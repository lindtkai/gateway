`timescale 1ns / 1ps

/*
=============================================================================
文件名    : gmii_to_internal.v
文件说明  : A1 §3.11 gmii转内部格式模块（含内部解析模块），剥离以太网/UDP/数据头还原内部格式
功能      : 解析 IPv4/UDP/VLAN 与 F1/F2 数据头、按 CAN/串口分流、输出目的通道号
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 §1.2 流程图 M2I 节点（DEC-03/05/08/13/14/42）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.11「gmii转内部格式模块」与 §1.2 流程图的 M2I 节点，
2. 完成 A1 §2.G 的第二次解包：通过自定义格式中的数据标志区分 CAN 与串口通道，
3. 剥离 Ethernet II / VLAN / IP / UDP 头及 4B Payload 数据头，还原 A1 附.5 内部格式。
4. 由于帧类型 F1/F2 位于 UDP 载荷起始字节，同样先暂存整帧并逐字节解析帧头，
5. 帧尾锁存 CAN/串口选路结果与目的通道号后再搬移载荷内容，避免帧首误判。
6. 方式 1（udp-dport）按 UDP 目的端口匹配 8 个串口源端口得到目标通道号；
7. 方式 2（自定义字段）按 2B 报文通道字段减 1 得到 0..7 通道号（DEC-03）。
8. CAN 与串口各配 10bit x 2048 输出缓存（DEC-13），满或帧头非法时整帧丢弃并计数（DEC-14）。
9. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module gmii_to_internal (
    input  wire         sys_clk,            // 125M 统一工作时钟
    input  wire         sys_rst_n,          // 低有效异步复位
    input  wire [7:0]   gmii_rxd,           // §3.10 输出客户帧字节
    input  wire         gmii_rx_dv,         // GMII 接收有效
    input  wire         gmii_rx_er,         // GMII 接收错误
    input  wire         gmii_sof,           // GMII 帧首指示
    input  wire         gmii_eof,           // GMII 帧尾指示
    input  wire [1:0]   decap_mode,         // 第三次解包方式 1=dport 2=通道号
    input  wire [127:0] cfg_uart_src_port,  // 8 路串口源端口号，方式 1 匹配用
    input  wire         can_ready,          // 下游 CAN 解包就绪
    input  wire         uart_ready,         // 下游 1 分 8 就绪
    output wire [7:0]   can_data_out,       // 还原的 CAN 内部格式数据
    output wire [2:0]   can_ctrl_out,       // CAN 侧 {sof,eof,valid}
    output wire [7:0]   uart_data_out,      // 还原的串口内部格式数据
    output wire [2:0]   uart_ctrl_out,      // 串口侧 {sof,eof,valid}
    output wire [15:0]  udp_dport,          // 解析得到的 UDP 目的端口
    output wire [7:0]   hdr_type,           // 解析得到的数据头通道标识 F1/F2
    output wire [2:0]   dst_ch_idx,         // 1 分 8 目标通道号 0..7
    output wire [31:0]  can_frame_cnt,      // CAN 侧还原帧计数
    output wire [31:0]  uart_frame_cnt,     // 串口侧还原帧计数
    output wire [31:0]  err_cnt             // 帧头非法或缓存溢出丢弃计数
    );

    localparam [2:0] M2I_STATE_IDLE = 3'd0;  // 等待客户帧首
    localparam [2:0] M2I_STATE_RECV = 3'd1;  // 暂存整帧并解析帧头
    localparam [2:0] M2I_STATE_OUT  = 3'd2;  // 剥离头并搬移内容到出口
    localparam [2:0] M2I_STATE_DROP = 3'd3;  // 暂存满时整帧丢弃

    wire        stage_full;     // 暂存缓存满标志
    wire        stage_empty;    // 暂存缓存空标志
    wire [9:0]  stage_rdata;    // 暂存 FWFT 读出字
    wire        stage_wr;       // 暂存写使能
    wire        stage_rd;       // 暂存读使能
    wire [8:0]  payload_start;  // 内容起始字节序号 46 或 50
    wire        vlan_frame;     // 本帧含 4B VLAN tag
    wire        hdr_valid;      // 以太网/IP/UDP/数据头合法
    wire        can_route;      // 本帧送 CAN 侧
    wire        uart_route;     // 本帧送串口侧
    wire [7:0]  ch_match;       // 方式 1 源端口匹配向量
    wire [2:0]  ch_idx;         // 计算得到的目标通道号
    wire [1:0]  fifo_full;      // 2 路出口缓存满标志
    wire [1:0]  fifo_empty;     // 2 路出口缓存空标志
    wire [19:0] fifo_rdata;     // 2 路出口 FWFT 读出
    wire [1:0]  out_wr;         // 2 路出口写使能 0=CAN 1=串口
    wire [1:0]  out_rd;         // 2 路出口读使能
    reg  [2:0]  cur_state;      // 三段式 FSM 当前状态
    reg  [2:0]  nxt_state;      // 三段式 FSM 组合次态
    reg  [8:0]  byte_idx;       // 帧接收字节序号
    reg  [15:0] eth_type;       // EtherType 字段
    reg  [7:0]  eth_type_hi;    // EtherType 高字节暂存
    reg  [7:0]  ip_proto;       // IP 协议号
    reg  [15:0] udp_dport_r;    // UDP 目的端口
    reg  [7:0]  dport_hi;       // UDP 目的端口高字节
    reg  [7:0]  hdr_type_r;     // 4B 数据头通道标识
    reg  [7:0]  hdr_cnt_r;      // 4B 数据头报文个数
    reg  [15:0] dst_ch;         // 2B 报文通道字段
    reg  [1:0]  route;          // 帧尾锁存的选路 1=CAN 2=串口
    reg  [2:0]  ch_idx_r;       // 帧尾锁存的目标通道号
    reg         out_drop;       // 搬移阶段出口满丢弃标志
    reg  [31:0] can_cnt;        // CAN 侧还原帧计数
    reg  [31:0] uart_cnt;       // 串口侧还原帧计数
    reg  [31:0] err_cnt_r;      // 非法或溢出丢弃计数
    wire [9:0]  can_word;       // CAN 出口读字拆分
    wire [9:0]  uart_word;      // 串口出口读字拆分

    /*
     帧头偏移：无 VLAN 时 IP 头在 12、UDP 载荷在 40、内容从 46 开始；
     有 VLAN 时依次右移 4 字节，内容从 50 开始。
     40/44 = 14(或18) + 20(IP) + 8(UDP)，再加 4B Payload 数据头即 44/48；
     因此内容首字节序号为 46/50，后续 2B 报文通道与 8B 时间戳属于内容部分，
     原样传给下游 uart_tx_fmt_conv.v 按 A1 §3.16 剥离，不在此处重复解析。
    */
    assign vlan_frame    = (eth_type == 16'h8100);                        // 0x8100 表示 VLAN 帧
    assign payload_start = vlan_frame ? 9'd50 : 9'd46;                    // 跳过 42/46B 头与 4B 数据头
    assign hdr_valid     = (eth_type == 16'h0800) && (ip_proto == 8'h11) &&
        (byte_idx >= (vlan_frame ? 9'd48 : 9'd44));
    assign can_route     = hdr_valid && (hdr_type_r == 8'hF1);            // F1 送 CAN 侧
    assign uart_route    = hdr_valid && (hdr_type_r == 8'hF2);            // F2 送串口侧
    assign stage_wr      = gmii_rx_dv && !stage_full && (cur_state == M2I_STATE_RECV);
    assign stage_rd      = (cur_state == M2I_STATE_OUT) && !stage_empty;  // 暂存读出使能
    assign out_wr[0]     = stage_rd && !out_drop && (byte_idx >= payload_start) && (route == 2'd1);
    assign out_wr[1]     = stage_rd && !out_drop && (byte_idx >= payload_start) && (route == 2'd2);
    assign out_rd[0]     = can_ready && !fifo_empty[0];                   // CAN 出口读使能
    assign out_rd[1]     = uart_ready && !fifo_empty[1];                  // 串口出口读使能
    assign can_data_out  = can_word[7:0];                                 // CAN 出口数据字节
    assign uart_data_out = uart_word[7:0];                                // 串口出口数据字节
    assign can_ctrl_out  = {fifo_rdata[9], fifo_rdata[8], out_rd[0]};     // CAN 侧帧边界控制
    assign uart_ctrl_out = {fifo_rdata[19], fifo_rdata[18], out_rd[1]};   // 串口侧帧边界控制
    assign udp_dport     = udp_dport_r;                                   // UDP 目的端口输出
    assign hdr_type      = hdr_type_r;                                    // 数据头标识输出
    assign dst_ch_idx    = ch_idx_r;                                      // 目标通道号输出
    assign can_frame_cnt = can_cnt;                                       // CAN 帧计数输出
    assign uart_frame_cnt = uart_cnt;                                     // 串口帧计数输出
    assign err_cnt       = err_cnt_r;                                     // 丢弃帧计数输出
    /*
     出口读字拆分：避免对位选结果再次做部分位选的 Verilog-2005 语法限制。
    */
    assign can_word  = fifo_rdata[9:0];
    assign uart_word = fifo_rdata[19:10];

    /*
     方式 1 按 UDP 目的端口匹配 8 个串口源端口；方式 2 按 2B 报文通道 1..8 减 1。
     方式 1 要求软件配置 16 个源端口号互不相同、payload 中通道字段无效；
     方式 2 允许源端口重复、以 2B 报文通道字段定位目的口并支持混合通道组包（DEC-03）。
     未命中任何源端口或通道号越界时统一落到 7 号通道，由下游满丢包策略兜底，
     避免产生非法索引导致复合赋值越界。
    */
    genvar c_i;
    generate
        for (c_i = 0; c_i < 8; c_i = c_i + 1) begin : g_src_match
            assign ch_match[c_i] = (udp_dport_r == cfg_uart_src_port[c_i*16 +: 16]);
        end
    endgenerate
    assign ch_idx = (decap_mode == 2'd1) ?
        (ch_match[0] ? 3'd0 : ch_match[1] ? 3'd1 : ch_match[2] ? 3'd2 :
         ch_match[3] ? 3'd3 : ch_match[4] ? 3'd4 : ch_match[5] ? 3'd5 :
         ch_match[6] ? 3'd6 : ch_match[7] ? 3'd7 : 3'd7) :
        ((dst_ch >= 16'd1) && (dst_ch <= 16'd8)) ? (dst_ch[2:0] - 3'd1) : 3'd7;

    /*
     暂存缓存与 CAN/串口两路 2048B 出口缓存。
     三路缓存相互独立，使 CAN 与串口在 §1.2 中彻底分路，
     满足 A1 §2.E「CAN 数据和串口数据不能互转」的约束。
     每路出口满时单独置 fifo_full[0/1]，仅丢弃对应域的当前帧，
     避免某一域拥塞反压另一域导致全局停流（DEC-14）。
    */
    core_sync_fifo #(
        .C_DATA_WIDTH (10),
        .C_ADDR_WIDTH (11)
    ) u_stage_fifo (
        .clk         (sys_clk),                         // 125M 统一时钟
        .rst_n       (sys_rst_n),                       // 低有效复位
        .wr_en       (stage_wr),                        // 暂存写入
        .wr_data     ({gmii_sof, gmii_eof, gmii_rxd}),  // 打包帧边界
        .rd_en       (stage_rd),                        // 暂存读出
        .rd_data     (stage_rdata),                     // FWFT 读出字
        .full        (stage_full),                      // 满标志触发整帧丢弃
        .empty       (stage_empty),                     // 空标志
        .almost_full (),                                // 不用近满
        .data_count  ()                                 // 不用深度
    );
    genvar ch_i;
    generate
        for (ch_i = 0; ch_i < 2; ch_i = ch_i + 1) begin : g_m2i_fifo
            core_sync_fifo #(
                .C_DATA_WIDTH (10),
                .C_ADDR_WIDTH (11)
            ) u_ch_fifo (
            .clk         (sys_clk),                    // 125M 统一时钟
            .rst_n       (sys_rst_n),                  // 低有效复位
            .wr_en       (out_wr[ch_i]),               // 出口写使能
            .wr_data     (stage_rdata),                // 搬移内容字节
            .rd_en       (out_rd[ch_i]),               // 出口读使能
            .rd_data     (fifo_rdata[ch_i*10 +: 10]),  // FWFT 读出字
            .full        (fifo_full[ch_i]),            // 满标志
            .empty       (fifo_empty[ch_i]),           // 空标志
            .almost_full (),                           // 不用近满
            .data_count  ()                            // 不用深度
            );
        end
    endgenerate

    /*
     组合次态：RECV 暂存并解析，帧尾进入 OUT；暂存满或帧头非法进 DROP 丢弃。
     第二次解包依赖 UDP 载荷中的 F1/F2 标志，同样必须等帧尾才能确定 CAN/串口选路；
     把帧头字段校验放在 RECV 态实时进行，可在帧尚未结束时提前判定非法帧，
     避免把无效内容搬入下游缓存污染后续帧（DEC-14）。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            M2I_STATE_IDLE: begin
                if (gmii_rx_dv && gmii_sof) begin
                    if (stage_full) begin
                        nxt_state = M2I_STATE_DROP;
                    end else begin
                        nxt_state = M2I_STATE_RECV;
                    end
                end
            end
            M2I_STATE_RECV: begin
                if (!hdr_valid || (hdr_type_r != 8'hF1 && hdr_type_r != 8'hF2)) begin
                    nxt_state = M2I_STATE_DROP;
                end else if (gmii_rx_dv && gmii_eof) begin
                    nxt_state = M2I_STATE_OUT;
                end
            end
            M2I_STATE_OUT: begin
                if (stage_rd && stage_rdata[8]) begin
                    nxt_state = M2I_STATE_IDLE;
                end
            end
            M2I_STATE_DROP: begin
                if (gmii_rx_dv && gmii_eof) begin
                    nxt_state = M2I_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = M2I_STATE_IDLE;
            end
        endcase
    end

    /*
     时序解析：按 byte_idx 锁存协议字段、帧尾决定选路与通道号，
     搬移阶段遇出口满则丢弃同帧剩余内容并递增 err_cnt_r（DEC-14）。
     头部字节（byte_idx < payload_start）在 OUT 态只推进暂存读指针而不写入出口，
     相当于以字节序号完成「剥离以太网/UDP/数据头」而不必另存剥头后的副本；
     帧首 sof 与帧尾 eof 随内容字节一并写入出口缓存，供下游 1 分 8 识别帧边界。
     方式 1 与方式 2 统一在帧尾计算 ch_idx_r，使下游 data_demux8 接口与解包方式解耦。
     can_cnt/uart_cnt 只统计帧头合法且完成搬移的帧，便于与 §3.12 出口计数交叉核对。
     M2I_STATE_DROP 在帧首计一次 err_cnt_r，避免逐字节重复累计同一丢弃帧。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= M2I_STATE_IDLE;
            byte_idx    <= 9'd0;
            eth_type    <= 16'h0000;
            eth_type_hi <= 8'h00;
            ip_proto    <= 8'h00;
            udp_dport_r <= 16'h0000;
            dport_hi    <= 8'h00;
            hdr_type_r  <= 8'h00;
            hdr_cnt_r   <= 8'h00;
            dst_ch      <= 16'd0;
            route       <= 2'd0;
            ch_idx_r    <= 3'd0;
            out_drop    <= 1'b0;
            can_cnt     <= 32'd0;
            uart_cnt    <= 32'd0;
            err_cnt_r   <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == M2I_STATE_IDLE) begin
                byte_idx   <= 9'd0;
                eth_type   <= 16'h0000;
                ip_proto   <= 8'h00;
                hdr_type_r <= 8'h00;
                out_drop   <= 1'b0;
                if (gmii_rx_dv && gmii_sof) begin
                    byte_idx <= 9'd1;
                    if (stage_full) err_cnt_r <= err_cnt_r + 32'd1;
                end
            end else if (cur_state == M2I_STATE_RECV) begin
                if (gmii_rx_dv) begin
                    byte_idx <= byte_idx + 9'd1;
                    if (byte_idx == 9'd12) eth_type_hi <= gmii_rxd;
                    if (byte_idx == 9'd13) eth_type <= {eth_type_hi, gmii_rxd};
                    if (byte_idx == (vlan_frame ? 9'd25 : 9'd21)) ip_proto <= gmii_rxd;
                    if (byte_idx == (vlan_frame ? 9'd38 : 9'd34)) dport_hi <= gmii_rxd;
                    if (byte_idx == (vlan_frame ? 9'd39 : 9'd35)) begin
                        udp_dport_r <= {dport_hi, gmii_rxd};
                    end
                    if (byte_idx == (vlan_frame ? 9'd44 : 9'd40)) hdr_type_r <= gmii_rxd;
                    if (byte_idx == (vlan_frame ? 9'd45 : 9'd41)) hdr_cnt_r  <= gmii_rxd;
                    if (byte_idx == (vlan_frame ? 9'd46 : 9'd42)) dst_ch[15:8] <= gmii_rxd;
                    if (byte_idx == (vlan_frame ? 9'd47 : 9'd43)) dst_ch[7:0]  <= gmii_rxd;
                    if (gmii_eof) begin
                        if (can_route) begin
                            route    <= 2'd1;
                            can_cnt  <= can_cnt + 32'd1;
                        end else if (uart_route) begin
                            route    <= 2'd2;
                            uart_cnt <= uart_cnt + 32'd1;
                        end else begin
                            err_cnt_r <= err_cnt_r + 32'd1;
                        end
                        ch_idx_r <= ch_idx;
                    end
                end
            end else if (cur_state == M2I_STATE_OUT) begin
                if (stage_rd) begin
                    if (fifo_full[route == 2'd1 ? 1'b0 : 1'b1] && !out_drop) begin
                        out_drop  <= 1'b1;
                        err_cnt_r <= err_cnt_r + 32'd1;
                    end
                end
            end else if (cur_state == M2I_STATE_DROP) begin
                if (gmii_sof) err_cnt_r <= err_cnt_r + 32'd1;
            end
        end
    end

endmodule
