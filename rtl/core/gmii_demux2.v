`timescale 1ns / 1ps

/*
=============================================================================
文件名    : gmii_demux2.v
文件说明  : A1 §3.10 gmii-1分2模块（第一次解包：协议解析），按 UDP 目的端口分流客户帧与管理帧
功能      : 解析 Ethernet/VLAN/IP/UDP 头、匹配 16 个源端口号、2 路出口缓存与满丢包统计
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 §1.2 流程图 S12 节点（DEC-05/08/13/14/42）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.10「gmii-1分2模块」与 §1.2 流程图的「1分2 协议解析」节点，
2. 完成 A1 §2.G 的第一次解包：区分客户 can/串口数据帧与上管理口数据帧，
3. 判断条件为 UDP 目的端口号等于软件配置的 16 个源端口号之一（DEC-05）。
4. 由于 UDP 目的端口位于帧内第 34/38 字节，不能用帧首字段提前选路，
5. 故先写入一级 2048B 暂存缓存并从帧头逐字节解析，帧尾再锁存选路结果，
6. 随后按选路把整帧搬入出口 0（客户帧）或出口 1（管理帧/DSA）的 2048B 缓存。
7. 三级缓存均为 10bit x 2048（8bit 数据 + sof/eof，等效 2048B，DEC-13），
8. 任一缓存满时整帧丢弃并递增对应丢包计数（DEC-14），绝不输出半帧。
9. 入口与两路出口分别统计完整帧数，供 §3.18 寄存器控制与 CNT 汇总（DEC-20）。
10. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module gmii_demux2 (
    input  wire         sys_clk,         // 125M 统一工作时钟
    input  wire         sys_rst_n,       // 低有效异步复位
    input  wire [7:0]   gmii_rxd,        // P5 网口 GMII 接收字节
    input  wire         gmii_rx_dv,      // GMII 接收数据有效
    input  wire         gmii_rx_er,      // GMII 接收错误指示
    input  wire         gmii_sof,        // GMII 帧首指示
    input  wire         gmii_eof,        // GMII 帧尾指示
    input  wire [255:0] cfg_src_ports,   // 16 个源端口号，每路 16bit
    input  wire [1:0]   out_ready,       // 2 路下游就绪
    output wire [15:0]  gmii_data_out,   // 2 路 GMII 输出数据
    output wire [1:0]   gmii_en_out,     // 2 路 GMII 输出有效
    output wire [1:0]   gmii_sof_out,    // 2 路 GMII 帧首指示
    output wire [1:0]   gmii_eof_out,    // 2 路 GMII 帧尾指示
    output wire [1:0]   fifo_full,       // 2 路出口缓存满标志
    output wire [31:0]  in_frame_cnt,    // 入口完整帧计数
    output wire [31:0]  out0_frame_cnt,  // 出口 0 客户帧计数
    output wire [31:0]  out1_frame_cnt,  // 出口 1 管理帧计数
    output wire [31:0]  drop0_cnt,       // 出口 0 满丢包计数
    output wire [31:0]  drop1_cnt        // 出口 1 满丢包计数
    );

    localparam [2:0] DEMUX2_STATE_IDLE = 3'd0;  // 等待 GMII 帧首
    localparam [2:0] DEMUX2_STATE_RECV = 3'd1;  // 暂存整帧并解析帧头
    localparam [2:0] DEMUX2_STATE_OUT  = 3'd2;  // 按帧尾选路搬入出口缓存
    localparam [2:0] DEMUX2_STATE_DROP = 3'd3;  // 暂存缓存满时整帧丢弃

    wire        stage_full;   // 暂存缓存满标志
    wire        stage_empty;  // 暂存缓存空标志
    wire [9:0]  stage_rdata;  // 暂存缓存 FWFT 读出字
    wire        stage_wr;     // 暂存缓存写使能
    wire        stage_rd;     // 暂存缓存读使能
    wire [1:0]  fifo_empty;   // 2 路出口缓存空标志
    wire [19:0] out_rdata;    // 2 路出口 FWFT 读出
    wire [9:0]  word0;        // 出口 0 读出字
    wire [9:0]  word1;        // 出口 1 读出字
    wire [1:0]  out_wr;       // 2 路出口缓存写使能
    wire [1:0]  out_rd;       // 2 路出口缓存读使能
    wire        vlan_frame;   // 本帧含 4B VLAN tag
    wire        is_customer;  // UDP 目的端口命中源端口
    wire [1:0]  sel_out;      // 解析得到的选路出口
    wire        port_hit;     // 16 个源端口命中指示
    reg  [2:0]  cur_state;    // 三段式 FSM 当前状态
    reg  [2:0]  nxt_state;    // 三段式 FSM 组合次态
    reg  [8:0]  byte_idx;     // 帧接收字节序号 0..511
    reg  [15:0] eth_type;     // 以太网 EtherType 字段
    reg  [7:0]  eth_type_hi;  // EtherType 高字节暂存
    reg  [7:0]  ip_proto;     // IP 协议号，0x11 为 UDP
    reg  [15:0] udp_dport;    // 解析得到的 UDP 目的端口
    reg  [7:0]  dport_hi;     // UDP 目的端口高字节暂存
    reg  [1:0]  route;        // 帧尾锁存的选路结果
    reg         out_drop;     // 出口搬移阶段溢出丢弃标志
    reg  [31:0] in_cnt;       // 入口帧数
    reg  [31:0] out0_cnt;     // 出口 0 帧数
    reg  [31:0] out1_cnt;     // 出口 1 帧数
    reg  [31:0] drop0_r;      // 出口 0 丢包数
    reg  [31:0] drop1_r;      // 出口 1 丢包数

    /*
     帧头解析：EtherType 位于字节 12..13；VLAN tag 时 IP 头起点 16，否则 12。
     IP 协议号在 IP 起点 +9，UDP 目的端口在 IP 起点 +22..23。
     以 byte_idx 与 vlan_frame 比较而不是固定偏移，是为了同时兼容标准 Ethernet II
     与 DEC-15 优先级模式 2 插入的 4B VLAN tag，不需软件下发额外偏移寄存器。
     前导码与 FCS 已在 §3.8/§3.10 上游处理，本模块只见纯帧体字节。
    */
    assign vlan_frame  = (eth_type == 16'h8100);                         // 0x8100 表示插入 VLAN tag
    assign is_customer = (eth_type == 16'h0800) && (ip_proto == 8'h11) && port_hit;
    assign sel_out     = is_customer ? 2'd0 : 2'd1;                      // 客户帧走 0，管理帧走 1
    assign stage_wr    = gmii_rx_dv && !stage_full && (cur_state == DEMUX2_STATE_RECV);
    assign stage_rd    = (cur_state == DEMUX2_STATE_OUT) && !stage_empty;
    assign out_wr[0]   = stage_rd && !out_drop && !fifo_full[0] && (route == 2'd0);
    assign out_wr[1]   = stage_rd && !out_drop && !fifo_full[1] && (route == 2'd1);
    assign out_rd[0]   = out_ready[0] && !fifo_empty[0];                 // 出口 0 读使能
    assign out_rd[1]   = out_ready[1] && !fifo_empty[1];                 // 出口 1 读使能
    assign word0       = out_rdata[9:0];                                 // 出口 0 读出字
    assign word1       = out_rdata[19:10];                               // 出口 1 读出字
    assign gmii_data_out = {word1[7:0], word0[7:0]};                     // 2 路 GMII 输出字节
    assign gmii_en_out   = out_rd;                                       // 2 路输出有效
    assign gmii_sof_out  = {word1[9], word0[9]};                         // 2 路输出帧首
    assign gmii_eof_out  = {word1[8], word0[8]};                         // 2 路输出帧尾
    assign in_frame_cnt  = in_cnt;                                       // 入口帧计数输出
    assign out0_frame_cnt = out0_cnt;                                    // 出口 0 帧计数输出
    assign out1_frame_cnt = out1_cnt;                                    // 出口 1 帧计数输出
    assign drop0_cnt     = drop0_r;                                      // 出口 0 丢包输出
    assign drop1_cnt     = drop1_r;                                      // 出口 1 丢包输出

    /*
     16 个软件源端口匹配：源端口 0..15 对应 8 路 CAN + 8 路串口，
     生成循环展开比较，避免可变位宽索引综合出大选择器。
    */
    wire [15:0] port_match;
    genvar p_i;
    generate
        for (p_i = 0; p_i < 16; p_i = p_i + 1) begin : g_port_match
            assign port_match[p_i] = (udp_dport == cfg_src_ports[p_i*16 +: 16]);
        end
    endgenerate
    assign port_hit = (port_match != 16'h0000);

    /*
     暂存与两路出口缓存：均为 10bit x 2048，控制位随字节一起存储。
     10bit 中高 2 位为 sof/eof、低 8 位为数据，等效净数据容量 2048B（DEC-13）。
     把帧边界与数据同存一处，搬移时无需额外帧长表或状态位，
     避免缓存读写指针与帧边界寄存器之间出现跨拍不同步。
    */
    core_sync_fifo #(
        .C_DATA_WIDTH (10),
        .C_ADDR_WIDTH (11)
    ) u_stage_fifo (
        .clk         (sys_clk),                         // 125M 统一时钟
        .rst_n       (sys_rst_n),                       // 低有效复位
        .wr_en       (stage_wr),                        // 暂存写使能
        .wr_data     ({gmii_sof, gmii_eof, gmii_rxd}),  // 帧边界与字节
        .rd_en       (stage_rd),                        // 暂存读使能
        .rd_data     (stage_rdata),                     // FWFT 读出字
        .full        (stage_full),                      // 满标志触发整帧丢弃
        .empty       (stage_empty),                     // 空标志
        .almost_full (),                                // 不用近满
        .data_count  ()                                 // 不用深度
    );
    genvar ch_i;
    generate
        for (ch_i = 0; ch_i < 2; ch_i = ch_i + 1) begin : g_demux_fifo
            core_sync_fifo #(
                .C_DATA_WIDTH (10),
                .C_ADDR_WIDTH (11)
            ) u_ch_fifo (
            .clk         (sys_clk),                   // 125M 统一时钟
            .rst_n       (sys_rst_n),                 // 低有效复位
            .wr_en       (out_wr[ch_i]),              // 出口写使能
            .wr_data     (stage_rdata),               // 搬移暂存读出字
            .rd_en       (out_rd[ch_i]),              // 出口读使能
            .rd_data     (out_rdata[ch_i*10 +: 10]),  // FWFT 读出字
            .full        (fifo_full[ch_i]),           // 满标志
            .empty       (fifo_empty[ch_i]),          // 空标志
            .almost_full (),                          // 不用近满
            .data_count  ()                           // 不用深度
            );
        end
    endgenerate

    /*
     组合次态：帧首选路，RECV 暂存整帧，帧尾后进 OUT 搬移，暂存满进 DROP。
     采用「先暂存、后选路」而不是帧首直接选路，是因为第一次解包依据位于
     UDP 目的端口（帧内第 34 或 38 字节），帧首尚未到达该字段；
     若按上一帧残留端口锁存选路，会把管理帧误送客户通道或反之。
     OUT 态读完暂存最后一字节（eof 位为 1）才回 IDLE，保证帧原子性。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            DEMUX2_STATE_IDLE: begin
                if (gmii_rx_dv && gmii_sof) begin
                    if (stage_full) begin
                        nxt_state = DEMUX2_STATE_DROP;
                    end else begin
                        nxt_state = DEMUX2_STATE_RECV;
                    end
                end
            end
            DEMUX2_STATE_RECV: begin
                if (gmii_rx_dv && gmii_eof) begin
                    nxt_state = DEMUX2_STATE_OUT;
                end
            end
            DEMUX2_STATE_OUT: begin
                if (stage_rd && stage_rdata[8]) begin
                    nxt_state = DEMUX2_STATE_IDLE;
                end
            end
            DEMUX2_STATE_DROP: begin
                if (gmii_rx_dv && gmii_eof) begin
                    nxt_state = DEMUX2_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = DEMUX2_STATE_IDLE;
            end
        endcase
    end

    /*
     时序逻辑：逐字节解析帧头、帧尾锁存选路，搬移阶段检测出口满并整帧丢弃。
     出口满时只读丢弃暂存数据直至读到 eof，保证不向该出口输出半帧。
     之所以在帧尾而非帧首更新 in_cnt，是为了只统计真正完整收到的帧；
     在 eof 拍同时刷新 route，避免 OUT 态使用帧首阶段的旧选路值。
     drop0_r/drop1_r 各自独立累计，使软件可按客户口与管理口分别定位拥塞（DEC-20）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= DEMUX2_STATE_IDLE;
            byte_idx    <= 9'd0;
            eth_type    <= 16'h0000;
            eth_type_hi <= 8'h00;
            ip_proto    <= 8'h00;
            udp_dport   <= 16'h0000;
            dport_hi    <= 8'h00;
            route       <= 2'd1;
            out_drop    <= 1'b0;
            in_cnt      <= 32'd0;
            out0_cnt    <= 32'd0;
            out1_cnt    <= 32'd0;
            drop0_r     <= 32'd0;
            drop1_r     <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == DEMUX2_STATE_IDLE) begin
                byte_idx    <= 9'd0;
                eth_type    <= 16'h0000;
                ip_proto    <= 8'h00;
                udp_dport   <= 16'h0000;
                out_drop    <= 1'b0;
                if (gmii_rx_dv && gmii_sof) begin
                    byte_idx <= 9'd1;
                    route    <= sel_out;
                    if (stage_full) begin
                        if (sel_out == 2'd0) drop0_r <= drop0_r + 32'd1;
                        else drop1_r <= drop1_r + 32'd1;
                    end
                end
            end else if (cur_state == DEMUX2_STATE_RECV) begin
                if (gmii_rx_dv) begin
                    byte_idx <= byte_idx + 9'd1;
                    if (byte_idx == 9'd12) eth_type_hi <= gmii_rxd;
                    if (byte_idx == 9'd13) eth_type <= {eth_type_hi, gmii_rxd};
                    if (byte_idx == (vlan_frame ? 9'd25 : 9'd21)) ip_proto <= gmii_rxd;
                    if (byte_idx == (vlan_frame ? 9'd38 : 9'd34)) dport_hi <= gmii_rxd;
                    if (byte_idx == (vlan_frame ? 9'd39 : 9'd35)) begin
                        udp_dport <= {dport_hi, gmii_rxd};
                    end
                    if (gmii_eof) begin
                        in_cnt <= in_cnt + 32'd1;
                        route  <= sel_out;
                    end
                end
            end else if (cur_state == DEMUX2_STATE_OUT) begin
                if (stage_rd) begin
                    if (fifo_full[route] && !out_drop) begin
                        out_drop <= 1'b1;
                        if (route == 2'd0) drop0_r <= drop0_r + 32'd1;
                        else drop1_r <= drop1_r + 32'd1;
                    end
                    if (out_wr[route] && stage_rdata[8]) begin
                        if (route == 2'd0) out0_cnt <= out0_cnt + 32'd1;
                        else out1_cnt <= out1_cnt + 32'd1;
                    end
                end
            end
        end
    end

endmodule
