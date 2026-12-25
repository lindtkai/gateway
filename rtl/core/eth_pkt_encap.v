/*
=============================================================================
文件名    : eth_pkt_encap.v
文件说明  : A1 §3.7 以太网报文封装模块，按转发表添加 Ethernet II / VLAN / IP / UDP 头
功能      : ICB TBL 查表、IP 与 UDP 校验和计算、VLAN tag / DSCP 条件生效、2048B 缓存
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 §1.1 流程图 ENC 节点（DEC-01/03/09/12/15/28/40）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.7 与 §1.1 流程图的「以太网报文封装」节点，
2. 输入为 §3.6 输出的 Payload 内部格式（4B 数据头 + 串口/CAN 内容，A1 附.2/附.3），
3. 输出为完整以太网帧（不含前导码与 FCS，由 §3.8 补齐）：
4. 目的 MAC(6) + 源 MAC(6) + [4B VLAN tag] + 0x0800 + IP(20) + UDP(8) + Payload。
5. 查表索引按 DEC-40 表项编排 {源端口序号[3:0], 目的通道序号[2:0]}，
6. 帧首发起查表、帧尾锁存 151bit tbl_rsp_data，字段位布局与 reg_ctrl.v 严格一致。
7. 按 DEC-15/DEC-40 优先级规则：表项有效且优先级使能=1 且模式=1 时改 IP DSCP；
8. 模式=2 时在 Dmac/Smac 后插入 4B VLAN tag；优先级使能=0 发标准 Ethernet II 帧。
9. IP 头校验和按 RFC 791 反码和计算；UDP 校验和按 RFC 768 含伪首部与 Payload 计算。
10. 为在 UDP 头发出前得到完整校验和，采用单 FIFO 同拍读写回环扫描：
11. CSUM 态读出字节同拍写回同一 2048B 缓存并累加 16bit 字，扫描结束读指针自然归零，
12. 既避免第二份缓存也保证 2048B 数据容量口径（DEC-13）；帧长超 1500B 或数据头非法时整帧丢弃（DEC-14）。
13. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module eth_pkt_encap (
    input  wire         sys_clk,        // 125M 统一工作时钟
    input  wire         sys_rst_n,      // 低有效异步复位
    input  wire [7:0]   data_in,        // §3.6 输出 Payload 内部格式字节
    input  wire [2:0]   ctrl_in,        // {sof,eof,valid} 输入控制
    input  wire [3:0]   src_port_idx,   // 本帧源端口序号 0..15，查表索引高 4 位
    input  wire [15:0]  src_udp_port,   // 本通道 UDP 源端口号，填入 UDP 头
    input  wire [47:0]  local_mac,      // 本机 48bit MAC，填入以太网源 MAC
    input  wire [31:0]  local_ip,       // 全局单一源 IP，填入 IP 源地址
    input  wire         out_ready,      // §3.8 GMII 封装就绪，逐字节背压
    output wire         tbl_req_valid,  // ICB TBL 查表请求有效
    output wire [6:0]   tbl_req_index,  // ICB TBL 表项编号 0..127
    input  wire [150:0] tbl_rsp_data,   // ICB TBL 151bit 表项响应
    output wire [7:0]   data_out,       // 封装后以太网帧字节
    output wire [2:0]   ctrl_out,       // 封装后 {sof,eof,valid}
    output wire [31:0]  pkt_cnt         // 成功封装发送帧计数
    output wire [31:0]  err_cnt         // 数据头非法或超长整帧丢弃计数
    );

    /*
     状态编码：IDLE 等帧首，RECV 缓存并解析头字段，CSUM_INIT 初始化校验和，
     CSUM 回环扫描 Payload，CSUM_END 补奇数字节，HDR 输出帧头，PAYLOAD 输出内容，DROP 丢弃。
    */
    localparam [3:0] ENC_STATE_IDLE      = 4'd0;   // 等待 Payload 帧首
    localparam [3:0] ENC_STATE_RECV      = 4'd1;   // 缓存 Payload 并解析头字段
    localparam [3:0] ENC_STATE_CSUM_INIT = 4'd2;   // 初始化 UDP 伪首部累加和
    localparam [3:0] ENC_STATE_CSUM      = 4'd3;   // 回环扫描计算 UDP 校验和
    localparam [3:0] ENC_STATE_CSUM_END  = 4'd4;   // 补齐奇数长度末字并折叠
    localparam [3:0] ENC_STATE_HDR       = 4'd5;   // 输出以太网/VLAN/IP/UDP 头
    localparam [3:0] ENC_STATE_PAYLOAD   = 4'd6;   // 输出 Payload 内容
    localparam [3:0] ENC_STATE_DROP      = 4'd7;   // 非法帧整帧丢弃
    localparam [7:0] C_HDR_CH_CAN        = 8'hF1;  // A1 附.2 CAN 通道标识
    localparam [7:0] C_HDR_CH_UART       = 8'hF2;  // A1 附.2 串口通道标识

    wire        in_valid;       // 输入数据有效位
    wire        in_sof;         // 输入帧首指示
    wire        in_eof;         // 输入帧尾指示
    wire        fifo_full;      // 2048B Payload 缓存满标志
    wire        fifo_empty;     // 2048B Payload 缓存空标志
    wire [9:0]  fifo_rdata;     // FWFT 读出 10bit 字
    wire        csum_rd;        // 校验和回环扫描读使能
    wire        fifo_rd;        // Payload 缓存读使能
    wire        fifo_wr;        // Payload 缓存写使能
    wire [9:0]  fifo_wr_final;  // 实际写入缓存的 10bit 字
    wire        payload_bad;    // 数据头通道标识或报文个数非法
    wire        len_bad;        // 长度字段或总帧长越界
    wire        hdr_valid;      // 输出字节有效
    wire        hdr_sof;        // 输出帧首指示
    wire        hdr_eof;        // 输出帧尾指示
    wire [7:0]  hdr_byte;       // 当前输出帧头字节
    wire [5:0]  hdr_last;       // 帧头末字节序号 41 或 45
    reg  [3:0]  cur_state;      // 三段式 FSM 当前状态
    reg  [3:0]  nxt_state;      // 三段式 FSM 组合次态
    reg  [15:0] payload_len;    // 已接收 Payload 字节数
    reg  [15:0] final_len;      // 本帧 Payload 总字节数
    reg  [15:0] csum_idx;       // 校验和扫描字节序号
    reg  [7:0]  word_hi;        // UDP 校验和奇数字节暂存高字节
    reg  [5:0]  hdr_idx;        // 输出头字节序号 0..45
    reg  [15:0] payload_left;   // 输出阶段剩余 Payload 字节
    reg  [15:0] exp_len;        // 4B 数据头声明的内容长度
    reg  [7:0]  hdr_type;       // 数据头通道标识 F1/F2
    reg  [7:0]  hdr_cnt;        // 数据头报文个数 n
    reg  [15:0] dst_ch;         // 数据内容 2B 目的通道
    reg  [150:0] tbl_rsp_l;     // 帧尾锁存的查表结果
    reg  [19:0] csum_acc;       // UDP 校验和 20bit 累加器
    wire [15:0] udp_chksum;     // 计算得到的 UDP 校验和
    wire [15:0] ip_chksum;      // 计算得到的 IP 头校验和
    reg  [31:0] pkt_cnt_r;      // 成功封装帧计数
    reg  [31:0] err_cnt_r;      // 非法帧丢弃计数

    /*
     151bit 转发表响应位切分，与 rtl/core/reg_ctrl.v 的拼装顺序严格一致。
     锁存 tbl_rsp_l 而不是直连 tbl_rsp_data，保证帧封装期间查表口可被下一帧复用。
    */
    wire        tbl_valid;      // 表项有效使能
    wire        tbl_pri_en;     // 表项优先级使能
    wire [1:0]  tbl_pri_mode;   // 1=改 DSCP 2=插 VLAN tag
    wire [2:0]  tbl_dscp;       // IP DSCP 优先级 0..7
    wire [11:0] tbl_vlan_id;    // VLAN ID 12bit
    wire [15:0] tbl_tpid;       // VLAN TPID，默认 0x8100
    wire [2:0]  tbl_pcp;        // VLAN PCP 3bit
    wire        tbl_dei;        // VLAN DEI 1bit
    wire [47:0] tbl_dst_mac;    // 目的 MAC 48bit
    wire [31:0] tbl_dst_ip;     // 目的 IP 32bit
    wire [15:0] tbl_dst_port;   // 目的 UDP 端口 16bit
    wire        vlan_en;        // 本帧是否插入 4B VLAN tag
    wire        dscp_en;        // 本帧是否改写 IP DSCP
    wire [7:0]  ip_tos;         // IP 服务类型字节
    wire [15:0] udp_len;        // UDP 长度 8 + Payload
    wire [15:0] ip_total_len;   // IP 总长 20 + 8 + Payload
    wire [15:0] eth_total_len;  // 以太网帧长，含 VLAN 时加 4B
    wire [15:0] cur_len;        // 接收中实时帧长，避免沿用上一帧锁存值

    assign tbl_valid    = tbl_rsp_l[150];                         // 表项有效位
    assign tbl_pri_en   = tbl_rsp_l[149];                         // 优先级使能位
    assign tbl_pri_mode = tbl_rsp_l[148:147];                     // 优先级模式 1=DSCP 2=VLAN
    assign tbl_dscp     = tbl_rsp_l[146:144];                     // DSCP 值
    assign tbl_vlan_id  = tbl_rsp_l[143:132];                     // VLAN ID
    assign tbl_tpid     = tbl_rsp_l[131:116];                     // VLAN TPID
    assign tbl_pcp      = tbl_rsp_l[115:113];                     // VLAN PCP
    assign tbl_dei      = tbl_rsp_l[112];                         // VLAN DEI
    assign tbl_dst_mac  = tbl_rsp_l[111:64];                      // 目的 MAC
    assign tbl_dst_ip   = tbl_rsp_l[63:32];                       // 目的 IP
    assign tbl_dst_port = tbl_rsp_l[31:16];                       // 目的 UDP 端口
    assign vlan_en      = tbl_valid && tbl_pri_en && (tbl_pri_mode == 2'd2);
    assign dscp_en      = tbl_valid && tbl_pri_en && (tbl_pri_mode == 2'd1);
    assign ip_tos       = dscp_en ? {tbl_dscp, 5'b00000} : 8'h00; // DSCP 占 TOS 高 6bit
    assign udp_len      = 16'd8 + final_len;                      // UDP 头 8B + Payload
    assign ip_total_len = 16'd28 + final_len;                     // IP 头 20B + UDP 8B + Payload
    assign cur_len       = (cur_state == ENC_STATE_RECV) ? (payload_len + 16'd1) : final_len;
    assign eth_total_len = 16'd46 + cur_len;                      // 按最坏含 VLAN 头 46B 判 MTU

    assign in_valid      = ctrl_in[0];                                   // 输入 valid 位
    assign in_sof        = ctrl_in[2];                                   // 输入 sof 位
    assign in_eof        = ctrl_in[1];                                   // 输入 eof 位
    assign tbl_req_index = {src_port_idx, dst_ch[2:0]};                  // DEC-40 索引=源端口序号+目的序号
    assign tbl_req_valid = (cur_state == ENC_STATE_IDLE) && in_valid && in_sof;
    assign payload_bad   = ((hdr_type != C_HDR_CH_CAN) && (hdr_type != C_HDR_CH_UART)) ||
    assign len_bad       = ((exp_len + 16'd4) != cur_len) || (eth_total_len > 16'd1500);
    assign hdr_last      = vlan_en ? 6'd45 : 6'd41;                      // 有 VLAN 头长 46B，否则 42B
    assign hdr_valid     = out_ready && out_active;                      // 下游就绪才输出
    assign hdr_sof       = hdr_valid && (cur_state == ENC_STATE_HDR) && (hdr_idx == 6'd0);
    assign hdr_eof       = hdr_valid && (cur_state == ENC_STATE_PAYLOAD) && (payload_left == 16'd1);
    assign pkt_cnt       = pkt_cnt_r;                                    // 成功帧计数输出
    assign err_cnt       = err_cnt_r;                                    // 丢弃帧计数输出

    /*
     次级组合判定与 FIFO 控制：同拍读写回环保证校验和扫描不消耗第二份缓存。
    */
    wire        hdr_chk;                                                  // 报文个数非 1 亦判非法
    wire        len_chk;                                                  // 空帧亦判非法
    assign hdr_chk       = (hdr_cnt != 8'h01);                            // 单帧仅承载 1 条内容
    assign len_chk       = (hdr_cnt == 8'h00) || (cur_len < 16'd14);      // 至少含 4B 头 + 10B 通道时标
    assign csum_rd       = (cur_state == ENC_STATE_CSUM) && !fifo_empty;  // 校验和扫描读缓存
    assign fifo_rd       = csum_rd || (out_ready && !fifo_empty &&        // 扫描或输出读使能
    assign fifo_wr       = ((cur_state == ENC_STATE_RECV) && in_valid && !fifo_full) || csum_rd;
    assign fifo_wr_final = (cur_state == ENC_STATE_CSUM) ? fifo_rdata : {in_sof, in_eof, data_in};
    assign data_out      = (cur_state == ENC_STATE_HDR) ? hdr_byte : fifo_rdata[7:0];
    assign ctrl_out      = {hdr_sof, hdr_eof, hdr_valid};                 // 输出帧边界控制
        (cur_state == ENC_STATE_PAYLOAD));
    /*
     输出有效阶段合并头与 Payload 两态，供 hdr_valid 与帧边界控制共用，
     避免两处状态判定不一致导致某拍数据有效但 sof/eof 缺失。
    */
    wire out_active;
    assign out_active = (cur_state == ENC_STATE_HDR) || (cur_state == ENC_STATE_PAYLOAD);

    /*
     Payload 缓存：RECV 写入，CSUM 回环扫描，PAYLOAD 读出（2048B 口径，DEC-13）。
    */
    core_sync_fifo #(
        .C_DATA_WIDTH (10),
        .C_ADDR_WIDTH (11)
    ) u_payload_fifo (
        .clk         (sys_clk),        // 125M 统一时钟
        .rst_n       (sys_rst_n),      // 低有效复位
        .wr_en       (fifo_wr),        // 接收或扫描回写使能
        .wr_data     (fifo_wr_final),  // 写入字
        .rd_en       (fifo_rd),        // 扫描或输出读使能
        .rd_data     (fifo_rdata),     // FWFT 读出字
        .full        (fifo_full),      // 满标志触发整帧丢弃
        .empty       (fifo_empty),     // 空标志
        .almost_full (),               // 整帧丢包不用近满
        .data_count  ()                // 占用深度留空
    );

    /*
     二进制反码求和折叠：20bit 累加和折回 16bit 再取反（RFC 791/768）。
     两次折叠足以把最多 10 个 16bit 字之和收敛到 16bit 以内；
     采用纯组合连线而非 function，便于综合工具共享加法器并避免函数体 begin 排版冲突。
    */
    wire [19:0] ip_sum_f1;                                                  // IP 校验和一次折叠
    wire [19:0] ip_sum_f2;                                                  // IP 校验和二次折叠
    wire [19:0] csum_f1;                                                    // UDP 校验和一次折叠
    wire [19:0] csum_f2;                                                    // UDP 校验和二次折叠
    assign ip_sum_f1 = {15'd0, ip_sum[19:16]} + {4'd0, ip_sum[15:0]};       // 进位折回低 16 位
    assign ip_sum_f2 = {15'd0, ip_sum_f1[19:16]} + {4'd0, ip_sum_f1[15:0]}; // 再次折回消除进位
    assign ip_chksum = ~ip_sum_f2[15:0];                                    // 反码得到 IP 头校验和
    assign csum_f1 = {15'd0, csum_final[19:16]} + {4'd0, csum_final[15:0]}; // UDP 进位折回
    assign csum_f2 = {15'd0, csum_f1[19:16]} + {4'd0, csum_f1[15:0]};       // UDP 再次折回
    assign udp_chksum = ~csum_f2[15:0];                                     // 组合 UDP 校验和

    /*
     IP 头与 UDP 伪首部校验和组合累加：基于帧尾锁存的 tbl_rsp_l。
    */
    wire [159:0] ip_hdr;        // IPv4 固定 20B 头部字段
    wire [63:0]  udp_hdr;       // UDP 固定 8B 头部字段
    wire [335:0] hdr_no_vlan;   // 标准 Ethernet II 整头 42B
    wire [367:0] hdr_vlan;      // 含 VLAN tag 整头 46B
    wire [19:0]  ip_sum;        // IP 头校验和累加项
    wire [19:0]  udp_init_sum;  // UDP 伪首部与头初始累加项
    assign ip_hdr = {8'h45, ip_tos, ip_total_len, 16'h0000, 16'h4000,
        8'h40, 8'h11, ip_chksum, local_ip, tbl_dst_ip};
    assign udp_hdr = {src_udp_port, tbl_dst_port, udp_len, udp_chksum};
    assign hdr_no_vlan = {tbl_dst_mac, local_mac, 16'h0800, ip_hdr, udp_hdr};
    assign hdr_vlan = {tbl_dst_mac, local_mac, tbl_tpid,
        {tbl_pcp, tbl_dei, tbl_vlan_id[11:8]}, tbl_vlan_id[7:0],
        16'h0800, ip_hdr, udp_hdr};
    assign hdr_byte = vlan_en ? hdr_vlan[hdr_idx*8 +: 8] : hdr_no_vlan[hdr_idx*8 +: 8];
    assign ip_sum = {4'd0, 16'h4500} + {4'd0, {8'd0, ip_tos}} +
        {4'd0, ip_total_len} + {4'd0, 16'h4000} + {4'd0, 16'h4011} +
        {4'd0, local_ip[31:16]} + {4'd0, local_ip[15:0]} +
        {4'd0, tbl_dst_ip[31:16]} + {4'd0, tbl_dst_ip[15:0]};
    assign udp_init_sum = {4'd0, local_ip[31:16]} + {4'd0, local_ip[15:0]} +
        {4'd0, tbl_dst_ip[31:16]} + {4'd0, tbl_dst_ip[15:0]} +
        {4'd0, 16'h0011} + {4'd0, udp_len} +
        {4'd0, src_udp_port} + {4'd0, tbl_dst_port};

    /*
     奇数字节末字补 0x00 后折叠，得到最终 UDP 校验和。
    */
    wire [19:0] csum_final;
    assign csum_final = final_len[0] ? (csum_acc + {word_hi, 8'h00}) : csum_acc;

    /*
     组合次态：RECV 收到 eof 进 CSUM_INIT，CSUM 扫完进 CSUM_END，
     CSUM_END 进 HDR，HDR 结束进 PAYLOAD，非法帧转 DROP 并等待 eof。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            ENC_STATE_IDLE: begin
                if (in_valid && in_sof) begin
                    nxt_state = ENC_STATE_RECV;
                end
            end
            ENC_STATE_RECV: begin
                if (payload_bad || hdr_chk || len_bad || len_chk || fifo_full) begin
                    nxt_state = ENC_STATE_DROP;
                end else if (in_valid && in_eof) begin
                    nxt_state = ENC_STATE_CSUM_INIT;
                end
            end
            ENC_STATE_CSUM_INIT: begin
                nxt_state = ENC_STATE_CSUM;
            end
            ENC_STATE_CSUM: begin
                if (csum_idx >= final_len) begin
                    nxt_state = ENC_STATE_CSUM_END;
                end
            end
            ENC_STATE_CSUM_END: begin
                nxt_state = ENC_STATE_HDR;
            end
            ENC_STATE_HDR: begin
                if (hdr_valid && (hdr_idx == hdr_last)) begin
                    nxt_state = ENC_STATE_PAYLOAD;
                end
            end
            ENC_STATE_PAYLOAD: begin
                if (hdr_eof) begin
                    nxt_state = ENC_STATE_IDLE;
                end
            end
            ENC_STATE_DROP: begin
                if (in_valid && in_eof) begin
                    nxt_state = ENC_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = ENC_STATE_IDLE;
            end
        endcase
    end

    /*
     时序输出：头字段解析、长度/校验和计算与帧计数。
     CSUM 态同拍读写回环，逐 16bit 字累加 Payload（奇数长度末字节补 0x00）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state    <= ENC_STATE_IDLE;
            payload_len  <= 16'd0;
            final_len    <= 16'd0;
            csum_idx     <= 16'd0;
            word_hi      <= 8'h00;
            hdr_idx      <= 6'd0;
            payload_left <= 16'd0;
            exp_len      <= 16'd0;
            hdr_type     <= 8'h00;
            hdr_cnt      <= 8'h00;
            dst_ch       <= 16'd0;
            tbl_rsp_l    <= 151'd0;
            csum_acc     <= 20'd0;
            pkt_cnt_r    <= 32'd0;
            err_cnt_r    <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == ENC_STATE_IDLE) begin
                payload_len  <= 16'd0;
                hdr_idx      <= 6'd0;
                payload_left <= 16'd0;
            end else if (cur_state == ENC_STATE_RECV) begin
                if (in_valid) begin
                    payload_len <= payload_len + 16'd1;
                    if (payload_len == 16'd0) hdr_type <= data_in;
                    if (payload_len == 16'd1) hdr_cnt  <= data_in;
                    if (payload_len == 16'd2) exp_len[15:8] <= data_in;
                    if (payload_len == 16'd3) exp_len[7:0]  <= data_in;
                    if (payload_len == 16'd4) dst_ch[15:8]  <= data_in;
                    if (payload_len == 16'd5) dst_ch[7:0]   <= data_in;
                end
                if (in_valid && in_eof) begin
                    final_len    <= payload_len + 16'd1;
                    payload_left <= payload_len + 16'd1;
                    tbl_rsp_l    <= tbl_rsp_data;
                end
            end
            if (cur_state == ENC_STATE_RECV &&
                (payload_bad || hdr_chk || len_bad || len_chk || fifo_full)) begin
                err_cnt_r <= err_cnt_r + 32'd1;
            end
            if (cur_state == ENC_STATE_CSUM_INIT) begin
                csum_acc  <= udp_init_sum;
                csum_idx  <= 16'd0;
                word_hi   <= 8'h00;
            end else if (cur_state == ENC_STATE_CSUM) begin
                if (csum_rd) begin
                    if (csum_idx[0]) begin
                        csum_acc <= csum_acc + {8'd0, word_hi, fifo_rdata[7:0]};
                        word_hi  <= 8'h00;
                    end else begin
                        word_hi <= fifo_rdata[7:0];
                    end
                    csum_idx <= csum_idx + 16'd1;
                end
            end else if (cur_state == ENC_STATE_CSUM_END) begin
                hdr_idx <= 6'd0;
            end
            if (hdr_valid && (cur_state == ENC_STATE_HDR)) begin
                hdr_idx <= hdr_idx + 6'd1;
            end else if (hdr_valid && (cur_state == ENC_STATE_PAYLOAD)) begin
                payload_left <= payload_left - 16'd1;
                if (hdr_eof) begin
                    pkt_cnt_r <= pkt_cnt_r + 32'd1;
                end
            end
        end
    end

endmodule
