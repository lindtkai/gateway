`timescale 1ns / 1ps

/*
=============================================================================
文件名    : eth_pkt_encap.v
文件说明  : A1 §3.7 以太网报文封装模块，按转发表添加 Ethernet II / VLAN / IP / UDP 头
功能      : 最多 8 目的遍历查表、IP 与 UDP 校验和计算、2048B 单帧缓存复用
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-032 落地 A1 §2.D 标准网关 8 组播/单播与 §2.E 中继回转 1→7 复制
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.7 与 §1.1 流程图的「以太网报文封装」节点，
2. 输入为 §3.6 输出的 Payload 内部格式（4B 数据头 + 串口/CAN 内容，A1 附.2/附.3），
3. 输出为完整以太网帧（不含前导码与 FCS，由 §3.8 补齐）：
4. 目的 MAC(6) + 源 MAC(6) + [4B VLAN tag] + 0x0800 + IP(20) + UDP(8) + Payload。
5. 按 A1 §2.D 与 DEC-26，一帧 Payload 可复制到最多 8 个目的：
6. 帧尾锁存后依次遍历目的序号 dst_idx=0..7，每次查 {src_port_idx, dst_idx} 表项，
7. 仅当 dst_mask[dst_idx]=1 且表项有效时独立计算 IP/UDP 校验和并输出一份以太网帧，
8. 标准网关模式 dst_mask=8'hFF（表项有效决定单播/组播），
9. 中继回转模式 dst_mask=rly_mask[源端口行] 且自动排除源口（最多 7 个同类目的）。
10. 单份 2048B 字节缓存 payload_mem 保存原始 Payload，多目的输出时按地址重复扫描，
11. 无需第二份帧缓存；151bit 字段布局与 reg_ctrl.v 严格一致（DEC-40）。
12. 按 DEC-15/DEC-40 优先级规则：表项有效且优先级使能=1 且模式=1 时改 IP DSCP；
13. 模式=2 时在 Dmac/Smac 后插入 4B VLAN tag；优先级使能=0 发标准 Ethernet II 帧。
14. 采用同步写、组合读的 2048B 分布式缓存，校验和扫描与帧输出各自从地址 0 起读，
15. 避免回环写回造成的读指针漂移，使任意目的序号都能重复读取同一份 Payload。
16. IP 头校验和按 RFC 791 反码和计算；UDP 校验和按 RFC 768 含伪首部与 Payload 计算。
17. 帧长超 1500B、内容超 1450B 或数据头非法时整帧丢弃并递增 err_cnt（DEC-12/14）。
18. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module eth_pkt_encap (
    input  wire         sys_clk,        // 125M 统一工作时钟
    input  wire         sys_rst_n,      // 低有效异步复位
    input  wire [7:0]   data_in,        // §3.6 输出 Payload 内部格式字节
    input  wire [2:0]   ctrl_in,        // {sof,eof,valid} 输入控制
    input  wire [3:0]   src_port_idx,   // 本帧源端口序号 0..15，查表索引高 4 位
    input  wire [15:0]  src_udp_port,   // 本通道 UDP 源端口号，填入 UDP 头
    input  wire [7:0]   dst_mask,       // 目的序号 0..7 允许发送掩码
    input  wire [47:0]  local_mac,      // 本机 48bit MAC，填入以太网源 MAC
    input  wire [31:0]  local_ip,       // 全局单一源 IP，填入 IP 源地址
    input  wire         out_ready,      // §3.8 GMII 封装就绪，逐字节背压
    output wire        in_ready,        // 空闲或丢弃态可接收，供 §3.6 背压
    output wire         tbl_req_valid,  // ICB TBL 查表请求有效
    output wire [6:0]   tbl_req_index,  // ICB TBL 表项编号 0..127
    input  wire [150:0] tbl_rsp_data,   // ICB TBL 151bit 表项响应
    output wire [7:0]   data_out,       // 封装后以太网帧字节
    output wire [2:0]   ctrl_out,       // 封装后 {sof,eof,valid}
    output wire [31:0]  pkt_cnt,        // 成功封装发送帧计数
    output wire [31:0]  err_cnt         // 数据头非法或超长整帧丢弃计数
    );

    /*
     状态编码：IDLE 等帧首，RECV 缓存并解析头字段，TBL_REQ/TBL_WAIT 逐目的查表，
     CSUM_INIT/CSUM/CSUM_END 计算 UDP 校验和，HDR 输出帧头，PAYLOAD 输出内容，
     NEXT_DST 推进目的序号，DROP 丢弃非法帧。
    */
    localparam [3:0] ENC_STATE_IDLE      = 4'd0;      // 等待 Payload 帧首
    localparam [3:0] ENC_STATE_RECV      = 4'd1;      // 缓存 Payload 并解析头字段
    localparam [3:0] ENC_STATE_TBL_REQ   = 4'd2;      // 发起当前目的序号查表
    localparam [3:0] ENC_STATE_TBL_WAIT  = 4'd3;      // 锁存查表结果并判有效
    localparam [3:0] ENC_STATE_CSUM_INIT = 4'd4;      // 初始化 UDP 伪首部累加和
    localparam [3:0] ENC_STATE_CSUM      = 4'd5;      // 顺序扫描 Payload 计算校验和
    localparam [3:0] ENC_STATE_CSUM_END  = 4'd6;      // 补齐奇数长度末字并折叠
    localparam [3:0] ENC_STATE_HDR       = 4'd7;      // 输出以太网/VLAN/IP/UDP 头
    localparam [3:0] ENC_STATE_PAYLOAD   = 4'd8;      // 输出 Payload 内容
    localparam [3:0] ENC_STATE_NEXT_DST  = 4'd9;      // 推进下一目的序号或结束
    localparam [3:0] ENC_STATE_DROP      = 4'd10;     // 非法帧整帧丢弃
    localparam [7:0] C_HDR_CH_CAN        = 8'hF1;     // A1 附.2 CAN 通道标识
    localparam [7:0] C_HDR_CH_UART       = 8'hF2;     // A1 附.2 串口通道标识
    localparam [15:0] C_MAX_CONTENT      = 16'd1450;  // 单帧最大内容长度，DEC-12

    wire        in_valid;              // 输入数据有效位
    wire        in_sof;                // 输入帧首指示
    wire        in_eof;                // 输入帧尾指示
    wire        hdr_ready;             // 前 2B 头字段已锁存
    wire        len_ready;             // 前 4B 长度字段已锁存
    wire        payload_bad;           // 数据头通道标识非法
    wire        len_bad;               // 长度字段或总帧长越界
    wire        hdr_chk;               // 报文个数为 0 判非法
    wire        len_chk;               // 空帧或过短帧判非法
    wire        content_over;          // 已收字节达到 1450B 上限
    wire        recv_bad;              // 接收阶段任一非法条件
    wire        out_active;            // 帧头或内容输出阶段
    wire        hdr_valid;             // 输出字节有效
    wire        hdr_sof;               // 输出帧首指示
    wire        hdr_eof;               // 输出帧尾指示
    wire [7:0]  hdr_byte;              // 当前输出帧头字节
    wire [7:0]  csum_byte;             // 校验和扫描读出的字节
    wire [5:0]  hdr_last;              // 帧头末字节序号 41 或 45
    wire [15:0] udp_chksum;            // 计算得到的 UDP 校验和
    wire [15:0] ip_chksum;             // 计算得到的 IP 头校验和
    wire [19:0] csum_final;            // 奇数长度补字后的校验和累加
    reg  [3:0]  cur_state;             // 三段式 FSM 当前状态
    reg  [3:0]  nxt_state;             // 三段式 FSM 组合次态
    reg  [15:0] payload_len;           // 已接收 Payload 字节数
    reg  [15:0] final_len;             // 本帧 Payload 总字节数
    reg  [15:0] csum_idx;              // 校验和扫描字节序号
    reg  [15:0] out_idx;               // Payload 输出字节序号
    reg  [7:0]  word_hi;               // UDP 校验和奇数字节暂存高字节
    reg  [5:0]  hdr_idx;               // 输出头字节序号 0..45
    reg  [2:0]  dst_idx;               // 当前遍历目的序号 0..7
    reg  [15:0] exp_len;               // 4B 数据头声明的内容长度
    reg  [7:0]  hdr_type;              // 数据头通道标识 F1/F2
    reg  [7:0]  hdr_cnt;               // 数据头报文个数 n
    reg  [15:0] dst_ch;                // 数据内容 2B 目的通道
    reg  [150:0] tbl_rsp_l;            // 当前目的锁存的查表结果
    reg  [19:0] csum_acc;              // UDP 校验和 20bit 累加器
    reg  [31:0] pkt_cnt_r;             // 成功封装帧计数
    reg  [31:0] err_cnt_r;             // 非法帧丢弃计数
    reg  [7:0]  payload_mem [0:2047];  // 2048B 单帧缓存，多目的重复扫描

    /*
     151bit 转发表响应位切分，与 rtl/core/reg_ctrl.v 的拼装顺序严格一致。
     锁存 tbl_rsp_l 而不是直连 tbl_rsp_data，保证头输出与校验和计算期间字段稳定。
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
    wire        vlan_en;        // 本目的帧是否插入 4B VLAN tag
    wire        dscp_en;        // 本目的帧是否改写 IP DSCP
    wire [7:0]  ip_tos;         // IP 服务类型字节
    wire [15:0] udp_len;        // UDP 长度 8 + Payload
    wire [15:0] ip_total_len;   // IP 总长 20 + 8 + Payload
    wire [15:0] eth_total_len;  // 含 VLAN 最坏以太网帧长判 MTU
    wire [15:0] cur_len;        // 接收中实时帧长，避免沿用上一帧锁存值

    assign tbl_valid    = tbl_rsp_l[150];                       // 表项有效位
    assign tbl_pri_en   = tbl_rsp_l[149];                       // 优先级使能位
    assign tbl_pri_mode = tbl_rsp_l[148:147];                   // 优先级模式 1=DSCP 2=VLAN
    assign tbl_dscp     = tbl_rsp_l[146:144];                   // DSCP 值
    assign tbl_vlan_id  = tbl_rsp_l[143:132];                   // VLAN ID
    assign tbl_tpid     = tbl_rsp_l[131:116];                   // VLAN TPID
    assign tbl_pcp      = tbl_rsp_l[115:113];                   // VLAN PCP
    assign tbl_dei      = tbl_rsp_l[112];                       // VLAN DEI
    assign tbl_dst_mac  = tbl_rsp_l[111:64];                    // 目的 MAC
    assign tbl_dst_ip   = tbl_rsp_l[63:32];                     // 目的 IP
    assign tbl_dst_port = tbl_rsp_l[31:16];                     // 目的 UDP 端口
    assign vlan_en      = tbl_valid && tbl_pri_en && (tbl_pri_mode == 2'd2);
    assign dscp_en      = tbl_valid && tbl_pri_en && (tbl_pri_mode == 2'd1);
    assign ip_tos       = dscp_en ? {tbl_dscp, 5'b00000} : 8'h00;
    assign udp_len      = 16'd8 + final_len;                    // UDP 头 8B + Payload
    assign ip_total_len = 16'd28 + final_len;                   // IP 头 20B + UDP 8B + Payload
    assign cur_len      = (cur_state == ENC_STATE_RECV) ? (payload_len + 16'd1) : final_len;
    assign eth_total_len = 16'd46 + cur_len;                    // 46B 最坏头长加 Payload 判 1500B MTU

    /*
     输入头字段解析、接收越界判定与目的查表控制：
     CAN 合包可能产生 n>1 的 Payload，故仅禁止 n=0，长度由 exp_len 统一约束。
    */
    assign in_valid      = ctrl_in[0];                                      // 输入 valid 位
    assign in_sof        = ctrl_in[2];                                      // 输入 sof 位
    assign in_eof        = ctrl_in[1];                                      // 输入 eof 位
    assign tbl_req_index = {src_port_idx, dst_idx};                         // DEC-40 索引
    assign tbl_req_valid = (cur_state == ENC_STATE_TBL_REQ);                // 逐目的查表
    assign hdr_ready     = (payload_len >= 16'd2);                          // 前 2B 已锁存
    assign len_ready     = (payload_len >= 16'd4);                          // 长度字段已锁存
    assign payload_bad   = hdr_ready && ((hdr_type != C_HDR_CH_CAN) &&      // 通道标识
        (hdr_type != C_HDR_CH_UART));       // 仅 F1/F2 合法
    assign hdr_chk       = hdr_ready && (hdr_cnt == 8'h00);                 // 报文个数非 0
    assign len_chk       = len_ready && (cur_len < 16'd14);                 // 至少 14B 内容
    assign content_over  = in_valid && (payload_len >= C_MAX_CONTENT);      // 超 1450B 丢弃
    assign len_bad       = len_ready && (((exp_len + 16'd4) != cur_len) ||  // 长度校验
        (eth_total_len > 16'd1500));       // 含 VLAN 不超 1500B
    assign recv_bad      = payload_bad || hdr_chk || len_bad ||             // 接收非法汇总
        len_chk || content_over;           // 任一越界整帧丢弃
    assign out_active    = (cur_state == ENC_STATE_HDR) ||                  // 输出阶段
        (cur_state == ENC_STATE_PAYLOAD);  // 内容输出阶段
    assign hdr_valid     = out_ready && out_active;                         // 下游就绪才输出
    assign hdr_sof       = hdr_valid && (cur_state == ENC_STATE_HDR) &&     // 帧首
        (hdr_idx == 6'd0);                 // 帧头首字节置 sof
    assign hdr_eof       = hdr_valid && (cur_state == ENC_STATE_PAYLOAD) && // 帧尾
        (out_idx == (final_len - 16'd1)); // 内容末字节置 eof
    assign hdr_last      = vlan_en ? 6'd45 : 6'd41;                         // 头长 46/42B
    assign csum_byte     = payload_mem[csum_idx[10:0]];                     // 组合读缓存
    assign pkt_cnt       = pkt_cnt_r;                                       // 成功帧计数
    assign err_cnt       = err_cnt_r;                                       // 丢弃帧计数
    assign in_ready      = (cur_state == ENC_STATE_IDLE) ||                 // 空闲/丢弃态
        (cur_state == ENC_STATE_DROP);      // 多目的复制期间阻断 §3.6 新帧
    /*
     输出数据选择：头阶段输出拼装字节，内容阶段按 out_idx 重读同一份 Payload 缓存。
    */
    assign data_out      = (cur_state == ENC_STATE_HDR) ? hdr_byte :        // 帧头或内容
        payload_mem[out_idx[10:0]];        // 按输出序号重读缓存
    assign ctrl_out      = {hdr_sof, hdr_eof, hdr_valid};                   // 输出帧边界控制

    /*
     二进制反码求和折叠：20bit 累加和折回 16bit 再取反（RFC 791/768）。
     采用纯组合连线而非 function，便于综合工具共享加法器并避免函数体 begin 排版冲突。
    */
    wire [19:0] ip_sum;                                                     // IP 头校验和累加项
    wire [19:0] udp_init_sum;                                               // UDP 伪首部与头初始累加项
    wire [19:0] ip_sum_f1;                                                  // IP 校验和一次折叠
    wire [19:0] ip_sum_f2;                                                  // IP 校验和二次折叠
    wire [19:0] csum_f1;                                                    // UDP 校验和一次折叠
    wire [19:0] csum_f2;                                                    // UDP 校验和二次折叠
    assign ip_sum_f1  = {15'd0, ip_sum[19:16]} + {4'd0, ip_sum[15:0]};      // 进位折回低 16 位
    assign ip_sum_f2  = {15'd0, ip_sum_f1[19:16]} + {4'd0, ip_sum_f1[15:0]};
    assign ip_chksum  = ~ip_sum_f2[15:0];                                   // 反码得到 IP 头校验和
    assign csum_f1    = {15'd0, csum_final[19:16]} + {4'd0, csum_final[15:0]};
    assign csum_f2    = {15'd0, csum_f1[19:16]} + {4'd0, csum_f1[15:0]};    // UDP 再次折回
    assign udp_chksum = ~csum_f2[15:0];                                     // 组合 UDP 校验和

    /*
     IP 头与 UDP 伪首部校验和组合累加：基于当前目的锁存的 tbl_rsp_l。
    */
    wire [159:0] ip_hdr;        // IPv4 固定 20B 头部字段
    wire [63:0]  udp_hdr;       // UDP 固定 8B 头部字段
    wire [335:0] hdr_no_vlan;   // 标准 Ethernet II 整头 42B
    wire [367:0] hdr_vlan;      // 含 VLAN tag 整头 46B
    assign ip_hdr = {8'h45, ip_tos, ip_total_len, 16'h0000, 16'h4000,
        8'h40, 8'h11, ip_chksum, local_ip, tbl_dst_ip}; // IPv4 20B：TTL=64、UDP
    assign udp_hdr = {src_udp_port, tbl_dst_port, udp_len, udp_chksum};
    assign hdr_no_vlan = {tbl_dst_mac, local_mac, 16'h0800, ip_hdr, udp_hdr};
    assign hdr_vlan = {tbl_dst_mac, local_mac, tbl_tpid,
        {tbl_pcp, tbl_dei, tbl_vlan_id[11:8]}, tbl_vlan_id[7:0], // TCI 与 VID 低 8 位
        16'h0800, ip_hdr, udp_hdr}; // 含 VLAN 的头共 46B
    assign hdr_byte = vlan_en ? hdr_vlan[hdr_idx*8 +: 8] : hdr_no_vlan[hdr_idx*8 +: 8];
    assign ip_sum = {4'd0, 16'h4500} + {4'd0, {8'd0, ip_tos}} +
        {4'd0, ip_total_len} + {4'd0, 16'h4000} + {4'd0, 16'h4011} +
        {4'd0, local_ip[31:16]} + {4'd0, local_ip[15:0]} +
        {4'd0, tbl_dst_ip[31:16]} + {4'd0, tbl_dst_ip[15:0]};
    assign udp_init_sum = {4'd0, local_ip[31:16]} + {4'd0, local_ip[15:0]} +
        {4'd0, tbl_dst_ip[31:16]} + {4'd0, tbl_dst_ip[15:0]} +
        {4'd0, 16'h0011} + {4'd0, udp_len} +
        {4'd0, src_udp_port} + {4'd0, tbl_dst_port};
    assign csum_final = final_len[0] ? (csum_acc + {word_hi, 8'h00}) : csum_acc;

    /*
     组合次态：帧尾查表遍历 0..7，表项有效且 dst_mask 允许才计算校验和并输出；
     非法帧转 DROP 并等待 eof，default 回 IDLE 保证任意态可恢复（规范 §11）。
    */
    always @(*) begin // 组合次态，默认保持当前状态
        nxt_state = cur_state; // 避免锁存器
        case (cur_state) // 按当前状态分分支
            ENC_STATE_IDLE: begin // 等帧首
                if (in_valid && in_sof) begin
                    nxt_state = ENC_STATE_RECV;
                end
            end
            ENC_STATE_RECV: begin
                if (recv_bad) begin
                    nxt_state = ENC_STATE_DROP;
                end else if (in_valid && in_eof) begin
                    nxt_state = ENC_STATE_TBL_REQ;
                end
            end
            ENC_STATE_TBL_REQ: begin // 发出查表请求
                nxt_state = ENC_STATE_TBL_WAIT; // 下一拍采样响应
            end
            ENC_STATE_TBL_WAIT: begin // 判表项有效与掩码
                if (tbl_rsp_data[150] && dst_mask[dst_idx]) begin
                    nxt_state = ENC_STATE_CSUM_INIT;
                end else begin
                    nxt_state = ENC_STATE_NEXT_DST;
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
                    nxt_state = ENC_STATE_NEXT_DST;
                end
            end
            ENC_STATE_NEXT_DST: begin // 目的序号推进
                if (dst_idx < 3'd7) begin // 还有未遍历目的
                    nxt_state = ENC_STATE_TBL_REQ; // 查下一目的
                end else begin
                    nxt_state = ENC_STATE_IDLE; // 全目的已完成
                end
            end
            ENC_STATE_DROP: begin // 等非法帧尾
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
     时序输出：RECV 写入单份缓存并解析头字段，CSUM 扫描计算校验和，
     每个目的从地址 0 重读 Payload，NEXT_DST 推进下一目的序号。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state    <= ENC_STATE_IDLE;
            payload_len  <= 16'd0;
            final_len    <= 16'd0;
            csum_idx     <= 16'd0;
            out_idx      <= 16'd0;
            word_hi      <= 8'h00;
            hdr_idx      <= 6'd0;
            dst_idx      <= 3'd0;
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
            if (cur_state == ENC_STATE_RECV && in_valid && !content_over) begin
                payload_mem[payload_len[10:0]] <= data_in;
                payload_len <= payload_len + 16'd1;
                if (payload_len == 16'd0) hdr_type <= data_in;
                if (payload_len == 16'd1) hdr_cnt  <= data_in;
                if (payload_len == 16'd2) exp_len[15:8] <= data_in;
                if (payload_len == 16'd3) exp_len[7:0]  <= data_in;
                if (payload_len == 16'd4) dst_ch[15:8]  <= data_in;
                if (payload_len == 16'd5) dst_ch[7:0]   <= data_in;
                if (in_eof) begin
                    final_len <= payload_len + 16'd1;
                    dst_idx   <= 3'd0;
                end
            end
            if (cur_state == ENC_STATE_RECV && recv_bad) begin
                err_cnt_r <= err_cnt_r + 32'd1;
            end
            if (cur_state == ENC_STATE_TBL_WAIT) begin
                tbl_rsp_l <= tbl_rsp_data;
            end
            if (cur_state == ENC_STATE_CSUM_INIT) begin
                csum_acc <= udp_init_sum;
                csum_idx <= 16'd0;
                word_hi  <= 8'h00;
            end else if (cur_state == ENC_STATE_CSUM) begin
                if (csum_idx[0]) begin
                    csum_acc <= csum_acc + {8'd0, word_hi, csum_byte};
                    word_hi  <= 8'h00;
                end else begin
                    word_hi <= csum_byte;
                end
                csum_idx <= csum_idx + 16'd1;
            end else if (cur_state == ENC_STATE_CSUM_END) begin
                hdr_idx <= 6'd0;
                out_idx <= 16'd0;
            end
            if (hdr_valid && (cur_state == ENC_STATE_HDR)) begin
                hdr_idx <= hdr_idx + 6'd1;
            end else if (hdr_valid && (cur_state == ENC_STATE_PAYLOAD)) begin
                out_idx <= out_idx + 16'd1;
                if (hdr_eof) begin
                    pkt_cnt_r <= pkt_cnt_r + 32'd1;
                end
            end
            if (cur_state == ENC_STATE_NEXT_DST && (dst_idx < 3'd7)) begin
                dst_idx <= dst_idx + 3'd1;
            end
        end
    end

endmodule
