`timescale 1ns / 1ps

/*
=============================================================================
文件名    : uart_pack.v
文件说明  : A1 §1.1 串口集合帧长合包模块，按软件配置阈值聚合串口字节流
功能      : 2048B 缓存、阈值封包、空闲超时封包、整帧丢弃与 C_SYNC_MODE 编译期参数
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-032 落地 cfg_uart_pack_len（DEC-33/DEC-46）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块位于 A1 §3.14「串口数据接收」与 §3.15「串口数据接收格式转换」之间，
2. 按 DEC-33 软件逐端口配置的「集合帧长」（默认 1400B）把连续串口字节流
3. 聚合为一个 ≤1400B 的数据帧，再送 §3.15 加 2B 报文通道与 8B 时间戳、
4. 由「数据填包头」加 4B 数据头发出，整帧 Payload 不超过 1500B MTU（DEC-12）。
5. DEC-46 说明：A1 附.3 串口内容格式无单条长度字段，变长串口帧无法在接收端
6. 无歧义拆分为 n>1 多条内容，故串口 Payload 固定 n=1；软件页面的「集合帧长」
7. 按字节流聚合口径实现，既保证线格式与《报文手册》完全一致，又落实 1400B 合包。
8. 输入保留 §3.14 输出的 {sof,eof,valid} 帧边界但仅取其数据字节，
9. 连续子帧在缓存中顺序拼接，输出以单一 sof/eof 标识聚合帧，避免半帧输出。
10. 封包条件二选一：累计字节达到 pack_len 上限，或连续无有效字节达到
11. C_IDLE_TIMEOUT 拍（100us@125M）；缓存写满时整帧丢弃并递增 drop_cnt（DEC-14）。
12. C_SYNC_MODE 为 DEC-44 编译期参数入口，当前 A1 仅实现异步字节流，取值 0。
13. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module uart_pack #(
    parameter integer C_SYNC_MODE = 0  // 0=异步串口 1=同步模式预留（DEC-44）
)(
    input  wire        sys_clk,        // 125M 统一工作时钟
    input  wire        sys_rst_n,      // 低有效异步复位
    input  wire [7:0]  uart_data_in,   // §3.14 输出的串口字节
    input  wire [2:0]  uart_ctrl_in,   // {sof,eof,valid} 子帧边界
    input  wire [15:0] pack_len,       // 软件配置集合帧长，默认 1400
    input  wire        out_ready,      // 下游 §3.15 就绪，逐字节背压
    output wire        in_ready,       // 本模块帧边界就绪，供上游背压
    output wire [7:0]  uart_data_out,  // 聚合后串口字节流
    output wire [2:0]  uart_ctrl_out,  // 聚合帧 {sof,eof,valid}
    output wire [31:0] pack_frame_cnt, // 成功聚合输出帧计数
    output wire [31:0] drop_cnt        // 缓存溢出整帧丢弃计数
    );

    /*
     状态编码：IDLE 等子帧首，RECV 顺序拼接字节，OUT 输出聚合帧，DROP 等子帧尾。
    */
    localparam [1:0] PACK_STATE_IDLE = 2'd0;        // 等待新子帧帧首
    localparam [1:0] PACK_STATE_RECV = 2'd1;        // 累计字节直到阈值或超时
    localparam [1:0] PACK_STATE_OUT  = 2'd2;        // 输出一份聚合帧
    localparam [1:0] PACK_STATE_DROP = 2'd3;        // 超长整帧丢弃
    localparam [15:0] C_MAX_PACK_LEN = 16'd1400;    // 合包上限，保证 1500B MTU
    localparam [15:0] C_IDLE_TIMEOUT  = 16'd12500;  // 100us@125M 空闲封包超时

    wire        in_valid;      // 输入数据有效位
    wire        in_sof;        // 输入子帧首指示
    wire        in_eof;        // 输入子帧尾指示
    wire        in_recv;       // 处于字节累计阶段
    wire        in_out;        // 处于聚合帧输出阶段
    wire [15:0] eff_limit;     // 本通道有效合包阈值
    wire        limit_hit;     // 累计字节达到阈值
    wire        idle_hit;      // 空闲超时且已有缓存字节
    wire        buf_overflow;  // 2048B 缓存写满
    wire        out_valid;     // 下游就绪且处于输出阶段
    wire        out_sof;       // 聚合帧首字节置 sof
    wire        out_eof;       // 聚合帧末字节置 eof
    reg  [1:0]  cur_state;     // 三段式 FSM 当前状态
    reg  [1:0]  nxt_state;     // 三段式 FSM 组合次态
    reg  [15:0] acc_len;       // 当前缓存累计字节数
    reg  [15:0] out_idx;       // 输出阶段读字节序号
    reg  [15:0] idle_cnt;      // 无有效字节连续拍数
    reg  [31:0] frame_cnt_r;   // 成功聚合帧计数
    reg  [31:0] drop_cnt_r;    // 溢出丢弃帧计数
    reg [7:0] buf_r [0:2047];  // 2048B 聚合缓存（DEC-13）

    assign in_valid     = uart_ctrl_in[0];                              // 输入 valid 位
    assign in_sof       = uart_ctrl_in[2];                              // 输入帧首指示
    assign in_eof       = uart_ctrl_in[1];                              // 输入帧尾指示
    assign in_recv      = (cur_state == PACK_STATE_RECV);               // 累计阶段指示
    assign in_out       = (cur_state == PACK_STATE_OUT);                // 输出阶段指示
    assign eff_limit    = ((pack_len == 16'd0) ||                       // 0 取上限
        (pack_len > C_MAX_PACK_LEN)) ? C_MAX_PACK_LEN : pack_len;
    assign limit_hit    = in_recv && (acc_len >= eff_limit);            // 达到阈值封包
    assign idle_hit     = in_recv && (acc_len != 16'd0) &&              // 空闲超时
        (idle_cnt >= C_IDLE_TIMEOUT);      // 超时且已有数据
    assign buf_overflow = in_recv && in_valid && (acc_len >= 16'd2048); // 缓存满丢弃
    assign in_ready     = !in_out && !buf_overflow;                     // 帧边界背压
    assign out_valid    = out_ready && in_out;                          // 下游就绪输出
    assign out_sof      = out_valid && (out_idx == 16'd0);              // 聚合帧首
    assign out_eof      = out_valid && (out_idx == (acc_len - 16'd1));  // 聚合帧尾
    assign uart_data_out = buf_r[out_idx[10:0]];                        // 按序号读缓存
    assign uart_ctrl_out = {out_sof, out_eof, out_valid};               // 聚合帧边界
    assign pack_frame_cnt = frame_cnt_r;                                // 成功帧计数
    assign drop_cnt      = drop_cnt_r;                                  // 溢出丢弃计数
    /*
     组合次态：达阈值或空闲超时进入 OUT，缓存溢出进 DROP，default 回 IDLE。
    */
    always @(*) begin
        nxt_state = cur_state; // 默认保持
        case (cur_state) // 按状态转移
            PACK_STATE_IDLE: begin // 等子帧首
                if (in_valid && in_sof) begin
                    nxt_state = PACK_STATE_RECV; // 开始累计
                end
            end
            PACK_STATE_RECV: begin // 累计字节
                if (buf_overflow) begin
                    nxt_state = PACK_STATE_DROP; // 溢出整帧丢弃
                end else if (limit_hit || idle_hit) begin
                    nxt_state = PACK_STATE_OUT; // 触发封包
                end
            end
            PACK_STATE_OUT: begin // 输出聚合帧
                if (out_valid && (out_idx == (acc_len - 16'd1))) begin
                    nxt_state = PACK_STATE_IDLE; // 输出完成
                end
            end
            PACK_STATE_DROP: begin // 等子帧尾
                if (in_valid && in_eof) begin
                    nxt_state = PACK_STATE_IDLE; // 丢弃完成
                end
            end
            default: begin
                nxt_state = PACK_STATE_IDLE; // 安全态
            end
        endcase
    end
    /*
     时序输出：子帧数据字节顺序写入缓存，子帧 sof/eof 仅作边界参考不写入，
     输出阶段按 out_idx 逐字节读出并统计成功帧数。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= PACK_STATE_IDLE;
            acc_len     <= 16'd0;
            out_idx     <= 16'd0;
            idle_cnt    <= 16'd0;
            frame_cnt_r <= 32'd0;
            drop_cnt_r  <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == PACK_STATE_IDLE) begin
                acc_len  <= 16'd0;
                out_idx  <= 16'd0;
                idle_cnt <= 16'd0;
            end else if (cur_state == PACK_STATE_RECV) begin
                if (in_valid && !buf_overflow) begin
                    buf_r[acc_len[10:0]] <= uart_data_in;
                    acc_len  <= acc_len + 16'd1;
                    idle_cnt <= 16'd0;
                end else if (!in_valid && (idle_cnt < C_IDLE_TIMEOUT)) begin
                    idle_cnt <= idle_cnt + 16'd1;
                end
            end
            if (buf_overflow) begin
                drop_cnt_r <= drop_cnt_r + 32'd1;
            end
            if (out_valid) begin
                out_idx <= out_idx + 16'd1;
                if (out_eof) begin
                    frame_cnt_r <= frame_cnt_r + 32'd1;
                end
            end
        end
    end

endmodule
