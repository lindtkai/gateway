`timescale 1ns / 1ps

/*
=============================================================================
文件名    : uart_rx_fmt_conv.v
文件说明  : A1 §3.15 串口数据接收格式转换，串口字节流转内部格式并打 PTP 时间戳
功能      : 2048B 整帧缓存、1440B 上限整帧丢弃、2B 报文通道与 8B 时间戳封装
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-030 落实 A1 §1.1 的 PTP 接入点与附.3 串口内容格式
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §1.1 流程图的「串口数据格式转换模块」节点与 §3.15 规格，
2. 同时接收 PTP 时间戳连线（图 §1.1 中 PTP 指向 UCV1/UCV2），输出 A1 附.5 的
3. 8bit 内部格式（data + Sof/Eof/Valid），供流程图「数据填包头」模块接入。
4. 内部格式的内容部分严格按 A1 附.3「串口内容格式」组织：
5. 2B 报文通道（本通道号 channel_id，高字节在前）+ 8B 时间戳（PTP 锁存，
6. 高字节在前）+ 1~1440B 串口净荷数据；单条内容 11~1450B（DEC-12）。
7. 缓存采用 rtl/uart/ip/sync_fifo 的 8bit x 2048 单时钟 FIFO（DEC-13），
8. 整帧写入后再读出，避免读写同时发生时破坏帧边界。
9. 整帧丢包口径（DEC-14）：净荷达到 1440B 后仍有字节、或 2048B 缓存写满、
10. 或空帧（0 字节净荷）时，本帧整帧丢弃并递增 rx_drop_cnt，不向下一级输出半帧。
11. 时间戳在帧首 sof 拍锁存 PTP 值，保证同一报文内所有字节共享同一时间戳。
12. out_ready 提供 Req/Ack 逐字节背压（DEC-37），状态机三段式且状态名含 state。
=============================================================================
*/
module uart_rx_fmt_conv (
    input  wire        sys_clk,        // 125M 统一工作时钟，与上下游同域
    input  wire        sys_rst_n,      // 低有效异步复位
    input  wire [7:0]  uart_data_in,   // §3.14 输出原 IP 格式字节
    input  wire [2:0]  uart_ctrl_in,   // {sof, eof, valid} 输入控制
    input  wire [63:0] ptp_ts,         // PTP 64bit 时间戳，A1 §1.1 接入
    input  wire        ptp_ts_valid,   // 时间戳有效，无效时保留上次锁存值
    input  wire [15:0] channel_id,     // 本串口通道号，填入 2B 报文通道
    input  wire        out_ready,      // 下游数据填包头模块就绪，逐字节背压
    output wire        in_ready,       // 本模块帧边界就绪，供上游背压
    output wire [7:0]  uart_data_out,  // 内部格式 8bit 数据输出
    output wire [2:0]  uart_ctrl_out,  // {sof, eof, valid} 内部格式控制
    output wire [31:0] rx_byte_cnt,    // 实际接收净荷字节计数，32 位回绕
    output wire [31:0] rx_drop_cnt,    // 整帧丢弃计数，32 位回绕
    output wire [31:0] rx_frame_cnt    // 成功输出内部格式帧计数
    );

    /*
     状态编码（三段式 FSM，§11）：IDLE 等帧首，RECV 写缓存并统计长度，
     DROP 跳过越界帧余下字节，OUT_HDR 输出 10B 通道与时间戳，OUT_DATA 输出净荷。
    */
    localparam [3:0] UART_CVT_STATE_IDLE     = 4'd0;// 等待帧首 sof
    localparam [3:0] UART_CVT_STATE_RECV     = 4'd1;// 接收净荷并写 2048B 缓存
    localparam [3:0] UART_CVT_STATE_DROP     = 4'd2;// 整帧丢弃直到输入 eof
    localparam [3:0] UART_CVT_STATE_OUT_HDR  = 4'd3;// 输出 2B 通道与 8B 时间戳
    localparam [3:0] UART_CVT_STATE_OUT_DATA = 4'd4;// 从缓存输出 1~1440B 净荷

    wire        payload_over;    // 净荷字节数达到 1440B 上限
    wire        fifo_over;       // 2048B 缓存写满
    wire        in_recv;         // 处于净荷接收阶段
    wire        out_hdr;         // 处于输出 10B 头阶段
    wire        out_data;        // 处于输出净荷阶段
    wire        hdr_last;        // 10B 头输出至末字节
    wire        out_phase;       // 输出阶段组合指示
    wire        hdr_last_byte;   // 无净荷帧的头尾判决
    wire        data_last_byte;  // 净荷末字节判决
    wire        in_valid;        // 输入数据有效位，uart_ctrl_in[0]
    wire        in_sof;          // 输入帧首指示，uart_ctrl_in[2]
    wire        in_eof;          // 输入帧尾指示，uart_ctrl_in[1]
    wire        fifo_full;       // 2048B 缓存写满标志
    wire        fifo_empty;      // 2048B 缓存读空标志
    wire [7:0]  fifo_rdata;      // 缓存 FWFT 读出字节
    wire        wr_allow;        // 本拍净荷实际写入缓存
    wire        recv_overflow;   // 1440B 越界或缓存满，触发整帧丢包
    wire        out_valid;       // 内部格式有效输出
    wire        out_sof;         // 内部格式帧首输出
    wire        out_eof;         // 内部格式帧尾输出
    reg  [7:0]  hdr_byte;        // 当前输出的时间戳或通道字节
    reg  [3:0]  cur_state;       // 三段式 FSM 当前状态
    reg  [3:0]  nxt_state;       // 三段式 FSM 组合次态
    reg  [3:0]  hdr_idx;         // 10B 头字节序号 0..9
    reg  [15:0] payload_len;     // 当前帧已接收净荷长度
    reg  [15:0] payload_left;    // 输出阶段剩余净荷长度
    reg  [63:0] ptp_ts_l;        // 帧首锁存的 PTP 时间戳
    reg  [31:0] rx_byte_cnt_r;   // 接收字节累计计数寄存器
    reg  [31:0] rx_drop_cnt_r;   // 整帧丢弃累计计数寄存器
    reg  [31:0] rx_frame_cnt_r;  // 成功输出帧累计计数寄存器

    assign in_valid      = uart_ctrl_in[0];                        // 位域 {sof,eof,valid} 的 valid
    assign in_sof        = uart_ctrl_in[2];                        // 位域 {sof,eof,valid} 的 sof
    assign in_eof        = uart_ctrl_in[1];                        // 位域 {sof,eof,valid} 的 eof
    assign payload_over  = in_valid && (payload_len >= 16'd1440);  // 1440B 上限（DEC-12）
    assign fifo_over     = in_valid && fifo_full;                  // 缓存满触发整帧丢弃
    assign recv_overflow = payload_over || fifo_over;              // 任一越界即整帧丢弃
    assign in_recv       = (cur_state == UART_CVT_STATE_RECV);     // 接收阶段指示
    assign wr_allow      = in_recv && in_valid && !recv_overflow;  // 仅正常接收态写缓存
    assign out_hdr       = (cur_state == UART_CVT_STATE_OUT_HDR);  // 头阶段指示
    assign out_data      = (cur_state == UART_CVT_STATE_OUT_DATA); // 净荷阶段指示
    assign out_phase     = out_hdr || out_data;                    // 输出阶段组合指示
    assign hdr_last      = out_hdr && (hdr_idx == 4'd9);           // 头末字节判决
    assign hdr_last_byte = hdr_last && (payload_left == 16'd0);    // 无净荷帧的头尾判决
    assign data_last_byte= out_data && (payload_left == 16'd1);    // 净荷末字节判决
    assign in_ready      = !out_phase && !recv_overflow;           // 输出或丢弃阶段不接受新帧
    assign out_valid     = out_ready && out_phase;                 // 下游就绪才推进输出
    assign out_sof       = out_valid && out_hdr && (hdr_idx == 4'd0);
    assign out_eof       = out_valid && out_data && (payload_left == 16'd1);
    assign uart_ctrl_out = {out_sof, out_eof, out_valid};          // A1 附.5 内部格式控制位
    assign uart_data_out = out_hdr ? hdr_byte : fifo_rdata;        // 输出头字节或净荷字节
    assign rx_byte_cnt   = rx_byte_cnt_r;                          // 输出接收字节计数
    assign rx_drop_cnt   = rx_drop_cnt_r;                          // 输出整帧丢弃计数
    assign rx_frame_cnt  = rx_frame_cnt_r;                         // 输出成功帧计数

    /*
     10B 头字节选择：0..1 为 2B 报文通道（大端），2..9 为 8B PTP 时间戳（大端），
     与《报文手册》§2.2 串口内容格式及 §5.2 报文举例字节序完全一致。
    */
    always @(*) begin
        case (hdr_idx)
            4'd0: hdr_byte = channel_id[15:8];
            4'd1: hdr_byte = channel_id[7:0];
            4'd2: hdr_byte = ptp_ts_l[63:56];
            4'd3: hdr_byte = ptp_ts_l[55:48];
            4'd4: hdr_byte = ptp_ts_l[47:40];
            4'd5: hdr_byte = ptp_ts_l[39:32];
            4'd6: hdr_byte = ptp_ts_l[31:24];
            4'd7: hdr_byte = ptp_ts_l[23:16];
            4'd8: hdr_byte = ptp_ts_l[15:8];
            4'd9: hdr_byte = ptp_ts_l[7:0];
            default: hdr_byte = 8'h00;
        endcase
    end

    /*
     2048B 单时钟缓存（DEC-13）：写侧集中在 RECV 态，读侧集中在 OUT_DATA 态，
     两者在时间上天然分离，避免读写竞争导致帧内字节错位。
    */
    sync_fifo #(
    .C_DATA_WIDTH (8),  // 串口字节宽度 8bit
    .C_ADDR_WIDTH (11)  // 11bit 地址对应 2048B 深度
    ) u_payload_fifo (
    .clk      (sys_clk),                // 125M 统一时钟
    .rst_n    (sys_rst_n),              // 低有效复位
    .wr_en    (wr_allow),               // 整帧正常接收时写入
    .wr_data  (uart_data_in),           // 输入串口字节
    .rd_en    (out_valid && out_data),  // 输出净荷态推进读指针
    .rd_data  (fifo_rdata),             // FWFT 读出字节
    .full     (fifo_full),              // 缓存满触发整帧丢弃
    .empty    (fifo_empty),             // 缓存空标志用于读保护
    .almost_full (),                    // A1 整帧丢包，不用近满背压
    .data_count ()                      // 占用深度留空
    );

    /*
     组合次态：三段式 FSM 的次态分支，越界或空帧直接转丢弃/IDLE，
     default 回 UART_CVT_STATE_IDLE 确保 Any-State 恢复（§11）。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            UART_CVT_STATE_IDLE: begin
                if (in_valid && in_sof) begin
                    nxt_state = UART_CVT_STATE_RECV;
                end
            end
            UART_CVT_STATE_RECV: begin
                if (recv_overflow) begin
                    nxt_state = UART_CVT_STATE_DROP;
                end else if (in_valid && in_eof && (payload_len != 16'd0)) begin
                    nxt_state = UART_CVT_STATE_OUT_HDR;
                end else if (in_valid && in_eof) begin
                    nxt_state = UART_CVT_STATE_IDLE;
                end
            end
            UART_CVT_STATE_DROP: begin
                if (in_valid && in_eof) begin
                    nxt_state = UART_CVT_STATE_IDLE;
                end
            end
            UART_CVT_STATE_OUT_HDR: begin
                if (out_valid && (hdr_idx == 4'd9) && (payload_left == 16'd0)) begin
                    nxt_state = UART_CVT_STATE_IDLE;
                end else if (out_valid && (hdr_idx == 4'd9)) begin
                    nxt_state = UART_CVT_STATE_OUT_DATA;
                end
            end
            UART_CVT_STATE_OUT_DATA: begin
                if (out_valid && (payload_left == 16'd1)) begin
                    nxt_state = UART_CVT_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = UART_CVT_STATE_IDLE;
            end
        endcase
    end

    /*
     时序输出：状态寄存器、10B 头序号、帧长计数、时间戳锁存与统计计数。
     帧首锁存 PTP 时间戳，保证单帧 10B 头内的 8B 时间戳完全一致。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state       <= UART_CVT_STATE_IDLE;
            hdr_idx         <= 4'd0;
            payload_len     <= 16'd0;
            payload_left    <= 16'd0;
            ptp_ts_l        <= 64'd0;
            rx_byte_cnt_r   <= 32'd0;
            rx_drop_cnt_r   <= 32'd0;
            rx_frame_cnt_r  <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == UART_CVT_STATE_IDLE) begin
                payload_len <= 16'd0;
            end else if (wr_allow) begin
                payload_len   <= payload_len + 16'd1;
                rx_byte_cnt_r <= rx_byte_cnt_r + 32'd1;
            end
            if (in_valid && in_sof) begin
                if (ptp_ts_valid) begin
                    ptp_ts_l <= ptp_ts;
                end
            end
            if (recv_overflow) begin
                rx_drop_cnt_r <= rx_drop_cnt_r + 32'd1;
            end else if ((cur_state == UART_CVT_STATE_RECV) && in_valid && in_eof &&
                         (payload_len == 16'd0)) begin
                rx_drop_cnt_r <= rx_drop_cnt_r + 32'd1;
            end
            if ((cur_state == UART_CVT_STATE_RECV) && in_valid && in_eof &&
                !recv_overflow && (payload_len != 16'd0)) begin
                payload_left <= payload_len + 16'd1;
                hdr_idx <= 4'd0;
            end else if (out_valid && (cur_state == UART_CVT_STATE_OUT_HDR)) begin
                hdr_idx <= hdr_idx + 4'd1;
            end else if (out_valid && (cur_state == UART_CVT_STATE_OUT_DATA)) begin
                payload_left <= payload_left - 16'd1;
            end
            if (out_valid && (hdr_last_byte || data_last_byte)) begin
                rx_frame_cnt_r <= rx_frame_cnt_r + 32'd1;
            end
        end
    end

endmodule