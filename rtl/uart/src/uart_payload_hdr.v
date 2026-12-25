/*
=============================================================================
文件名    : uart_payload_hdr.v
文件说明  : A1 §1.1 数据填包头节点，为串口内部内容插入 4B Payload 数据头
功能      : 按 A1 附.2 生成 F2 通道标识、报文个数 n=1 与 2B 数据内容长度
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-030 落地流程图 UHD1/UHD2 节点，供后续 8 合 1 模块汇聚
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §1.1 流程图的「数据填包头」节点，位于 §3.15 串口数据接收
2. 格式转换之后、8 合 1 模块之前，输入与输出均为 A1 附.5 内部格式。
3. 按 A1 附.2 与 DEC-01，Payload 数据头固定 4B：
4. 字节 0 为通道标识 8'hF2（串口通道），字节 1 为报文个数 n=8'h01，
5. 字节 2..3 为数据内容总长度（2B，不含 4B 数据头，大端序）。
6. 输入内容为 §3.15 输出的串口内容（2B 报文通道 + 8B 时间戳 + 1~1440B 数据），
7. 因此输出数据头长度字段 = 10 + 净荷长度 = 11~1450B，整帧最大 1454B，
8. 小于 2048B 缓存深度，满足 1496B 以太网整帧（含 VLAN 1500B）的 MTU 口径（DEC-12）。
9. 采用 2048B 整帧缓存后再输出数据头，保证长度字段在首字节发出前已准确计算；
10. 超过 1450B 的内容整帧丢弃并递增 drop_cnt，不输出错误的长度字段（DEC-14）。
11. 输出数据头首字节置 sof，内容末字节置 eof，全程受 out_ready 逐字节背压。
=============================================================================
*/
module uart_payload_hdr (
    input  wire        sys_clk,        // 125M 统一工作时钟
    input  wire        sys_rst_n,      // 低有效异步复位
    input  wire [7:0]  uart_data_in,   // §3.15 输出内部格式字节
    input  wire [2:0]  uart_ctrl_in,   // {sof, eof, valid} 输入控制
    input  wire        out_ready,      // 8 合 1 模块就绪，逐字节背压
    output wire        in_ready,       // 本模块帧边界就绪，供上游背压
    output wire [7:0]  uart_data_out,  // 填入 4B 头后的内部格式字节
    output wire [2:0]  uart_ctrl_out,  // {sof, eof, valid} 输出控制
    output wire [15:0] payload_len,    // 本帧数据内容长度，不含 4B 数据头
    output wire [31:0] pkt_cnt,        // 成功填包头帧计数
    output wire [31:0] drop_cnt        // 超长整帧丢弃计数
    );

    /*
     数据头常量：F2 为串口通道标识（A1 附.2），n=1 表示本帧仅封装 1 条串口内容。
    */
    localparam [7:0] C_HDR_CHANNEL_UART = 8'hF2     // A1 附.2 串口通道标识 F2
    localparam [7:0] C_HDR_MSG_COUNT    = 8'h01     // 单帧封装 1 条串口内容
    localparam [15:0] C_MAX_CONTENT_LEN = 16'd1450  // 10B 头 + 1440B 数据（DEC-12）

    /*
     状态编码（三段式 FSM）：IDLE 等帧首，RECV 缓存并统计内容长度，
     DROP 等输入帧尾，OUT_HDR 输出 4B 数据头，OUT_DATA 输出缓存内容。
    */
    localparam [3:0] UART_HDR_STATE_IDLE     = 4'd0  // 等待帧首 sof
    localparam [3:0] UART_HDR_STATE_RECV     = 4'd1  // 缓存内部格式内容
    localparam [3:0] UART_HDR_STATE_DROP     = 4'd2  // 超长整帧丢弃
    localparam [3:0] UART_HDR_STATE_OUT_HDR  = 4'd3  // 输出 4B Payload 数据头
    localparam [3:0] UART_HDR_STATE_OUT_DATA = 4'd4  // 输出 4B 头后的内容

    wire        content_over;   // 内容长度达到 1450B 上限
    wire        fifo_over;      // 2048B 缓存写满
    wire        in_recv;        // 处于内容接收阶段
    wire        out_hdr;        // 处于输出 4B 数据头阶段
    wire        out_data;       // 处于输出内容阶段
    wire        out_phase;      // 处于输出阶段
    wire        in_valid;       // 输入数据有效位
    wire        in_sof;         // 输入帧首指示
    wire        in_eof;         // 输入帧尾指示
    wire        fifo_full;      // 2048B 缓存写满标志
    wire        fifo_empty;     // 2048B 缓存读空标志
    wire [7:0]  fifo_rdata;     // 缓存 FWFT 读出字节
    wire        wr_allow;       // 本拍内容字节实际写入
    wire        recv_overflow;  // 内容超 1450B 或缓存满
    wire        out_valid;      // 输出字节有效
    wire        out_sof;        // 输出帧首指示
    wire        out_eof;        // 输出帧尾指示
    wire [7:0]  hdr_byte;       // 4B 数据头当前字节
    reg  [3:0]  cur_state;      // 三段式 FSM 当前状态
    reg  [3:0]  nxt_state;      // 三段式 FSM 组合次态
    reg  [1:0]  hdr_idx;        // 4B 数据头序号 0..3
    reg  [15:0] content_len;    // 当前帧已缓存内容长度
    reg  [15:0] content_left;   // 输出阶段剩余内容长度
    reg  [15:0] last_len;       // 本帧提交给长度字段的内容长度
    reg  [31:0] pkt_cnt_r;      // 成功填包头帧计数寄存器
    reg  [31:0] drop_cnt_r;     // 超长丢弃帧计数寄存器

    assign in_valid      = uart_ctrl_in[0];                                 // 输入 valid 位
    assign in_sof        = uart_ctrl_in[2];                                 // 输入 sof 位
    assign in_eof        = uart_ctrl_in[1];                                 // 输入 eof 位
    assign content_over  = in_valid && (content_len >= C_MAX_CONTENT_LEN);  // 内容超 1450B 整帧丢弃
    assign fifo_over     = in_valid && fifo_full;                           // 缓存满触发整帧丢弃
    assign recv_overflow = content_over || fifo_over;                       // 任一越界即整帧丢弃
    assign in_recv       = (cur_state == UART_HDR_STATE_RECV);              // 接收阶段指示
    assign wr_allow      = in_recv && in_valid && !recv_overflow;           // 仅正常接收态写入缓存
    assign out_hdr       = (cur_state == UART_HDR_STATE_OUT_HDR);           // 数据头阶段指示
    assign out_data      = (cur_state == UART_HDR_STATE_OUT_DATA);          // 内容阶段指示
    assign out_phase     = out_hdr || out_data;                             // 输出阶段组合指示
    assign in_ready      = !out_phase && !recv_overflow;                    // 输出或丢弃阶段不接受新帧
    assign out_valid     = out_ready && out_phase;                          // 下游就绪才输出
    assign out_sof       = out_valid && out_hdr && (hdr_idx == 2'd0);       // F2 字节置帧首
    assign out_eof       = out_valid && out_data && (content_left == 16'd1);
    assign uart_ctrl_out = {out_sof, out_eof, out_valid};                   // 内部格式控制位组合
    assign uart_data_out = out_hdr ? hdr_byte : fifo_rdata;                 // 数据头字节或内容字节
    assign payload_len   = last_len;                                        // 本帧数据内容长度输出
    assign pkt_cnt       = pkt_cnt_r;                                       // 成功帧计数输出
    assign drop_cnt      = drop_cnt_r;                                      // 丢弃帧计数输出

    /*
     4B 数据头按 A1 附.2 拼装：F2 + 报文个数 n + 长度高字节 + 长度低字节；
     长度字段不含本 4B 数据头，与《报文手册》§一、§5.2 一致（DEC-01）。
    */
    always @(*) begin
        case (hdr_idx)
            2'd0: hdr_byte = C_HDR_CHANNEL_UART;
            2'd1: hdr_byte = C_HDR_MSG_COUNT;
            2'd2: hdr_byte = last_len[15:8];
            2'd3: hdr_byte = last_len[7:0];
            default: hdr_byte = 8'h00;
        endcase
    end

    sync_fifo #(
    .C_DATA_WIDTH (8)   // 内部格式字节宽度
    .C_ADDR_WIDTH (11)  // 2048B 缓存深度（DEC-13）
    ) u_content_fifo (
    .clk      (sys_clk),                // 125M 统一时钟
    .rst_n    (sys_rst_n),              // 低有效复位
    .wr_en    (wr_allow),               // 正常接收态写入内容
    .wr_data  (uart_data_in),           // 输入内部格式字节
    .rd_en    (out_valid && out_data),  // 输出内容态读使能
    .rd_data  (fifo_rdata),             // FWFT 读出内容字节
    .full     (fifo_full),              // 满标志用于整帧丢弃
    .empty    (fifo_empty),             // 空标志用于读保护
    .almost_full (),                    // A1 整帧丢包，不用近满背压
    .data_count ()                      // 占用深度留空
    );

    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            UART_HDR_STATE_IDLE: begin
                if (in_valid && in_sof) begin
                    nxt_state = UART_HDR_STATE_RECV;
                end
            end
            UART_HDR_STATE_RECV: begin
                if (recv_overflow) begin
                    nxt_state = UART_HDR_STATE_DROP;
                end else if (in_valid && in_eof && (content_len != 16'd0)) begin
                    nxt_state = UART_HDR_STATE_OUT_HDR;
                end else if (in_valid && in_eof) begin
                    nxt_state = UART_HDR_STATE_IDLE;
                end
            end
            UART_HDR_STATE_DROP: begin
                if (in_valid && in_eof) begin
                    nxt_state = UART_HDR_STATE_IDLE;
                end
            end
            UART_HDR_STATE_OUT_HDR: begin
                if (out_valid && (hdr_idx == 2'd3)) begin
                    nxt_state = UART_HDR_STATE_OUT_DATA;
                end
            end
            UART_HDR_STATE_OUT_DATA: begin
                if (out_valid && (content_left == 16'd1)) begin
                    nxt_state = UART_HDR_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = UART_HDR_STATE_IDLE;
            end
        endcase
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= UART_HDR_STATE_IDLE;
            hdr_idx     <= 2'd0;
            content_len <= 16'd0;
            content_left <= 16'd0;
            last_len    <= 16'd0;
            pkt_cnt_r   <= 32'd0;
            drop_cnt_r  <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == UART_HDR_STATE_IDLE) begin
                content_len <= 16'd0;
            end else if (wr_allow) begin
                content_len <= content_len + 16'd1;
            end
            if (recv_overflow) begin
                drop_cnt_r <= drop_cnt_r + 32'd1;
            end else if ((cur_state == UART_HDR_STATE_RECV) && in_valid && in_eof &&
                         (content_len == 16'd0)) begin
                drop_cnt_r <= drop_cnt_r + 32'd1;
            end
            if ((cur_state == UART_HDR_STATE_RECV) && in_valid && in_eof &&
                !recv_overflow && (content_len != 16'd0)) begin
                last_len     <= content_len + 16'd1;
                content_left <= content_len + 16'd1;
                hdr_idx      <= 2'd0;
            end else if (out_valid && (cur_state == UART_HDR_STATE_OUT_HDR)) begin
                hdr_idx <= hdr_idx + 2'd1;
            end else if (out_valid && (cur_state == UART_HDR_STATE_OUT_DATA)) begin
                content_left <= content_left - 16'd1;
            end
            if (out_valid && (cur_state == UART_HDR_STATE_OUT_DATA) &&
                (content_left == 16'd1)) begin
                pkt_cnt_r <= pkt_cnt_r + 32'd1;
            end
        end
    end

endmodule