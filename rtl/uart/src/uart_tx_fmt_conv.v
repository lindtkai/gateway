/*
=============================================================================
文件名    : uart_tx_fmt_conv.v
文件说明  : A1 §3.16 串口数据发送格式转换，剥离内部格式头并输出原 IP 格式字节流
功能      : 解析 4B 数据头与 2B 报文通道、去掉 8B 时间戳、2048B 缓存、整帧丢包
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-030 落实 A1 §1.2 中 1 分 8 至串口发送的转换节点
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §1.2 流程图的「串口发送数据格式转换模块」与 §3.16 规格，
2. 输入为 1 分 8 模块输出的内部格式（8bit 数据 + Sof/Eof/Valid），输出为
3. A1 §3.17「串口数据发送」所需的原 IP 格式字节流（仅净荷 + Sof/Eof/Valid）。
4. 按 A1 附.2/附.3 与《报文手册》§一/§2.2，输入内部格式按如下顺序解析：
5. 4B 数据头（F2 + 报文个数 n=1 + 2B 内容长度）+ 2B 报文通道 + 8B 时间戳 + 净荷；
6. 共剥离 14B 头，2B 报文通道由 dst_channel 输出供上层校验，8B 时间戳按
7. §3.13 对偶口径去除，仅 1~1440B 净荷写入缓存并转给串口发送核心。
8. 缓存采用 2048B 单时钟 sync_fifo，写入完毕后按 out_ready 逐字节读出，
9. 避免读写同拍竞争；净荷超过 1440B、缓存写满、通道标识非 F2、报文个数非 1
10. 或长度字段与实际净荷长度不符时，整帧丢弃并递增 rx_drop_cnt（DEC-14），
11. 绝不输出半帧破坏串口帧同步。
12. 状态机采用三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module uart_tx_fmt_conv (
    input  wire        sys_clk,        // 125M 统一工作时钟
    input  wire        sys_rst_n,      // 低有效异步复位
    input  wire [7:0]  uart_data_in,   // 1 分 8 输出内部格式字节
    input  wire [2:0]  uart_ctrl_in,   // {sof, eof, valid} 输入控制
    input  wire        out_ready,      // §3.17 串口发送模块就绪
    output wire        in_ready,       // 本模块帧边界就绪，供 1 分 8 背压
    output wire [7:0]  uart_data_out,  // 原 IP 格式净荷字节
    output wire [2:0]  uart_ctrl_out,  // {sof, eof, valid} 输出控制
    output wire [15:0] dst_channel,    // 解析得到的 2B 目的报文通道
    output wire [31:0] rx_byte_cnt,    // 送出的净荷字节计数
    output wire [31:0] rx_drop_cnt,    // 整帧丢弃计数
    output wire [31:0] rx_frame_cnt    // 成功送出帧计数
    );

    /*
     头部常量与长度边界：14B 内部头 = 4B 数据头 + 2B 通道 + 8B 时间戳；
     数据头长度字段为 10 + 净荷长度，范围 11..1450B（DEC-12）。
    */
    localparam [7:0]  C_CHANNEL_UART = 8'hF2     // A1 附.2 串口通道标识
    localparam [7:0]  C_MSG_COUNT    = 8'h01     // 单条串口内容报文个数
    localparam [3:0]  C_HDR_BYTES    = 4'd14     // 需剥离的内部头总字节数
    localparam [15:0] C_MIN_CONTENT  = 16'd11    // 最短串口内容 10+1 字节
    localparam [15:0] C_MAX_CONTENT  = 16'd1450  // 最长串口内容 10+1440 字节

    /*
     状态编码（三段式 FSM）：IDLE 等帧首，HDR 解析并校验 14B 头，
     RECV 缓存净荷，DROP 跳过越界帧，OUT 向串口发送核心输出净荷流。
    */
    localparam [3:0] UART_TXCVT_STATE_IDLE  = 4'd0  // 等待帧首 sof
    localparam [3:0] UART_TXCVT_STATE_HDR   = 4'd1  // 解析并校验 14B 内部头
    localparam [3:0] UART_TXCVT_STATE_RECV  = 4'd2  // 缓存 1~1440B 净荷
    localparam [3:0] UART_TXCVT_STATE_DROP  = 4'd3  // 非法帧整帧丢弃
    localparam [3:0] UART_TXCVT_STATE_OUT   = 4'd4  // 输出原 IP 格式净荷

    wire        in_valid;        // 输入有效位
    wire        in_sof;          // 输入帧首指示
    wire        in_eof;          // 输入帧尾指示
    wire        in_hdr;          // 头部解析阶段
    wire        in_recv;         // 净荷接收阶段
    wire        out_data;        // 净荷输出阶段
    wire        hdr_bad;         // 头部字段非法
    wire        hdr_ch_id;       // 通道标识字段非法
    wire        hdr_ch_n;        // 报文个数字段非法
    wire        hdr_chk;         // 通道标识或报文个数非法
    wire        payload_over;    // 净荷超过 1440B
    wire        fifo_over;       // 2048B 缓存写满
    wire        recv_overflow;   // 接收越界需整帧丢弃
    wire        fifo_full;       // 缓存写满标志
    wire        fifo_empty;      // 缓存读空标志
    wire [7:0]  fifo_rdata;      // 缓存 FWFT 读出字节
    wire        wr_allow;        // 本拍净荷写入缓存
    wire        out_valid;       // 输出字节有效
    wire        out_sof;         // 输出帧首指示
    wire        out_eof;         // 输出帧尾指示
    reg  [3:0]  cur_state;       // 三段式 FSM 当前状态
    reg  [3:0]  nxt_state;       // 三段式 FSM 组合次态
    reg  [3:0]  hdr_idx;         // 14B 内部头字节序号 0..13
    reg  [15:0] expect_len;      // 数据头声明的内容长度
    reg  [15:0] payload_len;     // 已接收净荷长度
    reg  [15:0] payload_total;   // 本帧净荷总长度
    reg  [15:0] payload_left;    // 输出阶段剩余字节数
    reg  [15:0] dst_channel_r;   // 解析得到的目的通道
    reg  [31:0] rx_byte_cnt_r;   // 净荷字节累计计数
    reg  [31:0] rx_drop_cnt_r;   // 整帧丢弃累计计数
    reg  [31:0] rx_frame_cnt_r;  // 成功输出帧累计计数

    /*
     头字段校验与越界判据：F2 通道标识、n=1、长度落在 11..1450B；
     越界条件拆成组合项，避免单行表达式过长（规范 v1.11 §4.1）。
    */
    assign in_valid      = uart_ctrl_in[0];                                 // 输入 valid 位
    assign in_sof        = uart_ctrl_in[2];                                 // 输入 sof 位
    assign in_eof        = uart_ctrl_in[1];                                 // 输入 eof 位
    assign in_hdr        = (cur_state == UART_TXCVT_STATE_HDR);             // 头解析阶段指示
    assign in_recv       = (cur_state == UART_TXCVT_STATE_RECV);            // 净荷接收阶段指示
    assign out_data      = (cur_state == UART_TXCVT_STATE_OUT);             // 净荷输出阶段指示
    assign hdr_ch_id     = (hdr_idx == 4'd0) && (uart_data_in != C_CHANNEL_UART);
    assign hdr_ch_n      = (hdr_idx == 4'd1) && (uart_data_in != C_MSG_COUNT);
    assign hdr_chk       = hdr_ch_id || hdr_ch_n;                           // 通道标识或报文个数非法
    assign hdr_bad       = in_hdr && in_valid && hdr_chk;                   // 头阶段检出非法字段
    assign payload_over  = in_valid && (payload_len >= 16'd1440);           // 单帧净荷 1440B 上限
    assign fifo_over     = in_valid && fifo_full;                           // 2048B 缓存写满
    assign recv_overflow = payload_over || fifo_over;                       // 越界整帧丢弃条件
    assign wr_allow      = in_recv && in_valid && !recv_overflow;           // 正常接收写入缓存
    assign in_ready      = !out_data && !recv_overflow;                     // 输出或丢弃阶段不接受新帧
    assign out_valid     = out_ready && out_data;                           // 下游就绪输出净荷
    assign out_sof       = out_valid && (payload_left == payload_total);    // 首字节置帧起始
    assign out_eof       = out_valid && (payload_left == 16'd1);            // 末字节置帧结束
    assign uart_ctrl_out = {out_sof, out_eof, out_valid};                   // 原 IP 格式控制位
    assign uart_data_out = fifo_rdata;                                      // 净荷字节直连输出
    assign dst_channel   = dst_channel_r;                                   // 目的通道输出
    assign rx_byte_cnt   = rx_byte_cnt_r;                                   // 净荷字节计数输出
    assign rx_drop_cnt   = rx_drop_cnt_r;                                   // 丢弃帧计数输出
    assign rx_frame_cnt  = rx_frame_cnt_r;                                  // 成功帧计数输出

    sync_fifo #(
    .C_DATA_WIDTH (8)   // 净荷字节宽度
    .C_ADDR_WIDTH (11)  // 2048B 缓存深度（DEC-13）
    ) u_tx_fmt_fifo (
    .clk      (sys_clk),       // 125M 统一时钟
    .rst_n    (sys_rst_n),     // 低有效复位
    .wr_en    (wr_allow),      // 接收态写入净荷
    .wr_data  (uart_data_in),  // 输入净荷字节
    .rd_en    (out_valid),     // 输出态推进读指针
    .rd_data  (fifo_rdata),    // FWFT 读出字节
    .full     (fifo_full),     // 写满触发整帧丢弃
    .empty    (fifo_empty),    // 读空用于异常保护
    .almost_full (),           // A1 整帧丢包，不用近满背压
    .data_count ()             // 占用深度留空
    );

    /*
     组合次态：头字段非法或长度越界直接转 DROP；净荷收齐且长度字段与
     实际净荷一致时转 OUT，default 回 IDLE 保证任意态可恢复（§11）。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            UART_TXCVT_STATE_IDLE: begin
                if (in_valid && in_sof) begin
                    nxt_state = UART_TXCVT_STATE_HDR;
                end
            end
            UART_TXCVT_STATE_HDR: begin
                if (hdr_bad) begin
                    nxt_state = UART_TXCVT_STATE_DROP;
                end else if (in_valid && (hdr_idx == C_HDR_BYTES - 4'd1) && in_eof) begin
                    nxt_state = UART_TXCVT_STATE_IDLE;
                end else if (in_valid && (hdr_idx == C_HDR_BYTES - 4'd1)) begin
                    nxt_state = UART_TXCVT_STATE_RECV;
                end
            end
            UART_TXCVT_STATE_RECV: begin
                if (recv_overflow) begin
                    nxt_state = UART_TXCVT_STATE_DROP;
                end else if (in_valid && in_eof) begin
                    nxt_state = UART_TXCVT_STATE_OUT;
                end
            end
            UART_TXCVT_STATE_DROP: begin
                if (in_valid && in_eof) begin
                    nxt_state = UART_TXCVT_STATE_IDLE;
                end
            end
            UART_TXCVT_STATE_OUT: begin
                if (out_valid && (payload_left == 16'd1)) begin
                    nxt_state = UART_TXCVT_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = UART_TXCVT_STATE_IDLE;
            end
        endcase
    end

    /*
     头部字段锁存与帧计数：长度字段在 hdr_idx=3 拼装，目的通道在 idx=5 拼装；
     帧尾比较期望内容长度与 10+实际净荷长度，不符即整帧丢弃（DEC-14）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state       <= UART_TXCVT_STATE_IDLE;
            hdr_idx         <= 4'd0;
            expect_len      <= 16'd0;
            payload_len     <= 16'd0;
            payload_total   <= 16'd0;
            payload_left    <= 16'd0;
            dst_channel_r   <= 16'd0;
            rx_byte_cnt_r   <= 32'd0;
            rx_drop_cnt_r   <= 32'd0;
            rx_frame_cnt_r  <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == UART_TXCVT_STATE_IDLE) begin
                hdr_idx     <= 4'd0;
                payload_len <= 16'd0;
            end else if (in_hdr && in_valid && (hdr_idx == 4'd2)) begin
                expect_len[15:8] <= uart_data_in;
            end else if (in_hdr && in_valid && (hdr_idx == 4'd3)) begin
                expect_len[7:0] <= uart_data_in;
            end else if (in_hdr && in_valid && (hdr_idx == 4'd4)) begin
                dst_channel_r[15:8] <= uart_data_in;
            end else if (in_hdr && in_valid && (hdr_idx == 4'd5)) begin
                dst_channel_r[7:0] <= uart_data_in;
            end else if (in_hdr && in_valid) begin
                hdr_idx <= hdr_idx + 4'd1;
            end else if (wr_allow) begin
                payload_len   <= payload_len + 16'd1;
                rx_byte_cnt_r <= rx_byte_cnt_r + 32'd1;
            end
            if (in_recv && in_valid && in_eof) begin
                payload_total <= payload_len + 16'd1;
                payload_left  <= payload_len + 16'd1;
            end else if (out_valid) begin
                payload_left <= payload_left - 16'd1;
            end
            if (hdr_bad || recv_overflow) begin
                rx_drop_cnt_r <= rx_drop_cnt_r + 32'd1;
            end else if (in_recv && in_valid && in_eof &&
                         ((expect_len < C_MIN_CONTENT) || (expect_len > C_MAX_CONTENT))) begin
                rx_drop_cnt_r <= rx_drop_cnt_r + 32'd1;
            end else if (in_recv && in_valid && in_eof &&
                         (expect_len != (payload_len + 16'd10))) begin
                rx_drop_cnt_r <= rx_drop_cnt_r + 32'd1;
            end
            if (out_valid && (payload_left == 16'd1)) begin
                rx_frame_cnt_r <= rx_frame_cnt_r + 32'd1;
            end
        end
    end

endmodule