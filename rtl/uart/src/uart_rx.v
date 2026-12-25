`timescale 1ns / 1ps

/*
=============================================================================
文件名    : uart_rx.v
文件说明  : A1 §3.14 串口数据接收，封装移植核心 asy_uart_rx 并输出 Sof/Eof/Valid 字节流
功能      : 125M 异步串口接收核心适配、3.5 字符自适应断帧、接收字节统计与原 IP 格式输出
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-030 将老 IP 内部 FIFO 读协议转换为 A1 流程图内部字节流接口
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §1.1 流程图的「串口数据接收」节点与 §3.14 规格。
2. 底层复用 B 方案规范化移植的 asy_uart_rx.v（125M 统一域、2048B 双口 FIFO、
3. 3.5 字符自适应断帧、1440B 整帧丢弃），本层只做读协议适配，不改动底层采样逻辑。
4. asy_uart_rx 以「帧长 FIFO + 字节 FIFO」成对读出方式向上提供整帧；本模块把它
5. 转换成 A1 附.5 的原 IP 格式 8bit 数据 + Sof/Eof/Valid 流，供 §3.15 格式转换接入。
6. 两路 FIFO 的读侧均接 sys_clk（125M），与写侧同域，无需二次 CDC；
7. 两个 FIFO 均为 FWFT 组合输出，rd_en 有效拍的 rd_data 即当前待输出字节。
8. out_ready 提供反压：仅当下游格式转换就绪且字节 FIFO 非空时推进读指针，
9. 保证一帧内字节顺序与帧边界不被打断，也不在帧中间插入其他帧数据。
10. 状态机采用三段式且状态名含 state（规范 v1.10），default 回 UART_RX_STATE_IDLE。
11. receive_byte_cnt 由 asy_uart_rx 按 32 位回绕累计，软件读寄存器后清零（DEC-20）。
=============================================================================
*/
module uart_rx #(
    parameter [31:0] C_INITIAL_CONFIG = 32'd1085,  // 125M 下 115200bps 默认波特率分频（DEC-11/31）
    parameter integer C_SYNC_MODE     = 0          // 0=异步 1=同步模式预留（DEC-44 编译期）
)(
    input  wire        sys_clk,           // 125M 统一工作时钟，采样与 FIFO 读侧同域
    input  wire        sys_rst_n,         // 低有效异步复位，同时清零底层两路 FIFO
    input  wire        uart_rx,           // 物理串口串行输入，低电平为起始位
    input  wire        uart_485_422_sel,  // 老接口兼容；RS-422 固定全双工不参与判定
    input  wire [31:0] uart_config,       // 波特率分频与数据位/校验/停止位配置字
    input  wire [31:0] uart_mode,         // 老接口兼容，本核心仅处理异步字节流
    input  wire [31:0] rx_delay_time,     // 老接口兼容；断帧已改 3.5 字符自适应
    input  wire        out_ready,         // 下游 §3.15 格式转换就绪，提供逐字节背压
    output wire [7:0]  uart_data,         // 原 IP 格式 8bit 串口数据，与 uart_ctrl 对齐
    output wire [2:0]  uart_ctrl,         // {sof, eof, valid}，帧首/帧尾/有效指示
    output wire [31:0] receive_byte_cnt,  // 32 位回绕接收字节计数，软件读清零
    output wire [31:0] parity_err_cnt,    // 奇偶校验错误累计
    output wire [31:0] frame_err_cnt,     // 帧错误累计
    output wire [31:0] overrun_err_cnt,   // 溢出错误累计
    output wire [31:0] break_err_cnt      // Break 检测累计
    );

    /*
     读协议状态编码：IDLE 等待帧长 FIFO 非空，LEN 锁存本帧字节数，
     DATA 逐字节输出并递减剩余计数；帧长 0 帧在 DATA 态直接返回 IDLE。
    */
    localparam [2:0] UART_RX_STATE_IDLE = 3'd0;  // 等待帧长 FIFO 非空
    localparam [2:0] UART_RX_STATE_LEN  = 3'd1;  // 锁存帧长并切换到数据输出
    localparam [2:0] UART_RX_STATE_DATA = 3'd2;  // 逐字节输出字节 FIFO 内容

    /*
     asy_uart_rx 输出接口：rx_data_rdata / rx_length_data 为 FWFT 组合输出，
     rx_data_rden / rx_length_rden 由本模块按状态机产生，两路 FIFO 成对读取。
    */
    wire [7:0]  rx_data_rdata;    // 字节 FIFO 读出数据，FWFT 组合输出
    wire        rx_data_empty;    // 字节 FIFO 空标志
    wire [10:0] rx_length_data;   // 帧长 FIFO 读出值，覆盖 1440B 上限
    wire        rx_length_empty;  // 帧长 FIFO 空标志，新帧到达指示
    wire        rx_data_rden;     // 字节 FIFO 读使能，out_ready 门控
    wire        rx_length_rden;   // 帧长 FIFO 读使能，IDLE 态单拍
    reg  [2:0]  cur_state;        // 三段式 FSM 当前状态寄存器
    reg  [2:0]  nxt_state;        // 三段式 FSM 组合次态
    reg  [10:0] rx_frame_total;   // 本帧总字节数，用于帧首 sof 判决
    reg  [10:0] rx_frame_left;    // 本帧剩余字节数，用于帧尾 eof 判决
    wire        uart_sof;         // 当前输出字节为本帧首字节
    wire        uart_eof;         // 当前输出字节为本帧末字节
    wire        uart_valid;       // 当前输出字节有效

    asy_uart_rx #(
    .INITIAL_CONFIG (C_INITIAL_CONFIG)  // 默认 115200bps 分频传递
    ) u_asy_uart_rx (
    .sys_clk          (sys_clk),           // 125M 采样与写域时钟
    .rx_fifo_clk      (sys_clk),           // 读侧同接 125M，免除二次 CDC
    .sys_rst_n        (sys_rst_n),         // 低有效复位
    .uart_485_422_sel (uart_485_422_sel),  // 老接口兼容位
    .uart_config      (uart_config),       // 波特率与帧格式配置
    .uart_mode        (uart_mode),         // 老接口兼容位
    .uart_rx          (uart_rx),           // 物理异步串行输入
    .rx_data_rden     (rx_data_rden),      // 字节 FIFO 读使能
    .rx_length_rden   (rx_length_rden),    // 帧长 FIFO 读使能
    .rx_delay_time    (rx_delay_time),     // 老接口兼容位
    .rx_data_rdata    (rx_data_rdata),     // 字节 FIFO 读出数据
    .rx_data_empty    (rx_data_empty),     // 字节 FIFO 空标志
    .rx_length_data   (rx_length_data),    // 帧长 FIFO 读出值
    .rx_length_empty  (rx_length_empty),   // 帧长 FIFO 空标志
    .receive_byte_cnt (receive_byte_cnt),  // 接收字节累计计数
    .parity_err_cnt   (parity_err_cnt),    // 奇偶校验错误累计
    .frame_err_cnt    (frame_err_cnt),     // 帧错误累计
    .overrun_err_cnt  (overrun_err_cnt),   // 溢出错误累计
    .break_err_cnt    (break_err_cnt)      // Break 检测累计
    );

    /*
     组合次态：三段式 FSM 的次态逻辑，default 回 IDLE 防止状态寄存器锁死。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            UART_RX_STATE_IDLE: begin
                if (!rx_length_empty) begin
                    nxt_state = UART_RX_STATE_LEN;
                end
            end
            UART_RX_STATE_LEN: begin
                nxt_state = UART_RX_STATE_DATA;
            end
            UART_RX_STATE_DATA: begin
                if (rx_frame_left == 11'd0) begin
                    nxt_state = UART_RX_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = UART_RX_STATE_IDLE;
            end
        endcase
    end

    /*
     FIFO 读使能与原 IP 格式控制字：FWFT 读模式下 rd_en 与 rd_data 同拍有效，
     out_ready 为 0 时保持读指针不动，字节流与下游握手严格对齐（DEC-37）。
    */
    assign rx_length_rden = (cur_state == UART_RX_STATE_IDLE) && !rx_length_empty;
    assign rx_data_rden   = (cur_state == UART_RX_STATE_DATA) && !rx_data_empty && out_ready;
    assign uart_data      = rx_data_rdata;  // FWFT 输出直连原 IP 格式数据
    assign uart_valid     = rx_data_rden;   // 读使能即本字节有效
    assign uart_sof       = uart_valid && (rx_frame_left == rx_frame_total);
    assign uart_eof       = uart_valid && (rx_frame_left == 11'd1);  // 末字节置位帧结束
    assign uart_ctrl      = {uart_sof, uart_eof, uart_valid};        // A1 附.5 控制位组合

    /*
     状态寄存器与帧长计数器：LEN 态锁存帧长，DATA 态每成功读出 1 字节递减，
     归零后由组合次态自动返回 IDLE 等待下一帧长度（DEC-14 整帧边界保持）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state <= UART_RX_STATE_IDLE;
        end else begin
            cur_state <= nxt_state;
        end
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_frame_total <= 11'd0;
            rx_frame_left  <= 11'd0;
        end else if (cur_state == UART_RX_STATE_LEN) begin
            rx_frame_total <= rx_length_data;
            rx_frame_left  <= rx_length_data;
        end else if (rx_data_rden) begin
            rx_frame_left  <= rx_frame_left - 11'd1;
        end
    end

endmodule