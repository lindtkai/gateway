`timescale 1ns / 1ps

/*
=============================================================================
文件名    : uart_tx.v
文件说明  : A1 §3.17 串口数据发送，封装移植核心 asy_uart_tx 并接收 Sof/Eof/Valid 字节流
功能      : 125M 异步串口发送、帧间隔、RS-422 全双工/RS-485 半双工、发送字节统计
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-030 将 §3.16 输出字节流转成老核心 tx_wren/tx_wrda 写入接口
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §1.2 流程图的「串口数据发送」节点与 §3.17 规格。
2. 底层复用 B 方案规范化移植的 asy_uart_tx.v（125M、2048B 发送缓存、
3. 软件可配帧间间隔、RS-422 固定全双工、RS-485 半双工自动方向，DEC-45），
4. 本层只把上游 §3.16 输出的 {sof,eof,valid} 字节流转换为 tx_wren/tx_wrda
5. 逐字节写脉冲，不改动底层逐位发送状态机。
6. in_ready 在发送缓存满或本帧未结束时拉低，向上游提供帧边界级背压：
7. 一帧内的字节连续写入，帧未结束时拒绝插入其他帧，保证帧边界不撕裂。
8. asy_uart_tx 引出的 tx_full 端口用于整帧丢弃判定，send_byte_cnt 为 32 位
9. 回绕统计，由软件读寄存器后清零（DEC-20）。
10. 状态机采用三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module uart_tx #(
    parameter integer C_SYNC_MODE = 0  // 0=异步 1=同步模式预留（DEC-44 编译期）
) (
    input  wire        sys_clk,           // 125M 统一工作时钟
    input  wire        sys_rst_n,         // 低有效异步复位
    input  wire [7:0]  uart_data_in,      // §3.16 输出原 IP 格式字节
    input  wire [2:0]  uart_ctrl_in,      // {sof, eof, valid} 输入控制
    input  wire        uart_485_422_sel,  // 0=422 全双工 1=485 半双工（DEC-45）
    input  wire [31:0] uart_config,       // 波特率分频与帧格式配置字
    input  wire [31:0] uart_mode,         // 老接口兼容位
    input  wire [31:0] tx_delay_time,     // 帧间间隔计数，软件可配（DEC-32）
    output wire        in_ready,          // 上游帧边界背压，缓存未满且帧空闲
    output wire        byte_ready,        // 逐字节背压，仅缓存未满时有效
    output wire        uart_tx,           // 物理串口发送引脚
    output wire        uart_tx_enable,    // RS-485 发送方向使能
    output wire        uart_rx_enable,    // RS-485 接收方向使能
    output wire [31:0] send_byte_cnt      // 32 位回绕发送字节计数
    );

    /*
     写字节状态编码：IDLE 等待帧首 sof，BYTE 逐字节写入底层 2048B 发送缓存，
     遇到 eof 回到 IDLE 并释放帧边界背压。
    */
    localparam [1:0] UART_TX_STATE_IDLE = 2'd0;// 等待帧首 sof
    localparam [1:0] UART_TX_STATE_BYTE = 2'd1;// 逐字节写入发送缓存

    wire        in_valid;    // 输入有效位
    wire        in_sof;      // 输入帧首指示
    wire        in_eof;      // 输入帧尾指示
    wire        tx_full;     // 2048B 发送缓存写域满标志
    wire        tx_wren;     // 底层发送缓存单拍写脉冲
    reg  [1:0]  cur_state;   // 三段式 FSM 当前状态
    reg  [1:0]  nxt_state;   // 三段式 FSM 组合次态
    reg         frame_open;  // 当前帧尚未收到 eof 的标志

    assign in_valid  = uart_ctrl_in[0];                                     // 输入 valid 位
    assign in_sof    = uart_ctrl_in[2];                                     // 输入 sof 位
    assign in_eof    = uart_ctrl_in[1];                                     // 输入 eof 位
    assign in_ready  = !tx_full && !frame_open;                             // 缓存未满且帧空闲才可接收新帧
    assign byte_ready = !tx_full;                                           // 逐字节写入仅受缓存满限制
    assign tx_wren   = (cur_state == UART_TX_STATE_BYTE) && in_valid && !tx_full;

    /*
     组合次态：仅在收到帧首时进入 BYTE，收到帧尾后回到 IDLE；
     default 回 UART_TX_STATE_IDLE 保证任意态可恢复（§11）。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            UART_TX_STATE_IDLE: begin
                if (in_valid && in_sof) begin
                    nxt_state = UART_TX_STATE_BYTE;
                end
            end
            UART_TX_STATE_BYTE: begin
                if (in_valid && in_eof) begin
                    nxt_state = UART_TX_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = UART_TX_STATE_IDLE;
            end
        endcase
    end

    /*
     帧边界标志：帧首置位、帧尾清零，与 tx_full 一起构成 in_ready 背压。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state  <= UART_TX_STATE_IDLE;
            frame_open <= 1'b0;
        end else begin
            cur_state <= nxt_state;
            if (in_valid && in_sof && !frame_open) begin
                frame_open <= 1'b1;
            end else if (in_valid && in_eof) begin
                frame_open <= 1'b0;
            end
        end
    end

    /*
     底层异步串口发送核心：DEC-45 下 422 固定全双工，485 半双工自动方向；
     tx_full 引出自 §3.16 与uart_tx的整帧丢弃/帧边界背压。
    */
    asy_uart_tx #(
    .INITIAL_SETUP (32'd1085)  // 默认 115200bps 分频（DEC-11/31）
    ) u_asy_uart_tx (
    .uart_485_422_sel (uart_485_422_sel),  // 物理类型选择
    .sys_clk          (sys_clk),           // 125M 统一时钟
    .sys_rst_n        (sys_rst_n),         // 低有效复位
    .uart_config      (uart_config),       // 波特率与帧格式配置
    .uart_mode        (uart_mode),         // 老接口兼容位
    .tx_wren          (tx_wren),           // 字节写脉冲
    .tx_wrda          (uart_data_in),      // 写入字节数据
    .tx_delay_time    (tx_delay_time),     // 软件可配帧间隔
    .uart_tx_enable   (uart_tx_enable),    // RS-485 发送使能
    .uart_rx_enable   (uart_rx_enable),    // RS-485 接收使能
    .uart_tx          (uart_tx),           // 物理发送引脚
    .tx_finish_asyc   (),                  // 帧间隔完成脉冲留空
    .send_byte_cnt    (send_byte_cnt),     // 发送字节计数输出
    .tx_full          (tx_full)            // 发送缓存满标志引出
    );

endmodule