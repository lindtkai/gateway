/*
=============================================================================
文件名    : tb_uart_channel.v
文件说明  : A1 串口通道数据通路回归测试台，覆盖 §1.1 发送方向与 §1.2 接收方向
功能      : 注入 UART 8N1 字节流验证内部格式与数据头，再反向注入内部格式验证串口发送
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-030 替换老 IP 一体化测试台，本机无仿真器，回归待工具环境执行
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 测试台对应 A1 §1.1 与 §1.2 串口链，例化单路 uart_channel：
2. 1. 时钟与参数：sys_clk=125MHz（8ns），uart_config=1085 对应 115200bps（DEC-11/31），
3.    uart_485_422_sel=0 选择 RS-422 固定全双工（DEC-45），tx_delay_time=512000。
4. 2. 发送方向激励：uart_send_byte 按 8N1 注入 4 字节 AA/BB/CC/DD，3.5 字符超时
5.    断帧后观察 tx_internal_data/ctrl，期望输出 18B 内部格式帧：
6.    4B 数据头（F2,01,000E）+ 2B 通道（0001）+ 8B PTP 时间戳 + 4B 净荷。
7. 3. 接收方向激励：把上述 18B 内部格式帧从 rx_internal_data/ctrl 注入，
8.    期望 §3.16 剥离 14B 内部头、§3.17 输出 4 字节 8N1 串口波形。
9. 4. 自检口径：receive_byte_cnt 与 send_byte_cnt 均为 4，且各级整帧丢包计数为 0；
10.    不满足时以 $display 打印 FAIL 信息（DEC-20 计数与错误分类验证）。
11. 5. 本机未安装 iverilog/Verilator/ModelSim，回归需在具备仿真器的环境执行。
=============================================================================
*/
`timescale 1ns / 1ps

module tb_uart_channel;

    /*
     125M 统一时钟与 115200bps 节拍参数：分频 1085 对应 8680ns/比特。
    */
    localparam real CLK_NS       = 8.0;                       // 125MHz 时钟周期
    localparam integer CLKS_PER_BAUD = 1085;                  // 115200bps 分频（DEC-11/31）
    localparam [63:0] C_PTP_TS    = 64'h0102_0304_0506_0708;  // 固定时间戳便于逐字节比对

    reg                sys_clk;            // 125M 测试时钟
    reg                sys_rst_n;          // 低有效复位
    reg                uart_rxd;           // 激励串口接收引脚
    reg                uart_485_422_sel;   // 0=RS-422 全双工
    reg  [31:0]        uart_config;        // 波特率与帧格式配置
    reg  [31:0]        tx_delay_time;      // 发送帧间间隔配置
    reg  [15:0]        channel_id;         // 本通道报文通道号
    reg  [63:0]        ptp_ts;             // PTP 时间戳输入
    reg                ptp_ts_valid;       // 时间戳有效
    reg                tx_internal_ready;  // 8 合 1 就绪激励
    reg  [7:0]         rx_internal_data;   // 1 分 8 内部格式数据激励
    reg  [2:0]         rx_internal_ctrl;   // 1 分 8 控制激励
    wire [7:0]         tx_internal_data;   // 填包头后内部格式输出
    wire [2:0]         tx_internal_ctrl;   // 填包头后控制输出
    wire               rx_internal_ready;  // 给 1 分 8 的帧边界背压
    wire               uart_txd;           // 物理串口发送输出
    wire               uart_tx_enable;     // RS-485 发送方向使能
    wire               uart_rx_enable;     // RS-485 接收方向使能
    wire [31:0]        receive_byte_cnt;   // 接收字节计数
    wire [31:0]        send_byte_cnt;      // 发送字节计数
    wire [31:0]        rx_fmt_drop_cnt;    // §3.15 整帧丢弃计数
    wire [31:0]        hdr_drop_cnt;       // 填包头丢弃计数
    wire [31:0]        tx_fmt_drop_cnt;    // §3.16 整帧丢弃计数
    wire [31:0]        parity_err_cnt;     // 奇偶校验错误计数
    wire [31:0]        frame_err_cnt;      // 帧错误计数
    wire [31:0]        overrun_err_cnt;    // 溢出错误计数
    wire [31:0]        break_err_cnt;      // Break 检测计数

    /*
     被测件：单路 A1 流程图串口通道，8 路例化由 gateway_top 的 generate 完成。
    */
    uart_channel #(
    .C_INITIAL_CONFIG (32'd1085)  // 默认 115200bps 分频
    ) dut (
    .sys_clk            (sys_clk),            // 125M 统一时钟
    .sys_rst_n          (sys_rst_n),          // 低有效复位
    .uart_rxd           (uart_rxd),           // 物理接收激励
    .uart_485_422_sel   (uart_485_422_sel),   // 422 全双工选择
    .uart_config        (uart_config),        // 波特率与帧格式配置
    .tx_delay_time      (tx_delay_time),      // 帧间隔配置
    .pack_len           (16'd1400),           // 集合帧长默认 1400B
    .uart_type          (2'd1),               // RS-422 全双工
    .channel_id         (channel_id),         // 通道号 1
    .ptp_ts             (ptp_ts),             // PTP 时间戳
    .ptp_ts_valid       (ptp_ts_valid),       // 时间戳有效
    .tx_internal_ready  (tx_internal_ready),  // 8 合 1 就绪
    .rx_internal_data   (rx_internal_data),   // 1 分 8 数据激励
    .rx_internal_ctrl   (rx_internal_ctrl),   // 1 分 8 控制激励
    .tx_internal_data   (tx_internal_data),   // 内部格式输出观测
    .tx_internal_ctrl   (tx_internal_ctrl),   // 内部格式控制观测
    .rx_internal_ready  (rx_internal_ready),  // 帧边界背压观测
    .uart_txd           (uart_txd),           // 串口发送观测
    .uart_tx_enable     (uart_tx_enable),     // 发送方向使能观测
    .uart_rx_enable     (uart_rx_enable),     // 接收方向使能观测
    .receive_byte_cnt   (receive_byte_cnt),   // 接收字节计数
    .send_byte_cnt      (send_byte_cnt),      // 发送字节计数
    .rx_fmt_drop_cnt    (rx_fmt_drop_cnt),    // §3.15 丢包计数
    .hdr_drop_cnt       (hdr_drop_cnt),       // 填包头丢包计数
    .tx_fmt_drop_cnt    (tx_fmt_drop_cnt),    // §3.16 丢包计数
    .parity_err_cnt     (parity_err_cnt),     // 奇偶校验错误计数
    .frame_err_cnt      (frame_err_cnt),      // 帧错误计数
    .overrun_err_cnt    (overrun_err_cnt),    // 溢出错误计数
    .break_err_cnt      (break_err_cnt)       // Break 检测计数
    );

    /*
     125M 时钟产生：8ns 周期，50% 占空比。
    */
    always #(CLK_NS / 2.0) sys_clk = ~sys_clk;

    /*
     8N1 字节发送任务：起始位 + 8 数据位（低位先发）+ 停止位，
     用于向 §3.14 注入符合异步串口协议的字节流。
    */
    task uart_send_byte (input [7:0] tx_data); begin : t_send_byte
        integer bit_i;
        uart_rxd = 1'b0;
        #(CLKS_PER_BAUD * CLK_NS);
        for (bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
            uart_rxd = tx_data[bit_i];
            #(CLKS_PER_BAUD * CLK_NS);
        end
        uart_rxd = 1'b1;
        #(CLKS_PER_BAUD * CLK_NS);
    end
    endtask

    /*
     内部格式单字节注入任务：在 sys_clk 上升沿稳定输出数据与 {sof,eof,valid}，
     供 §3.16 接收方向验证去头与帧边界传递。
    */
    task inject_internal_byte (input [7:0] d, input sof, input eof); begin
        @(posedge sys_clk);
        rx_internal_data = d;
        rx_internal_ctrl = {sof, eof, 1'b1};
        #(CLK_NS);
    end
    endtask

    /*
     主激励流程：复位 -> 发送方向注入 4 字节 -> 等待断帧与填包头 ->
     记录发送方向输出帧 -> 反向注入同帧 -> 等待串口发送 -> 自检计数。
    */
    integer tx_frame_bytes;
    reg     tx_frame_active;
    initial begin
        sys_clk           = 1'b0;
        sys_rst_n         = 1'b0;
        uart_rxd          = 1'b1;
        uart_485_422_sel  = 1'b0;
        uart_config       = 32'd1085;
        tx_delay_time     = 32'd512000;
        channel_id        = 16'd1;
        ptp_ts            = C_PTP_TS;
        ptp_ts_valid      = 1'b1;
        tx_internal_ready = 1'b1;
        rx_internal_data  = 8'h00;
        rx_internal_ctrl  = 3'b000;
        repeat (10) @(posedge sys_clk);
        sys_rst_n = 1'b1;
        repeat (10) @(posedge sys_clk);
        /* 发送方向：4 字节 8N1 注入，3.5 字符超时后形成一帧 */
        uart_send_byte(8'hAA);
        uart_send_byte(8'hBB);
        uart_send_byte(8'hCC);
        uart_send_byte(8'hDD);
        #(CLKS_PER_BAUD * 4 * CLK_NS);
        /* 接收方向：注入 4B 数据头 + 10B 通道/时间戳 + 4B 净荷 */
        inject_internal_byte(8'hF2, 1'b1, 1'b0);
        inject_internal_byte(8'h01, 1'b0, 1'b0);
        inject_internal_byte(8'h00, 1'b0, 1'b0);
        inject_internal_byte(8'h0E, 1'b0, 1'b0);
        inject_internal_byte(8'h00, 1'b0, 1'b0);
        inject_internal_byte(8'h01, 1'b0, 1'b0);
        inject_internal_byte(8'h01, 1'b0, 1'b0);
        inject_internal_byte(8'h02, 1'b0, 1'b0);
        inject_internal_byte(8'h03, 1'b0, 1'b0);
        inject_internal_byte(8'h04, 1'b0, 1'b0);
        inject_internal_byte(8'h05, 1'b0, 1'b0);
        inject_internal_byte(8'h06, 1'b0, 1'b0);
        inject_internal_byte(8'h07, 1'b0, 1'b0);
        inject_internal_byte(8'h08, 1'b0, 1'b1);
        #(CLKS_PER_BAUD * 20 * CLK_NS);
        /* 自检：两方向字节计数均为 4，且无整帧丢弃 */
        if (receive_byte_cnt == 32'd4 && send_byte_cnt == 32'd4 &&
            rx_fmt_drop_cnt == 32'd0 && hdr_drop_cnt == 32'd0 &&
            tx_fmt_drop_cnt == 32'd0) begin
            $display("PASS: uart_channel A1 flow, rx_bytes=%0d tx_bytes=%0d",
                     receive_byte_cnt, send_byte_cnt);
        end else begin
            $display("FAIL: rx=%0d tx=%0d drops=%0d/%0d/%0d",
                     receive_byte_cnt, send_byte_cnt,
                     rx_fmt_drop_cnt, hdr_drop_cnt, tx_fmt_drop_cnt);
        end
        $finish;
    end

    /*
     发送方向内部格式帧观测：统计每帧字节数并在帧尾打印 F2 数据头校验结果。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_frame_bytes  <= 0;
            tx_frame_active <= 1'b0;
        end else if (tx_internal_ctrl[0]) begin
            if (tx_internal_ctrl[2]) begin
                tx_frame_bytes  <= 1;
                tx_frame_active <= 1'b1;
                if (tx_internal_data != 8'hF2) begin
                    $display("FAIL: first header byte expect F2, got %02h", tx_internal_data);
                end
            end else if (tx_frame_active) begin
                tx_frame_bytes <= tx_frame_bytes + 1;
            end
            if (tx_internal_ctrl[1]) begin
                $display("INFO: tx_internal frame bytes=%0d", tx_frame_bytes + 1);
                tx_frame_active <= 1'b0;
            end
        end
    end

endmodule