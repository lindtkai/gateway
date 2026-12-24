//=============================================================================
// 文件名    : tb_uart_core.v
// 文件说明  : 串口规范化核心的自发自收仿真用例，验证 DEC-43 移植后的
//             uart_tx_core -> uart_rx_core 字节级收发与 3.5 字符断帧
// 功能      : 125M 时钟、115200bps（分频 1085）、8N1、4 字节环回比对；
//             本机未安装 iverilog，需在具备 Verilog 仿真器的环境运行
// 创建日期  : 2026-12-24 19:20
// 最后修改  : 2026-12-24 19:20
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 19:20  lindt  创建，覆盖 8N1 环回与帧长 FIFO
//=============================================================================

`timescale 1ns/1ps

module tb_uart_core;

    // ---- 时钟与复位 ----
    // 125M 对应 8ns 周期，与 A1 内部统一时钟一致（DEC-11）。
    // 测试台使用半周期 4ns 的 always 翻转生成时钟，避免重复驱动 clk；
    // 复位低有效，释放后等待 10 拍让两核状态机与 FIFO 指针稳定清零。
    // 时序单位设为 1ns/1ps，使 8N1 的位周期 1085*8ns=8680ns 可精确观察。
    // 本用例不依赖厂商仿真库，任何 Verilog-2005 仿真器均可直接编译。

    // 125M 对应 8ns 周期，与 A1 内部统一时钟一致（DEC-11）。
    reg         clk;  // 125M 时钟，初值 0
    reg         rst_n;  // 低有效复位
    initial     clk = 1'b0;
    always #4   clk = ~clk;

    // ---- 发送核心激励 ----
    // 115200bps 在 125M 下的分频为 1085，高 8 位全 0 表示 8N1 无校验。
    // tx_delay_time 设为 1000 拍，用于验证帧结束后发送核心能回到空闲；
    // 环回接线只连 uart_tx -> uart_rx，方向使能输出仅作观测不参与判决。
    // 若把 tx_485_422_sel 置 1，可扩展为 485 半双工方向切换回归用例。
    // 所有输入在复位期间赋确定值，避免 x 态沿状态机传播造成假失败。

    // 115200bps 在 125M 下的分频为 1085，高 8 位全 0 表示 8N1 无校验。
    reg  [31:0] tx_config;  // 发送波特率与帧格式配置
    reg  [31:0] tx_mode;  // 发送方向关闭位
    reg         tx_wren;  // 发送 FIFO 写脉冲
    reg  [7:0]  tx_wrda;  // 发送字节
    reg  [31:0] tx_delay_time;  // 帧间最小空闲时间，DEC-32
    reg         tx_485_422_sel;  // 0=全双工 422/232，1=485 半双工
    reg  [1:0]  tx_422_dir;  // 单通道 422 方向，DEC-43
    wire        tx_enable;  // 外部发送器使能输出
    wire        rx_enable;  // 外部接收器使能输出
    wire        uart_tx;  // 发送引脚并环回至接收
    wire        tx_finish;  // 帧间隔完成脉冲
    wire [31:0] send_byte_cnt;  // 累计发送字节数
    wire        tx_overflow;  // 发送 FIFO 溢出标志

    // ---- 接收核心观测 ----
    // 发送引脚直接环回到接收引脚，验证两端分频与采样点一致。
    // 接收侧同样按 1085 分频，起始位半比特采样与数据位整比特采样
    // 分别在 uart_rx_core 的 RX_BIT_START 与 RX_BIT_ZERO..SEVEN 中完成。
    // 断帧阈值由 3.5 字符时间自动给出：9 位 × 1085 × 3.5 约 34000 拍，
    // 因此 4 字节发送完毕后无需外部 rx_delay_time 即可正确产出帧长。
    // 帧错与校验错单独断言，便于把位序错误与帧同步错误区分定位。

    // 发送引脚直接环回到接收引脚，验证两端分频与采样点一致。
    reg  [31:0] rx_config;  // 接收波特率与帧格式配置
    reg  [31:0] rx_mode;  // 接收方向关闭位
    wire [7:0]  rx_data_rdata;  // 字节 FIFO 组合读出
    wire        rx_data_empty;  // 字节 FIFO 空
    reg         rx_data_rden;  // 字节 FIFO 读脉冲
    wire [10:0] rx_length_data;  // 本帧字节数
    wire        rx_length_empty;  // 帧长 FIFO 空
    reg         rx_length_rden;  // 帧长 FIFO 读脉冲
    wire [31:0] receive_byte_cnt;  // 累计接收字节数
    reg  [31:0] rx_delay_time;  // 保留兼容端口，断帧已自适应
    wire        rx_parity_err;  // 校验错误脉冲
    wire        rx_frame_err;  // 帧错误脉冲
    wire        rx_overflow;  // 字节 FIFO 溢出脉冲

    // ---- 参考数据与检查结果 ----
    // 4 字节测试向量覆盖 Start/End 与不同位型，便于定位位序错误。
    // 0x41 的位型 01000001 与非对称的 0x31/0x57 能同时检验 LSB-first
    // 移位方向、右移补零与字节边界，避免全 0/全 1 掩盖位序反转。
    // 超时上限 200000 拍远大于 4 字节发送加 3.5 字符断帧所需时间，
    // 既能捕获断帧失效，又不会让仿真无限挂起。
    // 读回顺序固定为「先帧长、后字节」，与 uart_ch.v 的复用顺序一致。

    // 4 字节测试向量覆盖 Start/End 与不同位型，便于定位位序错误。
    reg  [7:0]  exp_bytes [0:3];  // 4 字节参考向量
    integer     cycle;      // 复位与发数节拍计数
    integer     got_len;    // 实际读回帧长
    integer     idx;        // 字节比对索引
    reg  [7:0]  got_byte;   // 当前读回字节

    initial begin
        exp_bytes[0] = 8'h41; // 'A'
        exp_bytes[1] = 8'h31; // '1'
        exp_bytes[2] = 8'h47; // 'G'
        exp_bytes[3] = 8'h57; // 'W'

        // 所有配置在复位期间稳定，避免状态机采样到不定值。
        // 注意 uart_config 高 8 位为帧格式域，低 24 位为分频值；
        // 本用例只写低 24 位，等价于软件按 125M/baud 直写（DEC-31）。
        // 发送 FIFO 写使能与帧长读使能均以单拍脉冲方式驱动，
        // 防止多拍重复写入同一字节或重复消费同一帧长。

        clk            = 1'b0;
        rst_n          = 1'b0;
        tx_config      = 32'd1085;
        rx_config      = 32'd1085;
        tx_mode        = 32'd0;
        rx_mode        = 32'd0;
        tx_delay_time  = 32'd1000;
        rx_delay_time  = 32'd0;
        tx_485_422_sel = 1'b0;
        tx_422_dir     = 2'b00;
        tx_wren        = 1'b0;
        tx_wrda        = 8'd0;
        rx_data_rden   = 1'b0;
        rx_length_rden = 1'b0;

        // 释放复位并等待状态机进入确定空闲态。
        repeat (10) @(posedge clk);
        rst_n = 1'b1;  // 释放复位
        repeat (10) @(posedge clk);

        // 逐字节写入发送 FIFO，每字节间隔 20 拍以便观察波形。
        // 20 拍远小于一个比特周期 1085 拍，因此 4 字节会连续进入发送 FIFO，
        // 发送核心在 TX_WAIT_50MS 判到 FIFO 非空后直接连发，不插帧间隔；
        // 这同时验证 DEC-32「帧间隔=帧间最小空闲时间」而非字节间固定延时。
        // 使用阻塞赋值初始化 followed by 非阻塞写脉冲，确保采样沿关系确定。

        for (idx = 0; idx < 4; idx = idx + 1) begin
            tx_wren <= 1'b1;  // 写入一字节
            tx_wrda <= exp_bytes[idx];
            @(posedge clk);
            tx_wren <= 1'b0;
            repeat (20) @(posedge clk);
        end

        // 等待 3.5 字符自适应断帧写满帧长 FIFO，最多等 200000 拍。
        // 帧长 FIFO 的写使能来自 rx_finish，只有在静默超时后才出现；
        // 若在字节尚未发完时提前读帧长会得到偏小值，故必须先等 empty 为 0。
        // 该循环同时充当超时保护，失败时打印明确原因并结束仿真。

        cycle = 0;
        while (rx_length_empty && (cycle < 200000)) begin
            @(posedge clk);
            cycle = cycle + 1;
        end
        if (rx_length_empty) begin
            $display("FAIL: RX frame timeout, no length written");
            $finish;
        end

        // 先读帧长，确认断帧把 4 字节判为同一帧。
        // 帧长 FIFO 为异步双时钟结构，本用例两端同频同相，
        // 读使能在空标志为 0 后拉高一拍，读出值在下一拍稳定可用。
        // 帧长错误往往意味着断帧阈值公式或波特率分频不一致，需优先排查。

        rx_length_rden = 1'b1;
        @(posedge clk);
        got_len = rx_length_data;  // 采样帧长
        rx_length_rden = 1'b0;
        if (got_len != 4) begin
            $display("FAIL: expect length 4, got %0d", got_len);
            $finish;
        end

        // 逐字节比对，利用组合读出特性：在 rden 拉高当拍采样当前字节。
        // async_fifo 的读数据为组合输出，rd_en 在时钟沿推进读指针；
        // 在拉高 rden 的同一拍采样 rd_data 可拿到推进前的当前字节，
        // 下一拍再拉低 rden 使指针停在新位置，避免漏读或重复读。
        // 逐字节等待 empty=0 可容纳上游按波特率陆续到达的情况。

        for (idx = 0; idx < got_len; idx = idx + 1) begin
            cycle = 0;
            while (rx_data_empty && (cycle < 1000)) begin
                @(posedge clk);
                cycle = cycle + 1;
            end
            if (rx_data_empty) begin
                $display("FAIL: RX byte FIFO empty at index %0d", idx);
                $finish;
            end
            rx_data_rden = 1'b1;
            got_byte     = rx_data_rdata;  // 在推进指针前采样当前字节
            @(posedge clk);
            rx_data_rden = 1'b0;
            if (got_byte != exp_bytes[idx]) begin
                $display("FAIL: byte %0d expect %h got %h", idx, exp_bytes[idx], got_byte);
                $finish;
            end
        end

        // 检查错误统计均为 0，确认环回路径无校验错、帧错与溢出。
        // 本用例为 8N1 理想环回，任何错误脉冲都说明移植后的状态机、
        // 波特率计数器或 FIFO 指针存在缺陷，因此直接判失败。
        // 通过时打印实际帧长，便于和预期 4 字节对照留存仿真记录。

        if (rx_parity_err || rx_frame_err || rx_overflow || tx_overflow) begin
            $display("FAIL: unexpected error flags");
            $finish;
        end
        $display("PASS: uart_tx_core -> uart_rx_core loopback 4 bytes, len=%0d", got_len);  // 环回比对全部通过
        $finish;
    end

    // ---- 发送核心例化 ----
    uart_tx_core #(
        .C_TX_FIFO_AW  (7),
        .INITIAL_SETUP (32'd1085)
    ) u_tx (
        .sys_clk          (clk),
        .sys_rst_n        (rst_n),
        .uart_config      (tx_config),
        .uart_mode        (tx_mode),
        .tx_wren          (tx_wren),
        .tx_wrda          (tx_wrda),
        .tx_delay_time    (tx_delay_time),
        .uart_485_422_sel (tx_485_422_sel),
        .uart_422_dir     (tx_422_dir),
        .uart_tx_enable   (tx_enable),
        .uart_rx_enable   (rx_enable),
        .uart_tx          (uart_tx),
        .tx_finish_asyc   (tx_finish),
        .send_byte_cnt    (send_byte_cnt),
        .tx_overflow      (tx_overflow)
    );

    // ---- 接收核心例化 ----
    // 两核共用 125M 时钟，rx_fifo_clk 同频，等效于 A1 通道内配置。
    uart_rx_core #(
        .C_DATA_FIFO_AW   (7),
        .C_LENGTH_FIFO_AW (6),
        .INITIAL_CONFIG   (32'd1085)
    ) u_rx (
        .sys_clk          (clk),
        .rx_fifo_clk      (clk),
        .sys_rst_n        (rst_n),
        .uart_config      (rx_config),
        .uart_mode        (rx_mode),
        .uart_rx          (uart_tx),
        .rx_data_rden     (rx_data_rden),
        .rx_data_rdata    (rx_data_rdata),
        .rx_data_empty    (rx_data_empty),
        .rx_length_rden   (rx_length_rden),
        .rx_length_data   (rx_length_data),
        .rx_length_empty  (rx_length_empty),
        .receive_byte_cnt (receive_byte_cnt),
        .rx_delay_time    (rx_delay_time),
        .rx_parity_err    (rx_parity_err),
        .rx_frame_err     (rx_frame_err),
        .rx_overflow      (rx_overflow)
    );

endmodule
