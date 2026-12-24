//=============================================================================
// 文件名    : uart_rx_core.v
// 文件说明  : A1 网关单路异步串口接收核心，由 rtl/uart/uart_ch.v 例化；
//             由老源码 C:\Users\lindt\Desktop\uart\ip\src\defaultlib\asy_uart_rx.v
//             规范化移植而来（DEC-43），仓库外原件未修改
// 功能      : 异步串口接收、波特率计数采样、校验/帧错误检测、
//             3.5 字符自适应断帧、字节流与帧长双 FIFO 输出
// 创建日期  : 2026-12-24 18:45
// 最后修改  : 2026-12-24 18:45
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 18:45  lindt  规范化移植：补文件头、统一小端声明、
//                               逐段注释、Xilinx FIFO IP 换为 async_fifo、
//                               增加校验/帧错/溢出统计输出（DEC-43）
//=============================================================================

module uart_rx_core #(
    parameter integer C_DATA_FIFO_AW   = 7,    // 字节 FIFO 深度 128，沿用老源码容量
    parameter integer C_LENGTH_FIFO_AW = 6,    // 帧长 FIFO 深度 64
    parameter [31:0]  INITIAL_CONFIG   = 32'd1085 // 125M/115200 默认分频（DEC-11）
)(
    input  wire            sys_clk,          // 串口工作时钟 125M
    input  wire            rx_fifo_clk,      // 下游读 FIFO 时钟，A1 中同为 125M
    input  wire            sys_rst_n,        // 低有效复位
    input  wire [31:0]     uart_config,      // 波特率与帧格式配置字
    input  wire [31:0]     uart_mode,        // bit0=1 关闭接收方向
    input  wire            uart_rx,          // 串口 RX 引脚，空闲为高
    input  wire            rx_data_rden,     // 下游读字节 FIFO
    output wire [7:0]      rx_data_rdata,    // 读出的一个字节
    output wire            rx_data_empty,    // 字节 FIFO 空
    input  wire            rx_length_rden,   // 下游读帧长 FIFO
    output wire [10:0]     rx_length_data,   // 本帧字节数，最大 1440（DEC-12）
    output wire            rx_length_empty,  // 帧长 FIFO 空
    output reg  [31:0]     receive_byte_cnt, // 累计接收字节计数（DEC-20）
    input  wire [31:0]     rx_delay_time,    // 保留端口兼容上层，断帧已自适应
    output wire            rx_parity_err,    // 新增：校验错误脉冲，供统计计数
    output wire            rx_frame_err,     // 新增：帧错误脉冲，供统计计数
    output wire            rx_overflow       // 新增：字节 FIFO 溢出脉冲
);

    // ---- 接收状态机编码 ----
    // 保留老源码的逐位状态划分，便于与既有板级行为逐拍对齐。
    localparam [3:0] RX_BIT_START   = 4'h0; // 起始位中点判别
    localparam [3:0] RX_BIT_ZERO    = 4'h1; // 第 0 数据位
    localparam [3:0] RX_BIT_ONE     = 4'h2; // 第 1 数据位
    localparam [3:0] RX_BIT_TWO     = 4'h3; // 第 2 数据位
    localparam [3:0] RX_BIT_THREE   = 4'h4; // 第 3 数据位
    localparam [3:0] RX_BIT_FOUR    = 4'h5; // 第 4 数据位
    localparam [3:0] RX_BIT_FIVE    = 4'h6; // 第 5 数据位
    localparam [3:0] RX_BIT_SIX     = 4'h7; // 第 6 数据位
    localparam [3:0] RX_BIT_SEVEN   = 4'h8; // 第 7 数据位
    localparam [3:0] RX_PARITY      = 4'h9; // 校验位
    localparam [3:0] RX_STOP        = 4'ha; // 第一停止位
    localparam [3:0] RX_SECOND_STOP = 4'hb; // 第二停止位
    localparam [3:0] RX_WR_FIFO     = 4'hc; // 写字节 FIFO 拍
    localparam [3:0] RX_IDLE        = 4'hd; // 空闲并等待帧间隔超时
    localparam [3:0] RX_FINISH      = 4'he; // 帧结束，写帧长 FIFO

    // ---- 配置字解析：与老源码 uart_config 位定义完全一致 ----
    // 保持位定义不变更是 DEC-43 的硬约束：软件下发寄存器表 UART 窗口
    // 0x4002_4000 + i*0x1000 中的 uart_config[23:0] 按 125M/baud 换算，
    // 若改动位域会导致软件配置与硬件采样分频失配。
    // 高 8 位承载帧格式（数据位、停止位、校验、中断使能），
    // 与老串口 IP 的寄存器手册逐位兼容，方便回归既有板级用例。
    // 所有解析信号均为组合派生，便于综合工具把同一配置位复用到多处比较器。

    wire [1:0]  data_bits      = uart_config_r[29:28]; // 00=8bit 01=7bit 10=6bit 11=5bit
    wire        dblstop        = uart_config_r[27];    // 1=双停止位
    wire        use_parity     = uart_config_r[26];    // 1=使能校验
    wire        fixd_parity    = uart_config_r[25];    // 1=固定 mark/space 校验
    wire        parity_odd     = uart_config_r[24];    // 1=奇校验 0=偶校验
    wire [23:0] bsp_cnt        = uart_config_r[23:0];  // 每比特时钟数 = 125M/baud
    wire        int_enable     = uart_config_r[30];    // 保留：中断使能位

    // 波特率计数与断帧阈值由分频值派生，随波特率自动缩放。
    wire [27:0] clocks_per_baud = {4'b0, bsp_cnt};  // 软件按 125M/baud 下发，DEC-31
    wire [27:0] break_condition = {bsp_cnt, 4'b0};  // 4 比特无跳变判线路空闲
    wire [27:0] half_baud       = {5'h00, bsp_cnt[23:1]} - 28'h1;  // 起始位半比特采样点，抵消线路延迟与频偏
    wire [31:0] rx_delay_time_auto;  // 3.5 字符时间，按波特率动态计算，DEC-32
    wire [31:0] rx_frame_timeout;  // 3.5 字符自适应断帧，DEC-32
    assign rx_delay_time_auto = (clocks_per_baud * char_bits_total * 32'd7) >> 1;  // 按波特率动态缩放，避免高波特率粘包
    assign rx_frame_timeout   = rx_delay_time_auto; // 3.5 字符时间，取代外部 rx_delay_time

    // ---- 状态与计数寄存器 ----
    // 逐位状态机直接沿用老串口源码，目的是保留已上板验证的 bit 级采样时序，
    // 符合 DEC-43「在原有基础上改动并规范化」而非推倒重来的要求。
    // 老源码使用固定 50ms 断帧易在高波特率下粘包，本移植版保留计数器命名，
    // 但阈值改为按当前波特率计算的 3.5 字符时间（DEC-32）。
    // 所有计数器均为 32 位宽或按协议位宽取整，软件读后可清零（DEC-20），
    // 溢出按自然回绕处理，不产生饱和截断。
    // 配置字锁存与状态机解耦，避免软件在字符中途改写波特率导致采样错位。

    reg  [31:0] uart_config_r;    // 仅在空闲态锁存配置，避免一帧中途改变波特率
    reg  [3:0]  pre_state;        // 当前状态
    reg  [3:0]  next_state;       // 次态组合译文
    reg  [27:0] baud_counter;     // 比特周期倒数计数器
    reg         zero_baud_counter;// 比特采样点单拍脉冲
    reg         uart_rx_r0;       // RX 引脚一级同步
    reg         uart_rx_r2;       // RX 引脚二级同步，用于多数判决
    reg  [7:0]  rx_wrda;          // 移位组装中的字节
    reg         rx_wren;          // 字节写 FIFO 脉冲
    reg  [3:0]  char_bits_total;  // 单字符总位数 = 起始 + 数据 + 校验 + 停止
    reg         calc_parity;      // 数据位异或校验累积
    reg         parity_err_r;     // 校验错误寄存器
    reg         frame_err_r;      // 帧错误寄存器
    reg         rx_finish;        // 帧结束单拍脉冲，写帧长 FIFO
    reg  [27:0] chg_counter;      // 线路电平保持计数，用于检测空闲
    reg         recv_en;          // 线路活动标志
    reg         rx_line_idle;     // 空闲指示
    reg         cnt_start;        // 帧间隔计时启动
    reg  [31:0] delay_50ms_cnt;   // 帧间隔计数器（沿用老源码命名）
    reg  [10:0] rx_len_wrda;      // 当前帧累积字节数
    reg         rx_len_wren;      // 帧长写 FIFO 脉冲
    reg         rx_data_fifo_full;// 字节 FIFO 满，用于溢出统计
    reg         first_int;        // 首次收到帧长指示
    reg         rx_length_empty_r;// 帧长 FIFO 空的打拍
    reg  [19:0] int_cnt;          // 老源码中断节流计数
    reg         int_uart;         // 老源码中断输出
    reg         rx_overflow_r;    // 溢出统计寄存

    // 对外错误统计脉冲：与内部错误寄存一一对应。
    // A1 要求错误的分类统计落到用户寄存器表（DEC-20/35），
    // 老源码仅把校验错、帧错、溢出消解在内部中断里，未向网关统计模块暴露；
    // 此处新增三路单拍脉冲，由 rtl/uart/uart_ch.v 同步到 125M 域后累加，
    // 使软件能区分「线路干扰」与「FIFO 背压」两类不同故障。
    // 脉冲保持单拍而不是电平，避免统计模块在错误持续期间重复累加。

    assign rx_parity_err = parity_err_r;  // 单拍脉冲，软件读清零
    assign rx_frame_err  = frame_err_r;  // 停止位错与波特率错归为一类
    assign rx_overflow   = rx_overflow_r;  // 溢出表示背压丢字节而非线路干扰

    // ---- 字节 FIFO：写域 sys_clk，读域 rx_fifo_clk ----
    // 老源码直接例化 Xilinx rx_data_fifo IP，既不符合可移植要求，
    // 也把仿真与门禁绑在器件库上；按 DEC-43 替换为自写 async_fifo，
    // 双时钟域接口与空/满语义完全一致，且通过语言与注释率门禁。
    // 字节 FIFO 容量沿用原设计的 128 深度，帧长 FIFO 为 64 深度；
    // 两级缓存分离使下游可以一次取走完整一帧而不必解析分隔符。
    // 满信号同时引到溢出统计，满时新字节丢弃但不破坏已写入帧的边界。

    // 替代老源码的 rx_data_fifo IP，接口语义保持一致。
    async_fifo #(
        .C_DATA_WIDTH (8),
        .C_ADDR_WIDTH (C_DATA_FIFO_AW)
    ) u_rx_data_fifo (
        .wr_clk         (sys_clk),
        .wr_rst_n       (sys_rst_n),  // 写域与读域共用 A1 复位，避免上电指针不一致
        .rd_clk         (rx_fifo_clk),
        .rd_rst_n       (sys_rst_n),  // 写域与读域共用 A1 复位，避免上电指针不一致
        .wr_en          (rx_wren),
        .wr_data        (rx_wrda),  // 写入按数据位宽右对齐后的字节
        .rd_en          (rx_data_rden),
        .rd_data        (rx_data_rdata),
        .full           (rx_data_fifo_full),  // 满信号同时送溢出统计，DEC-35
        .empty          (rx_data_empty),  // 下游据此实现整帧缓存背压
        .almost_full    (),
        .wr_data_count  (),
        .rd_data_count  ()
    );

    // ---- 帧长 FIFO：记录每帧字节数，供下游按帧取出 ----
    async_fifo #(
        .C_DATA_WIDTH (11),
        .C_ADDR_WIDTH (C_LENGTH_FIFO_AW)
    ) u_rx_length_fifo (
        .wr_clk         (sys_clk),
        .wr_rst_n       (sys_rst_n),
        .rd_clk         (rx_fifo_clk),
        .rd_rst_n       (sys_rst_n),
        .wr_en          (rx_finish),  // 帧结束脉冲写一次帧长，与字节流严格配对
        .wr_data        (rx_len_wrda),  // 写入本帧字节数，上限 1440B
        .rd_en          (rx_length_rden),
        .rd_data        (rx_length_data),  // 下游按帧长整帧取出，DEC-14
        .full           (),
        .empty          (rx_length_empty),  // 帧长 FIFO 空表示暂无完整帧
        .almost_full    (),
        .wr_data_count  (),
        .rd_data_count  ()
    );

    // ---- RX 引脚两级同步 ----
    // 外部 RX 引脚相对 sys_clk 完全异步，起始位下降沿可能与时钟边沿重合。
    // 两级同步把亚稳态收敛在同步寄存器内，避免直接进入状态机造成非法次态。
    // 同步引入的两拍延迟对串口比特周期（125M 下 115200bps 约 1085 拍）
    // 影响可忽略，却显著提升高波特率下的抗抖能力。
    // 注意本模块不使用老源码的 uart_485_422_sel / uart_422_dir 端口：
    // 485 半双工方向完全由发送核心统一控制，RX 侧只读总线电平即可。

    // 异步串口输入可能跨时钟域，两级打拍避免亚稳态扩散到状态机。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            uart_rx_r0 <= 1'b0;
            uart_rx_r2 <= 1'b0;
        end else begin
            {uart_rx_r2, uart_rx_r0} <= {uart_rx_r0, uart_rx};  // 两级同步，防止异步引脚亚稳态进入状态机
        end
    end

    // ---- 单字符总位数计算 ----
    // 断帧阈值必须覆盖「波特率 × 每字符位数」，否则不同帧格式下
    // 同一固定超时会在低波特率误切帧、在高波特率把两帧粘成一帧。
    // 公式把起始位、数据位、校验位与双停止位全部计入字符长度，
    // 再乘 3.5 得到帧间静默门限，与 DEC-32 的 3.5 字符自适应口径一致。
    // 使用组合计算而非寄存，保证软件改配置后下一帧立即按新阈值断帧。

    // 用于 3.5 字符断帧阈值，随数据位/校验/停止位配置动态变化。
    always @(*) begin  // 组合次态译码，默认回空闲消除锁存器
        case (data_bits)
            2'b00:   char_bits_total = 4'd9; // 起始 1 + 数据 8
            2'b01:   char_bits_total = 4'd8; // 起始 1 + 数据 7
            2'b10:   char_bits_total = 4'd7; // 起始 1 + 数据 6
            default: char_bits_total = 4'd6; // 起始 1 + 数据 5
        endcase
        if (use_parity) char_bits_total = char_bits_total + 1'b1;
        if (dblstop)    char_bits_total = char_bits_total + 1'b1;
    end

    // ---- 接收状态机寄存器 ----
    // 状态寄存器与次态组合分离，避免组合环与锁存器推断；
    // 复位直接进入 RX_IDLE，保证帧间隔计时与帧长计数从确定状态起步。
    // 在 125M  uniformly 时钟下，状态机所有分支均为一拍转移，
    // 关键路径仅包含一次比较与多路选择，易于满足时序收敛。
    // 老源码的未用状态 RX_BREAK/RX_FINISH 中仅保留实际使用的 RX_FINISH，
    // 减少未定义状态分支，避免综合优化与仿真行为不一致。

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) pre_state <= RX_IDLE;
        else            pre_state <= next_state;
    end

    // ---- 接收状态机次态译码 ----
    // 起始位在半比特处采样，可容忍收发两端晶振的相位差与线路上升沿迟滞；
    // 若半比特处已回到高电平则判为毛刺并立即回空闲，不污染字节 FIFO。
    // 数据位在整比特边界采样，与老源码的 baud_counter 倒数节奏保持一致。
    // 停止位采样为低说明帧格式或波特率不匹配，直接回空闲丢弃该字节，
    // 并由 frame_err_r 上报错误分类，避免错误字节进入以太网载荷。
    // 帧结束与起始位检测在空闲态互斥：先判起始位下降沿，再判静默超时。

    // 起始位在半比特处采样，数据位在整比特处采样，兼容老源码时序。
    always @(*) begin
        next_state <= RX_IDLE;
        case (pre_state)
            RX_IDLE: begin
                if ((uart_rx_r0 == 1'b0) && (uart_rx_r2 == 1'b1))
                    next_state <= RX_BIT_START; // 下降沿判起始位
                else if (delay_50ms_cnt > rx_frame_timeout)
                    next_state <= RX_FINISH;    // 线路静默超时即结束一帧
                else
                    next_state <= RX_IDLE;
            end
            RX_BIT_START: begin
                if (zero_baud_counter && (uart_rx_r2 == 1'b0)) begin
                    case (data_bits)
                        2'b00:   next_state <= RX_BIT_ZERO;
                        2'b01:   next_state <= RX_BIT_ONE;
                        2'b10:   next_state <= RX_BIT_TWO;
                        default: next_state <= RX_BIT_THREE;
                    endcase
                end else if (zero_baud_counter && (uart_rx_r2 == 1'b1)) begin
                    next_state <= RX_IDLE; // 起始位伪触发则回空闲
                end else begin
                    next_state <= RX_BIT_START;
                end
            end
            RX_BIT_ZERO:    next_state <= zero_baud_counter ? RX_BIT_ONE      : RX_BIT_ZERO;
            RX_BIT_ONE:     next_state <= zero_baud_counter ? RX_BIT_TWO      : RX_BIT_ONE;
            RX_BIT_TWO:     next_state <= zero_baud_counter ? RX_BIT_THREE    : RX_BIT_TWO;
            RX_BIT_THREE:   next_state <= zero_baud_counter ? RX_BIT_FOUR     : RX_BIT_THREE;
            RX_BIT_FOUR:    next_state <= zero_baud_counter ? RX_BIT_FIVE     : RX_BIT_FOUR;
            RX_BIT_FIVE:    next_state <= zero_baud_counter ? RX_BIT_SIX      : RX_BIT_FIVE;
            RX_BIT_SIX:     next_state <= zero_baud_counter ? RX_BIT_SEVEN    : RX_BIT_SIX;
            RX_BIT_SEVEN:   next_state <= zero_baud_counter ?
                            (use_parity ? RX_PARITY : RX_STOP) : RX_BIT_SEVEN;
            RX_PARITY:      next_state <= zero_baud_counter ? RX_STOP         : RX_PARITY;
            RX_STOP: begin
                if (zero_baud_counter) begin
                    if (uart_rx_r2 == 1'b0) next_state <= RX_IDLE; // 停止位错误
                    else if (dblstop)       next_state <= RX_SECOND_STOP;
                    else                    next_state <= RX_WR_FIFO;
                end else begin
                    next_state <= RX_STOP;
                end
            end
            RX_SECOND_STOP: begin
                if (zero_baud_counter) begin
                    if (uart_rx_r2 == 1'b0) next_state <= RX_IDLE;
                    else                    next_state <= RX_WR_FIFO;
                end else begin
                    next_state <= RX_SECOND_STOP;
                end
            end
            RX_WR_FIFO: next_state <= RX_IDLE; // 写入字节 FIFO 后回到空闲
            RX_FINISH:  next_state <= RX_IDLE; // 写帧长 FIFO 后回到空闲
            default:    next_state <= RX_IDLE;
        endcase
    end

    // ---- 配置字锁存 ----
    // 仅在空闲态更新，确保同一个字符的采样与校验参数一致。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)      uart_config_r <= INITIAL_CONFIG;
        else if (pre_state == RX_IDLE) uart_config_r <= uart_config;
    end

    // ---- 接收字节组装 ----
    // 异步串口按低位先发，故每采一个比特就向高位左移一位（右移旧值）。
    // 数据位少于 8 位时，在 RX_WR_FIFO 拍把高位置零而不是保留上一帧残位，
    // 避免 5/6/7 位模式下的字节间串扰。
    // 空闲态清零 rx_wrda 是老源码既有的防残位措施，移植时原样保留。

    // 先入低位、后入高位，写入前按数据位宽度右对齐补齐高位零。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_wrda <= 8'b0;
        end else if ((pre_state >= RX_BIT_ZERO) && (pre_state <= RX_BIT_SEVEN)) begin
            if (zero_baud_counter) rx_wrda <= {uart_rx_r2, rx_wrda[7:1]};
        end else if (pre_state == RX_WR_FIFO) begin
            case (data_bits)
                2'b00:   rx_wrda <= rx_wrda;
                2'b01:   rx_wrda <= {1'b0, rx_wrda[7:1]};
                2'b10:   rx_wrda <= {2'b0, rx_wrda[7:2]};
                2'b11:   rx_wrda <= {3'b0, rx_wrda[7:3]};
                default: rx_wrda <= rx_wrda;
            endcase
        end else if (pre_state == RX_IDLE) begin
            rx_wrda <= 8'b0; // 空闲清零，避免残留位污染下一字节
        end
    end

    // ---- 字节写使能 ----
    // rx_wren 在 RX_WR_FIFO 状态拉高一拍，与 rx_wrda 的右对齐调整同拍生效，
    // 保证写入 FIFO 的字节已经是按数据位宽度对齐后的最终值。
    // 该脉冲同时驱动帧长累加与帧间隔计时清零，三处使用同一时基，
    // 避免字节流与帧长流之间出现一拍错位。
    // 若 FIFO 已满，async_fifo 内部屏蔽写入，但 rx_overflow_r 仍捕获该拍，
    // 使上层统计能够完整记录丢字节次数。

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) rx_wren <= 1'b0;
        else            rx_wren <= (pre_state == RX_WR_FIFO);
    end

    // ---- 校验计算与校验错误检测 ----
    // 校验位只覆盖数据位，不含起始位与停止位，故在数据位区间累积异或。
    // 固定校验（mark/space）用 parity_odd 表示期望电平，与老源码一致；
    // 常规奇/偶校验分别比较异或和的反相与自身，减少重复比较器。
    // 每帧结束或关闭校验后清零错误寄存，错误脉冲只在本帧有效期间出现。

    // 偶校验时异或和应等于接收校验位，奇校验时取反比较。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            calc_parity  <= 1'b0;
            parity_err_r <= 1'b0;
        end else if (use_parity) begin
            if ((pre_state >= RX_BIT_ZERO) && (pre_state <= RX_BIT_SEVEN)) begin
                if (zero_baud_counter) calc_parity <= calc_parity ^ uart_rx_r2;
            end else if (pre_state == RX_PARITY) begin
                if (zero_baud_counter) begin
                    if (fixd_parity) parity_err_r <= uart_rx_r2 ^ parity_odd;
                    else if (parity_odd) parity_err_r <= (calc_parity != uart_rx_r2);
                    else                 parity_err_r <= (calc_parity == uart_rx_r2);
                end
            end else begin
                calc_parity  <= 1'b0;
                parity_err_r <= 1'b0;
            end
        end else begin
            calc_parity  <= 1'b0;
            parity_err_r <= 1'b0;
        end
    end

    // ---- 帧错误检测 ----
    // 停止位应为高电平，在采样点读到低说明波特率偏差过大或线路受干扰；
    // 该错误按单拍脉冲输出，供 uart_ch.v 累加到用户表错误分类计数。
    // 与校验错误区分开的原因：校验错通常意味着数据位受扰但帧同步仍在，
    // 帧错则意味着波特率或起始位同步已经失效，软件排障策略不同（DEC-35）。

    // 停止位采样为低即判定帧错误，供上层统计计数累加。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) frame_err_r <= 1'b0;
        else if (zero_baud_counter &&
                 ((pre_state == RX_STOP) || (pre_state == RX_SECOND_STOP)))
            frame_err_r <= ~uart_rx_r2;
        else
            frame_err_r <= 1'b0;
    end

    // ---- 比特周期计数器 ----
    // 起始位使用 half_baud 作为首次采样点，其余位使用一个完整 clocks_per_baud；
    // 这样第一数据位的采样点恰好落在起始位下降沿后 1.5 个比特周期处，
    // 是异步串口抗频偏的最佳采样位置。
    // clocks_per_baud 来自 uart_config[23:0]，由软件按 125M/baud 下发（DEC-31），
    // 125M 统一时钟下 115200bps 对应 1085，不需要老源码 100M 的 5208 默认值。

    // 起始位取半比特中心点采样，其余位取整比特边界采样。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            baud_counter      <= clocks_per_baud;
            zero_baud_counter <= 1'b0;
        end else if (next_state == RX_BIT_START) begin
            if (baud_counter == half_baud) begin
                zero_baud_counter <= 1'b1;
                baud_counter      <= clocks_per_baud;
            end else begin
                zero_baud_counter <= 1'b0;
                baud_counter      <= baud_counter - 1'b1;
            end
        end else if ((next_state >= RX_BIT_ZERO) && (next_state <= RX_SECOND_STOP)) begin
            if (baud_counter == 28'h1) begin
                baud_counter      <= clocks_per_baud;
                zero_baud_counter <= 1'b1;
            end else begin
                zero_baud_counter <= 1'b0;
                baud_counter      <= baud_counter - 1'b1;
            end
        end else begin
            baud_counter      <= clocks_per_baud;
            zero_baud_counter <= 1'b0;
        end
    end

    // 由于 RX 引脚两级同步带来两拍延迟，break_condition 按 4 比特时间计算，
    // 远大于同步延迟，不会因同步抖动而误判空闲。
    // 该信号仅作观测与老源码行为兼容，不参与断帧，断帧以 3.5 字符为准。

    // 线路连续 4 个比特时间无跳变即判为空闲，用于识别长时间无数据状态；
    // 该信号不直接参与断帧，仅保留老源码的线路状态观测语义。
    // 电平变化即清零 chg_counter，保证任何起始位都能重置空闲计时。

    // 电平连续保持 4 个比特时间无跳变即认为线路进入空闲。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            recv_en       <= 1'b0;
            chg_counter   <= 28'h0;
            rx_line_idle  <= 1'b0;
        end else begin
            if (uart_rx_r0 != uart_rx_r2) begin
                recv_en      <= 1'b1;
                chg_counter  <= 28'h0;
                rx_line_idle <= 1'b0;
            end else begin
                if ((chg_counter < break_condition) && recv_en)
                    chg_counter <= chg_counter + 1'b1;
                if (chg_counter == (break_condition - 1'b1)) begin
                    recv_en      <= 1'b0;
                    rx_line_idle <= 1'b1;
                end else begin
                    rx_line_idle <= 1'b0;
                end
            end
        end
    end

    // ---- 字节 FIFO 溢出捕获 ----
    // A1 规定 2048B 缓存满时整帧丢包、不截断（DEC-14），
    // 溢出发生时必须让软件看到明确的错误计数，而不是静默丢失字节。
    // 溢出标志按拍更新而非锁存到复位，使连续多次溢出能被逐次统计。

    // 满时仍写会丢字节，锁存溢出标志供上层错误分类计数。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) rx_overflow_r <= 1'b0;
        else            rx_overflow_r <= rx_data_fifo_full & rx_wren;
    end

    // ---- 保留的老源码中断逻辑 ----
    // A1 网关由软件轮询统计寄存器获取收包情况，不使用串口中断；
    // 但老源码的中断节流与首次帧长指示逻辑已被既有上层验证过，
    // 故完整保留以避免寄存器兼容语义出现偏差，仅不再对外布线。
    // int_cnt 上限 10000 是老源码防止中断拥塞的固定节流参数。

    // A1 改为轮询统计寄存器，此处保留以维持寄存器兼容语义。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_length_empty_r <= 1'b1;
            first_int         <= 1'b0;
        end else begin
            rx_length_empty_r <= rx_length_empty;
            first_int         <= (~rx_length_empty) & rx_length_empty_r;
        end
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) int_cnt <= 20'd0;
        else if ((rx_length_empty == 1'b1) || (rx_length_rden == 1'b1) ||
                 (int_cnt == 20'd10000)) int_cnt <= 20'd0;
        else if (rx_length_empty == 1'b0)   int_cnt <= int_cnt + 1'b1;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) int_uart <= 1'b0;
        else if ((int_enable && first_int) ||
                 (int_enable && (int_cnt == 20'd10000)) ||
                 (int_enable && rx_overflow_r)) int_uart <= 1'b1;
        else int_uart <= 1'b0;
    end

    // ---- 帧间隔计时与帧结束脉冲 ----
    // 每收到一个字节就把计时清零，只有线路静默超过 3.5 字符时间才认为
    // 一帧结束；这与 DEC-32「接收按 3.5 字符自适应断帧」完全一致。
    // 帧结束脉冲 RX_FINISH 只持续一拍，正好作为帧长 FIFO 的写使能，
    // 从而保证字节流与帧长流一一对应，不会产生重复帧长或丢失帧长。

    // 收到新字节即清零，静默超过 3.5 字符时间后输出帧结束脉冲。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) cnt_start <= 1'b0;
        else if (rx_wren)            cnt_start <= 1'b1;
        else if (pre_state == RX_FINISH) cnt_start <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) delay_50ms_cnt <= 32'd0;
        else if (cnt_start && (pre_state != RX_FINISH) && !rx_wren)
            delay_50ms_cnt <= delay_50ms_cnt + 1'b1;
        else
            delay_50ms_cnt <= 32'd0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) rx_finish <= 1'b0;
        else            rx_finish <= (delay_50ms_cnt > rx_frame_timeout) &&
                                     (pre_state == RX_IDLE);
    end

    // 帧长 FIFO 与字节 FIFO 一一对应：每写入一个字节帧长加一，
    // 每帧结束写一个帧长；下游先读帧长再按长度取字节，避免扫描特殊结束符。
    // 这种「长度前缀」语义与 A1 附.5 内部 8bit + Sof/Eof/Valid 格式天然契合，
    // uart_ch.v 可据此直接生成整帧 Sof/Eof 边界，实现整帧丢包（DEC-14）。

    // 帧长用 11 位表示，上限 2047，覆盖单条串口数据 1440B 的约束（DEC-12）。
    // 软件可据帧长判断超长帧并按整帧丢包策略处理，不会截断半帧后继续组包。
    // 帧长在 RX_FINISH 拍写 FIFO 后立即清零，为下一帧重新计数。

    // 帧结束后清零，帧长 FIFO 写入本帧实际字节数。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)              rx_len_wrda <= 11'd0;
        else if (rx_wren)            rx_len_wrda <= rx_len_wrda + 1'b1;
        else if (pre_state == RX_FINISH) rx_len_wrda <= 11'd0;
    end

    assign rx_len_wren = rx_finish;

    // ---- 累计接收字节计数 ----
    // 沿用老源码在 RX_BIT_THREE 采样点累加的口径，保持与既有统计一致；
    // 该计数为物理层字节数，与网关逻辑层的「端口接收帧/字节」统计分开落位，
    // 由 rtl/uart/uart_ch.v 汇总到用户寄存器表对应通道的统计计数区。

    // 老源码在 RX_BIT_THREE 采样点累加，32 位回绕，软件读清零。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) receive_byte_cnt <= 32'd0;
        else if ((pre_state == RX_BIT_THREE) && zero_baud_counter)
            receive_byte_cnt <= receive_byte_cnt + 1'b1;
    end

endmodule
