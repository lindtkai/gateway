//=============================================================================
// 文件名    : uart_tx_core.v
// 文件说明  : A1 网关单路异步串口发送核心，由 rtl/uart/uart_ch.v 例化；
//             由老源码 C:\Users\lindt\Desktop\uart\ip\src\defaultlib\asy_uart_tx.v
//             规范化移植而来（DEC-43），仓库外原件未修改
// 功能      : 异步串口发送、波特率计数移位、校验/停止位生成、
//             可配置帧间间隔、单通道 232/422/485 收发方向控制
// 创建日期  : 2026-12-24 18:50
// 最后修改  : 2026-12-24 18:50
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 18:50  lindt  规范化移植：补文件头、统一小端声明、
//                               逐段注释、Xilinx FIFO IP 换为 sync_fifo、
//                               增加发送溢出统计；不实现两 485 合一 422（DEC-43）
//=============================================================================

module uart_tx_core #(
    parameter integer C_TX_FIFO_AW   = 7,     // 发送字节 FIFO 深度 128
    parameter [31:0]  INITIAL_SETUP  = 32'd1085 // 125M/115200 默认分频（DEC-11）
)(
    input  wire            sys_clk,          // 串口工作时钟 125M
    input  wire            sys_rst_n,        // 低有效复位
    input  wire [31:0]     uart_config,      // 波特率与帧格式配置字
    input  wire [31:0]     uart_mode,        // bit0=1 关闭发送方向
    input  wire            tx_wren,          // 上游写字节 FIFO
    input  wire [7:0]      tx_wrda,          // 待发送字节
    input  wire [31:0]     tx_delay_time,    // 帧间最小空闲时间（DEC-32）
    input  wire            uart_485_422_sel, // 1=RS485 半双工，0=RS422/RS232 全双工
    input  wire [1:0]      uart_422_dir,     // 单通道 422 方向：00 全双工 01 只收 10 只发
    output wire            uart_tx_enable,   // 外部 485/422 发送器使能
    output wire            uart_rx_enable,   // 外部 485/422 接收器使能
    output reg             uart_tx,          // 串口 TX 引脚，空闲为高
    output reg             tx_finish_asyc,   // 帧间隔计数完成脉冲
    output reg  [31:0]     send_byte_cnt,    // 累计发送字节计数（DEC-20）
    output wire            tx_overflow       // 新增：发送 FIFO 溢出脉冲
);

    // ---- 发送状态机编码 ----
    // 逐位状态直接继承老串口源码，确保停止位、校验位与帧间隔的时序与
    // 已验证板级行为逐拍一致，符合 DEC-43「原有基础上规范化」的要求。
    // 状态编码保持 4 位，与老源码的 TX_DATA_READ~TX_START_50MS 一一对应，
    // 方便用既有仿真激励回归比对而不需要重写测试向量。
    // 新增的发送溢出统计在状态机之外完成，不改变发送时序本身。
    // 所有状态跳转都在 125M 时钟下同步完成，无异步置位或锁存器。

    // 沿用老源码逐位状态命名，保证与原板级发送时序一致。
    localparam [3:0] TX_DATA_READ    = 4'h0; // 从 FIFO 读一字节
    localparam [3:0] TX_BIT_START    = 4'h1; // 起始位
    localparam [3:0] TX_BIT_ZERO     = 4'h2; // 第 0 数据位
    localparam [3:0] TX_BIT_ONE      = 4'h3; // 第 1 数据位
    localparam [3:0] TX_BIT_TWO      = 4'h4; // 第 2 数据位
    localparam [3:0] TX_BIT_THREE    = 4'h5; // 第 3 数据位
    localparam [3:0] TX_BIT_FOUR     = 4'h6; // 第 4 数据位
    localparam [3:0] TX_BIT_FIVE     = 4'h7; // 第 5 数据位
    localparam [3:0] TX_BIT_SIX      = 4'h8; // 第 6 数据位
    localparam [3:0] TX_BIT_SEVEN    = 4'h9; // 第 7 数据位
    localparam [3:0] TX_PARITY       = 4'ha; // 校验位
    localparam [3:0] TX_STOP         = 4'hb; // 第一停止位
    localparam [3:0] TX_SECOND_STOP  = 4'hc; // 第二停止位
    localparam [3:0] TX_IDLE         = 4'hd; // 空闲
    localparam [3:0] TX_WAIT_50MS    = 4'he; // 一帧发完，等待是否还有后续字节
    localparam [3:0] TX_START_50MS   = 4'hf; // 启动帧间间隔计时

    // ---- 485 方向控制参数 ----
    // RS485_SETUP=20 沿用老源码经验值：DE 必须提前于起始位建立，
    // 否则总线收发器尚未切换完成，首比特低电平会被端点丢失。
    // 停止位之后再保持一个完整比特时间，保证最后一位驱动到线路末端
    // 才释放总线，避免半双工下游把尾部误判为线路空闲。
    // 422 模式下不做自动方向切换，完全由单通道方向寄存器静态控制（DEC-43）；
    // 明确不实现旧架构「两个 485 合并成一个 422」的跨通道组合功能。

    localparam [3:0] TX_SHIFT_FIRST  = TX_BIT_START;   // 移位起始状态
    localparam [3:0] TX_SHIFT_LAST   = TX_SECOND_STOP; // 移位结束状态
    localparam [7:0] RS485_SETUP     = 8'd20;          // DE 提前于起始位的时钟数
    localparam [1:0] DIR_422_FULL    = 2'b00;          // 422 全双工
    localparam [1:0] DIR_422_RX_ONLY = 2'b01;          // 422 只接收
    localparam [1:0] DIR_422_TX_ONLY = 2'b10;          // 422 只发送

    // ---- 配置字解析 ----
    wire [23:0] clocks_per_baud = uart_config_r[23:0];  // 125M/baud，软件直写，DEC-31
    wire [1:0]  data_bits       = uart_config_r[29:28];  // 00=8bit，与老源码配置字一致
    wire        dblstop         = uart_config_r[27];  // 1=双停止位
    wire        use_parity      = uart_config_r[26];  // 1=使能校验位
    wire        fixd_parity     = uart_config_r[25];  // 1=固定 mark/space 校验
    wire        parity_odd      = uart_config_r[24];  // 奇校验使能，固定校验时表示期望电平
    wire [27:0] break_condition = {clocks_per_baud, 4'b0};  // 沿用老源码线路空闲检测宽度

    // ---- 内部状态与计数 ----
    // 状态寄存器与次态译码分离，避免组合反馈环；
    // tx_busy 覆盖从取数到帧间隔结束的全过程，保证一帧内配置稳定。
    // 发送 FIFO 空标志打两拍再生成 tx_send，是老源码抑制空标志抖动的做法，
    // 可避免 FIFO 刚写入一字节时状态机被瞬时空信号打断。
    // 帧间隔计时 delay_50ms 沿用老源码命名，但阈值来自软件配置的
    // tx_delay_time（DEC-32），不再固定 50ms，从而适配不同波特率与对端分帧要求。

    reg  [31:0] uart_config_r;   // 仅在空闲态更新配置
    reg  [23:0] baud_counter;    // 每比特时钟倒数
    reg         zero_baud_counter;  // 比特边界单拍使能
    reg  [3:0]  pre_state;  // 当前 bit 级状态寄存器
    reg  [3:0]  next_state;  // 组合次态译码输出
    reg         tx_busy;         // 移位忙标志
    reg         tx_empty_r0;     // FIFO 空打拍一级
    reg         tx_empty_r1;     // FIFO 空打拍二级
    reg         tx_rden;         // FIFO 读脉冲
    reg  [7:0]  tx_rdata;        // FIFO 读出字节
    reg  [7:0]  send_data;       // 右移发送寄存器
    reg         tx_send;         // FIFO 非空指示
    reg         calc_parity;     // 发送校验累积
    reg  [31:0] delay_50ms;      // 帧间间隔计数（沿用老源码命名）
    reg         rs485_tx_hold;   // 485 半双工发送窗口
    reg  [23:0] rs485_hold_cnt;  // 停止位后的总线保持计数
    reg  [7:0]  rs485_setup_cnt; // 起始位前的方向建立计数
    reg         tx_full;         // 发送 FIFO 满
    reg         tx_empty;        // 发送 FIFO 空

    wire        tx_shifting     = (pre_state >= TX_SHIFT_FIRST) &&  // 移位期间强制占用 485 总线
                                  (pre_state <= TX_SHIFT_LAST);  // 移位窗口覆盖起始位到第二停止位
    wire        rs485_dir_ready = (uart_485_422_sel == 1'b0) ||  // 方向建立完成前禁止启动发送
                                  (rs485_tx_hold && (rs485_setup_cnt >= RS485_SETUP));  // 422 无需方向建立，直接允许发送

    // 发送 FIFO 溢出：满时仍写即丢字节，供上层错误分类统计。
    assign tx_overflow = tx_full & tx_wren;  // 满时写即丢字节，供错误分类统计

    // ---- 发送字节 FIFO ----
    // 老源码直接例化 Xilinx tx_fifo IP；按 DEC-43 替换为自写 sync_fifo，
    // 消除器件库依赖并满足仅 Verilog-2005 与注释率的工程门禁。
    // 发送侧读写同属 125M 时钟域，无需格雷码指针与跨域同步，
    // 空/满判据由读写指针差值直接给出，时序路径更短。
    // 满时仍写会置位 tx_overflow，供上层统计「发送背压丢包」，
    // 软件据此可判断是否需要降低聚合阈值或增大帧间隔。

    // 替代老源码的 tx_fifo IP；单时钟 125M 域内工作。
    sync_fifo #(
        .C_DATA_WIDTH (8),
        .C_ADDR_WIDTH (C_TX_FIFO_AW)
    ) u_tx_fifo (
        .clk          (sys_clk),
        .rst_n        (sys_rst_n),  // 同 125M 域复位，指针同步清零
        .wr_en        (tx_wren),  // 上游按 2048B 缓存背压写入
        .wr_data      (tx_wrda),
        .rd_en        (tx_rden),  // 仅 TX_DATA_READ 拍取一字节
        .rd_data      (tx_rdata),
        .full         (tx_full),  // 与 tx_wren 相与生成发送溢出统计
        .empty        (tx_empty),  // 两级打拍后生成 tx_send，抑制空标志抖动
        .almost_full  (),
        .data_count   ()
    );

    // ---- FIFO 空状态两级同步 ----
    // 老源码用两级打拍生成 tx_send，保留该行为以维持帧间隔一致性。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_empty_r0 <= 1'b1;
            tx_empty_r1 <= 1'b1;
        end else begin
            tx_empty_r0 <= tx_empty;  // 空标志一级同步
            tx_empty_r1 <= tx_empty_r0;  // 空标志二级同步，生成稳定发送指示
        end
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) tx_send <= 1'b0;
        else            tx_send <= !tx_empty_r1;  // 老源码口径：空标志稳定为 0 才认为有数据
    end

    // ---- 发送状态机寄存器 ----
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) pre_state <= TX_IDLE;
        else            pre_state <= next_state;  // 状态寄存器同步推进，无异步分支
    end

    // ---- 发送状态机次态译码 ----
    // 帧发送完毕后先进入 TX_WAIT_50MS 判断 FIFO 是否仍有后续字节：
    // 有则直接回 TX_IDLE 连续发送，无则进入 TX_START_50MS 强制空闲，
    // 这正是 DEC-32「发送帧间隔=帧间最小空闲时间」的硬件落点。
    // 485 模式下 TX_IDLE 进入 TX_DATA_READ 前需等 rs485_dir_ready，
    // 防止 DE 尚未建立就拉低 TX 线造成首比特丢失。
    // uart_mode[0]=1 时保持空闲，允许软件单通道关闭发送而不影响其余 7 路。

    // 485 模式下须等方向建立完成才允许进入起始位，避免丢失首比特。
    always @(*) begin
        next_state <= TX_IDLE;  // 组合默认回空闲，避免未覆盖分支推断锁存器
        case (pre_state)
            TX_IDLE: begin
                if (uart_mode[0] == 1'b1) next_state <= TX_IDLE;  // 软件可单通道关闭发送，不影响其余 7 路
                else if (tx_send && rs485_dir_ready) next_state <= TX_DATA_READ;  // 485 需等 DE 建立完成才拉低起始位
                else next_state <= TX_IDLE;
            end
            TX_DATA_READ: next_state <= TX_BIT_START;  // 该拍同步预装 send_data，下一拍发起始位
            TX_BIT_START: begin
                if (zero_baud_counter) begin
                    case (data_bits)
                        2'b00:   next_state <= TX_BIT_ZERO;
                        2'b01:   next_state <= TX_BIT_ONE;
                        2'b10:   next_state <= TX_BIT_TWO;
                        default: next_state <= TX_BIT_THREE;
                    endcase
                end else begin
                    next_state <= TX_BIT_START;
                end
            end
            TX_BIT_ZERO:   next_state <= zero_baud_counter ? TX_BIT_ONE        : TX_BIT_ZERO;
            TX_BIT_ONE:    next_state <= zero_baud_counter ? TX_BIT_TWO        : TX_BIT_ONE;
            TX_BIT_TWO:    next_state <= zero_baud_counter ? TX_BIT_THREE      : TX_BIT_TWO;
            TX_BIT_THREE:  next_state <= zero_baud_counter ? TX_BIT_FOUR       : TX_BIT_THREE;
            TX_BIT_FOUR:   next_state <= zero_baud_counter ? TX_BIT_FIVE       : TX_BIT_FOUR;
            TX_BIT_FIVE:   next_state <= zero_baud_counter ? TX_BIT_SIX        : TX_BIT_FIVE;
            TX_BIT_SIX:    next_state <= zero_baud_counter ? TX_BIT_SEVEN      : TX_BIT_SIX;
            TX_BIT_SEVEN:  next_state <= zero_baud_counter ?
                           (use_parity ? TX_PARITY : TX_STOP) : TX_BIT_SEVEN;
            TX_PARITY:     next_state <= zero_baud_counter ? TX_STOP           : TX_PARITY;
            TX_STOP: begin
                if (zero_baud_counter)
                    next_state <= dblstop ? TX_SECOND_STOP : TX_WAIT_50MS;
                else
                    next_state <= TX_STOP;
            end
            TX_SECOND_STOP: next_state <= zero_baud_counter ? TX_WAIT_50MS : TX_SECOND_STOP;
            TX_WAIT_50MS: begin
                if (tx_empty_r1 == 1'b1) next_state <= TX_START_50MS;
                else next_state <= TX_IDLE; // FIFO 中仍有后续字节则连续发送
            end
            TX_START_50MS: begin
                if (tx_finish_asyc == 1'b1) next_state <= TX_IDLE;
                else next_state <= TX_START_50MS;
            end
            default: next_state <= TX_IDLE;
        endcase
    end

    // ---- 配置字锁存 ----
    // 仅在空闲态更新，避免一帧中途改变波特率造成位宽错乱。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) uart_config_r <= INITIAL_SETUP;
        else if (next_state == TX_IDLE) uart_config_r <= uart_config;
    end

    // ---- 发送 FIFO 读脉冲 ----
    // TX_DATA_READ 一拍读出，下一拍进入起始位并锁存 send_data。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) tx_rden <= 1'b0;
        else            tx_rden <= (next_state == TX_DATA_READ);
    end

    // ---- 发送移位寄存器 ----
    // 异步串口低位先发，故每比特右移一位并取 send_data[0] 驱动 TX 引脚；
    // 非忙态预装 FIFO 读出值，使进入 TX_BIT_START 时数据已稳定就绪。
    // 右移补零可在 5/6/7 位模式下自然给出高位零，不污染低位数位。
    // 复位输出 8'hff 仅用于仿真初值，实际空闲电平由 TX_IDLE 分支保证为高。

    // 低位先发：每个比特边界右移一位，空闲时预装 FIFO 读出值。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            send_data <= 8'hff;
        end else if (!tx_busy) begin
            send_data <= tx_rdata;
        end else if (zero_baud_counter) begin
            send_data <= {1'b0, send_data[7:1]};
        end
    end

    // ---- TX 引脚与校验位生成 ----
    // 起始位拉低、停止位拉高是异步串口帧边界的基础，任何模式下都不可省略；
    // 校验位在 TX_PARITY 拍按奇/偶/固定三种口径生成，与 RX 侧严格对称。
    // 校验累积在起始位清零，保证每帧独立计算，避免跨帧残留。
    // 帧间隔期间 uart_tx 保持高电平，使对端可靠识别帧结束并准备下一帧。

    // uart_mode[0]=1 时强制输出空闲高电平，用于软件关闭发送。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            uart_tx     <= 1'b1;
            calc_parity <= 1'b0;
        end else if (uart_mode[0] == 1'b0) begin
            if (next_state == TX_BIT_START) begin
                uart_tx     <= 1'b0;
                calc_parity <= 1'b0;
            end else if ((next_state >= TX_BIT_ZERO) &&
                         (next_state <= TX_BIT_SEVEN)) begin
                if (zero_baud_counter) begin
                    uart_tx     <= send_data[0];
                    calc_parity <= calc_parity ^ send_data[0];
                end
            end else if (next_state == TX_PARITY) begin
                if (zero_baud_counter) begin
                    if (fixd_parity) uart_tx <= parity_odd;
                    else if (parity_odd) uart_tx <= ~calc_parity;
                    else                 uart_tx <= calc_parity;
                end
            end else if ((next_state == TX_STOP) ||
                         (next_state == TX_SECOND_STOP)) begin
                if (zero_baud_counter) uart_tx <= 1'b1;
            end else begin
                uart_tx <= 1'b1;
            end
        end
    end

    // ---- 比特周期计数器 ----
    // 每个非空闲状态按 clocks_per_baud 倒数，到 1 时产生采样脉冲。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            zero_baud_counter <= 1'b0;
            baud_counter      <= 24'b0;
        end else if ((next_state == TX_IDLE) || (next_state == TX_DATA_READ)) begin
            baud_counter      <= clocks_per_baud;
            zero_baud_counter <= 1'b0;
        end else if ((next_state >= TX_BIT_START) &&
                     (next_state <= TX_SECOND_STOP)) begin
            if (baud_counter == 24'h1) begin
                baud_counter      <= clocks_per_baud;
                zero_baud_counter <= 1'b1;
            end else begin
                baud_counter      <= baud_counter - 1'b1;
                zero_baud_counter <= 1'b0;
            end
        end else begin
            zero_baud_counter <= 1'b0;
            baud_counter      <= 24'b0;
        end
    end

    // ---- 发送忙状态 ----
    // 覆盖从数据读出到帧间隔结束全过程，防止配置中途变更。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) tx_busy <= 1'b0;
        else if ((pre_state == TX_DATA_READ) || (next_state == TX_IDLE))
            tx_busy <= 1'b0;
        else
            tx_busy <= 1'b1;
    end

    // ---- 帧间间隔计时 ----
    // 只有 FIFO 已空才启动帧间隔，避免发送队列积压时被人为插入额外空闲；
    // 达到 tx_delay_time 后 tx_finish_asyc 拉高，状态机回到 TX_IDLE，
    // 此时若 FIFO 又来了新字节，则立即开始下一帧且不违反最小空闲约束。
    // 计数值为 125M 时钟周期数，由软件按 帧间隔(ns)×125/1000 换算下发。

    // 帧结束后 FIFO 已空才启动，达到软件配置的 tx_delay_time 放行下一帧。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) delay_50ms <= 32'd0;
        else if ((pre_state == TX_START_50MS) && (tx_empty_r1 == 1'b1))
            delay_50ms <= delay_50ms + 1'b1;
        else
            delay_50ms <= 32'd0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) tx_finish_asyc <= 1'b0;
        else if (delay_50ms == tx_delay_time) tx_finish_asyc <= 1'b1;
        else if (next_state == TX_IDLE)       tx_finish_asyc <= 1'b0;
    end

    // ---- 485 半双工发送窗口 ----
    // 三个条件按优先级排列：移位期间强制占用总线 > 有待发数据时提前占用 >
    // 停止位保持期满释放；这样既避免首比特丢失，也避免尾比特被截断。
    // 保持计数在方向建立完成前清零，确保 RS485_SETUP 与保持时间不重叠计算。
    // 422/232 全双工模式下 rs485_tx_hold 恒为 0，不引入多余方向翻转。

    // 起始位前提前 RS485_SETUP 拍占用总线，停止位后再保持一个比特时间。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) rs485_tx_hold <= 1'b0;
        else if (!uart_485_422_sel) rs485_tx_hold <= 1'b0;
        else if (tx_shifting) rs485_tx_hold <= 1'b1;
        else if (tx_send && (pre_state == TX_IDLE) && !rs485_tx_hold)
            rs485_tx_hold <= 1'b1;
        else if (rs485_hold_cnt >= clocks_per_baud) rs485_tx_hold <= 1'b0;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) rs485_hold_cnt <= 24'd0;
        else if (tx_shifting || !rs485_tx_hold || (rs485_setup_cnt < RS485_SETUP))
            rs485_hold_cnt <= 24'd0;
        else if (rs485_hold_cnt < clocks_per_baud)
            rs485_hold_cnt <= rs485_hold_cnt + 1'b1;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) rs485_setup_cnt <= 8'd0;
        else if (!rs485_tx_hold) rs485_setup_cnt <= 8'd0;
        else if (rs485_setup_cnt < RS485_SETUP)
            rs485_setup_cnt <= rs485_setup_cnt + 1'b1;
    end

    // 方向输出只描述单路串口的收发器使能与 485 半双工切换，
    // 与 232/422/485 类型寄存器（用户表 +0x14）及 422 方向寄存器配合工作。
    // 若顶层把两路 485 的 TX/RX 交叉合并为一路 422，属于旧架构已废止功能，
    // 本模块与其上层均不提供该跨通道连接或相关配置位（DEC-43）。

    // 485 自动方向切换；422 按单通道方向寄存器静态设置（DEC-43）。
    // 不实现旧架构「两个 485 合并成一个 422」的跨通道组合形态。
    wire rs422_tx_en = (uart_422_dir != DIR_422_RX_ONLY);
    wire rs422_rx_en = (uart_422_dir != DIR_422_TX_ONLY);
    assign uart_tx_enable = uart_485_422_sel ? rs485_tx_hold : rs422_tx_en;  // 485 自动切换，422 静态使能
    assign uart_rx_enable = uart_485_422_sel ? !rs485_tx_hold : rs422_rx_en;  // 485 与发送互斥，422 静态使能

    // ---- 累计发送字节计数 ----
    // 在 tx_rden 有效拍累加，统计的是真正从 FIFO 取出并进入发送的字节数，
    // 与老源码的 send_byte_cnt 口径保持一致。
    // 该计数为 32 位回绕、软件读清零（DEC-20），由 uart_ch.v 汇总到
    // 用户寄存器表对应串口通道的统计计数区，供软件与接收字节数对账。

    // 在 FIFO 读出拍累加，32 位回绕，软件读清零（DEC-20）。
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) send_byte_cnt <= 32'd0;
        else if (tx_rden) send_byte_cnt <= send_byte_cnt + 1'b1;
    end

endmodule
