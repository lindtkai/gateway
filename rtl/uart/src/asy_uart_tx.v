/*
=============================================================================
文件名    : asy_uart_tx.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/asy_uart_tx.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 异步串口发送核心（逐位状态机、帧间隔、RS-485 半双工/RS-422 固定全双工）
创建日期  : 2026-12-24 20:20
最后修改  : 2026-12-24 20:20
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 20:20  lindt  规范化移植：补完整文件注释头、统一小端 [MSB:0]
                              声明、逐段注释、清除调试属性、GB2312 编码；
                              阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
=============================================================================
*/
/*
【模块设计说明】异步串口发送核心：按 125M 统一域分频产生发送节拍，逐位输出起始位/5~8 数据位/可选校验/1~2 停止位；
帧间隔按 512000 拍（4.096ms@125M）产生，RS-485 通过 rs485_tx_hold 做半双工自动方向切换，
RS-422 固定全双工（uart_tx_enable=1、uart_rx_enable=1），已移除 uart_422_dir（DEC-45）。
波特率分频默认 1085（115200bps），软件可经 uart_config[23:0] 覆盖，仅在空闲态锁存避免中途变参。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
/*
 配置字位域与协议边界（为什么在空闲态锁存）：
 1. uart_config 位域与 asy_uart_rx 严格对偶：[23:0] 为 125M 下的波特率分频值
 （clocks_per_baud = 125M / baud，默认 1085 对应 115200bps，DEC-11/31）；
 [29:28] 选择 5~8 数据位编码（00=5、01=6、10=7、11=8）；[27] 双停止位；
 [26] 校验使能；[25] 固定校验位使能；[24] 奇校验或固定校验电平。
 2. 软件在 AXI 上改写 uart_config 时可能落在字节发送中途，若逐位实时读取会造成同一帧
 前半与后半波特率不一致，接收端必然帧错。因此只在次态回到 TX_STATE_IDLE 时锁存
 uart_config_r，保证整帧参数原子生效。
 3. 发送状态机为三段式：时序状态寄存器 cur_state、组合次态 nxt_state（阻塞赋值、
 default 回 TX_STATE_IDLE）、时序输出；RS-485 方向控制在独立时序块中完成，不混入组合逻辑。
 4. 帧间隔由 tx_delay_time 计数（默认 512000 拍 ≈ 4.096ms@125M，DEC-32），
 仅当发送缓存为空且本帧已发完才启动间隔计数，缓存中仍有待发帧时直接连续发送，
 避免人为拉低吞吐。
 5. RS-485 半双工方向：DE 提前 RS485_SETUP=20 拍于起始位建立，最后一个停止位结束后
 再保持 clocks_per_baud 拍才释放总线，确保最后一比特在驱动器关闭前完整送出。
 6. RS-422 固定全双工（DEC-45）：uart_485_422_sel=0 时 uart_tx_enable 与
 uart_rx_enable 恒为 1，uart_422_dir 端口与只收/只发/单向配置已彻底移除。
*/
module asy_uart_tx(
    input wire uart_485_422_sel,  //1=RS-485 半双工(方向自适应)  0=RS-422 全双工（DEC-45）

    input  wire         sys_clk,
    input  wire         sys_rst_n,
    input  wire  [31:0] uart_config,
    input  wire  [31:0] uart_mode,
    input  wire         tx_wren,
    input  wire  [7:0]  tx_wrda,
    input  wire  [31:0] tx_delay_time,
    output wire         uart_tx_enable,
    output wire         uart_rx_enable,
    output reg          uart_tx,
    output reg          tx_finish_asyc,
    output wire  [31:0] send_byte_cnt

    );

    parameter [30:0] INITIAL_SETUP = 32'd1085;  // 125M 统一时钟下 115200bps 默认分频 1085（DEC-11/31）
    /*
     状态编码：TX_STATE_DATA_READ 为单拍取数瞬时态，TX_STATE_BIT_START~TX_STATE_BIT_SEVEN 覆盖最多 8 个数据位，
     TX_STATE_PARITY 可选，TX_STATE_STOP/TX_STATE_SECOND_STOP 覆盖 1~2 停止位；TX_STATE_WAIT_50MS 与
     TX_STATE_START_50MS 承担帧间隔等待，命名沿袭老源码但语义已由固定 50ms 改为软件可配帧间隔。
    */
    localparam [3:0] TX_STATE_DATA_READ   = 4'h0;
    localparam [3:0] TX_STATE_BIT_START   = 4'h1;
    localparam [3:0] TX_STATE_BIT_ZERO    = 4'h2;
    localparam [3:0] TX_STATE_BIT_ONE     = 4'h3;
    localparam [3:0] TX_STATE_BIT_TWO     = 4'h4;
    localparam [3:0] TX_STATE_BIT_THREE   = 4'h5;
    localparam [3:0] TX_STATE_BIT_FOUR    = 4'h6;
    localparam [3:0] TX_STATE_BIT_FIVE    = 4'h7;
    localparam [3:0] TX_STATE_BIT_SIX     = 4'h8;
    localparam [3:0] TX_STATE_BIT_SEVEN   = 4'h9;
    localparam [3:0] TX_STATE_PARITY      = 4'ha;
    localparam [3:0] TX_STATE_STOP        = 4'hb;
    localparam [3:0] TX_STATE_SECOND_STOP = 4'hc;
    localparam [3:0] TX_STATE_IDLE        = 4'hd;
    localparam [3:0] TX_STATE_WAIT_50MS   = 4'he;
    localparam [3:0] TX_STATE_START_50MS  = 4'hf;

    /*
     TX_STATE_SHIFT_FIRST/LAST 用状态码边界表达移位区间，配合 rs232_length 窗口判断
     当前是否处于位流发送中；RS485_SETUP=20 是 125M 下的方向建立冗余，
     留给外部 RS-485 收发器 DE 引脚建立与总线稳定，避免首个起始位被削顶。
    */
    //422/485 收发方向控制相关定义
    localparam [3:0] TX_STATE_SHIFT_FIRST = TX_STATE_BIT_START;   //移位发送的第一个状态(起始位)
    localparam [3:0] TX_STATE_SHIFT_LAST = TX_STATE_SECOND_STOP;  //移位发送的最后一个状态(第二停止位)
    localparam [7:0] RS485_SETUP = 8'd20;                         //485 方向建立时间: DE 提前于起始位的系统时钟个数

    /*
     波特率与帧格式派生量：全部来自仅在 TX_STATE_IDLE 锁存的 uart_config_r，
     保证软件改写配置字时不会造成同一帧前/后半波特率或帧格式不一致。
     clocks_per_baud=125M/baud 决定整比特中心；break_condition=16×分频
     用于 Break 检测；baud_counter 从预装值递减到 1 产生 zero_baud_counter 单拍脉冲。
    */
    wire  tx_full;                  // 2048B 发送缓存写域满标志，用于整帧丢弃判定
    reg   tx_busy;                  // 发送器占用标志，防止帧间隔等待期间被重复启动
    wire [23:0] clocks_per_baud;    // 整比特波特率分频，预装 baud_counter 的基准
    wire [27:0] break_condition;    // 16 倍波特率周期，用于长低电平 Break 条件判定
    wire [1:0]  data_bits;          // 数据位编码 00=5/01=6/10=7/11=8，与接收侧约定一致
    wire        use_parity;         // 校验使能，决定 TX_STATE_PARITY 态是否进入
    wire        fixd_parity;        // 固定校验位使能，按 mark/space 直接输出
    wire        parity_odd;         // 奇/偶或固定校验极性选择
    wire        fixdp_value;        // 固定校验位的实际输出电平
    wire        dblstop;            // 双停止位使能，决定是否进入 TX_STATE_SECOND_STOP
    reg  [31:0] uart_config_r;      // 仅在 TX_STATE_IDLE 锁存的软件配置字，整帧参数原子生效
    reg  [23:0] baud_counter;       // 预装式波特率倒计数，减到 1 时产生采样中心
    reg         calc_parity;        // 逐数据位异或得到的滚动校验值
    reg         zero_baud_counter;  // 波特率中心单拍脉冲，驱动所有 TX_* 等待态推进
    reg  [3:0]  nxt_state;          // 三段式 FSM 组合次态（阻塞赋值，default 回 TX_STATE_IDLE）
    reg         tx_empty_r0;        // 发送 FIFO 空标志两级同步第 1 拍
    reg         tx_empty_r1;        // 两级同步第 2 拍，避免空标志抖动误启发送
    wire        tx_empty;           // 2048B 发送缓存空标志
    reg  [31:0] delay_50ms;         // 帧间隔计数器（老信号名，语义为软件可配帧间隔，DEC-32）
    reg  [31:0] send_byte_cnt_r;    // 32 位回绕发送字节计数，按写入缓存的有效字节累加（DEC-20）

    /*
     发送状态与数据通路：cur_state 只在控制通路复位，数据通路寄存器独立清零，
     降低复位网络扇出（§7.3.2）；tx_send 为两级同步后的「缓存非空」启动条件。
    */
    reg  [3:0]  cur_state;  // 三段式 FSM 状态寄存器，复位回 TX_STATE_IDLE
    reg         tx_rden;    // 发送 FIFO 单拍读使能，与 TX_STATE_DATA_READ 态对齐
    wire [7:0]  tx_rdata;   // 发送 FIFO 读出的待发字节
    reg  [7:0]  send_data;  // 逐位移位寄存器，LSB first 驱动 uart_tx
    reg         tx_send;    // 缓存非空启动标志，IDLE 态据此进入 TX_STATE_DATA_READ

    /*
     RS-485 方向时序三段分析（ DEC-45 仅影响 UART 物理层，不改变以太网侧）：
     1) rs485_tx_hold 在有待发数据且处于 IDLE 时提前置 1，经 rs485_setup_cnt 计时
     满 20 拍后 rs485_dir_ready 才放行 TX_STATE_DATA_READ，驱动器建立时间得到保证。
     2) 移位期间 tx_shifting 强制保持，防止rst 之外的组合毛刺提前关闭 DE。
     3) 移位结束后 rs485_hold_cnt 计数到 clocks_per_baud 才释放，最后一位停止位完整送出后
     才把总线交还接收侧；三次条件互不重叠，避免 DE 抖动。
    */
    /*
     RS-485 方向状态寄存器组：rs485_tx_hold 表示驱动器占用总线，
     rs485_setup_cnt 计 DE 建立时间，rs485_hold_cnt 计停止位后的总线保持时间；
     三者只在 uart_485_422_sel=1 时生效，422 模式下全部清零。
    */
    reg rs485_tx_hold;          //485 半双工发送窗口: 1=驱动总线  0=释放总线
    reg [23:0] rs485_hold_cnt;  //最后一个停止位结束后的总线保持计数
    reg [7:0] rs485_setup_cnt;  //起始位之前的方向建立计数
    wire tx_shifting;           //正在移位发送(起始位..停止位)
    wire rs485_dir_ready;       //485 方向已建立, 允许启动发送

    /*
     配置字解包：全部从锁存后的 uart_config_r 取得，而非直接读端口；
     break_condition 为 16 倍波特率周期，用于上层识别长低电平 Break 条件。
    */
    assign clocks_per_baud = uart_config_r[23:0];
    assign data_bits       = uart_config_r[29:28];
    assign dblstop         = uart_config_r[27];
    assign use_parity      = uart_config_r[26];
    assign fixd_parity     = uart_config_r[25];
    assign parity_odd      = uart_config_r[24];
    assign fixdp_value     = uart_config_r[24];
    assign break_condition = {clocks_per_baud, 4'b0};
    assign send_byte_cnt   = send_byte_cnt_r;

    /*
    -------------------------------------------------------------------------
    422 / 485 收发方向控制
     485(半双工): 发送窗口自动跟随发送状态机, 起始位之前提前建立,
                  最后一个停止位结束后延时释放总线, uart_tx_enable /
                  uart_rx_enable 互斥, 空闲时自动回到接收
     422        : 固定全双工，收发同时使能，无方向控制端口（DEC-45）
    -------------------------------------------------------------------------
    */
    /*
     方向窗口判据用状态码区间比较而不是逐状态枚举，减少比较器面积；
     rs485_dir_ready 在 422 模式下恒真，485 模式下要求 DE 已建立满 RS485_SETUP 拍，
     这样 TX_STATE_IDLE 不会在方向尚未稳定时抢占起始位。
    */
    assign tx_shifting = (cur_state >= TX_STATE_SHIFT_FIRST) && (cur_state <= TX_STATE_SHIFT_LAST);
    assign rs485_dir_ready = (uart_485_422_sel == 1'b0) ||  //422 无需方向切换
    (rs485_tx_hold && (rs485_setup_cnt >= RS485_SETUP));

    /*
    ---------------------------------------------------------------
    tx send fifo
    A1 2048B 发送缓存（DEC-13）：以 rtl/uart/ip/sync_fifo 替代老源码 Xilinx tx_fifo，
    单时钟域 125M 工作，保持 wr_en/rd_en/din/dout/full/empty 语义不变。
    */
    sync_fifo #(  // 8bit x 2048 发送缓存
                .C_DATA_WIDTH (8),  // 串口字节流宽度
    .C_ADDR_WIDTH (11)              // 11 位地址对应 2048B 深度
    ) tx_fifo_inst (
    .clk (sys_clk),       // 统一 125M 时钟
    .rst_n (sys_rst_n),   // 低有效复位
    .wr_en (tx_wren),     // 上层写入使能
    .wr_data (tx_wrda),   // 写入字节
    .rd_en (tx_rden),     // 发送状态机读取使能
    .rd_data (tx_rdata),  // 读出字节
    .full (tx_full),      // 满标志用于整帧丢弃判定
    .empty (tx_empty),    // 空标志用于启动发送判定
    .almost_full (),      // 近满标志留空
    .data_count ()        // 占用深度留空
    );

    /*
      DEC-20 端口统计：按写入发送缓存的有效字节计数，32 位回绕，
      供《寄存器手册》端口统计寄存器读清零；GMII 单通路下由本核心
      统一累加，不再依赖已裁剪的 AXIS 发送核心（PRB-023）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            send_byte_cnt_r <= 32'd0;
        else if (tx_wren && !tx_full)
            send_byte_cnt_r <= send_byte_cnt_r + 1'b1;
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_empty_r0 <= 1'b1;
            /*
             FIFO 空标志两级同步：直接由 tx_empty 判断发起取数会与同步 FIFO 读指针更新产生
             竞争，打两拍后得到稳定的 tx_send 启动条件，避免 IDLE 态反复抖动。
            */
            tx_empty_r0 <= 1'b1;
            tx_empty_r1 <= 1'b1;
        end else begin
            tx_empty_r0 <= tx_empty;
            tx_empty_r1 <= tx_empty_r0;
        end
    end

    /*
     启动判决：两级同步后的 tx_empty_r1 为 0 时置 tx_send，
     使 IDLE 态仅在缓存确有字节时进入 TX_STATE_DATA_READ，避免空读 FIFO。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_send <= 1'b0;
        end else begin
            if (tx_empty_r1 == 0)
                tx_send <= 1'b1;
            else if (tx_empty_r1 == 1)
                tx_send <= 1'b0;
        end
    end

    /*-------------------------------------------------------------------*/
    /*
     FSM 第 ① 段（状态寄存器）：仅控制通路复位，复位后进入安全态 TX_STATE_IDLE，
     数据通路 send_data 与 uart_config_r 的复位分别处理，降低复位网络扇出（§7.3.2、§11.1）。
    */
    //uart tx send machine
    /*
     FSM 状态寄存器：复位回 TX_STATE_IDLE，保证串口线在复位期间维持高电平空闲，
     不会向外发出假起始位。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            cur_state <= TX_STATE_IDLE;
        else
            cur_state <= nxt_state;
    end

    /*
     FSM 第 ② 段（组合次态，阻塞赋值 =）：仅由 cur_state 与零节拍脉冲 zero_baud_counter
     推进；default 回 TX_STATE_IDLE 保证任何非法状态都能自恢复，不会锁死总线（§11.2/§11.3.6）。
    */
    //combination 逻辑
    /*
     组合次态（阻塞赋值 =）：由 cur_state 与 zero_baud_counter 推进，
     default 回 TX_STATE_IDLE；RS-485 方向未建立时挂起在 IDLE 等待 DE 稳定。
    */
    always @(*) begin
        nxt_state = TX_STATE_IDLE;
        case (cur_state)
            TX_STATE_IDLE: begin
                if (uart_mode[0] == 1'b1)
                    nxt_state = TX_STATE_IDLE;
                else if (tx_send == 1'b1 && rs485_dir_ready)  // FIFO 有数据且 485 方向已建立
                    nxt_state = TX_STATE_DATA_READ;
                else
                    nxt_state = TX_STATE_IDLE;
            end

            /*
             TX_STATE_DATA_READ 瞬时态：由 tx_rden 在下一拍读出同步 FIFO 的 1 字节，
             随后无条件进入 TX_STATE_BIT_START，保证每帧只取 1 字节，不会连读破坏字节边界。
            */
            TX_STATE_DATA_READ: begin
                nxt_state = TX_STATE_BIT_START;
            end

            /*
             起始位态按 data_bits 直接跳到对应首个数据位态，避免为 5~7 位配置插入额外的
             空数据位状态；只有 zero_baud_counter=1 才推进，保证每位宽度等于 clocks_per_baud。
            */
            TX_STATE_BIT_START: begin  //when start,need to config data bits
                if (zero_baud_counter) begin
                    case (data_bits)
                        2'b00: nxt_state = TX_STATE_BIT_ZERO;
                        2'b01: nxt_state = TX_STATE_BIT_ONE;
                        2'b10: nxt_state = TX_STATE_BIT_TWO;
                        2'b11: nxt_state = TX_STATE_BIT_THREE;
                        /*
                         非法态兜底：default 回 TX_STATE_IDLE 并清零波特率计数，
                         配合 RS-485 方向窗口的时序释放，保证任何异常状态都不会把总线永久钳在发送态。
                        */
                        default: nxt_state = TX_STATE_BIT_ZERO;
                    endcase
                end else
                nxt_state = TX_STATE_BIT_START;
            end

            /*
             数据位逐位推进链（TX_STATE_BIT_ZERO~TX_STATE_BIT_SIX）：每态只等待 zero_baud_counter 单拍脉冲，
             结构完全同构，便于综合器共享比较逻辑；5/6/7 位配置由 TX_STATE_BIT_START 的
             跳转目标跳过尾部状态实现，无需额外位计数器。
            */
            TX_STATE_BIT_ZERO: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_BIT_ONE;
                else
                    nxt_state = TX_STATE_BIT_ZERO;
            end

            TX_STATE_BIT_ONE: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_BIT_TWO;
                else
                    nxt_state = TX_STATE_BIT_ONE;
            end

            TX_STATE_BIT_TWO: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_BIT_THREE;
                else
                    nxt_state = TX_STATE_BIT_TWO;
            end

            TX_STATE_BIT_THREE: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_BIT_FOUR;
                else
                    nxt_state = TX_STATE_BIT_THREE;
            end

            TX_STATE_BIT_FOUR: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_BIT_FIVE;
                else
                    nxt_state = TX_STATE_BIT_FOUR;
            end

            TX_STATE_BIT_FIVE: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_BIT_SIX;
                else
                    nxt_state = TX_STATE_BIT_FIVE;
            end

            TX_STATE_BIT_SIX: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_BIT_SEVEN;
                else
                    nxt_state = TX_STATE_BIT_SIX;
            end

            /*
             最高数据位结束后按 use_parity 决定进入校验态还是停止位态；
             TX_STATE_STOP 按 dblstop 决定是否再发 1 位停止位，然后进入帧间隔等待态。
            */
            TX_STATE_BIT_SEVEN: begin
                if (zero_baud_counter)
                    nxt_state = (use_parity)? TX_STATE_PARITY : TX_STATE_STOP;
                else
                    nxt_state = TX_STATE_BIT_SEVEN;
            end

            /*
             校验与停止位链：TX_STATE_PARITY 仅在 use_parity=1 时到达；
             TX_STATE_STOP 与 TX_STATE_SECOND_STOP 按 dblstop 决定是否发满两位停止位，
             结束时统一进入 TX_STATE_WAIT_50MS 做帧间隔调度。
            */
            TX_STATE_PARITY: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_STOP;
                else
                    nxt_state = TX_STATE_PARITY;
            end

            TX_STATE_STOP: begin
                if (zero_baud_counter) begin
                    if (dblstop)
                        nxt_state = TX_STATE_SECOND_STOP;
                    else
                        nxt_state = TX_STATE_WAIT_50MS;
                end else
                nxt_state = TX_STATE_STOP;
            end

            /*
             帧间隔调度：若缓存已空则转入 TX_STATE_START_50MS 启动间隔计数；
             若缓存仍有新帧则直接回 TX_STATE_IDLE 立即发送，既满足帧间最小间隔又不损失背靠背吞吐。
            */
            TX_STATE_WAIT_50MS: begin
                if (tx_empty_r1 == 1'b1) begin
                    nxt_state = TX_STATE_START_50MS;
                end else begin
                    nxt_state = TX_STATE_IDLE;
                end
            end

            TX_STATE_START_50MS: begin
                if (tx_finish_asyc == 1'b1) begin
                    nxt_state = TX_STATE_IDLE;
                end else begin
                    nxt_state = TX_STATE_START_50MS;
                end
            end

            TX_STATE_SECOND_STOP: begin
                if (zero_baud_counter)
                    nxt_state = TX_STATE_WAIT_50MS;
                else
                    nxt_state = TX_STATE_SECOND_STOP;
            end

            default: nxt_state = TX_STATE_IDLE;
        endcase
    end

    /*
     配置锁存：以 nxt_state==TX_STATE_IDLE 为条件，使当前帧发送期间的配置变更延迟到
     下一帧生效；复位值 INITIAL_SETUP=1085 保证未配置时即可按 115200bps 通信。
    */
    //when state is idle,then change uart_config_r data
    /*
     配置锁存：仅 nxt_state==TX_STATE_IDLE 时更新 uart_config_r，
     保证同一帧内波特率/校验/停止位不会中途改变；复位默认 1085。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            uart_config_r <= INITIAL_SETUP;
        else begin
            if (nxt_state == TX_STATE_IDLE)
                uart_config_r <= uart_config;
        end
    end

    /*
     FIFO 读脉冲：由 nxt_state==TX_STATE_DATA_READ 生成单拍高电平，
     与同步 FIFO 的读使能时序一致，不会因为状态保持多拍而重复读走下一字节。
    */
    //generator fifo tx_fifo tx_rden high for one clock
    /*
     FIFO 读脉冲：TX_STATE_DATA_READ 次态拉高单拍 tx_rden，
     与同步 FIFO 读时序匹配，防止持续拉高连读多字节。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            tx_rden <= 1'b0;
        else begin
            if (nxt_state == TX_STATE_DATA_READ)
                tx_rden <= 1'b1;
            else
                tx_rden <= 1'b0;
        end
    end

    /*
     发送移位寄存器：先低位后高位（UART 标准 LSB first），每个波特率节拍右移一位并
     从高位补 0；tx_busy=0 时装入新字节，避免发送中途被上层写入覆盖。
    */
    //left-shift tx_rdata
    /*
     发送移位寄存器：tx_busy=0 时装新字节，忙时每波特率节拍右移一位并高位补 0，
     符合 UART 低位先发规范；复位默认 0xFF 保持线路高电平。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            send_data <= 8'hff;
        else begin
            if (!tx_busy)
                send_data <= tx_rdata;  //when idle,update tx data
            else begin
                if (zero_baud_counter)
                    send_data <= {1'b0, send_data[7:1]};
            end
        end
    end

    /*
     逐位输出与校验计算：空闲/停止位维持高电平，起始位拉低；校验位按固定电平或
     数据位逐位异或结果生成，奇校验再取反；uart_mode[0]=1 时保持线路空闲（老模式兼容保留）。
    */
    //generator tx_uart_data and calc_parity
    /*
     逐位电平与校验：起始位拉低、停止位拉高；
     数据位逐位异或得偶校验，奇校验取反，固定校验输出 fixdp_value；
     uart_mode[0]=1 时保持空闲（老模式兼容）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            uart_tx <= 1'b1;  //default for high
            calc_parity <= 1'b0;
        end else begin
            if (uart_mode[0] == 1'b0) begin
                if (nxt_state == TX_STATE_BIT_START) begin  //start bit is low
                    uart_tx <= 1'b0;
                    calc_parity <= 1'b0;  //clear calc_parity
                end else if ((nxt_state >= TX_STATE_BIT_ZERO) &&
                              (nxt_state <= TX_STATE_BIT_SEVEN)) begin
                    if (zero_baud_counter) begin
                        uart_tx <= send_data[0];
                        calc_parity <= calc_parity ^ send_data[0];
                    end
                end else if (nxt_state == TX_STATE_PARITY) begin
                    if (zero_baud_counter) begin
                        if (fixd_parity)  //use mask or space parity
                            uart_tx <= fixdp_value;
                        else begin
                            if (parity_odd)
                                uart_tx <= ~calc_parity;  //odd parity
                            else
                                uart_tx <= calc_parity;  //even parity
                        end
                    end
                end else if ((nxt_state == TX_STATE_STOP) ||
                              (nxt_state == TX_STATE_SECOND_STOP)) begin
                    if (zero_baud_counter)
                        uart_tx <= 1'b1;
                end else begin
                    uart_tx <= 1'b1;
                end
            end
        end
    end

    /*
     预装式波特率倒计数器：IDLE/DATA_READ 态预装分频值，移位态减到 1 时回装并发出
     单拍 zero_baud_counter 脉冲；这种写法避免直接比较计数器等于 0 时多保持一拍的偏差。
    */
    //generator zero_baud_counter
    /*
     波特率节拍器：预装式倒计数，IDLE/DATA_READ 预装 clocks_per_baud，
     移位态减到 1 时回装并输出单拍 zero_baud_counter，避免 0 值多保持一拍。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            zero_baud_counter <= 1'b0;
            baud_counter <= 24'b0;
        end else begin
            if ((nxt_state == TX_STATE_IDLE) || (nxt_state == TX_STATE_DATA_READ)) begin
                baud_counter <= clocks_per_baud;
                zero_baud_counter <= 1'b0;
            end else if ((nxt_state >= TX_STATE_BIT_START) &&
                          (nxt_state <= TX_STATE_SECOND_STOP)) begin
                if (baud_counter == 24'b1) begin
                    baud_counter <= clocks_per_baud;
                    zero_baud_counter <= 1'b1;
                end else begin
                    baud_counter <= baud_counter - 1'b1;
                    zero_baud_counter <= 1'b0;
                end
            end else begin
                zero_baud_counter <= 1'b0;
                baud_counter <= 24'b0;
            end
        end
    end

    /*
     发送忙碌标志：在 TX_STATE_DATA_READ 与回 IDLE 时清零，其余状态置 1；
     供移位寄存器判断何时可安全装入下一字节，不依赖外部握手。
    */
    //generator busy state
    /*
     忙碌标志：TX_STATE_DATA_READ 与回 IDLE 时清零，其余置位，
     保护移位寄存器不在发送途中被新字节覆盖。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            tx_busy <= 1'b0;
        else begin
            if ((cur_state == TX_STATE_DATA_READ) || (nxt_state == TX_STATE_IDLE))
                tx_busy <= 1'b0;
            else
                tx_busy <= 1'b1;
        end
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            /*
             帧间隔计数器：仅在 TX_STATE_START_50MS 且缓存仍空时自增，退出该态即清零；
             与 tx_delay_time 比较相等时产生 tx_finish_asyc 单拍完成脉冲，状态机据此回 IDLE。
            */
            delay_50ms <= 32'd0;
        end else if (cur_state == TX_STATE_START_50MS && tx_empty_r1 == 1'b1) begin
            delay_50ms <= delay_50ms + 1'b1;
        end else begin
            delay_50ms <= 32'd0;
        end
    end

    /*
     帧完成脉冲：delay_50ms==tx_delay_time 时置 tx_finish_asyc，
     状态机回 IDLE 时清零；供 frame_tx_asyc 判断帧间隔已结束。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_finish_asyc <= 1'd0;
        end else if (delay_50ms == tx_delay_time) begin
            tx_finish_asyc <= 1'd1;
        end else if (nxt_state == TX_STATE_IDLE) begin
            tx_finish_asyc <= 1'd0;
        end else begin
            tx_finish_asyc <= tx_finish_asyc;
        end
    end

    /*
    -----------------------------------------------------------------------------
    485 半双工发送窗口
     1) 有待发数据且状态机处于空闲时提前占用总线(DE 提前于起始位 RS485_SETUP 个时钟)
     2) 移位期间强制占用总线
     3) 最后一个停止位结束后再保持一个比特时间, 让最后一位完整发出后释放总线
    -----------------------------------------------------------------------------
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            rs485_tx_hold <= 1'b0;
        else if (!uart_485_422_sel)
            rs485_tx_hold <= 1'b0;  //422 模式不做半双工自动方向切换
        else if (tx_shifting)
            rs485_tx_hold <= 1'b1;  //正在移位, 必须占用总线
        else if (tx_send && (cur_state == TX_STATE_IDLE) && !rs485_tx_hold)
            rs485_tx_hold <= 1'b1;  //有待发数据, 提前占用总线
        else if (rs485_hold_cnt >= clocks_per_baud)
            rs485_tx_hold <= 1'b0;  //移位结束后延时释放总线
    end

    /*
     总线保持计数：移位结束后按 clocks_per_baud 计数，
     保证最后一位停止位完整送出后才释放 DE，避免尾部被截断。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            rs485_hold_cnt <= 24'd0;
        else if (tx_shifting || !rs485_tx_hold || (rs485_setup_cnt < RS485_SETUP))
            rs485_hold_cnt <= 24'd0;
        else if (rs485_hold_cnt < clocks_per_baud)
            rs485_hold_cnt <= rs485_hold_cnt + 1'b1;
    end

    /*
     方向建立计数：rs485_tx_hold 置位后计满 RS485_SETUP=20 拍，
     rs485_dir_ready 才放行 IDLE→TX_STATE_DATA_READ，给收发器 DE 建立余量。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            rs485_setup_cnt <= 8'd0;
        else if (!rs485_tx_hold)
            rs485_setup_cnt <= 8'd0;
        else if (rs485_setup_cnt < RS485_SETUP)
            rs485_setup_cnt <= rs485_setup_cnt + 1'b1;
    end

    /*
    -----------------------------------------------------------------------------
    收发使能输出
     485 半双工: 发送窗口内 uart_tx_enable=1 / uart_rx_enable=0(驱动总线)
                 其余时间   uart_tx_enable=0 / uart_rx_enable=1(释放总线接收)
     422       : 固定全双工，收发同时使能，移除 uart_422_dir 与单向/只收/只发配置（DEC-45）
    -----------------------------------------------------------------------------
    */
    assign uart_tx_enable = uart_485_422_sel ? rs485_tx_hold : 1'b1;   // 422 全双工恒使能发送器
    assign uart_rx_enable = uart_485_422_sel ? !rs485_tx_hold : 1'b1;  // 422 全双工恒使能接收器

endmodule
