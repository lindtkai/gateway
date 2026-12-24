/*
=============================================================================
文件名    : stream_uart_tx.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_uart_tx.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP AXIS 流模式 UART 发送核心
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
【模块设计说明】AXIS 流模式 UART 发送核心：与 asy_uart_tx 同构的逐位发送状态机（cur_state/nxt_state 三段式），
默认分频 1085（125M/115200），RS-485 半双工自动方向、RS-422 固定全双工并移除 uart_422_dir（DEC-45）。
老 IP 流模式兼容保留，A1 网关顶层仅使用 GMII 通路（DEC-42）。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
/*
 与 asy_uart_tx 的关系及差异说明（B 方案老源码规范化移植）：
 1. stream_uart_tx 与 asy_uart_tx 是同一异步串口发送状态机的两份老 IP 副本：
 125M 统一域、1085 默认分频、5~8 数据位/可选校验/1~2 停止位、
 uart_config 仅在 TX_IDLE 锁存、帧间隔由 tx_delay_time 控制；
 本文件额外累加 send_byte_cnt（32 位回绕，软件读清零，DEC-20）。
 2. 两份副本保持独立是为了兼容老 IP 的 GMII 与 AXIS 两套顶层：
 GMII 路径例化 asy_uart_tx，AXIS 路径例化 stream_uart_tx，
 从而保证 B 方案逐份移植阶段端口与计数语义与老源码一致。
 3. DEC-45 物理方向：uart_485_422_sel=1 时 RS-485 半双工自动方向
 （DE 提前 RS485_SETUP=20 拍建立、停止位后再保持 1 比特释放）；
 =0 时 RS-422 固定全双工，uart_tx_enable/uart_rx_enable 恒 1，
 uart_422_dir 端口与只收/只发/单向配置已彻底移除。
 4. 组合次态逻辑已按《代码规范》§11.2 由非阻塞 <= 改为阻塞 =，
 仅改变赋值语义表达，不改变单 always 块内的状态转移结果。
 5. DEC-42 口径：A1 最终只保留 GMII，本文件随 AXIS 流通路在后续统一裁剪。
*/
    module stream_uart_tx(
        input wire uart_485_422_sel,  //1=RS-485 半双工(方向自适应)  0=RS-422 全双工（DEC-45）

        input  wire         sys_clk       ,
        input  wire         sys_rst_n     ,
        input  wire  [31:0] uart_config   ,
        input  wire  [31:0] uart_mode     ,
        input  wire         tx_wren       ,
        input  wire  [7:0]  tx_wrda       ,
        input  wire  [31:0] tx_delay_time ,
        output wire         uart_tx_enable,
        output wire         uart_rx_enable,
        output reg          uart_tx       ,
    /*
     帧间隔完成脉冲与 frame_tx_asyc 的 STATE_OUPUT_SIGNAL 配对：
     本模块计满 tx_delay_time 后给单拍高电平，上游状态机据此结束本帧并回到
     STATE_IDLE，从而把帧间隔控制在软件可配的寄存器口径下（DEC-32）。
    */
        output reg          tx_finish_asyc,
        output wire  [31:0] send_byte_cnt

    );

    parameter [30:0] INITIAL_SETUP = 32'd1085;   // 125M 统一时钟下 115200bps 默认分频 1085（DEC-11/31）
    /*
     16 状态编码与 asy_uart_tx 逐项一致：TX_DATA_READ 单拍取字节，
     TX_BIT_START~TX_BIT_SEVEN 逐位发送，TX_PARITY/TX_STOP/TX_SECOND_STOP
     处理校验与停止位，TX_WAIT_50MS/TX_START_50MS 处理软件可配帧间隔。
    */
    /*
     状态编码与 asy_uart_tx 逐项一致的工程原因：
     老 IP 的 GMII 分支与 AXIS 分支各自带一份 UART 发送副本，
     B 方案要求逐份原号移植并保持接口等价，因此不合并两份副本；
     后续按 DEC-42 清理 AXIS 通路时整体删除本文件，GMII 分支不受影响。
    */
    localparam [3:0] TX_DATA_READ   = 4'h0;
    localparam [3:0] TX_BIT_START   = 4'h1;
    localparam [3:0] TX_BIT_ZERO    = 4'h2;
    localparam [3:0] TX_BIT_ONE     = 4'h3;
    localparam [3:0] TX_BIT_TWO     = 4'h4;
    localparam [3:0] TX_BIT_THREE   = 4'h5;
    localparam [3:0] TX_BIT_FOUR    = 4'h6;
    localparam [3:0] TX_BIT_FIVE    = 4'h7;
    localparam [3:0] TX_BIT_SIX     = 4'h8;
    localparam [3:0] TX_BIT_SEVEN   = 4'h9;
    localparam [3:0] TX_PARITY      = 4'ha;
    localparam [3:0] TX_STOP        = 4'hb;
    localparam [3:0] TX_SECOND_STOP = 4'hc;
    localparam [3:0] TX_IDLE        = 4'hd;
    localparam [3:0] TX_WAIT_50MS   = 4'he;
    localparam [3:0] TX_START_50MS  = 4'hf;

    /*
     方向控制常量：TX_SHIFT_FIRST/LAST 定义位流移位窗口，
     RS485_SETUP=20 在 125M 下预留驱动器 DE 建立时间，避免起始位沿被削顶；
     422 全双工下这些常量不产生任何方向切换动作。
    */
    //422/485 收发方向控制相关定义
    localparam [3:0] TX_SHIFT_FIRST = TX_BIT_START;   //移位发送的第一个状态(起始位)
    localparam [3:0] TX_SHIFT_LAST = TX_SECOND_STOP;   //移位发送的最后一个状态(第二停止位)
    localparam [7:0] RS485_SETUP = 8'd20;   //485 方向建立时间: DE 提前于起始位的系统时钟个数

    reg  [31:0] send_byte_cnt_reg;

    /*
     端口字节计数：仅在 wirte_wen_asyc 有效拍自增，32 位自然回绕，
     由寄存器文件映射给软件读清零（DEC-20）；与 asy_uart_tx 的差异仅此一处。
    */
    assign send_byte_cnt = send_byte_cnt_reg;

    wire  tx_full;
    reg   tx_busy;
    wire[23:0] clocks_per_baud;
    wire[27:0] break_condition;
    wire[1:0] data_bits;
    wire        use_parity;
    wire        fixd_parity;
    wire        parity_odd;
    wire        fixdp_value;
    wire        dblstop;
    reg  [31:0] uart_config_r;
    reg  [23:0] baud_counter;
    reg         calc_parity;
    reg         zero_baud_counter;
    reg  [3:0]  nxt_state;
    reg         tx_empty_r0;
    reg         tx_empty_r1;
    wire        tx_empty;
    reg  [31:0] delay_50ms;

    reg[3:0] cur_state;
    reg   tx_rden;
    wire[7:0] tx_rdata;
    reg[7:0] send_data;
    reg   tx_send;

    /*
     RS-485 方向窗口三段时序：待发数据到达时提前占用总线并计满 RS485_SETUP=20 拍，
     移位期间强制保持，最后停止位后再按 clocks_per_baud 保持一比特后释放；
     422 模式 uart_485_422_sel=0 时 rs485_tx_hold 恒 0，完全跳过方向切换。
    */
    reg rs485_tx_hold;   //485 半双工发送窗口: 1=驱动总线  0=释放总线
    reg [23:0] rs485_hold_cnt;   //最后一个停止位结束后的总线保持计数
    reg [7:0] rs485_setup_cnt;   //起始位之前的方向建立计数
    wire tx_shifting;   //正在移位发送(起始位..停止位)
    /*
     RS-485 方向就绪由 rs485_tx_hold 与 rs485_setup_cnt 共同决定：
     只有 DE 提前建立满 20 个 sys_clk 周期才允许发起起始位；
     422 模式（uart_485_422_sel=0）恒就绪，收发同时使能（DEC-45）。
    */
    wire rs485_dir_ready;   //485 方向已建立, 允许启动发送

    /*
     配置字解包：全部取自锁存寄存器 uart_config_r，[23:0] 波特率分频、
     [29:28] 数据位、[27] 双停止位、[26] 校验使能、[25] 固定校验、[24] 奇校验/固定电平；
     与接收核心 asy_uart_rx 位域完全对偶。
    */
    assign clocks_per_baud = uart_config_r[23:0];
    assign data_bits       = uart_config_r[29:28];
    assign dblstop         = uart_config_r[27];
    assign use_parity      = uart_config_r[26];
    assign fixd_parity     = uart_config_r[25];
    assign parity_odd      = uart_config_r[24];
    assign fixdp_value     = uart_config_r[24];
    assign break_condition = {clocks_per_baud, 4'b0};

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
     方向建立判据：422 模式 rs485_dir_ready 恒真；485 模式要求 rs485_tx_hold
     已建立满 20 拍才放行 TX_DATA_READ，确保半双工方向切换不吞起始位。
    */
    assign tx_shifting = (cur_state >= TX_SHIFT_FIRST) && (cur_state <= TX_SHIFT_LAST);
    assign rs485_dir_ready = (uart_485_422_sel == 1'b0) ||   //422 无需方向切换
                            (rs485_tx_hold && (rs485_setup_cnt >= RS485_SETUP));

    /*
    ---------------------------------------------------------------
    tx send fifo
    */
    tx_fifo tx_fifo_inst(
        .srst (!sys_rst_n),  //fifo_rst|tx_fifo_rst
        .clk   (sys_clk),
        .wr_en (tx_wren),
        .din   (tx_wrda),
        .rd_en (tx_rden),
        .dout  (tx_rdata),
        .full  (tx_full),
        .empty (tx_empty)
    );

    /*
     空标志两级同步：同步 FIFO 的 tx_empty 与读指针更新同拍，
     直接驱动发送启动会在 IDLE 边界产生竞争；打两拍后得到稳定的 tx_send。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_empty_r0 <= 1'b1;
            tx_empty_r1 <= 1'b1;
        end else begin
            tx_empty_r0 <= tx_empty;
            tx_empty_r1 <= tx_empty_r0;
        end
    end

    /*
     启动判决：两级同步后的空标志为 0 时置 tx_send，
     使 IDLE 态仅在缓存确实有字节时进入 TX_DATA_READ，避免空读。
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
     FSM 第 ① 段（状态寄存器）：高有效 sys_rst_n 取反作为异步复位，
     复位后回安全态 TX_IDLE，避免复位期间线路被拉低形成假起始位。
    */
    //uart tx send machine
    /*
     FSM 状态寄存器：复位回 TX_IDLE，保证串口线在复位期间维持高电平空闲，
     不会向外发出假起始位。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            cur_state <= TX_IDLE;
        else
            cur_state <= nxt_state;
    end

    /*
     FSM 第 ② 段（组合次态，阻塞赋值 =）：由 cur_state 与 zero_baud_counter
     单拍脉冲推进；default 回 TX_IDLE，无无限等待路径（§11.2/§11.3.6）。
    */
    //combination 逻辑
    /*
     组合次态（阻塞赋值 =）：由 cur_state 与 zero_baud_counter 推进，
     default 回 TX_IDLE；RS-485 方向未建立时 rs485_dir_ready=0 挂起在 IDLE。
    */
    always @(*) begin
        nxt_state = TX_IDLE;
        case (cur_state)
            TX_IDLE: begin
                if (uart_mode[0] == 1'b1)
                    nxt_state = TX_IDLE;
                else if (tx_send == 1'b1 && rs485_dir_ready)   //this is data in FIFO,start to send(485 需等方向建立完成)
                    nxt_state = TX_DATA_READ;
                else
                    nxt_state = TX_IDLE;
            end

    /*
     TX_DATA_READ 单拍瞬时态：tx_rden 读出一个字节后进入 TX_BIT_START；
     同时驱动 send_byte_cnt_reg 自增（与 asy_uart_tx 唯一的计数行为差异）。
    */
            TX_DATA_READ: begin
                nxt_state = TX_BIT_START;
            end

    /*
     起始位态依据 data_bits 直接跳到对应首个数据位，5~7 位配置通过跳过
     尾部数据位态实现，无需额外位计数器；zero_baud_counter 为唯一推进条件。
    */
            TX_BIT_START: begin   //when start,need to config data bits
                if (zero_baud_counter) begin
                    case (data_bits)
                        2'b00: nxt_state = TX_BIT_ZERO;
                        2'b01: nxt_state = TX_BIT_ONE;
                        2'b10: nxt_state = TX_BIT_TWO;
                        2'b11: nxt_state = TX_BIT_THREE;
                        default: nxt_state = TX_BIT_ZERO;
                    endcase
                end else
                    nxt_state = TX_BIT_START;
            end

            TX_BIT_ZERO: begin
                if (zero_baud_counter)
                    nxt_state = TX_BIT_ONE;
                else
                    nxt_state = TX_BIT_ZERO;
            end

            TX_BIT_ONE: begin
                if (zero_baud_counter)
                    nxt_state = TX_BIT_TWO;

                else
                    nxt_state = TX_BIT_ONE;
            end

            TX_BIT_TWO: begin
                if (zero_baud_counter)
                    nxt_state = TX_BIT_THREE;
                else
                    nxt_state = TX_BIT_TWO;
            end

            TX_BIT_THREE: begin
                if (zero_baud_counter)
                    nxt_state = TX_BIT_FOUR;
                else
                    nxt_state = TX_BIT_THREE;
            end

            TX_BIT_FOUR: begin
                if (zero_baud_counter)
                    nxt_state = TX_BIT_FIVE;
                else
                    nxt_state = TX_BIT_FOUR;
            end

            TX_BIT_FIVE: begin
                if (zero_baud_counter)
                    nxt_state = TX_BIT_SIX;
                else
                    nxt_state = TX_BIT_FIVE;
            end

            TX_BIT_SIX: begin
                if (zero_baud_counter)
                    nxt_state = TX_BIT_SEVEN;
                else
                    nxt_state = TX_BIT_SIX;
            end

    /*
     数据位尾部与校验/停止位分岔：use_parity 决定经过 TX_PARITY，
     dblstop 决定发一位还是两位停止位，随后统一进入帧间隔调度态。
    */
            TX_BIT_SEVEN: begin
                if (zero_baud_counter)
                    nxt_state = (use_parity)? TX_PARITY : TX_STOP;
                else
                    nxt_state = TX_BIT_SEVEN;
            end

            TX_PARITY: begin
                if (zero_baud_counter)
                    nxt_state = TX_STOP;
                else
                    nxt_state = TX_PARITY;
            end

            TX_STOP: begin
                if (zero_baud_counter) begin
                    if (dblstop)
                        nxt_state = TX_SECOND_STOP;
                    else
                        nxt_state = TX_WAIT_50MS;
                end else
                    nxt_state = TX_STOP;
            end

    /*
     帧间隔调度：FIFO 已空时进入 TX_START_50MS 等待 tx_delay_time 计数到
     产生 tx_finish_asyc；仍有新帧则直接回 TX_IDLE 连续发送，兼顾间隔与吞吐。
    */
            TX_WAIT_50MS:begin
                if (tx_empty_r1 == 1'b1)begin
                    nxt_state = TX_START_50MS;
                end else begin
                    nxt_state = TX_IDLE;
                end
            end

            TX_START_50MS:begin
                if (tx_finish_asyc == 1'b1)begin
                    nxt_state = TX_IDLE;
                end else begin
                    nxt_state = TX_START_50MS;
                end
            end

            TX_SECOND_STOP: begin
                if (zero_baud_counter)
                    nxt_state = TX_WAIT_50MS;
                else
                    nxt_state = TX_SECOND_STOP;
            end

            default: nxt_state = TX_IDLE;
        endcase
    end

    /*
     配置锁存：仅在 nxt_state==TX_IDLE 更新，保证整帧的波特率与帧格式一致，
     软件在中途改写寄存器不会撕裂在途字节。
    */
    //when state is idle,then change uart_config_r data
    /*
     配置锁存：仅 nxt_state==TX_IDLE 时更新 uart_config_r，
     保证同一帧内波特率/校验/停止位不会中途改变；复位默认 1085（115200bps）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            uart_config_r <= INITIAL_SETUP;
        else begin
            if (nxt_state == TX_IDLE)
                uart_config_r <= uart_config;
        end
    end

    /*
     FIFO 单拍读脉冲：由 TX_DATA_READ 次态产生，避免状态多拍保持时重复读取。
    */
    //generator fifo tx_fifo tx_rden high for one clock
    /*
     FIFO 读脉冲：TX_DATA_READ 次态拉高单拍 tx_rden，
     与同步 FIFO 读时序匹配，防止持续拉高连读多字节。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            tx_rden <= 1'b0;
        else begin
            if (nxt_state == TX_DATA_READ)
                tx_rden <= 1'b1;
            else
                tx_rden <= 1'b0;
        end
    end

    /*
     LSB-first 移位寄存器：每个波特率节拍右移一位并高位补 0，
     tx_busy=0 时才能装入新字节，防止在途帧被覆盖。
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
                send_data <= tx_rdata;   //when idle,update tx data
            else begin
                if (zero_baud_counter)
                    send_data <= {1'b0, send_data[7:1]};
            end
        end
    end

    /*
     逐位电平生成与校验：空闲/停止位为高、起始位为低；
     偶校验取逐位异或和，奇校验取反，固定校验模式输出 fixdp_value；
     uart_mode[0]=1 时保持线路空闲（老模式兼容）。
    */
    //generator tx_uart_data and calc_parity
    /*
     逐位电平与校验：起始位拉低、停止位拉高；
     数据位逐位异或得偶校验，奇校验取反，固定校验输出 fixdp_value；
     uart_mode[0]=1 时保持空闲（老模式兼容）。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            uart_tx <= 1'b1;   //default for high
            calc_parity <= 1'b0;
        end else begin
            if (uart_mode[0] == 1'b0)begin
                if (nxt_state == TX_BIT_START) begin   //start bit is low
                uart_tx <= 1'b0;
                calc_parity <= 1'b0;   //clear calc_parity
                end else if ((nxt_state >= TX_BIT_ZERO) && (nxt_state <= TX_BIT_SEVEN)) begin
                if (zero_baud_counter) begin
                    uart_tx <= send_data[0];
                    calc_parity <= calc_parity ^ send_data[0];
                    end
                end else if (nxt_state == TX_PARITY) begin
                if (zero_baud_counter) begin
                    if (fixd_parity)   //use mask or space parity
                        uart_tx <= fixdp_value;
                    else begin
                        if (parity_odd)
                            uart_tx <= ~calc_parity;   //odd parity
                        else
                            uart_tx <= calc_parity;   //even parity
                        end
                    end
                end else if ((nxt_state == TX_STOP) || (nxt_state == TX_SECOND_STOP)) begin
                if (zero_baud_counter)
                    uart_tx <= 1'b1;
                end else begin
                uart_tx <= 1'b1;
                end
            end
        end
    end

    /*
     预装式倒计数节拍器：IDLE/DATA_READ 预装 clocks_per_baud，
     移位态减到 1 时回装并输出单拍 zero_baud_counter，避免计数到 0 多保持一拍。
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
            if ((nxt_state == TX_IDLE) || (nxt_state == TX_DATA_READ)) begin
                baud_counter <= clocks_per_baud;
                zero_baud_counter <= 1'b0;
            end else if ((nxt_state >= TX_BIT_START) && (nxt_state <= TX_SECOND_STOP)) begin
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
     发送忙碌标志：TX_DATA_READ 与回 IDLE 时清零，其余置位，
     用于保护移位寄存器装入时机。
    */
    //generator busy state
    /*
     忙碌标志：TX_DATA_READ 与回 IDLE 时清零，其余置位，
     保护移位寄存器不在发送途中被新字节覆盖。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            tx_busy <= 1'b0;
        else begin
            if ((cur_state == TX_DATA_READ) || (nxt_state == TX_IDLE))
                tx_busy <= 1'b0;
            else
                tx_busy <= 1'b1;
        end
    end

    /*
     帧间隔计数器：缓存空且进入 TX_START_50MS 后自增，
     与 tx_delay_time 比较相等时产生完成脉冲，使帧间隔由软件可配（DEC-32）。
    */
    always @(posedge sys_clk or negedge sys_rst_n)begin
    if (!sys_rst_n)begin
    /*
     帧间隔计数与完成脉冲成对设计：delay_50ms 仅在 TX_START_50MS
     且 FIFO 已空时自增，避免缓存中有新帧时人为插入等待；
     计数到 tx_delay_time 后由下一时序块输出单拍 tx_finish_asyc，
     供 frame_tx_asyc 从 OUTPUT_SIGNAL 态回到 IDLE，完成帧级流速控制（DEC-32）。
    */
        delay_50ms <= 32'd0;
        end else if (cur_state == TX_START_50MS && tx_empty_r1 == 1'b1)begin
        delay_50ms <= delay_50ms + 1'b1;
        end else begin
        delay_50ms <= 32'd0;
        end
    end

    /*
     帧完成脉冲：delay_50ms==tx_delay_time 时置 tx_finish_asyc，
     状态机回 IDLE 时清零；供 frame_tx_asyc 判断帧间隔已结束。
    */
    always @(posedge sys_clk or negedge sys_rst_n)begin
        if (!sys_rst_n)begin
        tx_finish_asyc <= 1'd0;
        end else if (delay_50ms == tx_delay_time)begin
        tx_finish_asyc <= 1'd1;
        end else if (nxt_state == TX_IDLE)begin
            tx_finish_asyc <= 1'd0;
        end else begin
        tx_finish_asyc <= tx_finish_asyc;
        end
    end

    /*
     发送字节计数（本文件相对 asy_uart_tx 的增量）：
     在 TX_BIT_THREE 的零拍脉冲自增，32 位回绕，经寄存器读出供软件读清零（DEC-20）。
    */
    always @(posedge sys_clk or negedge sys_rst_n)begin
        if (!sys_rst_n)begin
        send_byte_cnt_reg <= 32'd0;
        end else if ((cur_state == TX_BIT_THREE) && zero_baud_counter == 1'b1)begin
        send_byte_cnt_reg <= send_byte_cnt_reg + 1'b1;
        end else begin
        send_byte_cnt_reg <= send_byte_cnt_reg;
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
        rs485_tx_hold <= 1'b0;   //422 模式不做半双工自动方向切换
    else if (tx_shifting)
        rs485_tx_hold <= 1'b1;   //正在移位, 必须占用总线
    else if (tx_send && (cur_state == TX_IDLE) && !rs485_tx_hold)
        rs485_tx_hold <= 1'b1;   //有待发数据, 提前占用总线
    else if (rs485_hold_cnt >= clocks_per_baud)
        rs485_tx_hold <= 1'b0;   //移位结束后延时释放总线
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
     rs485_dir_ready 才放行 IDLE→TX_DATA_READ，给收发器 DE 建立余量。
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
    /*
     物理方向使能输出：485 半双工下 tx/rx 使能互斥，发送窗口内关接收避免自发自收；
     422 固定全双工下两者恒为 1，DEC-45 彻底移除 uart_422_dir 与单向方向配置。
    */
assign uart_tx_enable = uart_485_422_sel ? rs485_tx_hold : 1'b1;   // 422 全双工恒使能发送器
assign uart_rx_enable = uart_485_422_sel ? !rs485_tx_hold : 1'b1;   // 422 全双工恒使能接收器

endmodule
