//=============================================================================
// 文件名    : asy_uart_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/asy_uart_tx.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
// 功能      : 异步串口发送核心（逐位状态机、帧间隔、RS-485 半双工/RS-422 固定全双工）
// 创建日期  : 2026-12-24 20:20
// 最后修改  : 2026-12-24 20:20
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 20:20  lindt  规范化移植：补完整文件注释头、统一小端 [MSB:0]
//                               声明、逐段注释、清除调试属性、GB2312 编码；
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
//=============================================================================
【模块设计说明】异步串口发送核心：按 125M 统一域分频产生发送节拍，逐位输出起始位/5~8 数据位/可选校验/1~2 停止位；
帧间隔按 512000 拍（4.096ms@125M）产生，RS-485 通过 rs485_tx_hold 做半双工自动方向切换，
RS-422 固定全双工（uart_tx_enable=1、uart_rx_enable=1），已移除 uart_422_dir（DEC-45）。
波特率分频默认 1085（115200bps），软件可经 uart_config[23:0] 覆盖，仅在空闲态锁存避免中途变参。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
    module asy_uart_tx(
        input wire  uart_485_422_sel ,   //1=RS-485 半双工(方向自适应)  0=RS-422 全双工（DEC-45）

        input  wire         sys_clk         ,
        input  wire         sys_rst_n       ,
        input  wire  [31:0] uart_config     ,
        input  wire  [31:0] uart_mode       ,
        input  wire         tx_wren         ,
        input  wire  [7:0]  tx_wrda         ,
        input  wire  [31:0] tx_delay_time   ,
        output wire         uart_tx_enable  ,
        output wire         uart_rx_enable  ,
        output reg          uart_tx         ,
        output reg          tx_finish_asyc

    );

    parameter  [30:0] INITIAL_SETUP  = 32'd1085;  // 125M 统一时钟下 115200bps 默认分频 1085（DEC-11/31）
    localparam [3:0]  TX_DATA_READ   = 4'h0;
    localparam [3:0]  TX_BIT_START   = 4'h1;
    localparam [3:0]  TX_BIT_ZERO    = 4'h2;
    localparam [3:0]  TX_BIT_ONE     = 4'h3;
    localparam [3:0]  TX_BIT_TWO     = 4'h4;
    localparam [3:0]  TX_BIT_THREE   = 4'h5;
    localparam [3:0]  TX_BIT_FOUR    = 4'h6;
    localparam [3:0]  TX_BIT_FIVE    = 4'h7;
    localparam [3:0]  TX_BIT_SIX     = 4'h8;
    localparam [3:0]  TX_BIT_SEVEN   = 4'h9;
    localparam [3:0]  TX_PARITY      = 4'ha;
    localparam [3:0]  TX_STOP        = 4'hb;
    localparam [3:0]  TX_SECOND_STOP = 4'hc;
    localparam [3:0]  TX_IDLE        = 4'hd;
    localparam [3:0]  TX_WAIT_50MS   = 4'he;
    localparam [3:0]  TX_START_50MS  = 4'hf;

    //422/485 收发方向控制相关定义
    localparam [3:0]  TX_SHIFT_FIRST = TX_BIT_START;    //移位发送的第一个状态(起始位)
    localparam [3:0]  TX_SHIFT_LAST  = TX_SECOND_STOP;  //移位发送的最后一个状态(第二停止位)
    localparam [7:0]  RS485_SETUP    = 8'd20;           //485 方向建立时间: DE 提前于起始位的系统时钟个数

    wire tx_full;
    reg  tx_busy;
    wire[23:0]  clocks_per_baud  ;
    wire[27:0]  break_condition  ;
    wire[1:0]  data_bits        ;
    wire       use_parity       ;
    wire       fixd_parity      ;
    wire       parity_odd       ;
    wire       fixdp_value      ;
    wire       dblstop          ;
    reg  [31:0] uart_config_r    ;
    reg  [23:0] baud_counter     ;
    reg        calc_parity      ;
    reg        zero_baud_counter;
    reg  [3:0]  nxt_state        ;
    reg        tx_empty_r0      ;
    reg        tx_empty_r1      ;
    wire       tx_empty         ;
    reg  [31:0] delay_50ms       ;

    reg[3:0]    cur_state ;
    reg         tx_rden   ;
    wire[7:0]   tx_rdata  ;
    reg[7:0]    send_data ;
    reg         tx_send   ;

    reg        rs485_tx_hold  ;   //485 半双工发送窗口: 1=驱动总线  0=释放总线
    reg  [23:0] rs485_hold_cnt ;  //最后一个停止位结束后的总线保持计数
    reg  [7:0]  rs485_setup_cnt;  //起始位之前的方向建立计数
    wire       tx_shifting    ;   //正在移位发送(起始位..停止位)
    wire       rs485_dir_ready;   //485 方向已建立, 允许启动发送

    assign clocks_per_baud = uart_config_r[23:0];
    assign data_bits       = uart_config_r[29:28];
    assign dblstop         = uart_config_r[27];
    assign use_parity      = uart_config_r[26];
    assign fixd_parity     = uart_config_r[25];
    assign parity_odd      = uart_config_r[24];
    assign fixdp_value     = uart_config_r[24];
    assign break_condition = {clocks_per_baud,4'b0};

    //-------------------------------------------------------------------------
    //422 / 485 收发方向控制
    //  485(半双工): 发送窗口自动跟随发送状态机, 起始位之前提前建立,
    //               最后一个停止位结束后延时释放总线, uart_tx_enable /
    //               uart_rx_enable 互斥, 空闲时自动回到接收
    //  422        : 固定全双工，收发同时使能，无方向控制端口（DEC-45）
    //-------------------------------------------------------------------------
    assign tx_shifting     = (cur_state >= TX_SHIFT_FIRST) && (cur_state <= TX_SHIFT_LAST);
    assign rs485_dir_ready = (uart_485_422_sel == 1'b0) ||                     //422 无需方向切换
                            (rs485_tx_hold && (rs485_setup_cnt >= RS485_SETUP));

    //---------------------------------------------------------------
    //tx send fifo
    // A1 2048B 发送缓存（DEC-13）：以 rtl/common/sync_fifo 替代老源码 Xilinx tx_fifo，
    // 单时钟域 125M 工作，保持 wr_en/rd_en/din/dout/full/empty 语义不变。
    sync_fifo #(  // 8bit x 2048 发送缓存
        .C_DATA_WIDTH ( 8  ),         // 串口字节流宽度
        .C_ADDR_WIDTH ( 11 )          // 11 位地址对应 2048B 深度
    ) tx_fifo_inst (
        .clk         ( sys_clk   ),          // 统一 125M 时钟
        .rst_n       ( sys_rst_n ),          // 低有效复位
        .wr_en       ( tx_wren   ),          // 上层写入使能
        .wr_data     ( tx_wrda   ),          // 写入字节
        .rd_en       ( tx_rden   ),          // 发送状态机读取使能
        .rd_data     ( tx_rdata  ),          // 读出字节
        .full        ( tx_full   ),          // 满标志用于整帧丢弃判定
        .empty       ( tx_empty  ),          // 空标志用于启动发送判定
        .almost_full (           ),          // 近满标志留空
        .data_count  (           )           // 占用深度留空
    );

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n) begin
            tx_empty_r0 <= 1'b1;
            tx_empty_r1 <= 1'b1;
        end
        else begin
            tx_empty_r0 <= tx_empty;
            tx_empty_r1 <= tx_empty_r0;
        end
    end

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n) begin
            tx_send <= 1'b0;
        end
        else begin
            if(tx_empty_r1==0)
                tx_send <= 1'b1;
            else if(tx_empty_r1==1)
                tx_send <= 1'b0;
        end
    end

/*-------------------------------------------------------------------*/
    //uart tx send machine
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n)
            cur_state <= TX_IDLE;
        else
            cur_state <= nxt_state;
    end

    //combination 逻辑
    always @(*) begin
        nxt_state = TX_IDLE;
        case(cur_state)
            TX_IDLE: begin
                if(uart_mode[0]==1'b1)
                    nxt_state = TX_IDLE;
                else if(tx_send==1'b1 && rs485_dir_ready)   //this is data in FIFO,start to send(485 需等方向建立完成)
                    nxt_state = TX_DATA_READ;
                else
                    nxt_state = TX_IDLE;
            end

            TX_DATA_READ: begin
                nxt_state <= TX_BIT_START;
            end

            TX_BIT_START: begin                     //when start,need to config data bits
                if(zero_baud_counter) begin
                    case(data_bits)
                        2'b00: nxt_state <= TX_BIT_ZERO;
                        2'b01: nxt_state <= TX_BIT_ONE;
                        2'b10: nxt_state <= TX_BIT_TWO;
                        2'b11: nxt_state <= TX_BIT_THREE;
                        default: nxt_state <= TX_BIT_ZERO;
                    endcase
                end
                else
                    nxt_state <= TX_BIT_START;
            end

            TX_BIT_ZERO: begin
                if(zero_baud_counter)
                    nxt_state <= TX_BIT_ONE;
                else
                    nxt_state <= TX_BIT_ZERO;
            end

            TX_BIT_ONE: begin
                if(zero_baud_counter)
                    nxt_state <= TX_BIT_TWO;
                else
                    nxt_state <= TX_BIT_ONE;
            end

            TX_BIT_TWO: begin
                if(zero_baud_counter)
                    nxt_state <= TX_BIT_THREE;
                else
                    nxt_state <= TX_BIT_TWO;
            end

            TX_BIT_THREE: begin
                if(zero_baud_counter)
                    nxt_state <= TX_BIT_FOUR;
                else
                    nxt_state <= TX_BIT_THREE;
            end

            TX_BIT_FOUR: begin
                if(zero_baud_counter)
                    nxt_state <= TX_BIT_FIVE;
                else
                    nxt_state <= TX_BIT_FOUR;
            end

            TX_BIT_FIVE: begin
                if(zero_baud_counter)
                    nxt_state <= TX_BIT_SIX;
                else
                    nxt_state <= TX_BIT_FIVE;
            end

            TX_BIT_SIX: begin
                if(zero_baud_counter)
                    nxt_state <= TX_BIT_SEVEN;
                else
                    nxt_state <= TX_BIT_SIX;
            end

            TX_BIT_SEVEN: begin
                if(zero_baud_counter)
                    nxt_state <= (use_parity)? TX_PARITY : TX_STOP;
                else
                    nxt_state <= TX_BIT_SEVEN;
            end

            TX_PARITY: begin
                if(zero_baud_counter)
                    nxt_state <= TX_STOP;
                else
                    nxt_state <= TX_PARITY;
            end

            TX_STOP: begin
                if(zero_baud_counter) begin
                    if(dblstop)
                        nxt_state <= TX_SECOND_STOP;
                    else
                        nxt_state <= TX_WAIT_50MS;
                end
                else
                    nxt_state <= TX_STOP;
            end

            TX_WAIT_50MS:begin
                if(tx_empty_r1 == 1'b1)begin
                    nxt_state  <= TX_START_50MS;
                end
                else begin
                    nxt_state  <=TX_IDLE;
                end
            end

            TX_START_50MS:begin
                if(tx_finish_asyc == 1'b1)begin
                    nxt_state  <=TX_IDLE;
                end
                else begin
                    nxt_state  <=TX_START_50MS;
                end
            end

            TX_SECOND_STOP: begin
                if(zero_baud_counter)
                    nxt_state <= TX_WAIT_50MS;
                else
                    nxt_state <= TX_SECOND_STOP;
            end

            default: nxt_state <= TX_IDLE;
        endcase
    end

    //when state is idle,then change uart_config_r data
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n)
            uart_config_r <= INITIAL_SETUP;
        else begin
            if(nxt_state == TX_IDLE)
                uart_config_r <= uart_config;
        end
    end

    //generator fifo tx_fifo tx_rden high for one clock
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n)
            tx_rden <= 1'b0;
        else begin
            if(nxt_state == TX_DATA_READ)
                tx_rden <= 1'b1;
            else
                tx_rden <= 1'b0;
        end
    end

    //left-shift tx_rdata
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n)
            send_data <= 8'hff;
        else begin
            if(!tx_busy)
                send_data <= tx_rdata;                  //when idle,update tx data
            else begin
                if(zero_baud_counter)
                    send_data <= {1'b0,send_data[7:1]};
            end
        end
    end

    //generator tx_uart_data and calc_parity
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n) begin
            uart_tx <= 1'b1;                            //default for high
            calc_parity <= 1'b0;
        end
        else begin
            if(uart_mode[0]==1'b0)begin
                if(nxt_state == TX_BIT_START) begin  //start bit is low
                uart_tx <= 1'b0;
                calc_parity <= 1'b0;                    //clear calc_parity
                end
                else if((nxt_state>=TX_BIT_ZERO)&&(nxt_state<=TX_BIT_SEVEN)) begin
                if(zero_baud_counter) begin
                    uart_tx <= send_data[0];
                    calc_parity <= calc_parity ^ send_data[0];
                end
                end
                else if(nxt_state == TX_PARITY) begin
                if(zero_baud_counter) begin
                    if(fixd_parity)                     //use mask or space parity
                        uart_tx <= fixdp_value;
                    else begin
                        if(parity_odd)
                            uart_tx <= ~calc_parity;    //odd parity
                        else
                            uart_tx <= calc_parity;     //even parity
                    end
                end
                end
                else if((nxt_state == TX_STOP)||(nxt_state==TX_SECOND_STOP)) begin
                if(zero_baud_counter)
                    uart_tx <= 1'b1;
                end
                else begin
                uart_tx <= 1'b1;
                end
            end
        end
    end

    //generator zero_baud_counter
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n) begin
            zero_baud_counter <= 1'b0;
            baud_counter <= 24'b0;
        end
        else begin
            if((nxt_state==TX_IDLE)||(nxt_state==TX_DATA_READ)) begin
                baud_counter <= clocks_per_baud;
                zero_baud_counter <= 1'b0;
            end
            else if((nxt_state>=TX_BIT_START)&&(nxt_state<=TX_SECOND_STOP)) begin
                if(baud_counter == 24'b1) begin
                    baud_counter <= clocks_per_baud;
                    zero_baud_counter <= 1'b1;
                end
                else begin
                    baud_counter <= baud_counter - 1'b1;
                    zero_baud_counter <= 1'b0;
                end
            end
            else begin
                zero_baud_counter <= 1'b0;
                baud_counter <= 24'b0;
            end
        end
    end

    //generator busy state
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if(!sys_rst_n)
            tx_busy <= 1'b0;
        else begin
            if((cur_state==TX_DATA_READ)||(nxt_state==TX_IDLE))
                tx_busy <= 1'b0;
            else
                tx_busy <= 1'b1;
        end
    end

    always @(posedge sys_clk or negedge sys_rst_n)begin
    if(!sys_rst_n)begin
        delay_50ms <= 32'd0;
    end
    else if(cur_state == TX_START_50MS  && tx_empty_r1 == 1'b1 )begin
        delay_50ms <= delay_50ms + 1'b1;
    end
    else begin
        delay_50ms <= 32'd0;
    end
    end

    always @(posedge sys_clk or negedge sys_rst_n )begin
        if(!sys_rst_n)begin
        tx_finish_asyc  <= 1'd0;
        end
        else if(delay_50ms == tx_delay_time)begin
        tx_finish_asyc  <= 1'd1;
        end
        else if(nxt_state == TX_IDLE)begin
            tx_finish_asyc  <= 1'd0;
        end
        else begin
        tx_finish_asyc   <= tx_finish_asyc;
        end
    end

//-----------------------------------------------------------------------------
//485 半双工发送窗口
//  1) 有待发数据且状态机处于空闲时提前占用总线(DE 提前于起始位 RS485_SETUP 个时钟)
//  2) 移位期间强制占用总线
//  3) 最后一个停止位结束后再保持一个比特时间, 让最后一位完整发出后释放总线
//-----------------------------------------------------------------------------
always @(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n)
        rs485_tx_hold <= 1'b0;
    else if(!uart_485_422_sel)
        rs485_tx_hold <= 1'b0;                                  //422 模式不做半双工自动方向切换
    else if(tx_shifting)
        rs485_tx_hold <= 1'b1;                                  //正在移位, 必须占用总线
    else if(tx_send && (cur_state == TX_IDLE) && !rs485_tx_hold)
        rs485_tx_hold <= 1'b1;                                  //有待发数据, 提前占用总线
    else if(rs485_hold_cnt >= clocks_per_baud)
        rs485_tx_hold <= 1'b0;                                  //移位结束后延时释放总线
end

always @(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n)
        rs485_hold_cnt <= 24'd0;
    else if(tx_shifting || !rs485_tx_hold || (rs485_setup_cnt < RS485_SETUP))
        rs485_hold_cnt <= 24'd0;
    else if(rs485_hold_cnt < clocks_per_baud)
        rs485_hold_cnt <= rs485_hold_cnt + 1'b1;
end

always @(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n)
        rs485_setup_cnt <= 8'd0;
    else if(!rs485_tx_hold)
        rs485_setup_cnt <= 8'd0;
    else if(rs485_setup_cnt < RS485_SETUP)
        rs485_setup_cnt <= rs485_setup_cnt + 1'b1;
end

//-----------------------------------------------------------------------------
//收发使能输出
//  485 半双工: 发送窗口内 uart_tx_enable=1 / uart_rx_enable=0(驱动总线)
//              其余时间   uart_tx_enable=0 / uart_rx_enable=1(释放总线接收)
//  422       : 固定全双工，收发同时使能，移除 uart_422_dir 与单向/只收/只发配置（DEC-45）
//-----------------------------------------------------------------------------
assign uart_tx_enable = uart_485_422_sel ? rs485_tx_hold : 1'b1;   // 422 全双工恒使能发送器
assign uart_rx_enable = uart_485_422_sel ? !rs485_tx_hold : 1'b1;  // 422 全双工恒使能接收器

endmodule
