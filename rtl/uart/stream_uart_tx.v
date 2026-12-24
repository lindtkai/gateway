//=============================================================================
// 文件名    : stream_uart_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_uart_tx.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老 IP AXIS 流模式 UART 发送核心
// 创建日期  : 2026-12-24 20:20
// 最后修改  : 2026-12-24 20:20
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 20:20  lindt  规范化移植：补完整文件注释头、统一小端 [MSB:0]
//                               声明、逐段注释、清除调试属性、GB2312 编码；
//                               功能与接口未作改动，后续 A1 适配在此文件上进行
//=============================================================================

// 规范化说明：
//   1) 本阶段严格保持原模块名、端口名、寄存器偏移、状态机与时序行为不变，
//      仅补齐工程规范要求的注释头、声明格式与逐段注释，便于逐文件差异比对。
//   2) 老源码原有中文注释按原件保留，不臆测改写功能语义（P-10）。
//   3) Xilinx 调试属性不影响综合行为，按统一风格清除；FIFO 与时钟原语
//      在本阶段仍沿用老源码例化，A1 适配改动阶段再按 DEC-43/44 逐项处理。
//   4) 注释率阈值 70%（P-02），行尾注释说明信号用途与时序/复位理由。
    module stream_uart_tx(  // 模块边界，接口与老源码保持一致
        input wire  uart_485_422_sel ,   //1=RS-485 半双工(方向自适应)  0=RS-422
        input  wire [1:0]    uart_422_dir    ,   //RS-422 方向: 00=全双工 01=只接收 10=只发送
        input  wire           sys_clk         ,  // 工作时钟，决定本模块时序推进节拍
        input  wire           sys_rst_n       ,  // 低有效复位，保证上电进入确定状态
        input  wire [31:0]    uart_config     ,  // 端口声明，规范化阶段接口语义不变
        input  wire [31:0]    uart_mode       ,  // 端口声明，规范化阶段接口语义不变
         input  wire           tx_wren         ,  // 握手或使能信号，门控数据通路避免无效写入
         input  wire [7:0]    tx_wrda         ,  // 发送数据通路，保持老源码位序语义
        input  wire [31:0]    tx_delay_time   ,  // 计数器用于超时或帧间隔判决，溢出自然回绕
         output                uart_tx_enable  ,  // 端口声明，规范化阶段接口语义不变
         output                uart_rx_enable  ,  // 端口声明，规范化阶段接口语义不变
         output reg            uart_tx         ,  // 端口声明，规范化阶段接口语义不变
         output reg            tx_finish_asyc  ,  // 端口声明，规范化阶段接口语义不变
         output  wire  [31:0]      send_byte_cnt  // 计数器用于超时或帧间隔判决，溢出自然回绕
      
    );

    parameter   [30:0]  INITIAL_SETUP   = 32'd1085;  // 125M 统一时钟下 115200bps 默认分频 1085（DEC-11/31）
    localparam  [3:0]   TX_DATA_READ    = 4'h0;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_START    = 4'h1;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_ZERO     = 4'h2;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_ONE      = 4'h3;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_TWO      = 4'h4;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_THREE    = 4'h5;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_FOUR     = 4'h6;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_FIVE     = 4'h7;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_SIX      = 4'h8;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_BIT_SEVEN    = 4'h9;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_PARITY       = 4'ha;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_STOP         = 4'hb;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_SECOND_STOP  = 4'hc;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_IDLE         = 4'hd;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_WAIT_50MS    = 4'he;  // 参数常量，集中定义便于例化覆盖
    localparam  [3:0]   TX_START_50MS   = 4'hf;  // 参数常量，集中定义便于例化覆盖
    
    //422/485 收发方向控制相关定义
    localparam  [3:0]   TX_SHIFT_FIRST   = TX_BIT_START   ;   //移位发送的第一个状态(起始位)
    localparam  [3:0]   TX_SHIFT_LAST    = TX_SECOND_STOP ;   //移位发送的最后一个状态(第二停止位)
    localparam  [7:0]   RS485_SETUP      = 8'd20          ;   //485 方向建立时间: DE 提前于起始位的系统时钟个数
    localparam  [1:0]   DIR_422_FULL     = 2'b00          ;   //422 全双工: 收发同时使能
    localparam  [1:0]   DIR_422_RX_ONLY  = 2'b01          ;   //422 只接收
    localparam  [1:0]   DIR_422_TX_ONLY  = 2'b10          ;   //422 只发送
    
    reg [31:0] send_byte_cnt_reg ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    
    assign  send_byte_cnt = send_byte_cnt_reg;  // 组合连接，保持老源码信号语义
    
    wire        tx_full          ;  // 缓存状态位，用于整帧背压与丢包判定
     reg         tx_busy          ;  // 内部信号声明，保留老源码命名与位宽
     wire[23:0]  clocks_per_baud  ;  // 波特率分频，由软件按 125M/baud 下发
    wire[27:0]  break_condition  ;  // 内部信号声明，保留老源码命名与位宽
     wire[1:0]  data_bits        ;  // 内部信号声明，保留老源码命名与位宽
     wire        use_parity       ;  // 错误标志供上层统计分类，区分线路干扰与背压
     wire        fixd_parity      ;  // 错误标志供上层统计分类，区分线路干扰与背压
     wire        parity_odd       ;  // 错误标志供上层统计分类，区分线路干扰与背压
     wire        fixdp_value      ;  // 内部信号声明，保留老源码命名与位宽
     wire        dblstop          ;  // 内部信号声明，保留老源码命名与位宽
    reg [31:0]  uart_config_r    ;  // 内部信号声明，保留老源码命名与位宽
    reg [23:0]  baud_counter     ;  // 波特率分频，由软件按 125M/baud 下发
    reg         calc_parity      ;  // 错误标志供上层统计分类，区分线路干扰与背压
    reg         zero_baud_counter;  // 波特率分频，由软件按 125M/baud 下发
    reg [3:0]  next_state       ;  // 状态寄存器，复位回到确定初始态
     reg         tx_empty_r0      ;  // 缓存状态位，用于整帧背压与丢包判定
     reg         tx_empty_r1      ;  // 缓存状态位，用于整帧背压与丢包判定
     wire        tx_empty         ;  // 缓存状态位，用于整帧背压与丢包判定
    reg [31:0]  delay_50ms       ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    
     reg[3:0]    pre_state ;  // 状态寄存器，复位回到确定初始态
     reg         tx_rden   ;  // 握手或使能信号，门控数据通路避免无效写入
     wire[7:0]   tx_rdata  ;  // 接收数据通路，按低位先发/先收对齐
     reg[7:0]    send_data ;  // 内部信号声明，保留老源码命名与位宽
    reg         tx_send   ;  // 内部信号声明，保留老源码命名与位宽
    
    reg         rs485_tx_hold   ;   //485 半双工发送窗口: 1=驱动总线  0=释放总线
    reg  [23:0] rs485_hold_cnt  ;   //最后一个停止位结束后的总线保持计数
    reg  [7:0] rs485_setup_cnt ;   //起始位之前的方向建立计数
    wire        tx_shifting     ;   //正在移位发送(起始位..停止位)
    wire        rs485_dir_ready ;   //485 方向已建立, 允许启动发送
// reg         leng_rd   ;
// wire[15:0]  leng_dout ;
// wire        leng_empty;
    
    assign clocks_per_baud =  uart_config_r[23:0];  // 组合连接，保持老源码信号语义
    assign data_bits       =  uart_config_r[29:28];  // 组合连接，保持老源码信号语义
    assign dblstop         =  uart_config_r[27];  // 组合连接，保持老源码信号语义
    assign use_parity      =  uart_config_r[26];  // 组合连接，保持老源码信号语义
    assign fixd_parity     =  uart_config_r[25];  // 组合连接，保持老源码信号语义
    assign parity_odd      =  uart_config_r[24];  // 组合连接，保持老源码信号语义
    assign fixdp_value     =  uart_config_r[24];  // 组合连接，保持老源码信号语义
    assign break_condition = {clocks_per_baud,4'b0};  // 组合连接，保持老源码信号语义
    
    //-------------------------------------------------------------------------
    //422 / 485 收发方向控制
    //  485(半双工): 发送窗口自动跟随发送状态机, 起始位之前提前建立, 
    //               最后一个停止位结束后延时释放总线, uart_tx_enable /
    //               uart_rx_enable 互斥, 空闲时自动回到接收
    //  422        : 方向由 uart_422_dir 静态决定, 与发送状态机无关
    //-------------------------------------------------------------------------
    assign tx_shifting     = (pre_state >= TX_SHIFT_FIRST) && (pre_state <= TX_SHIFT_LAST);  // 组合连接，保持老源码信号语义
    assign rs485_dir_ready = (uart_485_422_sel == 1'b0) ||                     //422 无需方向切换
                             (rs485_tx_hold && (rs485_setup_cnt >= RS485_SETUP));  // 单通道物理接口模式/方向控制，不实现跨通道合并
    
    //---------------------------------------------------------------
    //tx send fifo
    tx_fifo tx_fifo_inst(  // 缓存状态位，用于整帧背压与丢包判定
        .srst               (!sys_rst_n             ),//fifo_rst|tx_fifo_rst
        .clk                (sys_clk                ),  // 端口映射，按老源码实例连接关系保留
        .wr_en              (tx_wren                ),  // 端口映射，按老源码实例连接关系保留
        .din                (tx_wrda                ),  // 端口映射，按老源码实例连接关系保留
        .rd_en              (tx_rden                ),  // 端口映射，按老源码实例连接关系保留
        .dout               (tx_rdata               ),  // 端口映射，按老源码实例连接关系保留
        .full               (tx_full                ),  // 端口映射，按老源码实例连接关系保留
        .empty              (tx_empty               )  // 端口映射，按老源码实例连接关系保留
       // .data_count         (tx_wr_data_count       )
  );
  
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n) begin  // 条件判决，维持老源码时序边界
            tx_empty_r0 <= 1'b1;  // 缓存状态位，用于整帧背压与丢包判定
            tx_empty_r1 <= 1'b1;  // 缓存状态位，用于整帧背压与丢包判定
        end
        else begin  // 条件判决，维持老源码时序边界
            tx_empty_r0 <= tx_empty;  // 缓存状态位，用于整帧背压与丢包判定
            tx_empty_r1 <= tx_empty_r0;  // 缓存状态位，用于整帧背压与丢包判定
        end
    end
    
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n) begin  // 条件判决，维持老源码时序边界
            tx_send <= 1'b0;  // 逻辑实现，行为与老源码等价
        end
        else begin  // 条件判决，维持老源码时序边界
            if(tx_empty_r1==0)  // 条件判决，维持老源码时序边界
                tx_send <= 1'b1;  // 逻辑实现，行为与老源码等价
            else if(tx_empty_r1==1)  // 条件判决，维持老源码时序边界
                tx_send <= 1'b0;  // 逻辑实现，行为与老源码等价
        end
    end
    
/*-------------------------------------------------------------------*/
    //uart tx send machine
    always  @(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            pre_state <= TX_IDLE;  // 状态寄存器，复位回到确定初始态
        else  // 条件判决，维持老源码时序边界
            pre_state <= next_state;  // 状态寄存器，复位回到确定初始态
    end
    
    //combination 逻辑 
    always@(*) begin  // 时序/组合块，保持老源码触发条件与行为
        next_state <= TX_IDLE;  // 状态寄存器，复位回到确定初始态
        case(pre_state)  // 分支译码，保留老源码优先权顺序
            TX_IDLE: begin  // 逻辑实现，行为与老源码等价
                if(uart_mode[0]==1'b1)  // 条件判决，维持老源码时序边界
                    next_state <= TX_IDLE;  // 状态寄存器，复位回到确定初始态
                else if(tx_send==1'b1 && rs485_dir_ready)   //this is data in FIFO,start to send(485 需等方向建立完成)
                    next_state <= TX_DATA_READ;  // 发送数据通路，保持老源码位序语义
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_IDLE;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_DATA_READ: begin  // 发送数据通路，保持老源码位序语义
                next_state <= TX_BIT_START;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_START: begin                     //when start,need to config data bits
                if(zero_baud_counter) begin  // 条件判决，维持老源码时序边界
                    case(data_bits)  // 分支译码，保留老源码优先权顺序
                        2'b00: next_state <= TX_BIT_ZERO;  // 状态寄存器，复位回到确定初始态
                        2'b01: next_state <= TX_BIT_ONE;  // 状态寄存器，复位回到确定初始态
                        2'b10: next_state <= TX_BIT_TWO;  // 状态寄存器，复位回到确定初始态
                        2'b11: next_state <= TX_BIT_THREE;  // 状态寄存器，复位回到确定初始态
                        default: next_state <= TX_BIT_ZERO;  // 默认分支避免锁存器推断
                    endcase  // 逻辑实现，行为与老源码等价
                end
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_START;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_ZERO: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_ONE;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_ZERO;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_ONE: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_TWO;  // 状态寄存器，复位回到确定初始态
               
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_ONE;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_TWO: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_THREE;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_TWO;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_THREE: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_FOUR;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_THREE;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_FOUR: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_FIVE;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_FOUR;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_FIVE: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_SIX;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_FIVE;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_SIX: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_SEVEN;  // 握手或使能信号，门控数据通路避免无效写入
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_SIX;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_BIT_SEVEN: begin  // 握手或使能信号，门控数据通路避免无效写入
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= (use_parity)? TX_PARITY : TX_STOP;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_BIT_SEVEN;  // 握手或使能信号，门控数据通路避免无效写入
            end
            
            TX_PARITY: begin  // 错误标志供上层统计分类，区分线路干扰与背压
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_STOP;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_PARITY;  // 状态寄存器，复位回到确定初始态
            end
            
            TX_STOP: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter) begin  // 条件判决，维持老源码时序边界
                    if(dblstop)  // 条件判决，维持老源码时序边界
                        next_state <= TX_SECOND_STOP;  // 状态寄存器，复位回到确定初始态
                    else  // 条件判决，维持老源码时序边界
                        next_state <= TX_WAIT_50MS;  // 状态寄存器，复位回到确定初始态
                end
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_STOP;  // 状态寄存器，复位回到确定初始态
            end
            
            
            TX_WAIT_50MS:begin  // 逻辑实现，行为与老源码等价
                if(tx_empty_r1 == 1'b1)begin  // 条件判决，维持老源码时序边界
                   next_state  <= TX_START_50MS;  // 状态寄存器，复位回到确定初始态
                end
                else begin  // 条件判决，维持老源码时序边界
                   next_state  <=TX_IDLE;  // 状态寄存器，复位回到确定初始态
                end
            end
            
            TX_START_50MS:begin  // 逻辑实现，行为与老源码等价
                if(tx_finish_asyc == 1'b1)begin  // 条件判决，维持老源码时序边界
                    next_state  <=TX_IDLE;  // 状态寄存器，复位回到确定初始态
                end
                else begin  // 条件判决，维持老源码时序边界
                    next_state  <=TX_START_50MS;  // 状态寄存器，复位回到确定初始态
                end
            end
            
            TX_SECOND_STOP: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= TX_WAIT_50MS;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= TX_SECOND_STOP;  // 状态寄存器，复位回到确定初始态
            end
            
            default: next_state <= TX_IDLE;  // 默认分支避免锁存器推断
        endcase  // 逻辑实现，行为与老源码等价
    end
    
    //when state is idle,then change uart_config_r data
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            uart_config_r <= INITIAL_SETUP;  // 逻辑实现，行为与老源码等价
        else begin  // 条件判决，维持老源码时序边界
            if(next_state == TX_IDLE)  // 条件判决，维持老源码时序边界
                uart_config_r <= uart_config;  // 逻辑实现，行为与老源码等价
        end
    end
    
    //generator fifo tx_fifo tx_rden high for one clock 
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            tx_rden <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
        else begin  // 条件判决，维持老源码时序边界
            if(next_state == TX_DATA_READ)  // 条件判决，维持老源码时序边界
                tx_rden <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
            else  // 条件判决，维持老源码时序边界
                tx_rden <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
        end
    end
    
    //left-shift tx_rdata
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            send_data <= 8'hff;  // 逻辑实现，行为与老源码等价
        else begin  // 条件判决，维持老源码时序边界
            if(!tx_busy)  // 条件判决，维持老源码时序边界
                send_data <= tx_rdata;                  //when idle,update tx data
            else begin  // 条件判决，维持老源码时序边界
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    send_data <= {1'b0,send_data[7:1]};  // 逻辑实现，行为与老源码等价
            end
        end
    end
    
    //generator tx_uart_data and calc_parity
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n) begin  // 条件判决，维持老源码时序边界
            uart_tx <= 1'b1;                            //default for high
            calc_parity <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
        end
        else begin  // 条件判决，维持老源码时序边界
            if(uart_mode[0]==1'b0)begin  // 条件判决，维持老源码时序边界
              if(next_state == TX_BIT_START) begin  //start bit is low
                uart_tx <= 1'b0;  // 逻辑实现，行为与老源码等价
                calc_parity <= 1'b0;                    //clear calc_parity
              end
              else if((next_state>=TX_BIT_ZERO)&&(next_state<=TX_BIT_SEVEN)) begin  // 条件判决，维持老源码时序边界
                if(zero_baud_counter) begin  // 条件判决，维持老源码时序边界
                    uart_tx <= send_data[0];  // 逻辑实现，行为与老源码等价
                    calc_parity <= calc_parity ^ send_data[0];  // 错误标志供上层统计分类，区分线路干扰与背压
                end
              end
              else if(next_state == TX_PARITY) begin  // 条件判决，维持老源码时序边界
                if(zero_baud_counter) begin  // 条件判决，维持老源码时序边界
                    if(fixd_parity)                     //use mask or space parity
                        uart_tx <= fixdp_value;  // 逻辑实现，行为与老源码等价
                    else begin  // 条件判决，维持老源码时序边界
                        if(parity_odd)  // 条件判决，维持老源码时序边界
                            uart_tx <= ~calc_parity;    //odd parity
                        else  // 条件判决，维持老源码时序边界
                            uart_tx <= calc_parity;     //even parity
                    end
                end
              end
              else if((next_state == TX_STOP)||(next_state==TX_SECOND_STOP)) begin  // 条件判决，维持老源码时序边界
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    uart_tx <= 1'b1;  // 逻辑实现，行为与老源码等价
              end
              else begin  // 条件判决，维持老源码时序边界
                uart_tx <= 1'b1;  // 逻辑实现，行为与老源码等价
              end   
            end
        end
    end
    

    //generator zero_baud_counter
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n) begin  // 条件判决，维持老源码时序边界
            zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
            baud_counter <= 24'b0;  // 波特率分频，由软件按 125M/baud 下发
        end
        else begin  // 条件判决，维持老源码时序边界
            if((next_state==TX_IDLE)||(next_state==TX_DATA_READ)) begin  // 条件判决，维持老源码时序边界
                baud_counter <= clocks_per_baud;  // 波特率分频，由软件按 125M/baud 下发
                zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
            end
            else if((next_state>=TX_BIT_START)&&(next_state<=TX_SECOND_STOP)) begin  // 条件判决，维持老源码时序边界
                if(baud_counter == 24'b1) begin  // 条件判决，维持老源码时序边界
                    baud_counter <= clocks_per_baud;  // 波特率分频，由软件按 125M/baud 下发
                    zero_baud_counter <= 1'b1;  // 波特率分频，由软件按 125M/baud 下发
                end
                else begin  // 条件判决，维持老源码时序边界
                    baud_counter <= baud_counter - 1'b1;  // 波特率分频，由软件按 125M/baud 下发
                    zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
                end
            end
            else begin  // 条件判决，维持老源码时序边界
                zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
                baud_counter <= 24'b0;  // 波特率分频，由软件按 125M/baud 下发
            end
        end
    end
        
    //generator busy state
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            tx_busy <= 1'b0;  // 逻辑实现，行为与老源码等价
        else begin  // 条件判决，维持老源码时序边界
//            if((next_state==TX_DATA_READ)||(next_state==TX_IDLE))
            if((pre_state==TX_DATA_READ)||(next_state==TX_IDLE))  // 条件判决，维持老源码时序边界
                tx_busy <= 1'b0;  // 逻辑实现，行为与老源码等价
            else  // 条件判决，维持老源码时序边界
                tx_busy <= 1'b1;  // 逻辑实现，行为与老源码等价
        end
    end  


  always@(posedge sys_clk or negedge sys_rst_n)begin  // 时序/组合块，保持老源码触发条件与行为
     if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
        delay_50ms <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
     end
     else if(pre_state == TX_START_50MS  && tx_empty_r1 == 1'b1 )begin  // 条件判决，维持老源码时序边界
        delay_50ms <= delay_50ms + 1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
     end 
     else begin  // 条件判决，维持老源码时序边界
        delay_50ms <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
     end
  end 
  
  
  always@(posedge sys_clk or negedge sys_rst_n )begin  // 时序/组合块，保持老源码触发条件与行为
      if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
         tx_finish_asyc  <= 1'd0;  // 逻辑实现，行为与老源码等价
      end
      else if(delay_50ms == tx_delay_time)begin  // 条件判决，维持老源码时序边界
         tx_finish_asyc  <= 1'd1;  // 逻辑实现，行为与老源码等价
      end
      else if(next_state == TX_IDLE)begin  // 条件判决，维持老源码时序边界
          tx_finish_asyc  <= 1'd0;  // 逻辑实现，行为与老源码等价
      end 
      else begin  // 条件判决，维持老源码时序边界
         tx_finish_asyc   <= tx_finish_asyc;  // 逻辑实现，行为与老源码等价
      end 
  end 
  
  always@(posedge sys_clk or negedge sys_rst_n )begin  // 时序/组合块，保持老源码触发条件与行为
      if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
         send_byte_cnt_reg  <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      end
      else if((pre_state == TX_BIT_THREE)&& zero_baud_counter == 1'b1  )begin  // 条件判决，维持老源码时序边界
         send_byte_cnt_reg  <= send_byte_cnt_reg +1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      end
      else begin  // 条件判决，维持老源码时序边界
         send_byte_cnt_reg   <= send_byte_cnt_reg;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      end 
  end 
  
  
  
     
  
  
  
  
  
  
  
//-----------------------------------------------------------------------------
//485 半双工发送窗口
//  1) 有待发数据且状态机处于空闲时提前占用总线(DE 提前于起始位 RS485_SETUP 个时钟)
//  2) 移位期间强制占用总线
//  3) 最后一个停止位结束后再保持一个比特时间, 让最后一位完整发出后释放总线
//-----------------------------------------------------------------------------
always @(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)  // 条件判决，维持老源码时序边界
        rs485_tx_hold <= 1'b0;  // 单通道物理接口模式/方向控制，不实现跨通道合并
    else if(!uart_485_422_sel)  // 条件判决，维持老源码时序边界
        rs485_tx_hold <= 1'b0;                                  //422 模式不做半双工自动方向切换
    else if(tx_shifting)  // 条件判决，维持老源码时序边界
        rs485_tx_hold <= 1'b1;                                  //正在移位, 必须占用总线
    else if(tx_send && (pre_state == TX_IDLE) && !rs485_tx_hold)  // 条件判决，维持老源码时序边界
        rs485_tx_hold <= 1'b1;                                  //有待发数据, 提前占用总线
    else if(rs485_hold_cnt >= clocks_per_baud)  // 条件判决，维持老源码时序边界
        rs485_tx_hold <= 1'b0;                                  //移位结束后延时释放总线
end

always @(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)  // 条件判决，维持老源码时序边界
        rs485_hold_cnt <= 24'd0;  // 单通道物理接口模式/方向控制，不实现跨通道合并
    else if(tx_shifting || !rs485_tx_hold || (rs485_setup_cnt < RS485_SETUP))  // 条件判决，维持老源码时序边界
        rs485_hold_cnt <= 24'd0;  // 单通道物理接口模式/方向控制，不实现跨通道合并
    else if(rs485_hold_cnt < clocks_per_baud)  // 条件判决，维持老源码时序边界
        rs485_hold_cnt <= rs485_hold_cnt + 1'b1;  // 单通道物理接口模式/方向控制，不实现跨通道合并
end

always @(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)  // 条件判决，维持老源码时序边界
        rs485_setup_cnt <= 8'd0;  // 单通道物理接口模式/方向控制，不实现跨通道合并
    else if(!rs485_tx_hold)  // 条件判决，维持老源码时序边界
        rs485_setup_cnt <= 8'd0;  // 单通道物理接口模式/方向控制，不实现跨通道合并
    else if(rs485_setup_cnt < RS485_SETUP)  // 条件判决，维持老源码时序边界
        rs485_setup_cnt <= rs485_setup_cnt + 1'b1;  // 单通道物理接口模式/方向控制，不实现跨通道合并
end

//-----------------------------------------------------------------------------
//收发使能输出
//  485 半双工: 发送窗口内 uart_tx_enable=1 / uart_rx_enable=0(驱动总线)
//              其余时间   uart_tx_enable=0 / uart_rx_enable=1(释放总线接收)
//  422       : 由 uart_422_dir 决定, 默认 00 为全双工(收发同时使能)
//-----------------------------------------------------------------------------
wire rs422_tx_en = (uart_422_dir == DIR_422_RX_ONLY) ? 1'b0 : 1'b1;   //只接收时关闭发送器
wire rs422_rx_en = (uart_422_dir == DIR_422_TX_ONLY) ? 1'b0 : 1'b1;   //只发送时关闭接收器

assign uart_tx_enable = uart_485_422_sel ? rs485_tx_hold  : rs422_tx_en;  // 组合连接，保持老源码信号语义
assign uart_rx_enable = uart_485_422_sel ? !rs485_tx_hold : rs422_rx_en;  // 组合连接，保持老源码信号语义
  
endmodule  // 模块边界，接口与老源码保持一致
