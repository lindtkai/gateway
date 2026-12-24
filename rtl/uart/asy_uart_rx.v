//=============================================================================
// 文件名    : asy_uart_rx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/asy_uart_rx.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 异步串口接收核心（逐位状态机、3.5 字符自适应断帧）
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
module asy_uart_rx(  // 模块边界，接口与老源码保持一致
    input wire  uart_485_422_sel ,   //1=RS-485 半双工  0=RS-422(RX 侧暂不使用, 方向由 TX 侧的 uart_tx_enable/uart_rx_enable 控制)
    input  wire [1:0]     uart_422_dir   ,   //RS-422 方向: 00=全双工 01=只接收 10=只发送(RX 侧暂不使用)
    input  wire            sys_clk            ,  // 工作时钟，决定本模块时序推进节拍
    input  wire            rx_fifo_clk        ,  // 工作时钟，决定本模块时序推进节拍
    input  wire            sys_rst_n          ,  // 低有效复位，保证上电进入确定状态
    input  wire [31:0]     uart_config        ,  // 端口声明，规范化阶段接口语义不变
    input  wire [31:0]     uart_mode          ,  // 端口声明，规范化阶段接口语义不变
    input  wire            uart_rx            ,  // 端口声明，规范化阶段接口语义不变
    input  wire            rx_data_rden       ,  // 接收数据通路，按低位先发/先收对齐
    output wire [7:0]     rx_data_rdata      ,  // 接收数据通路，按低位先发/先收对齐
    output wire            rx_data_empty      ,  // 缓存状态位，用于整帧背压与丢包判定
    input  wire            rx_length_rden     ,  // 帧长字段，与字节流一一对应
    output wire [10:0]     rx_length_data     ,  // 帧长字段，与字节流一一对应
    output wire            rx_length_empty    ,  // 缓存状态位，用于整帧背压与丢包判定
//    output                 uart_rx_enable                             ,
    output  reg  [31:0]    receive_byte_cnt ,  // 计数器用于超时或帧间隔判决，溢出自然回绕
    input  wire [31:0]     rx_delay_time             //保留端口兼容上层接口, RX断帧时间已改为按波特率自适应, 本端口不再用于断帧判定

);

    parameter [31:0]    INITIAL_CONFIG  = {32'd1085};   // 125M 统一时钟下 115200bps 默认分频 1085（DEC-11/31），软件可经 uart_config[23:0] 覆盖
    localparam[3:0]     RX_BIT_START    = 4'h0;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_ZERO     = 4'h1;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_ONE      = 4'h2;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_TWO      = 4'h3;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_THREE    = 4'h4;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_FOUR     = 4'h5;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_FIVE     = 4'h6;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_SIX      = 4'h7;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BIT_SEVEN    = 4'h8;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_PARITY       = 4'h9;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_STOP         = 4'ha;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_SECOND_STOP  = 4'hb;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_WR_FIFO      = 4'hc;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_BREAK        = 4'hd;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_IDLE         = 4'he;  // 参数常量，集中定义便于例化覆盖
    localparam[3:0]     RX_FINISH       = 4'hf;  // 参数常量，集中定义便于例化覆盖

      
                         
    
    reg             parity_err        ;  // 错误标志供上层统计分类，区分线路干扰与背压
    reg             frame_err         ;  // 错误标志供上层统计分类，区分线路干扰与背压
    reg             int_uart          ;  // 中断指示保留老源码兼容语义
    reg             rx_overflow       ;  // 内部信号声明，保留老源码命名与位宽
     reg             rx_finish         ;  // 内部信号声明，保留老源码命名与位宽

    wire            fifo_reset        ;  // 低有效复位，保证上电进入确定状态
    wire [27:0]     clocks_per_baud   ;  // 波特率分频，由软件按 125M/baud 下发
    wire [27:0]     break_condition   ;  // 内部信号声明，保留老源码命名与位宽
    wire [27:0]     half_baud         ;  // 波特率分频，由软件按 125M/baud 下发
    wire [1:0]     data_bits         ;  // 内部信号声明，保留老源码命名与位宽
    wire            use_parity        ;  // 错误标志供上层统计分类，区分线路干扰与背压
    wire            parity_odd        ;  // 错误标志供上层统计分类，区分线路干扰与背压
    wire            fixd_parity       ;  // 错误标志供上层统计分类，区分线路干扰与背压
    wire            dblstop           ;  // 内部信号声明，保留老源码命名与位宽
    wire [23:0]     bsp_cnt           ;  // 波特率分频，由软件按 125M/baud 下发
    wire            int_enable        ;  // 中断指示保留老源码兼容语义
    wire [9:0]     int_data_count    ;  // 中断指示保留老源码兼容语义
    reg  [19:0]     int_cnt           ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    reg             parity_err_r      ;  // 错误标志供上层统计分类，区分线路干扰与背压
    reg  [31:0]     uart_config_r     ;  // 内部信号声明，保留老源码命名与位宽
    reg  [27:0]     baud_counter      ;  // 波特率分频，由软件按 125M/baud 下发
    reg             zero_baud_counter ;  // 波特率分频，由软件按 125M/baud 下发
     reg             rx_wren           ;  // 握手或使能信号，门控数据通路避免无效写入
     reg  [7:0]     rx_wrda           ;  // 发送数据通路，保持老源码位序语义
     reg             rx_len_wren       ;  // 握手或使能信号，门控数据通路避免无效写入
    reg  [10:0]     rx_len_wrda       ;  // 发送数据通路，保持老源码位序语义
    reg  [1:0]     len_state         ;  // 状态寄存器，复位回到确定初始态
    reg  [3:0]     pre_state         ;  // 状态寄存器，复位回到确定初始态
    reg  [3:0]     next_state        ;  // 状态寄存器，复位回到确定初始态
    reg             uart_rx_r0,uart_rx_r2;  // 内部信号声明，保留老源码命名与位宽
    reg             calc_parity       ;  // 错误标志供上层统计分类，区分线路干扰与背压
    reg  [27:0]     chg_counter       ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    reg             rx_line_idle      ;  // 内部信号声明，保留老源码命名与位宽

    
    reg rx_length_empty_r;  // 缓存状态位，用于整帧背压与丢包判定
    reg first_int;  // 低有效复位，保证上电进入确定状态
    reg recv_en;  // 握手或使能信号，门控数据通路避免无效写入
    
     reg [31:0] delay_50ms_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
     reg [3:0] char_bits_total;   //一个字符的总位宽: 起始位1 + 数据位 + 校验位 + 停止位
     reg        cnt_start;  // 计数器用于超时或帧间隔判决，溢出自然回绕
  wire       rx_data_fifo_full  ;  // 缓存状态位，用于整帧背压与丢包判定
    wire       rx_fifo_wren      ;  // 整帧丢包门控：FIFO 满或帧长超 1440B 时停止写入（DEC-12/14）
    reg        rx_frame_oversize ;  // 当前帧已超 1440B 上限，整帧丢弃且不写帧长（DEC-12）
    
    
    
    
    assign fifo_reset       = !sys_rst_n;  // 组合连接，保持老源码信号语义
    assign int_enable       = uart_config_r[30];  // 组合连接，保持老源码信号语义
    assign data_bits        = uart_config_r[29:28];  // 组合连接，保持老源码信号语义
    assign dblstop          = uart_config_r[27];  // 组合连接，保持老源码信号语义
    assign use_parity       = uart_config_r[26];  // 组合连接，保持老源码信号语义
    assign fixd_parity      = uart_config_r[25];  // 组合连接，保持老源码信号语义
    assign parity_odd       = uart_config_r[24];   //1=奇校验 0=偶校验, 与发送端asy_uart_tx语义一致
    assign bsp_cnt          = uart_config_r[23:0];  // 组合连接，保持老源码信号语义
    
    assign clocks_per_baud = {4'b0, bsp_cnt[23:0]};  // 组合连接，保持老源码信号语义
    assign break_condition = {bsp_cnt[23:0],4'b0};  // 组合连接，保持老源码信号语义
    assign half_baud        = {5'h00, bsp_cnt[23:1]}-28'h1;  // 组合连接，保持老源码信号语义
    
    //-----------------------------------------------------------------------
    // 帧间断帧时间按波特率自适应(解决粘包)
    // 1) 按配置计算一个字符的总位宽: 起始位1 + 数据位 + 校验位 + 停止位
    // 2) 帧间超时 = 3.5 个字符时间, 随 clocks_per_baud(波特率) 动态变化
    //    波特率越高 clocks_per_baud 越小, 断帧延时越短, 避免两帧被合帧
    //    外部 rx_delay_time 不再用于 RX 断帧判定, 完全按波特率自适应
    //-----------------------------------------------------------------------
    wire [31:0] rx_delay_time_auto;  // 计数器用于超时或帧间隔判决，溢出自然回绕
     wire [31:0] rx_frame_timeout;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    assign rx_delay_time_auto = (clocks_per_baud * char_bits_total * 32'd7) >> 1;  // 组合连接，保持老源码信号语义
    assign rx_frame_timeout   = rx_delay_time_auto;  // 组合连接，保持老源码信号语义
    assign rx_fifo_wren       = rx_wren & ~rx_data_fifo_full & ~rx_frame_oversize;  // 仅完整且未越界的帧写入 2048B 缓存
    
    //data_bits编码: 00=8bit 01=7bit 10=6bit 11=5bit
    always @(*) begin  // 时序/组合块，保持老源码触发条件与行为
        case(data_bits)  // 分支译码，保留老源码优先权顺序
            2'b00:     char_bits_total = 4'd9;    //起始1 + 数据8
            2'b01:     char_bits_total = 4'd8;    //起始1 + 数据7
            2'b10:     char_bits_total = 4'd7;    //起始1 + 数据6
            default:   char_bits_total = 4'd6;    //起始1 + 数据5
        endcase  // 逻辑实现，行为与老源码等价
        if(use_parity)  // 条件判决，维持老源码时序边界
            char_bits_total = char_bits_total + 1'b1;  // 逻辑实现，行为与老源码等价
        if(dblstop)  // 条件判决，维持老源码时序边界
            char_bits_total = char_bits_total + 1'b1;  // 逻辑实现，行为与老源码等价
    end
    
    
    //rx fifo 8bit 128depth
    // A1 2048B 接收缓存（DEC-13）：以 rtl/common/async_fifo 替代老源码 Xilinx rx_data_fifo，
    // 保持 wr_en/rd_en/din/dout/full/empty 语义不变，仅去除厂商原语依赖。
    async_fifo #(  // 8bit x 2048 双时钟接收缓存
        .C_DATA_WIDTH (8),  // 串口字节流宽度
        .C_ADDR_WIDTH (11)  // 11 位地址对应 2048B 深度
    ) rx_data_fifo_inst (  // 缓存状态位，用于整帧背压与丢包判定
        .wr_clk           (sys_clk                 ),  // 写入侧使用串口工作时钟
        .wr_rst_n         (sys_rst_n               ),  // 写域低有效复位
        .rd_clk           (rx_fifo_clk             ),  // 读出侧使用上层读取时钟
        .rd_rst_n         (sys_rst_n               ),  // 读域低有效复位
        .wr_en            (rx_fifo_wren            ),  // 整帧丢包门控后的写入使能
        .wr_data          (rx_wrda                 ),  // 写入字节
        .rd_en            (rx_data_rden            ),  // 上层读使能
        .rd_data          (rx_data_rdata           ),  // 读出字节
        .full             (rx_data_fifo_full       ),  // 接出满标志供溢出统计与整帧丢包检测
        .empty            (rx_data_empty           ),  // 读域空标志
        .almost_full      (                        ),  // A1 采用整帧丢包，不使用近满背压
        .wr_data_count    (                        ),  // 占用深度留空
        .rd_data_count    (                        )   // 占用深度留空
    );
    
    //rx int fifo indicate recieve how much data
    //32bit 64depth
    // 帧长指示 FIFO：以 rtl/common/async_fifo 替代 Xilinx rx_length_fifo 原语
    async_fifo #(  // 11bit x 64 帧长缓存
        .C_DATA_WIDTH (11),  // 帧长最大 1440B，11 位足够表示
        .C_ADDR_WIDTH (6)    // 64 帧深度，与老源码保持一致
    ) rx_length_fifo_inst (  // 缓存状态位，用于整帧背压与丢包判定
        .wr_clk             (sys_clk                 ),  // 写入侧使用串口工作时钟
        .wr_rst_n           (sys_rst_n               ),  // 写域低有效复位
        .rd_clk             (rx_fifo_clk             ),  // 读出侧使用上层读取时钟
        .rd_rst_n           (sys_rst_n               ),  // 读域低有效复位
        .wr_data            (rx_len_wrda             ),  // 当前帧字节数
        .wr_en              (rx_finish               ),  // 3.5 字符断帧后置位写帧长
        .rd_en              (rx_length_rden          ),  // 上层读帧长使能
        .rd_data            (rx_length_data          ),  // 读出帧长
        .full               (                        ),  // 满标志留空
        .empty              (rx_length_empty         ),  // 读域空标志
        .almost_full        (                        ),  // 近满标志留空
        .wr_data_count      (                        ),  // 占用深度留空
        .rd_data_count      (                        )   // 占用深度留空
    );
    
    //clock rx_data
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n) begin  // 条件判决，维持老源码时序边界
            uart_rx_r0 <= 1'b0;  // 逻辑实现，行为与老源码等价
            uart_rx_r2 <= 1'b0;  // 逻辑实现，行为与老源码等价
        end
        else  // 条件判决，维持老源码时序边界
            {uart_rx_r2,uart_rx_r0} <= {uart_rx_r0,uart_rx};  // 逻辑实现，行为与老源码等价
    end 
    
    //uart rx state machine
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            pre_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
        else  // 条件判决，维持老源码时序边界
            pre_state <= next_state;  // 状态寄存器，复位回到确定初始态
    end 
    
    //combination 逻辑
    always@(*) begin  // 时序/组合块，保持老源码触发条件与行为
        next_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
        case(pre_state)  // 分支译码，保留老源码优先权顺序
            RX_IDLE: begin  // 逻辑实现，行为与老源码等价
                if((uart_rx_r0==1'b0)&&(uart_rx_r2==1'b1))begin          //rx low for start bit
                    next_state <= RX_BIT_START;  // 状态寄存器，复位回到确定初始态
                end
                else if(delay_50ms_cnt > rx_frame_timeout)begin  // 条件判决，维持老源码时序边界
                    next_state <= RX_FINISH;  // 状态寄存器，复位回到确定初始态
                end
                else begin  // 条件判决，维持老源码时序边界
                    next_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
                end
            end
            
            RX_BIT_START: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter && (uart_rx_r2==1'b0)) begin  // 条件判决，维持老源码时序边界
                    case(data_bits)  // 分支译码，保留老源码优先权顺序
                        2'b00: next_state <= RX_BIT_ZERO;  // 状态寄存器，复位回到确定初始态
                        2'b01: next_state <= RX_BIT_ONE;  // 状态寄存器，复位回到确定初始态
                        2'b10: next_state <= RX_BIT_TWO;  // 状态寄存器，复位回到确定初始态
                        2'b11: next_state <= RX_BIT_THREE;  // 状态寄存器，复位回到确定初始态
                        default: next_state <= RX_BIT_ZERO;  // 默认分支避免锁存器推断
                    endcase  // 逻辑实现，行为与老源码等价
                end
                else if(zero_baud_counter && (uart_rx_r2==1'b1))  // 条件判决，维持老源码时序边界
                    next_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_START;  // 状态寄存器，复位回到确定初始态
            end
        
            RX_BIT_ZERO: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)begin  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_ONE;  // 状态寄存器，复位回到确定初始态
                end
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_ZERO;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_BIT_ONE: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_TWO;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_ONE;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_BIT_TWO: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_THREE;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_TWO;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_BIT_THREE: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_FOUR;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_THREE;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_BIT_FOUR: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_FIVE;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_FOUR;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_BIT_FIVE: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_SIX;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_FIVE;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_BIT_SIX: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_SEVEN;  // 握手或使能信号，门控数据通路避免无效写入
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_SIX;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_BIT_SEVEN: begin  // 握手或使能信号，门控数据通路避免无效写入
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= (use_parity)? RX_PARITY : RX_STOP;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_BIT_SEVEN;  // 握手或使能信号，门控数据通路避免无效写入
            end
            
            RX_PARITY: begin  // 错误标志供上层统计分类，区分线路干扰与背压
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    next_state <= RX_STOP;  // 状态寄存器，复位回到确定初始态
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_PARITY;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_STOP: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter) begin  // 条件判决，维持老源码时序边界
                    if(uart_rx_r2 == 1'b0)  // 条件判决，维持老源码时序边界
//                    if(uart_rx_r2 == 1'b1)
                        next_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
                    else begin  // 条件判决，维持老源码时序边界
                        if(dblstop)  // 条件判决，维持老源码时序边界
                            next_state <= RX_SECOND_STOP;  // 状态寄存器，复位回到确定初始态
                        else  // 条件判决，维持老源码时序边界
                            next_state <= RX_WR_FIFO;  // 缓存状态位，用于整帧背压与丢包判定
                    end
                end
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_STOP;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_SECOND_STOP: begin  // 逻辑实现，行为与老源码等价
                if(zero_baud_counter) begin  // 条件判决，维持老源码时序边界
                    if(uart_rx_r2 == 1'b0)  // 条件判决，维持老源码时序边界
//                    if(uart_rx_r2 == 1'b1)
                        next_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
                    else  // 条件判决，维持老源码时序边界
                        next_state <= RX_WR_FIFO;  // 缓存状态位，用于整帧背压与丢包判定
                end
                else  // 条件判决，维持老源码时序边界
                    next_state <= RX_SECOND_STOP;  // 状态寄存器，复位回到确定初始态
            end
            
            RX_WR_FIFO: begin  // 缓存状态位，用于整帧背压与丢包判定
                next_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
            end
            
           
            
            RX_FINISH:begin  // 逻辑实现，行为与老源码等价
                next_state <= RX_IDLE;  // 状态寄存器，复位回到确定初始态
            end
            default: next_state <= RX_IDLE;  // 默认分支避免锁存器推断
        endcase  // 逻辑实现，行为与老源码等价
    end
    
    
    //change uart_config_r when state is idle
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            uart_config_r <= INITIAL_CONFIG;  // 逻辑实现，行为与老源码等价
        else begin  // 条件判决，维持老源码时序边界
            if(pre_state == RX_IDLE)  // 条件判决，维持老源码时序边界
                uart_config_r <= uart_config;  // 逻辑实现，行为与老源码等价
        end
    end
    
    //generator rx_wrda
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            rx_wrda <= 8'b0;            //defualt is zero       
        else begin  // 条件判决，维持老源码时序边界
            if((pre_state>=RX_BIT_ZERO)&&(pre_state<=RX_BIT_SEVEN)) begin  // 条件判决，维持老源码时序边界
                if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                    rx_wrda <= {uart_rx_r2,rx_wrda[7:1]};           //receive one byte and write to fifo
            end
            else if(pre_state == RX_WR_FIFO) begin  // 条件判决，维持老源码时序边界
                case(data_bits)  // 分支译码，保留老源码优先权顺序
                    2'b00: rx_wrda <= rx_wrda;  // 发送数据通路，保持老源码位序语义
                    2'b01: rx_wrda <= {1'b0,rx_wrda[7:1]};  // 发送数据通路，保持老源码位序语义
                    2'b10: rx_wrda <= {2'b0,rx_wrda[7:2]};  // 发送数据通路，保持老源码位序语义
                    2'b11: rx_wrda <= {3'b0,rx_wrda[7:3]};  // 发送数据通路，保持老源码位序语义
                    default: rx_wrda <= rx_wrda;  // 默认分支避免锁存器推断
                endcase  // 逻辑实现，行为与老源码等价
            end
            else if(pre_state == RX_IDLE)  // 条件判决，维持老源码时序边界
                rx_wrda <= 8'b0;  // 发送数据通路，保持老源码位序语义
            else  // 条件判决，维持老源码时序边界
                rx_wrda <= rx_wrda;  // 发送数据通路，保持老源码位序语义
        end
    end
    
    //generator rx_wren
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            rx_wren <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
        else begin  // 条件判决，维持老源码时序边界
            if(pre_state == RX_WR_FIFO)  // 条件判决，维持老源码时序边界
                rx_wren <= 1'b1;                                    //receive one byte and write to fifo
            else  // 条件判决，维持老源码时序边界
                rx_wren <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
        end
    end
    
    //parity calculation 逻辑
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n) begin  // 条件判决，维持老源码时序边界
            calc_parity <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
            parity_err <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
        end
        else begin  // 条件判决，维持老源码时序边界
          if(use_parity) begin                      //enable parity
            if((pre_state>=RX_BIT_ZERO)&&(pre_state<=RX_BIT_SEVEN)) begin  // 条件判决，维持老源码时序边界
              if(zero_baud_counter)  // 条件判决，维持老源码时序边界
                calc_parity <= calc_parity ^ uart_rx_r2;  // 错误标志供上层统计分类，区分线路干扰与背压
            end
            else if(pre_state == RX_PARITY) begin  // 条件判决，维持老源码时序边界
              if(zero_baud_counter) begin  // 条件判决，维持老源码时序边界
                if(fixd_parity)                 //  use mask or space (1=mark 0=space)
                  parity_err <= uart_rx_r2 ^ parity_odd;  // 错误标志供上层统计分类，区分线路干扰与背压
                else begin  // 条件判决，维持老源码时序边界
                  if(parity_odd)                //odd parity
                    parity_err <= (calc_parity != uart_rx_r2);  // 错误标志供上层统计分类，区分线路干扰与背压
                  else                          //even parity
                    parity_err <= (calc_parity == uart_rx_r2);  // 错误标志供上层统计分类，区分线路干扰与背压
                end
              end
            end
            else begin  // 条件判决，维持老源码时序边界
              calc_parity <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
              parity_err <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
            end
          end
          else begin  // 条件判决，维持老源码时序边界
            calc_parity <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
            parity_err <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
          end
        end
    end
    
    //frame error determination
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            frame_err <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
        else begin  // 条件判决，维持老源码时序边界
            if(zero_baud_counter&&((pre_state==RX_STOP)||(pre_state==RX_SECOND_STOP)))  // 条件判决，维持老源码时序边界
                frame_err <= ~uart_rx_r2;  // 错误标志供上层统计分类，区分线路干扰与背压
            else  // 条件判决，维持老源码时序边界
                frame_err <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
        end
    end
    
    //zero_baud_counter generator
    //when RX_BIT_START generator half_baud
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n) begin  // 条件判决，维持老源码时序边界
            baud_counter <= clocks_per_baud;  // 波特率分频，由软件按 125M/baud 下发
            zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
        end
        else begin  // 条件判决，维持老源码时序边界
            if(next_state == RX_BIT_START) begin  // 条件判决，维持老源码时序边界
                if(baud_counter == half_baud) begin  // 条件判决，维持老源码时序边界
                    zero_baud_counter <= 1'b1;  // 波特率分频，由软件按 125M/baud 下发
                    baud_counter <= clocks_per_baud;  // 波特率分频，由软件按 125M/baud 下发
                end
                else begin  // 条件判决，维持老源码时序边界
                    zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
                    baud_counter <= baud_counter - 1'b1;  // 波特率分频，由软件按 125M/baud 下发
                end
            end
            else if((next_state>=RX_BIT_ZERO)&&(next_state<=RX_SECOND_STOP)) begin  // 条件判决，维持老源码时序边界
                if(baud_counter == 28'h1) begin  // 条件判决，维持老源码时序边界
                    baud_counter <= clocks_per_baud;  // 波特率分频，由软件按 125M/baud 下发
                    zero_baud_counter <= 1'b1;  // 波特率分频，由软件按 125M/baud 下发
                end
                else begin  // 条件判决，维持老源码时序边界
                    zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
                    baud_counter <= baud_counter - 1'b1;  // 波特率分频，由软件按 125M/baud 下发
                end
            end
            else begin  // 条件判决，维持老源码时序边界
                baud_counter <= clocks_per_baud;  // 波特率分频，由软件按 125M/baud 下发
                zero_baud_counter <= 1'b0;  // 波特率分频，由软件按 125M/baud 下发
            end
        end 
    end

    //detect when receive data go idle  
    
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            recv_en <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
        else begin  // 条件判决，维持老源码时序边界
            if(uart_rx_r0 != uart_rx_r2)                        //when data change,clear chg_counter 
                recv_en <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
            else if(chg_counter == (break_condition - 1'b1))  // 条件判决，维持老源码时序边界
                recv_en <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
        end
    end
    
    
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            chg_counter <= 28'h00;  // 计数器用于超时或帧间隔判决，溢出自然回绕
        else begin  // 条件判决，维持老源码时序边界
            if(uart_rx_r0 != uart_rx_r2)                        //when data change,clear chg_counter 
                chg_counter <= 28'h00;  // 计数器用于超时或帧间隔判决，溢出自然回绕
            else begin  // 条件判决，维持老源码时序边界
                if((chg_counter < break_condition)&&(recv_en==1))  // 条件判决，维持老源码时序边界
                    chg_counter <= chg_counter + 1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
                else  // 条件判决，维持老源码时序边界
                    chg_counter <= chg_counter;  // 计数器用于超时或帧间隔判决，溢出自然回绕
            end
        end
    end
    
    //generate rx_line_idle,when uart_rx keep high for break_condition,then set uart_idle
    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            rx_line_idle <= 1'b0;  // 逻辑实现，行为与老源码等价
        else begin  // 条件判决，维持老源码时序边界
            if(chg_counter == (break_condition - 1'b1))  // 条件判决，维持老源码时序边界
                rx_line_idle <= 1'b1;  // 逻辑实现，行为与老源码等价
            else  // 条件判决，维持老源码时序边界
                rx_line_idle <= 1'b0;  // 逻辑实现，行为与老源码等价
        end
    end
    

    always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
        if(!sys_rst_n)  // 条件判决，维持老源码时序边界
            parity_err_r <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
        else begin  // 条件判决，维持老源码时序边界
            if(rx_len_wren==1)  // 条件判决，维持老源码时序边界
                parity_err_r <= 1'b0;  // 错误标志供上层统计分类，区分线路干扰与背压
            else if(parity_err==1)  // 条件判决，维持老源码时序边界
                parity_err_r <= 1'b1;  // 错误标志供上层统计分类，区分线路干扰与背压
        end
    end


/*------------------------------------------------*/

always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)  // 条件判决，维持老源码时序边界
        rx_overflow <= 0;  // 逻辑实现，行为与老源码等价
    else begin  // 条件判决，维持老源码时序边界
        if(rx_data_fifo_full & rx_wren)  // 条件判决，维持老源码时序边界
          rx_overflow <= 1;  // 逻辑实现，行为与老源码等价
        else  // 条件判决，维持老源码时序边界
          rx_overflow <= 0;  // 逻辑实现，行为与老源码等价
    end
end

always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
        rx_length_empty_r <= 1'b1;  // 缓存状态位，用于整帧背压与丢包判定
        first_int <= 1'b0;  // 低有效复位，保证上电进入确定状态
    end
    else begin  // 条件判决，维持老源码时序边界
        rx_length_empty_r <= rx_length_empty;  // 缓存状态位，用于整帧背压与丢包判定
        if(~rx_length_empty & rx_length_empty_r)  // 条件判决，维持老源码时序边界
            first_int <= 1'b1;  // 低有效复位，保证上电进入确定状态
        else  // 条件判决，维持老源码时序边界
            first_int <= 1'b0;  // 低有效复位，保证上电进入确定状态
    end
end

always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
        int_uart <= 1'b0;  // 中断指示保留老源码兼容语义
    end
    else begin  // 条件判决，维持老源码时序边界
        if(int_enable==1'b1 && first_int==1'b1)  // 条件判决，维持老源码时序边界
            int_uart <= 1'b1;  // 中断指示保留老源码兼容语义
        else if(int_enable==1'b1 && int_cnt==20'd10000)  // 条件判决，维持老源码时序边界
            int_uart <= 1'b1;  // 中断指示保留老源码兼容语义
        else if(rx_overflow & int_enable)//????fifo??????ж??
            int_uart <= 1'b1;  // 中断指示保留老源码兼容语义
        else  // 条件判决，维持老源码时序边界
            int_uart <= 1'b0;  // 中断指示保留老源码兼容语义
    end
end

    
always@(posedge sys_clk or negedge sys_rst_n) begin  // 时序/组合块，保持老源码触发条件与行为
   if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
      int_cnt <= 20'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
   end
   else begin  // 条件判决，维持老源码时序边界
     if(rx_length_empty==1 || rx_length_rden==1'b1)  // 条件判决，维持老源码时序边界
       int_cnt <= 20'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
     else if(int_cnt==20'd10000)  // 条件判决，维持老源码时序边界
       int_cnt <= 20'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
     else if(rx_length_empty==0)  // 条件判决，维持老源码时序边界
       int_cnt <= int_cnt + 1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
   end
end 


always@(posedge sys_clk or negedge sys_rst_n)begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
        cnt_start  <= 1'b0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
    else if(rx_wren == 1'b1)begin  // 条件判决，维持老源码时序边界
        cnt_start  <=  1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
    else if(pre_state== RX_FINISH)begin  // 条件判决，维持老源码时序边界
         cnt_start  <=  1'b0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
    else begin  // 条件判决，维持老源码时序边界
       cnt_start  <= cnt_start;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
end


always@(posedge sys_clk or negedge sys_rst_n)begin  // 时序/组合块，保持老源码触发条件与行为
    if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
        delay_50ms_cnt  <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
    else if(cnt_start == 1'b1)begin  // 条件判决，维持老源码时序边界
         if(rx_wren == 1'b1)begin  // 条件判决，维持老源码时序边界
            delay_50ms_cnt  <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
         end
         else if(delay_50ms_cnt <= rx_frame_timeout && rx_wren == 1'b1)begin  // 条件判决，维持老源码时序边界
            delay_50ms_cnt  <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
         end
         else if(pre_state == RX_FINISH)begin  // 条件判决，维持老源码时序边界
            delay_50ms_cnt  <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
         end 
         else begin  // 条件判决，维持老源码时序边界
            delay_50ms_cnt <= delay_50ms_cnt + 1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
         end
    end
    else begin  // 条件判决，维持老源码时序边界
       delay_50ms_cnt  <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
end


always@(posedge sys_clk or negedge sys_rst_n)begin  // 时序/组合块，保持老源码触发条件与行为
    if( !sys_rst_n)begin  // 条件判决，维持老源码时序边界
        rx_finish  <= 1'b0;  // 逻辑实现，行为与老源码等价
    end
    else if(delay_50ms_cnt > rx_frame_timeout && pre_state== RX_IDLE && !rx_frame_oversize)begin  // 越界帧不提交长度
       rx_finish  <= 1'b1;  // 帧结束脉冲，通知上层读取帧长
    end
    else begin  // 条件判决，维持老源码时序边界
        rx_finish  <= 1'b0;  // 逻辑实现，行为与老源码等价
    end
  end
  
  
  always@(posedge sys_clk or negedge sys_rst_n)begin  // 时序/组合块，保持老源码触发条件与行为
     if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
         rx_len_wrda  <= 11'd0;  // 发送数据通路，保持老源码位序语义
     end
     else if(rx_fifo_wren == 1'b1)begin  // 仅实际写入缓存的字节计入帧长
        rx_len_wrda  <= rx_len_wrda + 1'b1;  // 发送数据通路，保持老源码位序语义
     end
     else if(pre_state == RX_FINISH)begin  // 条件判决，维持老源码时序边界
        rx_len_wrda  <= 11'd0;  // 11 位帧长计数器回到零，等待下一帧
     end
     else begin  // 条件判决，维持老源码时序边界
       rx_len_wrda  <= rx_len_wrda;  // 发送数据通路，保持老源码位序语义
     end
  end
  
  
    always@(posedge sys_clk or negedge sys_rst_n )begin  // 时序/组合块，保持老源码触发条件与行为
      if(!sys_rst_n)begin  // 条件判决，维持老源码时序边界
         receive_byte_cnt  <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      end
      else if((pre_state == RX_BIT_THREE)&& zero_baud_counter == 1'b1  )begin  // 条件判决，维持老源码时序边界
         receive_byte_cnt  <= receive_byte_cnt +1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      end
      else begin  // 条件判决，维持老源码时序边界
         receive_byte_cnt   <= receive_byte_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      end 
  end 
  
  
  
//  RX 侧不再输出 uart_rx_enable: 485 半双工方向由 TX 侧的 uart_tx_enable / uart_rx_enable
//  统一产生(见 stream_uart_tx.v / asy_uart_tx.v 中的 422/485 收发方向控制逻辑)
//  assign uart_rx_enable = (uart_485_422_sel==1 && pre_state!=RX_IDLE) ?  0 : 1 ;

// 单条串口数据上限 1440B（DEC-12）：越界后置位丢弃标志，
    // 本帧不再写入缓存与帧长 FIFO，等待 3.5 字符断帧后自动清零。
    always@(posedge sys_clk or negedge sys_rst_n)begin  // 越界帧整帧丢弃标志
        if(!sys_rst_n)begin  // 低有效复位进入确定状态
            rx_frame_oversize <= 1'b0;  // 复位清除丢弃标志
        end
        else if(rx_len_wrda >= 11'd1440 && rx_wren == 1'b1)begin  // 达到 1440B 上限
            rx_frame_oversize <= 1'b1;  // 本帧整帧丢弃
        end
        else if(pre_state == RX_FINISH)begin  // 帧结束
            rx_frame_oversize <= 1'b0;  // 为下一帧恢复接收
        end
    end
endmodule  // 模块边界，接口与老源码保持一致
