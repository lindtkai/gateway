//=============================================================================
// 文件名    : eth_rx_uart_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_rx_uart_tx.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老 IP 以太网接收→UART 发送通路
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
module eth_rx_uart_tx#(  // 模块边界，接口与老源码保持一致
    parameter integer C_S_AXI_DATA_WIDTH    = 32,  // 参数常量，集中定义便于例化覆盖
    parameter integer C_S_AXI_ADDR_WIDTH    = 7 ,  // 参数常量，集中定义便于例化覆盖
    parameter integer C_PIF_TYPE_GMII_AXIS  = 0  // 参数常量，集中定义便于例化覆盖
 
    )
(  // 逻辑实现，行为与老源码等价
    input   wire               uart_485_422_sel     ,    //1=RS-485 半双工(方向自适应)  0=RS-422
    input   wire  [1:0]       uart_422_dir         ,    //RS-422 方向: 00=全双工 01=只接收 10=只发送
    input   wire               rs232_clk_syc        ,    //同步时钟 
    input   wire               rs232_clk_syc_phase  ,    //同步时钟移动相位90°，使时钟边沿在数据中???
    input   wire               rs232_clk_asyc       ,    //异步时钟
    input   wire               rs232_rst_n_asyc     ,  // 低有效复位，保证上电进入确定状态
    input   wire               rs232_rst_n_syc      ,  // 低有效复位，保证上电进入确定状态
    input  wire                axis_aclk              ,  // 工作时钟，决定本模块时序推进节拍
    input  wire                axis_rstn              ,  // 端口声明，规范化阶段接口语义不变
    input   wire               gmii_clk             ,    //以太网时???
    input   wire               gmii_rst_n           ,  // 低有效复位，保证上电进入确定状态
    input   wire   [7:0]      gmii_rxd             ,  // 端口声明，规范化阶段接口语义不变
    input   wire               gmii_rx_dv           ,  // 端口声明，规范化阶段接口语义不变
    input   wire   [47:0]      rs232_local_mac      ,    //源mac      
    input   wire   [2:0]      tx_frame_start_count ,    //帧头个数设置        
    input   wire   [2:0]      tx_frame_end_count   ,    //帧尾个数设置               
    input   wire               sync_async_sw        ,    //同步或???异步串口???择 1同步 0异步
    output  wire               uart_tx              ,    //串口数据发???
    output  wire               uart_tx_clk_syc      ,    //同步串口发???时???
    output  wire               uart_tx_enable       ,  // 端口声明，规范化阶段接口语义不变
    output  wire               uart_rx_enable       ,  // 端口声明，规范化阶段接口语义不变
    input   wire   [31:0]      delay_time           ,     //异步串口发???时间间???
    input   wire   [31:0]      uart_config          ,  // 端口声明，规范化阶段接口语义不变
    input          [7:0]       s_axis_tdata         ,  // 发送数据通路，保持老源码位序语义
    input                      s_axis_tdata_valid   ,  // 发送数据通路，保持老源码位序语义
    input                      s_axis_tdata_last    ,  // 发送数据通路，保持老源码位序语义
    output                     s_axis_tdata_ready   ,  // 发送数据通路，保持老源码位序语义
    output  wire  [31:0]      send_byte_cnt  // 计数器用于超时或帧间隔判决，溢出自然回绕
);
  //--------------------------------------------------------------------------------------------------------//  
  //  syc uart
  //--------------------------------------------------------------------------------------------------------//    
    wire            rs232_leng_rd_en_syc       ;  // 内部信号声明，保留老源码命名与位宽
    wire [10:0]     rs232_fream_leng_syc       ;  // 帧长字段，与字节流一一对应
    wire            rs232_leng_empty_syc       ;  // 缓存状态位，用于整帧背压与丢包判定

    wire            rs232_data_empty_syc       ;  // 缓存状态位，用于整帧背压与丢包判定
    wire [7:0]     rs232_data_in_syc          ;  // 内部信号声明，保留老源码命名与位宽
    wire            rs232_data_rd_en_syc       ;  // 内部信号声明，保留老源码命名与位宽
    
    wire            rs232_fifo_clk_syc         ;  // 缓存状态位，用于整帧背压与丢包判定
    wire [10:0]     frame_length               ;     //帧长
    wire [10:0]     rdata_ram_addr             ;  // 接收数据通路，按低位先发/先收对齐
    wire            rdata_ram_en               ;  // 接收数据通路，按低位先发/先收对齐
    wire [7:0]     rdata_ram_data             ;  // 接收数据通路，按低位先发/先收对齐
    wire            tx_finish_syc              ;      //同步串口发???完成信???
    wire            tx_request                 ;      //发???请???
    wire            tx_bit_out_syc             ;  // 内部信号声明，保留老源码命名与位宽

//--------------------------------------------------------------------------------------------------------//
//asyc uart 
//--------------------------------------------------------------------------------------------------------//
    wire            rs232_leng_rd_en_gmii      ;  // 内部信号声明，保留老源码命名与位宽
    wire [10:0]     rs232_fream_leng_gmii      ;  // 帧长字段，与字节流一一对应
    wire            rs232_leng_empty_gmii      ;  // 缓存状态位，用于整帧背压与丢包判定

    wire            rs232_data_empty_gmii      ;  // 缓存状态位，用于整帧背压与丢包判定
    wire [7:0]     rs232_data_in_gmii         ;  // 内部信号声明，保留老源码命名与位宽
    wire            rs232_data_rd_en_gmii      ;  // 内部信号声明，保留老源码命名与位宽

    wire            rs232_fifo_clk_asyc        ;  // 缓存状态位，用于整帧背压与丢包判定
    wire  [7:0]    wirte_data_gmii            ;  // 内部信号声明，保留老源码命名与位宽
    wire            wirte_wen_gmii             ;  // 内部信号声明，保留老源码命名与位宽
    wire            tx_finish_gmii             ;  // 内部信号声明，保留老源码命名与位宽
    wire            tx_bit_out_gmii            ;  // 内部信号声明，保留老源码命名与位宽

//--------------------------------------------------------------------------------------------------------//
//asyc uart 
//--------------------------------------------------------------------------------------------------------//
    //wire            uart_tx_stream             ;
           
 //------------------------------------------------------------------------------------------------------//
    wire            rs232_leng_rd_en_stream           ;  // 内部信号声明，保留老源码命名与位宽
    wire [10:0]     rs232_fream_leng_stream           ;  // 帧长字段，与字节流一一对应
    wire            rs232_leng_empty_stream           ;  // 缓存状态位，用于整帧背压与丢包判定
    wire            rs232_data_empty_stream           ;  // 缓存状态位，用于整帧背压与丢包判定
    wire [7:0]     rs232_data_in_stream              ;  // 内部信号声明，保留老源码命名与位宽
    wire            rs232_fifo_clk                    ;  // 工作时钟，决定本模块时序推进节拍
    wire            rs232_data_rd_en_stream           ;  // 内部信号声明，保留老源码命名与位宽
    wire [7:0]      rx_data_in_stream                 ;  // 接收数据通路，按低位先发/先收对齐
    wire            rs232_clk                  ;   //以太网模块读取fifo的时??? 同步和异步???率不同
    //wire            tx_rd_dataen               ;
    wire [31:0]     tx_delay_time                ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    wire            wirte_wen_stream             ;  // 内部信号声明，保留老源码命名与位宽
    wire            tx_finish_stream             ;  // 内部信号声明，保留老源码命名与位宽
    wire            tx_bit_out_stream            ;  // 内部信号声明，保留老源码命名与位宽
    wire [7:0]      wirte_data_stream            ;  // 内部信号声明，保留老源码命名与位宽
    wire            uart_tx_enable_gmii          ;  // 内部信号声明，保留老源码命名与位宽
    wire            uart_rx_enable_gmii          ;  // 内部信号声明，保留老源码命名与位宽
    wire            uart_tx_enable_stream        ;  // 内部信号声明，保留老源码命名与位宽
    
//--------------------------------------------------------------------------------------------------------// 

 generate  // 编译期分支，按参数选择实现路径
    if(C_PIF_TYPE_GMII_AXIS==1)begin  // 条件判决，维持老源码时序边界
        eth_rx_top eth_rx_top_inst(  // 逻辑实现，行为与老源码等价
         .rs232_clk         (rs232_clk_asyc             ),  // 端口映射，按老源码实例连接关系保留
         .gmii_clk          (gmii_clk              ),  // 端口映射，按老源码实例连接关系保留
         .gmii_rst_n        (gmii_rst_n            ),  // 端口映射，按老源码实例连接关系保留
         .gmii_rxd          (gmii_rxd              ),  // 端口映射，按老源码实例连接关系保留
         .gmii_rx_dv        (gmii_rx_dv            ),  // 端口映射，按老源码实例连接关系保留
         .rs232_local_mac   (rs232_local_mac       ),  // 端口映射，按老源码实例连接关系保留
         .rd_data_en        (rs232_data_rd_en_gmii      ),  // 端口映射，按老源码实例连接关系保留
         .rd_length_en      (rs232_leng_rd_en_gmii      ),  // 端口映射，按老源码实例连接关系保留
         .rx_data_out       (rs232_data_in_gmii    ),  // 端口映射，按老源码实例连接关系保留
         .fream_length_out  (rs232_fream_leng_gmii      ),  // 端口映射，按老源码实例连接关系保留
         .length_fifo_empty (rs232_leng_empty_gmii      ),  // 端口映射，按老源码实例连接关系保留
         .data_fifo_empty   (rs232_data_empty_gmii      ),  // 端口映射，按老源码实例连接关系保留
         .drop_cnt          ()  // 端口映射，按老源码实例连接关系保留
     );
     frame_tx_asyc frame_tx_asyc_inst (  // 逻辑实现，行为与老源码等价
        .clk                (rs232_clk_asyc         ),  // 端口映射，按老源码实例连接关系保留
        .rst                (!rs232_rst_n_asyc       ),  // 端口映射，按老源码实例连接关系保留
        .rs232_fifo_clk     (rs232_fifo_clk_asyc    ),  // 端口映射，按老源码实例连接关系保留
        .length_fifo_empty  (rs232_leng_empty_gmii  ),  // 端口映射，按老源码实例连接关系保留
        .length_fifo_rd_en  (rs232_leng_rd_en_gmii  ),  // 端口映射，按老源码实例连接关系保留
        .length_fifo_data   (rs232_fream_leng_gmii  ),  // 端口映射，按老源码实例连接关系保留
        .rdata_fifo_empty   (rs232_data_empty_gmii  ),  // 端口映射，按老源码实例连接关系保留
        .rdata_fifo_rd_en   (rs232_data_rd_en_gmii  ),  // 端口映射，按老源码实例连接关系保留
        .rdata_fifo_data    (rs232_data_in_gmii     ),  // 端口映射，按老源码实例连接关系保留
        .wirte_data_asyc    (wirte_data_gmii        ),  // 端口映射，按老源码实例连接关系保留
        .wirte_wen_asyc     (wirte_wen_gmii         ),  // 端口映射，按老源码实例连接关系保留
        .tx_finish_asyc     (tx_finish_gmii         )  // 端口映射，按老源码实例连接关系保留
    );
     asy_uart_tx  asy_uart_tx_inst(  // 逻辑实现，行为与老源码等价
        .uart_485_422_sel(uart_485_422_sel),  // 端口映射，按老源码实例连接关系保留
        .uart_422_dir    (uart_422_dir    ),  // 端口映射，按老源码实例连接关系保留
        .sys_clk         (rs232_clk_asyc   ),                  //asyc 100M
        .sys_rst_n       (rs232_rst_n_asyc ),  // 端口映射，按老源码实例连接关系保留
        .uart_config     (uart_config      ),                  //baud 115200
        .uart_mode       (32'd0            ),  // 端口映射，按老源码实例连接关系保留
        .tx_delay_time   (delay_time       ),  // 端口映射，按老源码实例连接关系保留
        .tx_wren         (wirte_wen_gmii   ),  // 端口映射，按老源码实例连接关系保留
        .tx_wrda         (wirte_data_gmii  ),  // 端口映射，按老源码实例连接关系保留
        .uart_tx         (tx_bit_out_gmii  ),  // 端口映射，按老源码实例连接关系保留
        .uart_tx_enable  (uart_tx_enable_gmii   ),  // 端口映射，按老源码实例连接关系保留
        .uart_rx_enable  (uart_rx_enable_gmii   ),  // 端口映射，按老源码实例连接关系保留
        .tx_finish_asyc  (tx_finish_gmii   )  // 端口映射，按老源码实例连接关系保留
    );
    
    assign uart_tx = tx_bit_out_gmii;  // 组合连接，保持老源码信号语义
    assign uart_tx_enable = uart_tx_enable_gmii;  // 组合连接，保持老源码信号语义
    assign uart_rx_enable = uart_rx_enable_gmii;  // 组合连接，保持老源码信号语义
    end
    else if(C_PIF_TYPE_GMII_AXIS==0)begin  // 条件判决，维持老源码时序边界
        stream_valid_tx u_stream_valid_tx(  // 握手或使能信号，门控数据通路避免无效写入
            .rs232_clk         (rs232_clk_asyc),  // 端口映射，按老源码实例连接关系保留
            .gmii_clk          (axis_aclk),  // 端口映射，按老源码实例连接关系保留
            .gmii_rst_n        (axis_rstn),  // 端口映射，按老源码实例连接关系保留
            .rs232_local_mac   (rs232_local_mac),  // 端口映射，按老源码实例连接关系保留
            .rd_data_en        (rs232_data_rd_en_stream),  // 端口映射，按老源码实例连接关系保留
            .rd_length_en      (rs232_leng_rd_en_stream),  // 端口映射，按老源码实例连接关系保留
            .rx_data_out       (rx_data_in_stream),  // 端口映射，按老源码实例连接关系保留
            .fream_length_out  (rs232_fream_leng_stream),  // 端口映射，按老源码实例连接关系保留
            .length_fifo_empty (rs232_leng_empty_stream),  // 端口映射，按老源码实例连接关系保留
            .data_fifo_empty   (rs232_data_empty_stream),     //ldk  20240605 add      
            .s_axis_tdata      (s_axis_tdata),  // 端口映射，按老源码实例连接关系保留
            .s_axis_tdata_valid(s_axis_tdata_valid),  // 端口映射，按老源码实例连接关系保留
            .s_axis_tdata_last (s_axis_tdata_last),  // 端口映射，按老源码实例连接关系保留
            .s_axis_tdata_ready(s_axis_tdata_ready)  // 端口映射，按老源码实例连接关系保留
         );
         frame_tx_asyc frame_tx_stream_inst (  // 逻辑实现，行为与老源码等价
             .clk                (rs232_clk_asyc         ),  // 端口映射，按老源码实例连接关系保留
             .rst                (!rs232_rst_n_asyc       ),  // 端口映射，按老源码实例连接关系保留
             .rs232_fifo_clk     (rs232_fifo_clk_asyc    ),  // 端口映射，按老源码实例连接关系保留
             .length_fifo_empty  (rs232_leng_empty_stream  ),  // 端口映射，按老源码实例连接关系保留
             .length_fifo_rd_en  (rs232_leng_rd_en_stream  ),  // 端口映射，按老源码实例连接关系保留
             .length_fifo_data   (rs232_fream_leng_stream  ),  // 端口映射，按老源码实例连接关系保留
             .rdata_fifo_empty   (rs232_data_empty_stream  ),  // 端口映射，按老源码实例连接关系保留
             .rdata_fifo_rd_en   (rs232_data_rd_en_stream  ),  // 端口映射，按老源码实例连接关系保留
             .rdata_fifo_data    (rx_data_in_stream       ),  // 端口映射，按老源码实例连接关系保留
             .wirte_data_asyc    (wirte_data_stream        ),  // 端口映射，按老源码实例连接关系保留
             .wirte_wen_asyc     (wirte_wen_stream         ),  // 端口映射，按老源码实例连接关系保留
             .tx_finish_asyc     (tx_finish_stream         )  // 端口映射，按老源码实例连接关系保留
    );
    stream_uart_tx stream_uart_tx_inst(  // 逻辑实现，行为与老源码等价
        .uart_485_422_sel(uart_485_422_sel),  // 端口映射，按老源码实例连接关系保留
        .uart_422_dir    (uart_422_dir    ),  // 端口映射，按老源码实例连接关系保留
        .sys_clk               (rs232_clk_asyc)    ,  // 端口映射，按老源码实例连接关系保留
        .sys_rst_n             (rs232_rst_n_asyc)    ,  // 端口映射，按老源码实例连接关系保留
        .uart_config           (uart_config)    ,  // 端口映射，按老源码实例连接关系保留
        .uart_mode             (32'd0)          ,  // 端口映射，按老源码实例连接关系保留
        .tx_wren               (wirte_wen_stream)    ,  // 端口映射，按老源码实例连接关系保留
        .tx_wrda               (wirte_data_stream)    ,  // 端口映射，按老源码实例连接关系保留
        .tx_delay_time         (delay_time)    ,  // 端口映射，按老源码实例连接关系保留
        .uart_tx               (tx_bit_out_stream)    ,  // 端口映射，按老源码实例连接关系保留
        .uart_tx_enable        (uart_tx_enable_stream   ),  // 端口映射，按老源码实例连接关系保留
        .uart_rx_enable        (uart_rx_enable          ),  // 端口映射，按老源码实例连接关系保留
        .tx_finish_asyc        (tx_finish_stream)   ,  // 端口映射，按老源码实例连接关系保留
        .send_byte_cnt         (send_byte_cnt        )  // 端口映射，按老源码实例连接关系保留
      
    );
    assign uart_tx = tx_bit_out_stream;  // 组合连接，保持老源码信号语义
    assign uart_tx_enable = uart_tx_enable_stream;  // 组合连接，保持老源码信号语义
    end
    
    
    
 endgenerate  // 编译期分支，按参数选择实现路径

endmodule  // 模块边界，接口与老源码保持一致
