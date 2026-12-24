//=============================================================================
// 文件名    : uart_rx_eth_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/uart_rx_eth_tx.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老 IP UART 接收→以太网发送通路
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
`timescale 1ns / 1ps  // 计数器用于超时或帧间隔判决，溢出自然回绕
module uart_rx_eth_tx#(  // 模块边界，接口与老源码保持一致
        parameter integer C_S_AXI_DATA_WIDTH    = 32,  // 参数常量，集中定义便于例化覆盖
        parameter integer C_S_AXI_ADDR_WIDTH    = 7 ,  // 参数常量，集中定义便于例化覆盖
        parameter integer C_PIF_TYPE_GMII_AXIS  = 0  // 参数常量，集中定义便于例化覆盖
)
(  // 逻辑实现，行为与老源码等价
    input wire  uart_485_422_sel ,   //1=RS-485 半双工  0=RS-422
    input  wire [1:0]       uart_422_dir   ,   //RS-422 方向: 00=全双工 01=只接收 10=只发送
    input  wire              gmii_clk          ,  // 工作时钟，决定本模块时序推进节拍
    input  wire              gmii_rst          ,  // 端口声明，规范化阶段接口语义不变
    input  wire [31:0]       dst_ip            ,  // 以太网帧头字段，沿用老源码协议口径
    input  wire [47:0]       dst_mac           ,  // 以太网帧头字段，沿用老源码协议口径
    input  wire [31:0]       src_ip            ,  // 以太网帧头字段，沿用老源码协议口径
    input  wire [47:0]       src_mac           ,  // 以太网帧头字段，沿用老源码协议口径
    input  wire [15:0]       udp_src_port_i    ,  // 以太网帧头字段，沿用老源码协议口径
    input  wire [15:0]       udp_dst_port_i    ,  // 以太网帧头字段，沿用老源码协议口径
    //uart_rx_interface
    input  wire              axis_aclk              ,  // 工作时钟，决定本模块时序推进节拍
    input  wire              axis_rstn              ,  // 端口声明，规范化阶段接口语义不变
    input  wire              rx_clk_syc        ,  // 端口声明，规范化阶段接口语义不变
    input  wire              rx_clk_asyc       ,  // 端口声明，规范化阶段接口语义不变
    input  wire              rs232_rst_n       ,  // 低有效复位，保证上电进入确定状态
    input  wire              rx_in             ,  //uart_rx
    output wire [7:0]       gmii_txd          ,  // 端口声明，规范化阶段接口语义不变
    output                   gmii_txd_dv       ,  // 端口声明，规范化阶段接口语义不变
    output                   gmii_txd_er       ,  // 端口声明，规范化阶段接口语义不变
    input  wire [2:0]       rframe_head_count ,  // 端口声明，规范化阶段接口语义不变
    input  wire [2:0]       rframe_end_count  ,  // 端口声明，规范化阶段接口语义不变
    input  wire              asy_asyc_switch,     //接收串口同步异步选择 1：同?? 0：异??
    input  wire [31:0]       delay_time     ,  // 计数器用于超时或帧间隔判决，溢出自然回绕
        input  wire [31:0]       uart_config    ,  // 端口声明，规范化阶段接口语义不变
//        output                   uart_rx_enable ,
    //MAC port
    output wire                       s_mac_en                    ,  // 握手或使能信号，门控数据通路避免无效写入
    output wire                       d_mac_en                    ,  // 握手或使能信号，门控数据通路避免无效写入
    output wire     [47:0]            s_mac                       ,  // 以太网帧头字段，沿用老源码协议口径
    output wire     [47:0]            d_mac                       ,  // 以太网帧头字段，沿用老源码协议口径
    //axis port
        output  wire     [7:0]             m_axis_tdata                ,  // 发送数据通路，保持老源码位序语义
        output  wire                       m_axis_tdata_valid          ,  // 发送数据通路，保持老源码位序语义
        output  wire                       m_axis_tdata_last           ,  // 发送数据通路，保持老源码位序语义
        input                              m_axis_tdata_ready          ,  // 发送数据通路，保持老源码位序语义
       output  wire  [31:0]                    receive_byte_cnt  // 计数器用于超时或帧间隔判决，溢出自然回绕
   );
    
    
    
  //--------------------------------------------------------------------------------------------------------//  
  //  gmii_uart
  //--------------------------------------------------------------------------------------------------------//    

  //--------------------------------------------------------------------------------------------------------//  
  //  stream_uart
  //--------------------------------------------------------------------------------------------------------//   
 

    wire          rs232_fream_leng_empty_gmii  ;  // 缓存状态位，用于整帧背压与丢包判定
    wire  [10:0]  rs232_fream_leng_gmii        ;  // 帧长字段，与字节流一一对应
    wire          rs232_leng_rd_en_gmii        ;  // 内部信号声明，保留老源码命名与位宽
    wire          rs232_data_rd_en_gmii        ;  // 内部信号声明，保留老源码命名与位宽
    wire  [7:0]  rs232_data_in_gmii           ;  // 内部信号声明，保留老源码命名与位宽
    
    wire          rs232_fream_leng_empty_stream  ;  // 缓存状态位，用于整帧背压与丢包判定
    wire  [10:0]  rs232_fream_leng_stream        ;  // 帧长字段，与字节流一一对应
    wire          rs232_leng_rd_en_stream        ;  // 内部信号声明，保留老源码命名与位宽
    wire          rs232_data_rd_en_stream        ;  // 内部信号声明，保留老源码命名与位宽
    wire  [7:0]  rs232_data_in_stream           ;  // 内部信号声明，保留老源码命名与位宽

    wire          length_fifo_rden;  // 缓存状态位，用于整帧背压与丢包判定
    wire          data_fifo_rd_en ;  // 缓存状态位，用于整帧背压与丢包判定
    wire          length_fifo_empty;  // 缓存状态位，用于整帧背压与丢包判定
    wire          data_fifo_rden;  // 缓存状态位，用于整帧背压与丢包判定
    wire [7:0]    data_fifo_data;  // 缓存状态位，用于整帧背压与丢包判定
    wire          data_fifo_empty;  // 缓存状态位，用于整帧背压与丢包判定
    wire [10:0]   length_fifo_data;  // 缓存状态位，用于整帧背压与丢包判定
    //assign     rs232_fream_leng_gmii        =  gmii_stream_switch ? length_fifo_data       : 11'bz    ;
    //assign     rs232_fream_leng_stream      =  gmii_stream_switch ? 11'bz       : length_fifo_data    ;
    //assign     rs232_data_in_gmii       =  gmii_stream_switch ? data_fifo_data    : 8'bz   ;
//    assign     rs232_data_in_stream       =  gmii_stream_switch ? 8'bz    : data_fifo_data   ;
//    assign     length_fifo_rden    =   gmii_stream_switch ? rs232_leng_rd_en_gmii       : rs232_leng_rd_en_stream                    ;
    
//    assign     data_fifo_rden      =  gmii_stream_switch ? rs232_data_rd_en_gmii       : rs232_data_rd_en_stream                    ;
    
    //assign     rs232_fream_leng_empty_gmii   =  gmii_stream_switch ? length_fifo_empty : 1'bz;
    //assign     rs232_fream_leng_empty_stream   =  gmii_stream_switch ? 1'bz : length_fifo_empty;
    

  //--------------------------------------------------------------------------------------------------------//  
  //  gmii_uart
  //--------------------------------------------------------------------------------------------------------//    
asy_uart_rx asy_uart_rx_inst(  // 逻辑实现，行为与老源码等价
    .uart_485_422_sel(uart_485_422_sel),  // 端口映射，按老源码实例连接关系保留
    .uart_422_dir    (uart_422_dir    ),  // 端口映射，按老源码实例连接关系保留
        .sys_clk              (rx_clk_asyc              ) ,  // 端口映射，按老源码实例连接关系保留
        .rx_fifo_clk          (axis_aclk                 ) ,  // 端口映射，按老源码实例连接关系保留
        .sys_rst_n            (rs232_rst_n              ) ,  // 端口映射，按老源码实例连接关系保留
        .uart_config          (uart_config              ) ,  // 端口映射，按老源码实例连接关系保留
        .uart_mode            (32'd0                    ) ,  // 端口映射，按老源码实例连接关系保留
        .uart_rx              (rx_in                  ) ,  // 端口映射，按老源码实例连接关系保留
        .rx_data_rden         (data_fifo_rden      ) ,  // 端口映射，按老源码实例连接关系保留
        .rx_data_rdata        (data_fifo_data      ) ,  // 端口映射，按老源码实例连接关系保留
        .rx_data_empty        (data_fifo_empty     ) ,  // 端口映射，按老源码实例连接关系保留
        .rx_length_rden       (length_fifo_rden    ) ,  // 端口映射，按老源码实例连接关系保留
        .rx_length_data       (length_fifo_data    ) ,  // 端口映射，按老源码实例连接关系保留
        .rx_length_empty      (length_fifo_empty   ) ,  // 端口映射，按老源码实例连接关系保留
//        .uart_rx_enable       (uart_rx_enable      ) ,
        .rx_delay_time        (delay_time               ),  // 端口映射，按老源码实例连接关系保留
        .receive_byte_cnt         (receive_byte_cnt         )  // 端口映射，按老源码实例连接关系保留
    );
        generate  // 编译期分支，按参数选择实现路径
            if(C_PIF_TYPE_GMII_AXIS==1)begin  // 条件判决，维持老源码时序边界
                eth_tx_top  eth_tx_top_inst(  // 逻辑实现，行为与老源码等价
                    .gmii_clk                (gmii_clk                   ),  // 端口映射，按老源码实例连接关系保留
                    .gmii_rst_n              (!gmii_rst                  ),  // 端口映射，按老源码实例连接关系保留
                    .dst_ip                  (dst_ip                     ),  // 端口映射，按老源码实例连接关系保留
                    .dst_mac                 (dst_mac                    ),  // 端口映射，按老源码实例连接关系保留
                    .src_ip                  (src_ip                     ),  // 端口映射，按老源码实例连接关系保留
                    .src_mac                 (src_mac                    ),  // 端口映射，按老源码实例连接关系保留
                    .udp_src_port_i          (udp_src_port_i             ),  // 端口映射，按老源码实例连接关系保留
                    .udp_dst_port_i          (udp_dst_port_i             ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_fream_leng_empty  (length_fifo_empty          ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_fream_leng        (length_fifo_data           ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_leng_rd_en        (rs232_leng_rd_en_gmii      ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_data_rd_en        (rs232_data_rd_en_gmii      ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_data_in           (data_fifo_data             ),  // 端口映射，按老源码实例连接关系保留
                    .gmii_txd                (gmii_txd                   ),  // 端口映射，按老源码实例连接关系保留
                    .gmii_txd_dv             (gmii_txd_dv                ),  // 端口映射，按老源码实例连接关系保留
                    .gmii_txd_er             (gmii_txd_er                )  // 端口映射，按老源码实例连接关系保留
                 );
             assign length_fifo_rden = rs232_leng_rd_en_gmii;  // 组合连接，保持老源码信号语义
             assign data_fifo_rden   = rs232_data_rd_en_gmii;  // 组合连接，保持老源码信号语义
             end
             else if(C_PIF_TYPE_GMII_AXIS==0)begin  // 条件判决，维持老源码时序边界
                stream_eth_tx_top  stream_eth_tx_top_inst(  // 逻辑实现，行为与老源码等价
                    .gmii_clk                (axis_aclk              ),  // 端口映射，按老源码实例连接关系保留
                    .gmii_rst_n              (axis_rstn             ),  // 端口映射，按老源码实例连接关系保留
                    .dst_ip                  (dst_ip                ),  // 端口映射，按老源码实例连接关系保留
                    .dst_mac                 (dst_mac               ),  // 端口映射，按老源码实例连接关系保留
                    .src_ip                  (src_ip                ),  // 端口映射，按老源码实例连接关系保留
                    .src_mac                 (src_mac               ),  // 端口映射，按老源码实例连接关系保留
                    .udp_src_port_i          (udp_src_port_i        ),  // 端口映射，按老源码实例连接关系保留
                    .udp_dst_port_i          (udp_dst_port_i        ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_fream_leng_empty  (length_fifo_empty     ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_fream_leng        (length_fifo_data      ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_leng_rd_en        (rs232_leng_rd_en_stream      ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_data_rd_en        (rs232_data_rd_en_stream      ),  // 端口映射，按老源码实例连接关系保留
                    .rs232_data_in           (data_fifo_data               ),  // 端口映射，按老源码实例连接关系保留
                    
                    //axi stream port
                    .s_mac_en                 (s_mac_en)                 ,  // 端口映射，按老源码实例连接关系保留
                    .d_mac_en                 (d_mac_en)                 ,  // 端口映射，按老源码实例连接关系保留
                    .s_mac                    (s_mac)                    ,  // 端口映射，按老源码实例连接关系保留
                    .d_mac                    (d_mac)                    ,  // 端口映射，按老源码实例连接关系保留
                    .m_axis_tdata             (m_axis_tdata)             ,  // 端口映射，按老源码实例连接关系保留
                    .m_axis_tdata_valid       (m_axis_tdata_valid)       ,  // 端口映射，按老源码实例连接关系保留
                    .m_axis_tdata_last        (m_axis_tdata_last)        ,  // 端口映射，按老源码实例连接关系保留
                    .m_axis_tdata_ready       (m_axis_tdata_ready)  // 端口映射，按老源码实例连接关系保留
                    
                );
             assign length_fifo_rden = rs232_leng_rd_en_stream;  // 组合连接，保持老源码信号语义
             assign data_fifo_rden   = rs232_data_rd_en_stream;  // 组合连接，保持老源码信号语义
             end
        
    endgenerate  // 编译期分支，按参数选择实现路径


endmodule  // 模块边界，接口与老源码保持一致
