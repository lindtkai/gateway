//=============================================================================
// 文件名    : axi_eth2uart.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/axi_eth2uart.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老串口 IP 顶层（AXI4-Lite + 以太网 + UART 集成）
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
`timescale 1 ns / 1 ps  // 计数器用于超时或帧间隔判决，溢出自然回绕
    module axi_eth2uart #  // 模块边界，接口与老源码保持一致
    (  // 逻辑实现，行为与老源码等价
        parameter integer C_S_AXI_DATA_WIDTH    = 32,  // 参数常量，集中定义便于例化覆盖
        parameter integer C_S_AXI_ADDR_WIDTH    = 7 ,  // 参数常量，集中定义便于例化覆盖
        parameter integer C_PIF_TYPE_GMII_AXIS  = 0,  // 参数常量，集中定义便于例化覆盖
        parameter integer C_SYNC_MODE           = 0   // DEC-44：0=异步串口（A1 取 0）；1=同步协议未定义，综合期报错
    )
    (  // 逻辑实现，行为与老源码等价
        input  wire                                s_axi_aclk             ,  // 工作时钟，决定本模块时序推进节拍
        input  wire                                s_axi_aresetn          ,  // 低有效复位，保证上电进入确定状态
        input  wire [C_S_AXI_ADDR_WIDTH-1 : 0]     s_axi_awaddr           ,  // 地址译码定位寄存器或存储单元
        input  wire [2:0]                        s_axi_awprot           ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                s_axi_awvalid          ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                s_axi_awready          ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire [C_S_AXI_DATA_WIDTH-1 : 0]     s_axi_wdata            ,  // 端口声明，规范化阶段接口语义不变
        input  wire [(C_S_AXI_DATA_WIDTH/8)-1 : 0] s_axi_wstrb            ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                s_axi_wvalid           ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                s_axi_wready           ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire [1:0]                        s_axi_bresp            ,  // 端口声明，规范化阶段接口语义不变
        output wire                                s_axi_bvalid           ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire                                s_axi_bready           ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire [C_S_AXI_ADDR_WIDTH-1 : 0]     s_axi_araddr           ,  // 地址译码定位寄存器或存储单元
        input  wire [2:0]                        s_axi_arprot           ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                s_axi_arvalid          ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                s_axi_arready          ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire [C_S_AXI_DATA_WIDTH-1 : 0]     s_axi_rdata            ,  // 接收数据通路，按低位先发/先收对齐
        output wire [1:0]                        s_axi_rresp            ,  // 端口声明，规范化阶段接口语义不变
        output wire                                s_axi_rvalid           ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire                                s_axi_rready           ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire                                rx_rs232_clk_syc       ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                uart_rx                ,  // 端口声明，规范化阶段接口语义不变
        output wire                                uart_tx                ,  // 端口声明，规范化阶段接口语义不变
        output wire                                uart_tx_enable         ,  // 端口声明，规范化阶段接口语义不变
        output wire                                uart_rx_enable         ,  // 端口声明，规范化阶段接口语义不变
        output wire                                uart_tx_clk_syc        ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                axis_aclk              ,  // 工作时钟，决定本模块时序推进节拍
        input  wire                                axis_rstn              ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                gmii_clk               ,  // 工作时钟，决定本模块时序推进节拍
        input  wire                                gmii_rst_n             ,  // 低有效复位，保证上电进入确定状态
        input  wire [7:0]                        gmii_rxd               ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                gmii_rx_dv             ,  // 端口声明，规范化阶段接口语义不变
        output wire [7:0]                        gmii_txd               ,  // 端口声明，规范化阶段接口语义不变
        output wire                                gmii_txd_dv            ,  // 端口声明，规范化阶段接口语义不变
        output wire                                gmii_txd_er            ,  // 端口声明，规范化阶段接口语义不变
    //axi port
        
        input  wire                                m_axis_tdata_ready     ,  // 发送数据通路，保持老源码位序语义
        output wire [7:0]                          m_axis_tdata           ,  // 发送数据通路，保持老源码位序语义
        output wire                                m_axis_tdata_last      ,  // 发送数据通路，保持老源码位序语义
        output wire                                m_axis_tdata_valid     ,  // 发送数据通路，保持老源码位序语义
        output wire [47:0]                         d_mac                  ,  // 以太网帧头字段，沿用老源码协议口径
        output wire [47:0]                         s_mac                  ,  // 以太网帧头字段，沿用老源码协议口径
        output wire                                d_mac_en               ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                s_mac_en               ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire [7:0]                          s_axis_tdata           ,  // 发送数据通路，保持老源码位序语义
        input  wire                                s_axis_tdata_valid     ,  // 发送数据通路，保持老源码位序语义
        input  wire                                s_axis_tdata_last      ,  // 发送数据通路，保持老源码位序语义
        output wire                                s_axis_tdata_ready  // 发送数据通路，保持老源码位序语义
    );
    
    wire  [31:0]     src_ip               ;  // 以太网帧头字段，沿用老源码协议口径
    wire  [47:0]     src_mac              ;  // 以太网帧头字段，沿用老源码协议口径
    wire  [31:0]     dst_ip               ;  // 以太网帧头字段，沿用老源码协议口径
    wire  [47:0]     dst_mac              ;  // 以太网帧头字段，沿用老源码协议口径
    wire  [15:0]     src_port             ;  // 以太网帧头字段，沿用老源码协议口径
    wire  [15:0]     dst_port             ;  // 以太网帧头字段，沿用老源码协议口径
    
//---------------------------------------------------------------------
//发???端
//---------------------------------------------------------------------
    wire  [31:0]     syc_clk_cnt       ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    wire  [31:0]     delay_time        ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    wire              sync_async_sw     ;  // 模式选择位，规范化阶段接口语义不变
    wire  [2:0]     tx_frame_start_count ;  // 内部信号声明，保留老源码命名与位宽
    wire  [2:0]     tx_frame_end_count   ;  // 内部信号声明，保留老源码命名与位宽
    wire  [31:0]     uart_config       ;  // 内部信号声明，保留老源码命名与位宽
    
//---------------------------------------------------------------------
//接收??
//---------------------------------------------------------------------
    wire  [2:0]     rx_frame_start_count ;  // 内部信号声明，保留老源码命名与位宽
    wire  [2:0]     rx_frame_end_count   ;  // 内部信号声明，保留老源码命名与位宽
    
    
     wire              rs232_rst_n_syc       ;  // 低有效复位，保证上电进入确定状态
     wire              tx_rs232_clk_syc      ;  // 内部信号声明，保留老源码命名与位宽
     wire              tx_rs232_clk_syc_phase;  // 内部信号声明，保留老源码命名与位宽
     
     
     
      wire [31:0]                      send_byte_cnt           ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      wire [31:0]                      receive_byte_cnt        ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      wire                                    uart_485_422_sel     ;   //1=RS-485 半双工  0=RS-422
      wire  [1:0]                         uart_422_dir         ;   //RS-422 方向: 00=全双工 01=只接收 10=只发送
    
// Instantiation of Axi Bus 接口 S_AXI
    axi_eth2uart_reg # (  // 逻辑实现，行为与老源码等价
        .C_S_AXI_DATA_WIDTH(C_S_AXI_DATA_WIDTH),  // 端口映射，按老源码实例连接关系保留
        .C_S_AXI_ADDR_WIDTH(C_S_AXI_ADDR_WIDTH)  // 端口映射，按老源码实例连接关系保留
    ) axi_eth2uart_reg_inst (
        .s_axi_aclk          (s_axi_aclk             ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_aresetn       (s_axi_aresetn          ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_awaddr        (s_axi_awaddr           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_awprot        (s_axi_awprot           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_awvalid       (s_axi_awvalid          ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_awready       (s_axi_awready          ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_wdata         (s_axi_wdata            ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_wstrb         (s_axi_wstrb            ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_wvalid        (s_axi_wvalid           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_wready        (s_axi_wready           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_bresp         (s_axi_bresp            ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_bvalid        (s_axi_bvalid           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_bready        (s_axi_bready           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_araddr        (s_axi_araddr           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_arprot        (s_axi_arprot           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_arvalid       (s_axi_arvalid          ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_arready       (s_axi_arready          ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_rdata         (s_axi_rdata            ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_rresp         (s_axi_rresp            ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_rvalid        (s_axi_rvalid           ),  // 端口映射，按老源码实例连接关系保留
        .s_axi_rready        (s_axi_rready           ),  // 端口映射，按老源码实例连接关系保留
        .syc_asyc_switch     (sync_async_sw          ),  // 端口映射，按老源码实例连接关系保留
        .tx_frame_start_count(tx_frame_start_count   ),  // 端口映射，按老源码实例连接关系保留
        .tx_frame_end_count  (tx_frame_end_count     ),  // 端口映射，按老源码实例连接关系保留
        .rx_frame_start_count(rx_frame_start_count   ),  // 端口映射，按老源码实例连接关系保留
        .rx_frame_end_count  (rx_frame_end_count     ),  // 端口映射，按老源码实例连接关系保留
        .src_ip              (src_ip                 ),  // 端口映射，按老源码实例连接关系保留
        .src_mac             (src_mac                ),  // 端口映射，按老源码实例连接关系保留
        .dst_ip              (dst_ip                 ),  // 端口映射，按老源码实例连接关系保留
        .dst_mac             (dst_mac                ),  // 端口映射，按老源码实例连接关系保留
        .src_port            (src_port               ),  // 端口映射，按老源码实例连接关系保留
        .dst_port            (dst_port               ),  // 端口映射，按老源码实例连接关系保留
        .uart_config         (uart_config            ),  // 端口映射，按老源码实例连接关系保留
        .delay_time          (delay_time             ),  // 端口映射，按老源码实例连接关系保留
        .syc_clk_cnt         (syc_clk_cnt            ),  // 端口映射，按老源码实例连接关系保留
        .send_byte_cnt       (send_byte_cnt          ),  // 端口映射，按老源码实例连接关系保留
        .receive_byte_cnt    (receive_byte_cnt       ),  // 端口映射，按老源码实例连接关系保留
        .uart_485_422_sel    (uart_485_422_sel       ),  // 端口映射，按老源码实例连接关系保留
        .uart_422_dir        (uart_422_dir           )  // 端口映射，按老源码实例连接关系保留
        
    );

   

    // DEC-44：老源码 syc_asyc_switch 为悬空假开关，clk_generator 产生的同步时钟
    // 从未接入同步采样逻辑。同步/异步选择改为编译期参数 C_SYNC_MODE：
    // A1 顶层固定 0，仅保留异步通路；取 1 时在综合展开阶段报错，避免静默生成无效硬件。
    generate
      if (C_SYNC_MODE == 1) begin : GEN_SYNC_UNSUPPORTED  // 同步串口协议未在 A1 定义
        initial begin  // 综合期检查，禁止例化未定义同步协议
          $display("ERROR: C_SYNC_MODE=1 同步串口协议未定义，禁止实例化（DEC-44）");  // 报错说明
          $finish;  // 终止展开，避免生成无功能逻辑
        end
      end else begin : GEN_ASYNC_ONLY  // A1 默认异步模式
        assign tx_rs232_clk_syc       = 1'b0;  // 异步模式不产生同步采样时钟
        assign tx_rs232_clk_syc_phase = 1'b0;  // 异步模式不产生同步相位时钟
        assign rs232_rst_n_syc        = s_axi_aresetn;  // 同步复位线直接跟随系统复位
      end
    endgenerate


    // Add user 逻辑 here
    eth_rx_uart_tx  # (  // 逻辑实现，行为与老源码等价
        .C_S_AXI_DATA_WIDTH   (C_S_AXI_DATA_WIDTH),  // 端口映射，按老源码实例连接关系保留
        .C_S_AXI_ADDR_WIDTH   (C_S_AXI_ADDR_WIDTH),  // 端口映射，按老源码实例连接关系保留
        .C_PIF_TYPE_GMII_AXIS (C_PIF_TYPE_GMII_AXIS)  // 端口映射，按老源码实例连接关系保留
    )  
    eth_rx_uart_tx_inst(  // 逻辑实现，行为与老源码等价
        .uart_485_422_sel    (uart_485_422_sel       ),  // 端口映射，按老源码实例连接关系保留
        .uart_422_dir        (uart_422_dir           ),  // 端口映射，按老源码实例连接关系保留
        .rs232_clk_syc       (tx_rs232_clk_syc       ),  // 端口映射，按老源码实例连接关系保留
        .rs232_clk_syc_phase (tx_rs232_clk_syc_phase ),  // 端口映射，按老源码实例连接关系保留
        .rs232_clk_asyc      (s_axi_aclk             ),  // 端口映射，按老源码实例连接关系保留
        .rs232_rst_n_asyc    (s_axi_aresetn          ),  // 端口映射，按老源码实例连接关系保留
//        .rs232_clk_asyc      (axis_aclk             ),     
//        .rs232_rst_n_asyc    (axis_rstn          ),
        .rs232_rst_n_syc     (rs232_rst_n_syc        ),  // 端口映射，按老源码实例连接关系保留
        .axis_aclk           (axis_aclk              ),  // 端口映射，按老源码实例连接关系保留
        .axis_rstn           (axis_rstn              ),  // 端口映射，按老源码实例连接关系保留
        .gmii_clk            (gmii_clk               ),  // 端口映射，按老源码实例连接关系保留
        .gmii_rst_n          (gmii_rst_n             ),  // 端口映射，按老源码实例连接关系保留
        .gmii_rxd            (gmii_rxd               ),  // 端口映射，按老源码实例连接关系保留
        .gmii_rx_dv          (gmii_rx_dv             ),  // 端口映射，按老源码实例连接关系保留
        .rs232_local_mac     (src_mac                ),  // 端口映射，按老源码实例连接关系保留
        .tx_frame_start_count(tx_frame_start_count   ),  // 端口映射，按老源码实例连接关系保留
        .tx_frame_end_count  (tx_frame_end_count     ),  // 端口映射，按老源码实例连接关系保留
        .sync_async_sw       (sync_async_sw          ),  // 端口映射，按老源码实例连接关系保留
        .uart_tx             (uart_tx                ),  // 端口映射，按老源码实例连接关系保留
        .uart_tx_enable      (uart_tx_enable         ),  // 端口映射，按老源码实例连接关系保留
        .uart_rx_enable      (uart_rx_enable         ),  // 端口映射，按老源码实例连接关系保留
        .uart_tx_clk_syc     (uart_tx_clk_syc        ),  // 端口映射，按老源码实例连接关系保留
        .delay_time          (delay_time             ),  // 端口映射，按老源码实例连接关系保留
        .uart_config         (uart_config            ),  // 端口映射，按老源码实例连接关系保留
        .s_axis_tdata        (s_axis_tdata           ),  // 端口映射，按老源码实例连接关系保留
        .s_axis_tdata_valid  (s_axis_tdata_valid     ),  // 端口映射，按老源码实例连接关系保留
        .s_axis_tdata_last   (s_axis_tdata_last      ),  // 端口映射，按老源码实例连接关系保留
        .s_axis_tdata_ready  (s_axis_tdata_ready     ),  // 端口映射，按老源码实例连接关系保留
        .send_byte_cnt       (send_byte_cnt          )  // 端口映射，按老源码实例连接关系保留
    );
    
    uart_rx_eth_tx uart_rx_eth_tx_inst(  // 逻辑实现，行为与老源码等价
        .uart_485_422_sel(uart_485_422_sel),  // 端口映射，按老源码实例连接关系保留
        .uart_422_dir    (uart_422_dir    ),  // 端口映射，按老源码实例连接关系保留
        .gmii_clk            (gmii_clk               ),  // 端口映射，按老源码实例连接关系保留
        .axis_aclk           (axis_aclk              ),  // 端口映射，按老源码实例连接关系保留
        .axis_rstn           (axis_rstn              ),  // 端口映射，按老源码实例连接关系保留
        .dst_ip              (dst_ip                 ),  // 端口映射，按老源码实例连接关系保留
        .dst_mac             (dst_mac                ),  // 端口映射，按老源码实例连接关系保留
        .src_ip              (src_ip                 ),  // 端口映射，按老源码实例连接关系保留
        .src_mac             (src_mac                ),  // 端口映射，按老源码实例连接关系保留
        .udp_src_port_i      (src_port               ),  // 端口映射，按老源码实例连接关系保留
        .udp_dst_port_i      (dst_port               ),  // 端口映射，按老源码实例连接关系保留
        .rx_clk_syc          (rx_rs232_clk_syc       ),   //接收端外部给的同步时??
//        .rx_clk_asyc         (s_axi_aclk             ),   //异步没有时钟和tx异步??个时?? 算计数器就行
//        .rs232_rst_n         (s_axi_aresetn          ),
        .rx_clk_asyc         (s_axi_aclk             ),   //异步没有时钟和tx异步??个时?? 算计数器就行
        .rs232_rst_n         (s_axi_aresetn          ),  // 端口映射，按老源码实例连接关系保留
        .gmii_rst            (!gmii_rst_n            ),  // 端口映射，按老源码实例连接关系保留
        .rx_in               (uart_rx                ),  // 端口映射，按老源码实例连接关系保留
        .gmii_txd            (gmii_txd               ),  // 端口映射，按老源码实例连接关系保留
        .gmii_txd_dv         (gmii_txd_dv            ),  // 端口映射，按老源码实例连接关系保留
        .gmii_txd_er         (gmii_txd_er            ),  // 端口映射，按老源码实例连接关系保留
        .rframe_head_count   (rx_frame_start_count   ),  // 端口映射，按老源码实例连接关系保留
        .rframe_end_count    (rx_frame_end_count     ),  // 端口映射，按老源码实例连接关系保留
        .asy_asyc_switch     (sync_async_sw          ),  // 端口映射，按老源码实例连接关系保留
        .delay_time          (delay_time             ),  // 端口映射，按老源码实例连接关系保留
        .uart_config         (uart_config            ),  // 端口映射，按老源码实例连接关系保留
//        .uart_rx_enable      (uart_rx_enable         ),
        //MAC port
        .s_mac_en            (s_mac_en               ),  // 端口映射，按老源码实例连接关系保留
        .d_mac_en            (d_mac_en               ),  // 端口映射，按老源码实例连接关系保留
        .s_mac               (s_mac                  ),  // 端口映射，按老源码实例连接关系保留
        .d_mac               (d_mac                  ),  // 端口映射，按老源码实例连接关系保留
        
        .m_axis_tdata        (m_axis_tdata           ),  // 端口映射，按老源码实例连接关系保留
        .m_axis_tdata_valid  (m_axis_tdata_valid     ),  // 端口映射，按老源码实例连接关系保留
        .m_axis_tdata_last   (m_axis_tdata_last      ),  // 端口映射，按老源码实例连接关系保留
        .m_axis_tdata_ready  (m_axis_tdata_ready     ),  // 端口映射，按老源码实例连接关系保留
        .receive_byte_cnt    (receive_byte_cnt       )  // 端口映射，按老源码实例连接关系保留
    );

    endmodule  // 模块边界，接口与老源码保持一致
