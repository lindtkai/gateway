//=============================================================================
// 文件名    : axi_eth2uart.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/axi_eth2uart.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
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
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
//=============================================================================
【模块设计说明】老串口 IP 顶层：集成 AXI4-Lite 寄存器从接口、GMII 以太网收发与 8 路 UART 通道例化。
本文件为 B 方案逐份移植后的阶段二改动载体：时钟统一到 125M，RS-422 固定全双工（DEC-45），
同步/异步选择由 generate if C_SYNC_MODE 在编译期裁剪（DEC-44），C_SYNC_MODE=1 综合期报错。
AXIS 相关端口为老 IP 兼容保留，A1 仅使用 GMII 通路（DEC-42）。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
`timescale 1 ns / 1 ps
    module axi_eth2uart #
    (
        parameter integer C_S_AXI_DATA_WIDTH    = 32,
        parameter integer C_S_AXI_ADDR_WIDTH    = 7 ,
        parameter integer C_PIF_TYPE_GMII_AXIS  = 0,
        parameter integer C_SYNC_MODE           = 0   // DEC-44：0=异步串口（A1 取 0）；1=同步协议未定义，综合期报错
    )
    (
        input  wire                                 s_axi_aclk        ,
        input  wire                                 s_axi_aresetn     ,
        input  wire  [C_S_AXI_ADDR_WIDTH-1 : 0]     s_axi_awaddr      ,
        input  wire  [2:0]                          s_axi_awprot      ,
        input  wire                                 s_axi_awvalid     ,
        output wire                                 s_axi_awready     ,
        input  wire  [C_S_AXI_DATA_WIDTH-1 : 0]     s_axi_wdata       ,
        input  wire  [(C_S_AXI_DATA_WIDTH/8)-1 : 0] s_axi_wstrb       ,
        input  wire                                 s_axi_wvalid      ,
        output wire                                 s_axi_wready      ,
        output wire  [1:0]                          s_axi_bresp       ,
        output wire                                 s_axi_bvalid      ,
        input  wire                                 s_axi_bready      ,
        input  wire  [C_S_AXI_ADDR_WIDTH-1 : 0]     s_axi_araddr      ,
        input  wire  [2:0]                          s_axi_arprot      ,
        input  wire                                 s_axi_arvalid     ,
        output wire                                 s_axi_arready     ,
        output wire  [C_S_AXI_DATA_WIDTH-1 : 0]     s_axi_rdata       ,
        output wire  [1:0]                          s_axi_rresp       ,
        output wire                                 s_axi_rvalid      ,
        input  wire                                 s_axi_rready      ,
        input  wire                                 rx_rs232_clk_syc  ,
        input  wire                                 uart_rx           ,
        output wire                                 uart_tx           ,
        output wire                                 uart_tx_enable    ,
        output wire                                 uart_rx_enable    ,
        output wire                                 uart_tx_clk_syc   ,
        input  wire                                 axis_aclk         ,
        input  wire                                 axis_rstn         ,
        input  wire                                 gmii_clk          ,
        input  wire                                 gmii_rst_n        ,
        input  wire  [7:0]                          gmii_rxd          ,
        input  wire                                 gmii_rx_dv        ,
        output wire  [7:0]                          gmii_txd          ,
        output wire                                 gmii_txd_dv       ,
        output wire                                 gmii_txd_er       ,
    //axi port

        input  wire                                 m_axis_tdata_ready,
        output wire  [7:0]                          m_axis_tdata      ,
        output wire                                 m_axis_tdata_last ,
        output wire                                 m_axis_tdata_valid,
        output wire  [47:0]                         d_mac             ,
        output wire  [47:0]                         s_mac             ,
        output wire                                 d_mac_en          ,
        output wire                                 s_mac_en          ,
        input  wire  [7:0]                          s_axis_tdata      ,
        input  wire                                 s_axis_tdata_valid,
        input  wire                                 s_axis_tdata_last ,
        output wire                                 s_axis_tdata_ready
    );

    wire [31:0] src_ip  ;
    wire [47:0] src_mac ;
    wire [31:0] dst_ip  ;
    wire [47:0] dst_mac ;
    wire [15:0] src_port;
    wire [15:0] dst_port;

//---------------------------------------------------------------------
//发???端
//---------------------------------------------------------------------
    wire [31:0] syc_clk_cnt         ;
    wire [31:0] delay_time          ;
    wire       sync_async_sw       ;
    wire [2:0]  tx_frame_start_count;
    wire [2:0]  tx_frame_end_count  ;
    wire [31:0] uart_config         ;

//---------------------------------------------------------------------
//接收??
//---------------------------------------------------------------------
    wire [2:0] rx_frame_start_count;
    wire [2:0] rx_frame_end_count  ;

    wire rs232_rst_n_syc       ;
    wire tx_rs232_clk_syc      ;
    wire tx_rs232_clk_syc_phase;

        wire [31:0] send_byte_cnt   ;
        wire [31:0] receive_byte_cnt;
        wire       uart_485_422_sel;   //1=RS-485 半双工  0=RS-422 全双工（DEC-45）

// Instantiation of Axi Bus 接口 S_AXI
    axi_eth2uart_reg # (
        .C_S_AXI_DATA_WIDTH ( C_S_AXI_DATA_WIDTH ),
        .C_S_AXI_ADDR_WIDTH ( C_S_AXI_ADDR_WIDTH )
    ) axi_eth2uart_reg_inst (
        .s_axi_aclk           ( s_axi_aclk           ),
        .s_axi_aresetn        ( s_axi_aresetn        ),
        .s_axi_awaddr         ( s_axi_awaddr         ),
        .s_axi_awprot         ( s_axi_awprot         ),
        .s_axi_awvalid        ( s_axi_awvalid        ),
        .s_axi_awready        ( s_axi_awready        ),
        .s_axi_wdata          ( s_axi_wdata          ),
        .s_axi_wstrb          ( s_axi_wstrb          ),
        .s_axi_wvalid         ( s_axi_wvalid         ),
        .s_axi_wready         ( s_axi_wready         ),
        .s_axi_bresp          ( s_axi_bresp          ),
        .s_axi_bvalid         ( s_axi_bvalid         ),
        .s_axi_bready         ( s_axi_bready         ),
        .s_axi_araddr         ( s_axi_araddr         ),
        .s_axi_arprot         ( s_axi_arprot         ),
        .s_axi_arvalid        ( s_axi_arvalid        ),
        .s_axi_arready        ( s_axi_arready        ),
        .s_axi_rdata          ( s_axi_rdata          ),
        .s_axi_rresp          ( s_axi_rresp          ),
        .s_axi_rvalid         ( s_axi_rvalid         ),
        .s_axi_rready         ( s_axi_rready         ),
        .syc_asyc_switch      ( sync_async_sw        ),
        .tx_frame_start_count ( tx_frame_start_count ),
        .tx_frame_end_count   ( tx_frame_end_count   ),
        .rx_frame_start_count ( rx_frame_start_count ),
        .rx_frame_end_count   ( rx_frame_end_count   ),
        .src_ip               ( src_ip               ),
        .src_mac              ( src_mac              ),
        .dst_ip               ( dst_ip               ),
        .dst_mac              ( dst_mac              ),
        .src_port             ( src_port             ),
        .dst_port             ( dst_port             ),
        .uart_config          ( uart_config          ),
        .delay_time           ( delay_time           ),
        .syc_clk_cnt          ( syc_clk_cnt          ),
        .send_byte_cnt        ( send_byte_cnt        ),
        .receive_byte_cnt     ( receive_byte_cnt     ),
        .uart_485_422_sel     ( uart_485_422_sel     )          // 端口映射：0x58 bit0 模式选择（DEC-45）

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
        assign tx_rs232_clk_syc       = 1'b0;           // 异步模式不产生同步采样时钟
        assign tx_rs232_clk_syc_phase = 1'b0;           // 异步模式不产生同步相位时钟
        assign rs232_rst_n_syc        = s_axi_aresetn;  // 同步复位线直接跟随系统复位
        end
    endgenerate

    // Add user 逻辑 here
    eth_rx_uart_tx  # (
        .C_S_AXI_DATA_WIDTH   ( C_S_AXI_DATA_WIDTH   ),
        .C_S_AXI_ADDR_WIDTH   ( C_S_AXI_ADDR_WIDTH   ),
        .C_PIF_TYPE_GMII_AXIS ( C_PIF_TYPE_GMII_AXIS )
    )
    eth_rx_uart_tx_inst(
        .uart_485_422_sel    (uart_485_422_sel       ),

        .rs232_clk_syc        ( tx_rs232_clk_syc       ),
        .rs232_clk_syc_phase  ( tx_rs232_clk_syc_phase ),
        .rs232_clk_asyc       ( s_axi_aclk             ),
        .rs232_rst_n_asyc     ( s_axi_aresetn          ),
        .rs232_rst_n_syc      ( rs232_rst_n_syc        ),
        .axis_aclk            ( axis_aclk              ),
        .axis_rstn            ( axis_rstn              ),
        .gmii_clk             ( gmii_clk               ),
        .gmii_rst_n           ( gmii_rst_n             ),
        .gmii_rxd             ( gmii_rxd               ),
        .gmii_rx_dv           ( gmii_rx_dv             ),
        .rs232_local_mac      ( src_mac                ),
        .tx_frame_start_count ( tx_frame_start_count   ),
        .tx_frame_end_count   ( tx_frame_end_count     ),
        .sync_async_sw        ( sync_async_sw          ),
        .uart_tx              ( uart_tx                ),
        .uart_tx_enable       ( uart_tx_enable         ),
        .uart_rx_enable       ( uart_rx_enable         ),
        .uart_tx_clk_syc      ( uart_tx_clk_syc        ),
        .delay_time           ( delay_time             ),
        .uart_config          ( uart_config            ),
        .s_axis_tdata         ( s_axis_tdata           ),
        .s_axis_tdata_valid   ( s_axis_tdata_valid     ),
        .s_axis_tdata_last    ( s_axis_tdata_last      ),
        .s_axis_tdata_ready   ( s_axis_tdata_ready     ),
        .send_byte_cnt        ( send_byte_cnt          )
    );

    uart_rx_eth_tx uart_rx_eth_tx_inst(
        .uart_485_422_sel(uart_485_422_sel),

        .gmii_clk       ( gmii_clk         ),
        .axis_aclk      ( axis_aclk        ),
        .axis_rstn      ( axis_rstn        ),
        .dst_ip         ( dst_ip           ),
        .dst_mac        ( dst_mac          ),
        .src_ip         ( src_ip           ),
        .src_mac        ( src_mac          ),
        .udp_src_port_i ( src_port         ),
        .udp_dst_port_i ( dst_port         ),
        .rx_clk_syc     ( rx_rs232_clk_syc ),  //接收端外部给的同步时??
//        .rx_clk_asyc         (s_axi_aclk             ),   //异步没有时钟和tx异步??个时?? 算计数器就行
        .rx_clk_asyc       ( s_axi_aclk           ),  //异步没有时钟和tx异步??个时?? 算计数器就行
        .rs232_rst_n       ( s_axi_aresetn        ),
        .gmii_rst          ( !gmii_rst_n          ),
        .rx_in             ( uart_rx              ),
        .gmii_txd          ( gmii_txd             ),
        .gmii_txd_dv       ( gmii_txd_dv          ),
        .gmii_txd_er       ( gmii_txd_er          ),
        .rframe_head_count ( rx_frame_start_count ),
        .rframe_end_count  ( rx_frame_end_count   ),
        .asy_asyc_switch   ( sync_async_sw        ),
        .delay_time        ( delay_time           ),
        .uart_config       ( uart_config          ),
        //MAC port
        .s_mac_en ( s_mac_en ),
        .d_mac_en ( d_mac_en ),
        .s_mac    ( s_mac    ),
        .d_mac    ( d_mac    ),

        .m_axis_tdata       ( m_axis_tdata       ),
        .m_axis_tdata_valid ( m_axis_tdata_valid ),
        .m_axis_tdata_last  ( m_axis_tdata_last  ),
        .m_axis_tdata_ready ( m_axis_tdata_ready ),
        .receive_byte_cnt   ( receive_byte_cnt   )
    );

    endmodule
