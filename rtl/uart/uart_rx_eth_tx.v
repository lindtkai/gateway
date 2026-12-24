//=============================================================================
// 文件名    : uart_rx_eth_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/uart_rx_eth_tx.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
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
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
//=============================================================================
【模块设计说明】UART 接收 → 以太网发送通路：读取 asy_uart_rx 的字节缓存与帧长缓存，
按 3.5 字符断帧边界组装 UDP/IP 帧并经 eth_tx_top 发送；C_PIF_TYPE_GMII_AXIS 仅保留老 IP 兼容，A1 走 GMII。
单帧上限 1440B、缓存 2048B、整帧丢弃口径与 asy_uart_rx 一致（DEC-12/13/14）。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
`timescale 1ns / 1ps
module uart_rx_eth_tx#(
        parameter integer C_S_AXI_DATA_WIDTH    = 32,
        parameter integer C_S_AXI_ADDR_WIDTH    = 7 ,
        parameter integer C_PIF_TYPE_GMII_AXIS  = 0
)
(
    input  wire         uart_485_422_sel  ,  //1=RS-485 半双工  0=RS-422 全双工（DEC-45）
    input  wire         gmii_clk          ,
    input  wire         gmii_rst          ,
    input  wire  [31:0] dst_ip            ,
    input  wire  [47:0] dst_mac           ,
    input  wire  [31:0] src_ip            ,
    input  wire  [47:0] src_mac           ,
    input  wire  [15:0] udp_src_port_i    ,
    input  wire  [15:0] udp_dst_port_i    ,
    //uart_rx_interface
    input  wire         axis_aclk         ,
    input  wire         axis_rstn         ,
    input  wire         rx_clk_syc        ,
    input  wire         rx_clk_asyc       ,
    input  wire         rs232_rst_n       ,
    input  wire         rx_in             ,  //uart_rx
    output wire  [7:0]  gmii_txd          ,
    output wire         gmii_txd_dv       ,
    output wire         gmii_txd_er       ,
    input  wire  [2:0]  rframe_head_count ,
    input  wire  [2:0]  rframe_end_count  ,
    input  wire         asy_asyc_switch   ,  //接收串口同步异步选择 1：同?? 0：异??
    input  wire  [31:0] delay_time        ,
    input  wire  [31:0] uart_config       ,
    //MAC port
    output wire         s_mac_en          ,
    output wire         d_mac_en          ,
    output wire  [47:0] s_mac             ,
    output wire  [47:0] d_mac             ,
    //axis port
        output wire  [7:0]  m_axis_tdata      ,
        output wire         m_axis_tdata_valid,
        output wire         m_axis_tdata_last ,
        input  wire         m_axis_tdata_ready,
        output wire  [31:0] receive_byte_cnt
    );

    //--------------------------------------------------------------------------------------------------------//
    //  gmii_uart
    //--------------------------------------------------------------------------------------------------------//

    //--------------------------------------------------------------------------------------------------------//
    //  stream_uart
    //--------------------------------------------------------------------------------------------------------//

    wire       rs232_fream_leng_empty_gmii;
    wire [10:0] rs232_fream_leng_gmii      ;
    wire       rs232_leng_rd_en_gmii      ;
    wire       rs232_data_rd_en_gmii      ;
    wire [7:0]  rs232_data_in_gmii         ;

    wire       rs232_fream_leng_empty_stream;
    wire [10:0] rs232_fream_leng_stream      ;
    wire       rs232_leng_rd_en_stream      ;
    wire       rs232_data_rd_en_stream      ;
    wire [7:0]  rs232_data_in_stream         ;

    wire       length_fifo_rden ;
    wire       data_fifo_rd_en  ;
    wire       length_fifo_empty;
    wire       data_fifo_rden   ;
    wire [7:0]  data_fifo_data   ;
    wire       data_fifo_empty  ;
    wire [10:0] length_fifo_data ;

    //--------------------------------------------------------------------------------------------------------//
    //  gmii_uart
    //--------------------------------------------------------------------------------------------------------//
asy_uart_rx asy_uart_rx_inst(
    .uart_485_422_sel ( uart_485_422_sel  ),
    .sys_clk          ( rx_clk_asyc       ) ,
    .rx_fifo_clk      ( axis_aclk         ) ,
    .sys_rst_n        ( rs232_rst_n       ) ,
    .uart_config      ( uart_config       ) ,
    .uart_mode        ( 32'd0             ) ,
    .uart_rx          ( rx_in             ) ,
    .rx_data_rden     ( data_fifo_rden    ) ,
    .rx_data_rdata    ( data_fifo_data    ) ,
    .rx_data_empty    ( data_fifo_empty   ) ,
    .rx_length_rden   ( length_fifo_rden  ) ,
    .rx_length_data   ( length_fifo_data  ) ,
    .rx_length_empty  ( length_fifo_empty ) ,
    .rx_delay_time    ( delay_time        ),
    .receive_byte_cnt ( receive_byte_cnt  )
    );
        generate
            if(C_PIF_TYPE_GMII_AXIS==1)begin
                eth_tx_top  eth_tx_top_inst(
                    .gmii_clk               ( gmii_clk              ),
                    .gmii_rst_n             ( !gmii_rst             ),
                    .dst_ip                 ( dst_ip                ),
                    .dst_mac                ( dst_mac               ),
                    .src_ip                 ( src_ip                ),
                    .src_mac                ( src_mac               ),
                    .udp_src_port_i         ( udp_src_port_i        ),
                    .udp_dst_port_i         ( udp_dst_port_i        ),
                    .rs232_fream_leng_empty ( length_fifo_empty     ),
                    .rs232_fream_leng       ( length_fifo_data      ),
                    .rs232_leng_rd_en       ( rs232_leng_rd_en_gmii ),
                    .rs232_data_rd_en       ( rs232_data_rd_en_gmii ),
                    .rs232_data_in          ( data_fifo_data        ),
                    .gmii_txd               ( gmii_txd              ),
                    .gmii_txd_dv            ( gmii_txd_dv           ),
                    .gmii_txd_er            ( gmii_txd_er           )
                );
            assign length_fifo_rden = rs232_leng_rd_en_gmii;
            assign data_fifo_rden   = rs232_data_rd_en_gmii;
            end
            else if(C_PIF_TYPE_GMII_AXIS==0)begin
                stream_eth_tx_top  stream_eth_tx_top_inst(
                    .gmii_clk               ( axis_aclk               ),
                    .gmii_rst_n             ( axis_rstn               ),
                    .dst_ip                 ( dst_ip                  ),
                    .dst_mac                ( dst_mac                 ),
                    .src_ip                 ( src_ip                  ),
                    .src_mac                ( src_mac                 ),
                    .udp_src_port_i         ( udp_src_port_i          ),
                    .udp_dst_port_i         ( udp_dst_port_i          ),
                    .rs232_fream_leng_empty ( length_fifo_empty       ),
                    .rs232_fream_leng       ( length_fifo_data        ),
                    .rs232_leng_rd_en       ( rs232_leng_rd_en_stream ),
                    .rs232_data_rd_en       ( rs232_data_rd_en_stream ),
                    .rs232_data_in          ( data_fifo_data          ),

                    //axi stream port
                    .s_mac_en           ( s_mac_en           )                 ,
                    .d_mac_en           ( d_mac_en           )                 ,
                    .s_mac              ( s_mac              )                    ,
                    .d_mac              ( d_mac              )                    ,
                    .m_axis_tdata       ( m_axis_tdata       )             ,
                    .m_axis_tdata_valid ( m_axis_tdata_valid )       ,
                    .m_axis_tdata_last  ( m_axis_tdata_last  )        ,
                    .m_axis_tdata_ready ( m_axis_tdata_ready )

                );
            assign length_fifo_rden = rs232_leng_rd_en_stream;
            assign data_fifo_rden   = rs232_data_rd_en_stream;
            end

    endgenerate

endmodule
