//=============================================================================
// 文件名    : eth_rx_uart_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_rx_uart_tx.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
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
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
//=============================================================================
【模块设计说明】以太网接收 → UART 发送通路：解析以太网帧载荷后写入 UART 发送 FIFO，由 asy_uart_tx 逐字节发出。
C_PIF_TYPE_GMII_AXIS 为老 IP 接口选择参数，A1 仅保留 GMII 通路（DEC-42）；
uart_485_422_sel=1 时按 RS-485 半双工自动方向，=0 时 RS-422 固定全双工（DEC-45）。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
module eth_rx_uart_tx#(
    parameter integer C_S_AXI_DATA_WIDTH    = 32,
    parameter integer C_S_AXI_ADDR_WIDTH    = 7 ,
    parameter integer C_PIF_TYPE_GMII_AXIS  = 0

    )
(
    input  wire         uart_485_422_sel    ,  //1=RS-485 半双工(方向自适应)  0=RS-422 全双工（DEC-45）
    input  wire         rs232_clk_syc       ,  //同步时钟
    input  wire         rs232_clk_syc_phase ,  //同步时钟移动相位90°，使时钟边沿在数据中???
    input  wire         rs232_clk_asyc      ,  //异步时钟
    input  wire         rs232_rst_n_asyc    ,
    input  wire         rs232_rst_n_syc     ,
    input  wire         axis_aclk           ,
    input  wire         axis_rstn           ,
    input  wire         gmii_clk            ,  //以太网时???
    input  wire         gmii_rst_n          ,
    input  wire  [7:0]  gmii_rxd            ,
    input  wire         gmii_rx_dv          ,
    input  wire  [47:0] rs232_local_mac     ,  //源mac
    input  wire  [2:0]  tx_frame_start_count,  //帧头个数设置
    input  wire  [2:0]  tx_frame_end_count  ,  //帧尾个数设置
    input  wire         sync_async_sw       ,  //同步或???异步串口???择 1同步 0异步
    output wire         uart_tx             ,  //串口数据发???
    output wire         uart_tx_clk_syc     ,  //同步串口发???时???
    output wire         uart_tx_enable      ,
    output wire         uart_rx_enable      ,
    input  wire  [31:0] delay_time          ,  //异步串口发???时间间???
    input  wire  [31:0] uart_config         ,
    input  wire  [7:0]  s_axis_tdata        ,
    input  wire         s_axis_tdata_valid  ,
    input  wire         s_axis_tdata_last   ,
    output wire         s_axis_tdata_ready  ,
    output wire  [31:0] send_byte_cnt
);
    //--------------------------------------------------------------------------------------------------------//
    //  syc uart
    //--------------------------------------------------------------------------------------------------------//
    wire       rs232_leng_rd_en_syc;
    wire [10:0] rs232_fream_leng_syc;
    wire       rs232_leng_empty_syc;

    wire      rs232_data_empty_syc;
    wire [7:0] rs232_data_in_syc   ;
    wire      rs232_data_rd_en_syc;

    wire       rs232_fifo_clk_syc;
    wire [10:0] frame_length      ;  //帧长
    wire [10:0] rdata_ram_addr    ;
    wire       rdata_ram_en      ;
    wire [7:0]  rdata_ram_data    ;
    wire       tx_finish_syc     ;   //同步串口发???完成信???
    wire       tx_request        ;   //发???请???
    wire       tx_bit_out_syc    ;

    //--------------------------------------------------------------------------------------------------------//
    //asyc uart
    //--------------------------------------------------------------------------------------------------------//
    wire       rs232_leng_rd_en_gmii;
    wire [10:0] rs232_fream_leng_gmii;
    wire       rs232_leng_empty_gmii;

    wire      rs232_data_empty_gmii;
    wire [7:0] rs232_data_in_gmii   ;
    wire      rs232_data_rd_en_gmii;

    wire      rs232_fifo_clk_asyc;
    wire [7:0] wirte_data_gmii    ;
    wire      wirte_wen_gmii     ;
    wire      tx_finish_gmii     ;
    wire      tx_bit_out_gmii    ;

    //--------------------------------------------------------------------------------------------------------//
    //asyc uart
    //--------------------------------------------------------------------------------------------------------//

    //------------------------------------------------------------------------------------------------------//
    wire       rs232_leng_rd_en_stream;
    wire [10:0] rs232_fream_leng_stream;
    wire       rs232_leng_empty_stream;
    wire       rs232_data_empty_stream;
    wire [7:0]  rs232_data_in_stream   ;
    wire       rs232_fifo_clk         ;
    wire       rs232_data_rd_en_stream;
    wire [7:0]  rx_data_in_stream      ;
    wire       rs232_clk              ;   //以太网模块读取fifo的时??? 同步和异步???率不同
    wire [31:0] tx_delay_time          ;
    wire       wirte_wen_stream       ;
    wire       tx_finish_stream       ;
    wire       tx_bit_out_stream      ;
    wire [7:0]  wirte_data_stream      ;
    wire       uart_tx_enable_gmii    ;
    wire       uart_rx_enable_gmii    ;
    wire       uart_tx_enable_stream  ;

    //--------------------------------------------------------------------------------------------------------//

generate
    if(C_PIF_TYPE_GMII_AXIS==1)begin
        eth_rx_top eth_rx_top_inst(
        .rs232_clk         ( rs232_clk_asyc        ),
        .gmii_clk          ( gmii_clk              ),
        .gmii_rst_n        ( gmii_rst_n            ),
        .gmii_rxd          ( gmii_rxd              ),
        .gmii_rx_dv        ( gmii_rx_dv            ),
        .rs232_local_mac   ( rs232_local_mac       ),
        .rd_data_en        ( rs232_data_rd_en_gmii ),
        .rd_length_en      ( rs232_leng_rd_en_gmii ),
        .rx_data_out       ( rs232_data_in_gmii    ),
        .fream_length_out  ( rs232_fream_leng_gmii ),
        .length_fifo_empty ( rs232_leng_empty_gmii ),
        .data_fifo_empty   ( rs232_data_empty_gmii ),
        .drop_cnt          (                       )
    );
    frame_tx_asyc frame_tx_asyc_inst (
        .clk               ( rs232_clk_asyc        ),
        .rst               ( !rs232_rst_n_asyc     ),
        .rs232_fifo_clk    ( rs232_fifo_clk_asyc   ),
        .length_fifo_empty ( rs232_leng_empty_gmii ),
        .length_fifo_rd_en ( rs232_leng_rd_en_gmii ),
        .length_fifo_data  ( rs232_fream_leng_gmii ),
        .rdata_fifo_empty  ( rs232_data_empty_gmii ),
        .rdata_fifo_rd_en  ( rs232_data_rd_en_gmii ),
        .rdata_fifo_data   ( rs232_data_in_gmii    ),
        .wirte_data_asyc   ( wirte_data_gmii       ),
        .wirte_wen_asyc    ( wirte_wen_gmii        ),
        .tx_finish_asyc    ( tx_finish_gmii        )
    );
    asy_uart_tx  asy_uart_tx_inst(
        .uart_485_422_sel ( uart_485_422_sel    ),
        .sys_clk          ( rs232_clk_asyc      ),  //asyc 100M
        .sys_rst_n        ( rs232_rst_n_asyc    ),
        .uart_config      ( uart_config         ),  //baud 115200
        .uart_mode        ( 32'd0               ),
        .tx_delay_time    ( delay_time          ),
        .tx_wren          ( wirte_wen_gmii      ),
        .tx_wrda          ( wirte_data_gmii     ),
        .uart_tx          ( tx_bit_out_gmii     ),
        .uart_tx_enable   ( uart_tx_enable_gmii ),
        .uart_rx_enable   ( uart_rx_enable_gmii ),
        .tx_finish_asyc   ( tx_finish_gmii      )
    );

    assign uart_tx        = tx_bit_out_gmii;
    assign uart_tx_enable = uart_tx_enable_gmii;
    assign uart_rx_enable = uart_rx_enable_gmii;
    end
    else if(C_PIF_TYPE_GMII_AXIS==0)begin
        stream_valid_tx u_stream_valid_tx(
            .rs232_clk          ( rs232_clk_asyc          ),
            .gmii_clk           ( axis_aclk               ),
            .gmii_rst_n         ( axis_rstn               ),
            .rs232_local_mac    ( rs232_local_mac         ),
            .rd_data_en         ( rs232_data_rd_en_stream ),
            .rd_length_en       ( rs232_leng_rd_en_stream ),
            .rx_data_out        ( rx_data_in_stream       ),
            .fream_length_out   ( rs232_fream_leng_stream ),
            .length_fifo_empty  ( rs232_leng_empty_stream ),
            .data_fifo_empty    ( rs232_data_empty_stream ),  //ldk  20240605 add
            .s_axis_tdata       ( s_axis_tdata            ),
            .s_axis_tdata_valid ( s_axis_tdata_valid      ),
            .s_axis_tdata_last  ( s_axis_tdata_last       ),
            .s_axis_tdata_ready ( s_axis_tdata_ready      )
        );
        frame_tx_asyc frame_tx_stream_inst (
            .clk               ( rs232_clk_asyc          ),
            .rst               ( !rs232_rst_n_asyc       ),
            .rs232_fifo_clk    ( rs232_fifo_clk_asyc     ),
            .length_fifo_empty ( rs232_leng_empty_stream ),
            .length_fifo_rd_en ( rs232_leng_rd_en_stream ),
            .length_fifo_data  ( rs232_fream_leng_stream ),
            .rdata_fifo_empty  ( rs232_data_empty_stream ),
            .rdata_fifo_rd_en  ( rs232_data_rd_en_stream ),
            .rdata_fifo_data   ( rx_data_in_stream       ),
            .wirte_data_asyc   ( wirte_data_stream       ),
            .wirte_wen_asyc    ( wirte_wen_stream        ),
            .tx_finish_asyc    ( tx_finish_stream        )
    );
    stream_uart_tx stream_uart_tx_inst(
        .uart_485_422_sel ( uart_485_422_sel      ),
        .sys_clk          ( rs232_clk_asyc        )    ,
        .sys_rst_n        ( rs232_rst_n_asyc      )    ,
        .uart_config      ( uart_config           )    ,
        .uart_mode        ( 32'd0                 )          ,
        .tx_wren          ( wirte_wen_stream      )    ,
        .tx_wrda          ( wirte_data_stream     )    ,
        .tx_delay_time    ( delay_time            )    ,
        .uart_tx          ( tx_bit_out_stream     )    ,
        .uart_tx_enable   ( uart_tx_enable_stream ),
        .uart_rx_enable   ( uart_rx_enable        ),
        .tx_finish_asyc   ( tx_finish_stream      )   ,
        .send_byte_cnt    ( send_byte_cnt         )

    );
    assign uart_tx        = tx_bit_out_stream;
    assign uart_tx_enable = uart_tx_enable_stream;
    end

endgenerate

endmodule
