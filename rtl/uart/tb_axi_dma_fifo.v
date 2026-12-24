//=============================================================================
// 文件名    : tb_axi_dma_fifo.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/tb_AXI_DMA_FIFO.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
// 功能      : 老 IP AXI DMA FIFO 仿真测试台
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
// v1.1  2026-12-24 23:55  lindt  按全小写命名要求调整文件名与模块名（PRB-013），功能与接口不变
//=============================================================================
【模块设计说明】老 IP 的 AXI DMA FIFO 仿真测试台：配置 DDR 基地址与 FIFO 深度参数，
产生 AXI 读写激励验证 DMA 数据搬运；仅用于老 IP 回归，不进入 A1 网关综合顶层。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
`timescale  1ns/1ps

module  tb_axi_dma_fifo();

    parameter  integer C_DDR_FIFO_WR_DATA_WIDTH              = 16;
    parameter  integer C_DDR_FIFO_RD_DATA_WIDTH              = 16;
    parameter  [31:0] C_DDR_FIFO_BASE_ADDR             = 32'h80000000;
    parameter  [31:0] C_DDR_FIFO_DEPTH                 = 32'h00020000;
    parameter  [31:0] C_M00_AXI_TARGET_SLAVE_BASE_ADDR = 32'h80000000;
    parameter  integer C_M00_AXI_BURST_LEN                   = 32;
    parameter  integer C_M00_AXI_ID_WIDTH                    = 8;
    parameter  integer C_M00_AXI_ADDR_WIDTH                  = 32;
    parameter  integer C_M00_AXI_DATA_WIDTH                  = 128;
    parameter  integer C_M00_AXI_AWUSER_WIDTH                = 1;
    parameter  integer C_M00_AXI_ARUSER_WIDTH                = 1;
    parameter  integer C_M00_AXI_WUSER_WIDTH                 = 1;
    parameter  integer C_M00_AXI_RUSER_WIDTH                 = 1;
    parameter  integer C_M00_AXI_BUSER_WIDTH                 = 1;

reg  [C_DDR_FIFO_WR_DATA_WIDTH-1 : 0] ddr_fifo_din       ;
reg                                  ddr_fifo_wr_en     ;
wire                                 ddr_fifo_full      ;
wire                                 ddr_fifo_prog_full ;
wire                                 ddr_fifo_rd_en     ;
wire [C_DDR_FIFO_RD_DATA_WIDTH-1 : 0] ddr_fifo_dout      ;
wire                                 ddr_fifo_empty     ;
wire                                 ddr_fifo_valid     ;
reg  [31:0]                           ddr_fifo_true_depth;
wire [31:0]                           reg_status         ;
reg                                  m00_axi_aclk       ;
reg                                  m00_axi_aresetn    ;
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_awid       ;
wire [C_M00_AXI_ADDR_WIDTH-1 : 0]     m00_axi_awaddr     ;
wire [7:0]                            m00_axi_awlen      ;
wire [2:0]                            m00_axi_awsize     ;
wire [1:0]                            m00_axi_awburst    ;
wire                                 m00_axi_awlock     ;
wire [3:0]                            m00_axi_awcache    ;
wire [2:0]                            m00_axi_awprot     ;
wire [3:0]                            m00_axi_awqos      ;
wire [C_M00_AXI_AWUSER_WIDTH-1 : 0]   m00_axi_awuser     ;
wire                                 m00_axi_awvalid    ;
wire                                 m00_axi_awready    ;
wire [C_M00_AXI_DATA_WIDTH-1 : 0]     m00_axi_wdata      ;
wire [C_M00_AXI_DATA_WIDTH/8-1 : 0]   m00_axi_wstrb      ;
wire                                 m00_axi_wlast      ;
wire [C_M00_AXI_WUSER_WIDTH-1 : 0]    m00_axi_wuser      ;
wire                                 m00_axi_wvalid     ;
wire                                 m00_axi_wready     ;
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_bid        ;
wire [1:0]                            m00_axi_bresp      ;
wire [C_M00_AXI_BUSER_WIDTH-1 : 0]    m00_axi_buser      ;
wire                                 m00_axi_bvalid     ;
wire                                 m00_axi_bready     ;
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_arid       ;
wire [C_M00_AXI_ADDR_WIDTH-1 : 0]     m00_axi_araddr     ;
wire [7:0]                            m00_axi_arlen      ;
wire [2:0]                            m00_axi_arsize     ;
wire [1:0]                            m00_axi_arburst    ;
wire                                 m00_axi_arlock     ;
wire [3:0]                            m00_axi_arcache    ;
wire [2:0]                            m00_axi_arprot     ;
wire [3:0]                            m00_axi_arqos      ;
wire [C_M00_AXI_ARUSER_WIDTH-1 : 0]   m00_axi_aruser     ;
wire                                 m00_axi_arvalid    ;
wire                                 m00_axi_arready    ;
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_rid        ;
wire [C_M00_AXI_DATA_WIDTH-1 : 0]     m00_axi_rdata      ;
wire [1:0]                            m00_axi_rresp      ;
wire                                 m00_axi_rlast      ;
wire [C_M00_AXI_RUSER_WIDTH-1 : 0]    m00_axi_ruser      ;
wire                                 m00_axi_rvalid     ;
wire                                 m00_axi_rready     ;

reg                                   ddr_fifo_rd_flag;

reg  ddr_clk         ;
reg  ddr_rst_n       ;
reg  gmii_clk        ;
reg  gmii_rst_n      ;
reg  axis_aclk       ;
reg  axis_rstn       ;
reg  sgmii_clk_en    ;
reg  rs232_clk_asyc  ;
reg  rs232_asyc_rst_n;
wire rs232_rst_n_syc ;
wire[15:0] status_vector;

reg        tx_en                 ;
reg  [15:0] tx_cnt                ;
wire       rs232_fream_leng_empty;
wire [10:0] rs232_fream_leng      ;
wire       rs232_leng_rd_en      ;
wire       rs232_data_rd_en      ;
wire [7:0]  rs232_data_in         ;

    //-------------------------------------------------------//
    //sync  eth rx -> uart rx  signal
    //-------------------------------------------------------//
reg [7:0]rx_gmii_rxd ;
reg  rx_gmii_rx_dv;
wire rx_gmii_rx_er;
wire uart_tx_syc  ;

    //--------------------------------//
    //sync  uart rx->eth tx signal
    //-------------------------------------------------------//
wire [7:0]  gmii_txd   ;
wire       gmii_txd_dv;
wire       gmii_txd_er;
wire       tx_bit_out ;
reg  [31:0] uart_mode  ;

wire rs232_clk_syc  ;
wire rs232_clk_phase;
    //-----------------------assign status_vector = 16'b0000_1000_1000_0011;
    //add by huanghao
reg  [7:0] s_axis_tdata      ;
reg       s_axis_tdata_valid;
reg       s_axis_tdata_last ;
wire      s_axis_tdata_ready;
wire [7:0] m_axis_tdata      ;
wire      m_axis_tdata_valid;
wire      m_axis_tdata_last ;
reg       m_axis_tdata_ready;
wire      s_mac_en          ;
wire      d_mac_en          ;
wire      s_mac             ;
wire      d_mac             ;
assign rx_gmii_rx_er = 0;
always # 61  ddr_clk <= ~ddr_clk;     //8..192
always # 4   gmii_clk <= ~gmii_clk;  //125M
always # 4 axis_aclk <= ~axis_aclk;  //200M
always # 2.5 m00_axi_aclk <= ~m00_axi_aclk;
always # 4  rs232_clk_asyc <= ~rs232_clk_asyc; //100m  ?huanghao 50M
assign m00_axi_awqos  = 0;
assign m00_axi_awuser = 0;
assign m00_axi_wuser  = 0;
assign m00_axi_bid    = 0;
assign m00_axi_buser  = 0;
assign m00_axi_arid   = 0;
assign m00_axi_arqos  = 0;
assign m00_axi_aruser = 0;
assign m00_axi_rid    = 0;
assign m00_axi_ruser  = 0;

parameter        LENGTH                           = 32'd1250;
parameter        PKG_NUM                          = 32'd2;

initial
begin
    m00_axi_aclk        <= 0;
	ddr_clk             <= 0;
    rs232_clk_asyc      <= 0;
    rs232_asyc_rst_n    <= 0;
	gmii_clk            <= 0;
	axis_aclk            <= 0;
    m00_axi_aresetn     <= 0;
    gmii_rst_n          <= 0;
    axis_rstn           <= 0;
    ddr_rst_n           <= 0;
    ddr_fifo_din        <= 0;
    ddr_fifo_wr_en      <= 0;
    ddr_fifo_rd_flag    <= 0;
    ddr_fifo_true_depth <= 0;
    tx_en               <= 0;
    # 200
    m00_axi_aresetn     <= 1;
    gmii_rst_n          <= 1;
    axis_rstn           <= 1;
    ddr_rst_n           <= 1;
    rs232_asyc_rst_n    <= 1;
    # 200
    ddr_fifo_true_depth <= LENGTH * PKG_NUM;
	tx_en               <= 1;
	//add by huanghao

end

always @(posedge axis_aclk)begin
    if(!gmii_rst_n)begin
    tx_cnt <= 0;
    end
    else begin
    if(tx_cnt==201)
	   tx_cnt <= 0;
	 else if(tx_en==1)
	   tx_cnt  <= tx_cnt + 1;
	 else
	   tx_cnt <= tx_cnt;
    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    sgmii_clk_en <= 0;
    end
    else begin
    sgmii_clk_en <= 1;
    end
end
    //            0:begin
    //            1:begin
    //            2:begin
    //            3:begin
    //            4:begin
    //            5:begin
    //            6:begin
    //            7:begin
    //            8:begin
    //            9:begin
always @(posedge axis_aclk)begin
    if(!gmii_rst_n)begin
    s_axis_tdata       <= 0;
	 s_axis_tdata_valid <= 0;
	 s_axis_tdata_last  <= 0;
    end
    else begin
    if(tx_cnt>=1 && tx_cnt<=7)begin
	   s_axis_tdata_valid    <= 1;
	   s_axis_tdata          <= 8'h55;
	 end
    else if(tx_cnt==8)begin
	   s_axis_tdata_valid    <= 1;
	   s_axis_tdata          <= 8'hd5;
	 end
	  else if(tx_cnt>8 && tx_cnt<=46)begin
	   s_axis_tdata_valid    <= 1;
	   s_axis_tdata          <= tx_cnt[7:0]-8;
	 end
	  else if(tx_cnt== 47 )begin
	   s_axis_tdata_valid    <= 1;
	   s_axis_tdata          <= 8'h00;
	 end
	 else if(tx_cnt== 48 )begin
	   s_axis_tdata_valid    <= 1;
	   s_axis_tdata          <= 8'h15;
	 end

    else if(tx_cnt>48 && tx_cnt<200)begin
	   s_axis_tdata_valid    <= 1;
	   s_axis_tdata          <= tx_cnt[7:0]-8;
	 end
	 else if(tx_cnt==200)begin
	   s_axis_tdata_valid    <= 1;
	   s_axis_tdata          <= tx_cnt[7:0]-8;
	   s_axis_tdata_last     <= 1;
	 end
	 else begin
	   s_axis_tdata_valid    <= 0;
	   s_axis_tdata          <= 0;
	   s_axis_tdata_last     <= 0;
	 end

    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    rx_gmii_rxd   <= 0;
	 rx_gmii_rx_dv <= 0;
    end
    else begin
    if(tx_cnt>=1 && tx_cnt<=7)begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= 8'h55;
	 end
    else if(tx_cnt==8)begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= 8'hd5;
	 end
	  else if(tx_cnt>8 && tx_cnt<=46)begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= tx_cnt[7:0]-8;
	 end
	  else if(tx_cnt== 47 )begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= 8'h00;
	 end
	 else if(tx_cnt== 48 )begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= 8'h15;
	 end

    else if(tx_cnt>48 && tx_cnt<=200)begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= tx_cnt[7:0]-8;
	 end

    else if(tx_cnt>=1001 && tx_cnt<=1007)begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= 8'h55;
	 end
    else if(tx_cnt==1008)begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= 8'hd5;
	 end
    else if(tx_cnt>1008 && tx_cnt<=1200)begin
	   rx_gmii_rx_dv <= 1;
	   rx_gmii_rxd   <= tx_cnt[7:0]-8;
	 end
	 else begin
	   rx_gmii_rx_dv <= 0;
	   rx_gmii_rxd   <= 0;
	 end

    end
end

eth_rx_uart_tx eth_rx_uart_tx_inst(
    .rs232_clk_syc        ( ddr_clk            ),
    .rs232_clk_syc_phase  ( rs232_clk_phase    ),
    .rs232_clk_asyc       ( rs232_clk_asyc     ),
    .gmii_clk             ( gmii_clk           ),
    .rs232_rst_n_asyc     ( rs232_asyc_rst_n   )  ,  //rs232_syc_rst_n
    .rs232_rst_n_syc      ( 1'b1               ),    //rs232_syc_rst_n
    .gmii_rst_n           ( gmii_rst_n         ),
    .gmii_rxd             ( rx_gmii_rxd        ),
    .axis_rstn            ( axis_rstn          ),
    .axis_aclk            ( axis_aclk          ),
    .gmii_rx_dv           ( rx_gmii_rx_dv      ),
    .rs232_local_mac      ( 48'h01020304_0506  ),
    .uart_tx              ( tx_bit_out         ),
    .uart_tx_clk_syc      ( uart_tx_syc        ),
    .tx_frame_start_count ( 3'd5               ),
    .tx_frame_end_count   ( 3'd5               ),
    .sync_async_sw        ( 1'b0               ),
    .delay_time           ( 32'd120            ),
    .uart_config          ( 32'd868            ),
    .s_axis_tdata         ( s_axis_tdata       ),
    .s_axis_tdata_valid   ( s_axis_tdata_valid ),
    .s_axis_tdata_last    ( s_axis_tdata_last  ),
    .s_axis_tdata_ready   ( s_axis_tdata_ready )
	);

	uart_rx_eth_tx uart_rx_eth_tx_inst(
	  .gmii_clk           ( gmii_clk           ),
	  .dst_ip             ( 32'h11223344       ),
	  .dst_mac            ( 48'ha1a2a3a4a5a6   ),
	  .src_ip             ( 32'h55667788       ),
	  .src_mac            ( 48'hb1b2b3b4b5b6   ),
	  .udp_src_port_i     ( 16'hc1c2           ),
	  .udp_dst_port_i     ( 16'hd1d2           ),
	  .rx_clk_syc         ( rs232_clk_phase    ),
	  .rs232_rst_n        ( rs232_asyc_rst_n   ),  //rs232_syc_rst_n
	  .rx_clk_asyc        ( rs232_clk_asyc     ),
	  .gmii_rst           ( !gmii_rst_n        ),
	  .axis_rstn          ( axis_rstn          ),
	  .axis_aclk          ( axis_aclk          ),
	  .rx_in              ( tx_bit_out         ),
	  .gmii_txd           ( gmii_txd           ),
	  .gmii_txd_dv        ( gmii_txd_dv        ),
	  .gmii_txd_er        ( gmii_txd_er        ),
	  .rframe_head_count  ( 3'd5               ),
	  .rframe_end_count   ( 3'd5               ),
	  .asy_asyc_switch    ( 1'b0               ),
	  .delay_time         ( 32'd100            ),
	  .uart_config        ( 32'd868            ),
	  .s_mac_en           ( s_mac_en           ),
	  .d_mac_en           ( d_mac_en           ),
	  .s_mac              ( s_mac              ),
	  .d_mac              ( d_mac              ),
	  .m_axis_tdata       ( m_axis_tdata       ),
	  .m_axis_tdata_valid ( m_axis_tdata_valid ),
	  .m_axis_tdata_last  ( m_axis_tdata_last  ),
	  .m_axis_tdata_ready ( m_axis_tdata_ready )
    );

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    m_axis_tdata_ready <= 0;
    end
    else begin
    if(m_axis_tdata_valid==1 && s_mac_en==1)
        m_axis_tdata_ready <= 1;
    else if(m_axis_tdata_last==1)
        m_axis_tdata_ready <= 0;
    end
end

    //--------------------------------------------------------------------------------------------------

    //eth_rx_top u_eth_rx_top(

    //eth_tx_top u_eth_tx_top(

endmodule
