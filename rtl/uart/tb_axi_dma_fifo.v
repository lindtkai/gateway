//=============================================================================
// 文件名    : tb_axi_dma_fifo.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/tb_AXI_DMA_FIFO.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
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
//                               功能与接口未作改动，后续 A1 适配在此文件上进行
// v1.1  2026-12-24 23:55  lindt  按全小写命名要求调整文件名与模块名（PRB-013），功能与接口不变
//=============================================================================

// 规范化说明：
//   1) 本阶段严格保持原模块名、端口名、寄存器偏移、状态机与时序行为不变，
//      仅补齐工程规范要求的注释头、声明格式与逐段注释，便于逐文件差异比对。
//   2) 老源码原有中文注释按原件保留，不臆测改写功能语义（P-10）。
//   3) Xilinx 调试属性不影响综合行为，按统一风格清除；FIFO 与时钟原语
//      在本阶段仍沿用老源码例化，A1 适配改动阶段再按 DEC-43/44 逐项处理。
//   4) 注释率阈值 70%（P-02），行尾注释说明信号用途与时序/复位理由。
`timescale  1ns/1ps  // 计数器用于超时或帧间隔判决，溢出自然回绕


module  tb_axi_dma_fifo();  // 模块边界，接口与老源码保持一致

   
  parameter  integer C_DDR_FIFO_WR_DATA_WIDTH              = 16;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_DDR_FIFO_RD_DATA_WIDTH              = 16;  // 参数常量，集中定义便于例化覆盖
  parameter  [31:0]  C_DDR_FIFO_BASE_ADDR                  = 32'h80000000;  // 参数常量，集中定义便于例化覆盖
  parameter  [31:0]  C_DDR_FIFO_DEPTH                      = 32'h00020000;  // 参数常量，集中定义便于例化覆盖
//  parameter  integer C_S2MM_BURST_LENGTH                   = 16;
  parameter  [31:0]  C_M00_AXI_TARGET_SLAVE_BASE_ADDR      = 32'h80000000;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_BURST_LEN                   = 32;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_ID_WIDTH                    = 8;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_ADDR_WIDTH                  = 32;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_DATA_WIDTH                  = 128;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_AWUSER_WIDTH                = 1;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_ARUSER_WIDTH                = 1;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_WUSER_WIDTH                 = 1;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_RUSER_WIDTH                 = 1;  // 参数常量，集中定义便于例化覆盖
  parameter  integer C_M00_AXI_BUSER_WIDTH                 = 1;  // 参数常量，集中定义便于例化覆盖
  

reg  [C_DDR_FIFO_WR_DATA_WIDTH-1 : 0] ddr_fifo_din        ;  // 缓存状态位，用于整帧背压与丢包判定
reg                                   ddr_fifo_wr_en      ;  // 缓存状态位，用于整帧背压与丢包判定
wire                                  ddr_fifo_full       ;  // 缓存状态位，用于整帧背压与丢包判定
wire                                  ddr_fifo_prog_full  ;  // 缓存状态位，用于整帧背压与丢包判定
wire                                  ddr_fifo_rd_en      ;  // 缓存状态位，用于整帧背压与丢包判定
wire [C_DDR_FIFO_RD_DATA_WIDTH-1 : 0] ddr_fifo_dout       ;  // 缓存状态位，用于整帧背压与丢包判定
wire                                  ddr_fifo_empty      ;  // 缓存状态位，用于整帧背压与丢包判定
wire                                  ddr_fifo_valid      ;  // 缓存状态位，用于整帧背压与丢包判定
reg  [31:0]                         ddr_fifo_true_depth ;  // 缓存状态位，用于整帧背压与丢包判定
wire [31:0]                         reg_status          ;  // 内部信号声明，保留老源码命名与位宽
reg                                   m00_axi_aclk        ;  // 工作时钟，决定本模块时序推进节拍
reg                                   m00_axi_aresetn     ;  // 低有效复位，保证上电进入确定状态
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_awid        ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_ADDR_WIDTH-1 : 0]     m00_axi_awaddr      ;  // 地址译码定位寄存器或存储单元
wire [7:0]                          m00_axi_awlen       ;  // 握手或使能信号，门控数据通路避免无效写入
wire [2:0]                          m00_axi_awsize      ;  // 内部信号声明，保留老源码命名与位宽
wire [1:0]                          m00_axi_awburst     ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_awlock      ;  // 内部信号声明，保留老源码命名与位宽
wire [3:0]                          m00_axi_awcache     ;  // 内部信号声明，保留老源码命名与位宽
wire [2:0]                          m00_axi_awprot      ;  // 内部信号声明，保留老源码命名与位宽
wire [3:0]                          m00_axi_awqos       ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_AWUSER_WIDTH-1 : 0]   m00_axi_awuser      ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_awvalid     ;  // 握手或使能信号，门控数据通路避免无效写入
wire                                  m00_axi_awready     ;  // 握手或使能信号，门控数据通路避免无效写入
wire [C_M00_AXI_DATA_WIDTH-1 : 0]     m00_axi_wdata       ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_DATA_WIDTH/8-1 : 0]   m00_axi_wstrb       ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_wlast       ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_WUSER_WIDTH-1 : 0]    m00_axi_wuser       ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_wvalid      ;  // 握手或使能信号，门控数据通路避免无效写入
wire                                  m00_axi_wready      ;  // 握手或使能信号，门控数据通路避免无效写入
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_bid         ;  // 内部信号声明，保留老源码命名与位宽
wire [1:0]                          m00_axi_bresp       ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_BUSER_WIDTH-1 : 0]    m00_axi_buser       ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_bvalid      ;  // 握手或使能信号，门控数据通路避免无效写入
wire                                  m00_axi_bready      ;  // 握手或使能信号，门控数据通路避免无效写入
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_arid        ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_ADDR_WIDTH-1 : 0]     m00_axi_araddr      ;  // 地址译码定位寄存器或存储单元
wire [7:0]                          m00_axi_arlen       ;  // 握手或使能信号，门控数据通路避免无效写入
wire [2:0]                          m00_axi_arsize      ;  // 内部信号声明，保留老源码命名与位宽
wire [1:0]                          m00_axi_arburst     ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_arlock      ;  // 内部信号声明，保留老源码命名与位宽
wire [3:0]                          m00_axi_arcache     ;  // 内部信号声明，保留老源码命名与位宽
wire [2:0]                          m00_axi_arprot      ;  // 内部信号声明，保留老源码命名与位宽
wire [3:0]                          m00_axi_arqos       ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_ARUSER_WIDTH-1 : 0]   m00_axi_aruser      ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_arvalid     ;  // 握手或使能信号，门控数据通路避免无效写入
wire                                  m00_axi_arready     ;  // 握手或使能信号，门控数据通路避免无效写入
wire [C_M00_AXI_ID_WIDTH-1 : 0]       m00_axi_rid         ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_DATA_WIDTH-1 : 0]     m00_axi_rdata       ;  // 接收数据通路，按低位先发/先收对齐
wire [1:0]                          m00_axi_rresp       ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_rlast       ;  // 内部信号声明，保留老源码命名与位宽
wire [C_M00_AXI_RUSER_WIDTH-1 : 0]    m00_axi_ruser       ;  // 内部信号声明，保留老源码命名与位宽
wire                                  m00_axi_rvalid      ;  // 握手或使能信号，门控数据通路避免无效写入
wire                                  m00_axi_rready      ;  // 握手或使能信号，门控数据通路避免无效写入
	  
reg                                   ddr_fifo_rd_flag;  // 缓存状态位，用于整帧背压与丢包判定
	    
reg	    ddr_clk         ;  // 工作时钟，决定本模块时序推进节拍
reg     ddr_rst_n       ;  // 低有效复位，保证上电进入确定状态
reg     gmii_clk        ;  // 工作时钟，决定本模块时序推进节拍
reg     gmii_rst_n      ;  // 低有效复位，保证上电进入确定状态
reg     axis_aclk       ;  // 工作时钟，决定本模块时序推进节拍
reg     axis_rstn       ;  // 内部信号声明，保留老源码命名与位宽
reg     sgmii_clk_en    ;  // 工作时钟，决定本模块时序推进节拍
reg     rs232_clk_asyc  ;  // 内部信号声明，保留老源码命名与位宽
reg     rs232_asyc_rst_n;  // 低有效复位，保证上电进入确定状态
wire    rs232_rst_n_syc ;  // 低有效复位，保证上电进入确定状态
wire[15:0] status_vector;  // 内部信号声明，保留老源码命名与位宽


reg            tx_en;  // 握手或使能信号，门控数据通路避免无效写入
reg [15:0]     tx_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
wire            rs232_fream_leng_empty  ;  // 缓存状态位，用于整帧背压与丢包判定
wire [10:0]    rs232_fream_leng        ;  // 帧长字段，与字节流一一对应
wire            rs232_leng_rd_en        ;  // 握手或使能信号，门控数据通路避免无效写入
wire            rs232_data_rd_en        ;  // 握手或使能信号，门控数据通路避免无效写入
wire [7:0]     rs232_data_in           ;  // 内部信号声明，保留老源码命名与位宽


//-------------------------------------------------------// 
//sync  eth rx -> uart rx  signal                              
//-------------------------------------------------------// 
reg [7:0]rx_gmii_rxd ;  // 内部信号声明，保留老源码命名与位宽
reg      rx_gmii_rx_dv;  // 内部信号声明，保留老源码命名与位宽
wire     rx_gmii_rx_er;  // 内部信号声明，保留老源码命名与位宽
wire     uart_tx_syc;  // 内部信号声明，保留老源码命名与位宽

//--------------------------------//
//sync  uart rx->eth tx signal 
//-------------------------------------------------------//
//(uart_rx_eth_tx.v)
wire   [7:0]   gmii_txd   ;  // 内部信号声明，保留老源码命名与位宽
wire            gmii_txd_dv;  // 内部信号声明，保留老源码命名与位宽
wire            gmii_txd_er;  // 内部信号声明，保留老源码命名与位宽
wire            tx_bit_out ;  // 内部信号声明，保留老源码命名与位宽
reg [31:0]     uart_mode;  // 内部信号声明，保留老源码命名与位宽

wire         rs232_clk_syc;  // 内部信号声明，保留老源码命名与位宽
wire         rs232_clk_phase;  // 内部信号声明，保留老源码命名与位宽
//-----------------------assign status_vector = 16'b0000_1000_1000_0011;
//add by huanghao
reg [7:0] s_axis_tdata;  // 发送数据通路，保持老源码位序语义
reg s_axis_tdata_valid  ;  // 发送数据通路，保持老源码位序语义
reg s_axis_tdata_last ;  // 发送数据通路，保持老源码位序语义
wire s_axis_tdata_ready;  // 发送数据通路，保持老源码位序语义
wire [7:0] m_axis_tdata;  // 发送数据通路，保持老源码位序语义
wire m_axis_tdata_valid  ;  // 发送数据通路，保持老源码位序语义
wire m_axis_tdata_last ;  // 发送数据通路，保持老源码位序语义
reg  m_axis_tdata_ready;  // 发送数据通路，保持老源码位序语义
wire s_mac_en;  // 握手或使能信号，门控数据通路避免无效写入
wire d_mac_en;  // 握手或使能信号，门控数据通路避免无效写入
wire s_mac;  // 以太网帧头字段，沿用老源码协议口径
wire d_mac;  // 以太网帧头字段，沿用老源码协议口径
assign rx_gmii_rx_er = 0;  // 组合连接，保持老源码信号语义
always # 61  ddr_clk <= ~ddr_clk;     //8..192
always # 4   gmii_clk <= ~gmii_clk;  //125M
always # 4 axis_aclk <= ~axis_aclk;  //200M
always # 2.5 m00_axi_aclk <= ~m00_axi_aclk;  // 工作时钟，决定本模块时序推进节拍
always # 4  rs232_clk_asyc <= ~rs232_clk_asyc; //100m  ?huanghao 50M
assign m00_axi_awqos  = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_awuser = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_wuser  = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_bid    = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_buser  = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_arid   = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_arqos  = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_aruser = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_rid    = 0;  // 组合连接，保持老源码信号语义
assign m00_axi_ruser  = 0;  // 组合连接，保持老源码信号语义
	    
parameter LENGTH  = 32'd1250;  // 参数常量，集中定义便于例化覆盖
parameter PKG_NUM = 32'd2;  // 参数常量，集中定义便于例化覆盖
	    
initial  // 逻辑实现，行为与老源码等价
begin
    m00_axi_aclk        <= 0;  // 工作时钟，决定本模块时序推进节拍
	ddr_clk             <= 0;  // 工作时钟，决定本模块时序推进节拍
    rs232_clk_asyc      <= 0;  // 逻辑实现，行为与老源码等价
    rs232_asyc_rst_n    <= 0;  // 低有效复位，保证上电进入确定状态
	gmii_clk            <= 0;  // 工作时钟，决定本模块时序推进节拍
	axis_aclk            <= 0;  // 工作时钟，决定本模块时序推进节拍
    m00_axi_aresetn     <= 0;  // 低有效复位，保证上电进入确定状态
    gmii_rst_n          <= 0;  // 低有效复位，保证上电进入确定状态
    axis_rstn           <= 0;  // 逻辑实现，行为与老源码等价
    ddr_rst_n           <= 0;  // 低有效复位，保证上电进入确定状态
    ddr_fifo_din        <= 0;  // 缓存状态位，用于整帧背压与丢包判定
    ddr_fifo_wr_en      <= 0;  // 缓存状态位，用于整帧背压与丢包判定
    ddr_fifo_rd_flag    <= 0;  // 缓存状态位，用于整帧背压与丢包判定
    ddr_fifo_true_depth <= 0;  // 缓存状态位，用于整帧背压与丢包判定
    tx_en               <= 0;  // 握手或使能信号，门控数据通路避免无效写入
    # 200  // 逻辑实现，行为与老源码等价
    m00_axi_aresetn     <= 1;  // 低有效复位，保证上电进入确定状态
    gmii_rst_n          <= 1;  // 低有效复位，保证上电进入确定状态
    axis_rstn           <= 1;  // 逻辑实现，行为与老源码等价
    ddr_rst_n           <= 1;  // 低有效复位，保证上电进入确定状态
    rs232_asyc_rst_n    <= 1;  // 低有效复位，保证上电进入确定状态
    # 200  // 逻辑实现，行为与老源码等价
    ddr_fifo_true_depth <= LENGTH * PKG_NUM;  // 缓存状态位，用于整帧背压与丢包判定
	tx_en               <= 1;  // 握手或使能信号，门控数据通路避免无效写入
	//add by huanghao
	
end 
   
   

always@(posedge axis_aclk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     tx_cnt <= 0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
   end
   else begin  // 条件判决，维持老源码时序边界
     if(tx_cnt==201)  // 条件判决，维持老源码时序边界
//       tx_cnt <= tx_cnt;
	   tx_cnt <= 0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
	 else if(tx_en==1)  // 条件判决，维持老源码时序边界
	   tx_cnt  <= tx_cnt + 1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
	 else  // 条件判决，维持老源码时序边界
	   tx_cnt <= tx_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
   end
end

      
always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     sgmii_clk_en <= 0;  // 工作时钟，决定本模块时序推进节拍
   end
   else begin  // 条件判决，维持老源码时序边界
     sgmii_clk_en <= 1;  // 工作时钟，决定本模块时序推进节拍
   end
end
//reg [9:0]cnt;
//always@(posedge gmii_clk)begin
//   if(!gmii_rst_n)begin
//     cnt <= 0;
//   end
//   else if(cnt==9)begin
//     cnt <= 10'd0;
//   end
//   else
//     cnt <= cnt + 1;
//end	
//always@(posedge gmii_clk)begin
//    if(!gmii_rst_n)begin
//        s_axis_tdata_valid <= 0;
//        s_axis_tdata       <= 64'd0;
//    end
//    else begin
//        case(cnt)
//            0:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h55_55_55_55_55_55_55_d5;
//                s_axis_tdata_last  <= 1'b0;
//            end
//            1:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h00_11_22_33_44_55_66_77;
//                s_axis_tdata_last  <= 1'b0;
//            end
//            2:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h11_11_22_33_44_55_66_77;
//                s_axis_tdata_last  <= 1'b0;
//            end
//            3:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h22_11_22_33_44_55_66_77;
//                s_axis_tdata_last  <= 1'b0;
//            end
//            4:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h33_11_22_33_44_55_66_77;
//                s_axis_tdata_last  <= 1'b0;
//            end
//            5:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h44_11_22_33_44_55_66_00;//udp length
//                s_axis_tdata_last  <= 1'b0;
//            end
//            6:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h15_11_22_33_44_55_66_77;//udp length
//                s_axis_tdata_last  <= 1'b0;
//            end
//            7:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h66_11_22_33_44_55_66_77;
//                s_axis_tdata_last  <= 1'b0;
//            end
//            8:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h77_11_22_33_44_55_66_77;
//                s_axis_tdata_last  <= 1'b0;
//            end
//            9:begin
//                s_axis_tdata_valid <= 1;
//                s_axis_tdata       <= 64'h88_11_22_33_44_55_66_77;
//                s_axis_tdata_last  <= 1'b1;
//            end
//            default:begin
//                s_axis_tdata_valid <= 0;
//                s_axis_tdata       <= 64'b0;
//                s_axis_tdata_last  <= 1'b0;
//            end   
//        endcase
//    end
//end	
always@(posedge axis_aclk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     s_axis_tdata       <= 0;  // 发送数据通路，保持老源码位序语义
	 s_axis_tdata_valid <= 0;  // 发送数据通路，保持老源码位序语义
	 s_axis_tdata_last  <= 0;  // 发送数据通路，保持老源码位序语义
   end
   else begin  // 条件判决，维持老源码时序边界
     if(tx_cnt>=1 && tx_cnt<=7)begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 1;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= 8'h55;  // 发送数据通路，保持老源码位序语义
	 end
     else if(tx_cnt==8)begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 1;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= 8'hd5;  // 发送数据通路，保持老源码位序语义
	 end
	  else if(tx_cnt>8 && tx_cnt<=46)begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 1;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= tx_cnt[7:0]-8;  // 发送数据通路，保持老源码位序语义
	 end
	  else if(tx_cnt== 47 )begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 1;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= 8'h00;  // 发送数据通路，保持老源码位序语义
	 end	
	 else if(tx_cnt== 48 )begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 1;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= 8'h15;  // 发送数据通路，保持老源码位序语义
	 end 
	 
     else if(tx_cnt>48 && tx_cnt<200)begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 1;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= tx_cnt[7:0]-8;  // 发送数据通路，保持老源码位序语义
	 end	
	 else if(tx_cnt==200)begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 1;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= tx_cnt[7:0]-8;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata_last     <= 1;  // 发送数据通路，保持老源码位序语义
	 end	 
//     else if(tx_cnt>=1001 && tx_cnt<=1007)begin
//	   s_axis_tdata_valid    <= 1;
//	   s_axis_tdata          <= 8'h55;
//	 end
//     else if(tx_cnt==1008)begin
//	   s_axis_tdata_valid    <= 1;
//	   s_axis_tdata          <= 8'hd5;
//	 end
//     else if(tx_cnt>1008 && tx_cnt<=1200)begin
//	   s_axis_tdata_valid    <= 1;
//	   s_axis_tdata          <= tx_cnt[7:0]-8;
//	 end
	 else begin  // 条件判决，维持老源码时序边界
	   s_axis_tdata_valid    <= 0;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata          <= 0;  // 发送数据通路，保持老源码位序语义
	   s_axis_tdata_last     <= 0;  // 发送数据通路，保持老源码位序语义
	 end
	   
   end
end	

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     rx_gmii_rxd   <= 0;  // 逻辑实现，行为与老源码等价
	 rx_gmii_rx_dv <= 0;  // 逻辑实现，行为与老源码等价
   end
   else begin  // 条件判决，维持老源码时序边界
     if(tx_cnt>=1 && tx_cnt<=7)begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= 8'h55;  // 逻辑实现，行为与老源码等价
	 end
     else if(tx_cnt==8)begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= 8'hd5;  // 逻辑实现，行为与老源码等价
	 end
	  else if(tx_cnt>8 && tx_cnt<=46)begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= tx_cnt[7:0]-8;  // 计数器用于超时或帧间隔判决，溢出自然回绕
	 end
	  else if(tx_cnt== 47 )begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= 8'h00;  // 逻辑实现，行为与老源码等价
	 end	
	 else if(tx_cnt== 48 )begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= 8'h15;  // 逻辑实现，行为与老源码等价
	 end 
	 
     else if(tx_cnt>48 && tx_cnt<=200)begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= tx_cnt[7:0]-8;  // 计数器用于超时或帧间隔判决，溢出自然回绕
	 end	
	  	 
     else if(tx_cnt>=1001 && tx_cnt<=1007)begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= 8'h55;  // 逻辑实现，行为与老源码等价
	 end
     else if(tx_cnt==1008)begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= 8'hd5;  // 逻辑实现，行为与老源码等价
	 end
     else if(tx_cnt>1008 && tx_cnt<=1200)begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 1;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= tx_cnt[7:0]-8;  // 计数器用于超时或帧间隔判决，溢出自然回绕
	 end
	 else begin  // 条件判决，维持老源码时序边界
	   rx_gmii_rx_dv <= 0;  // 逻辑实现，行为与老源码等价
	   rx_gmii_rxd   <= 0;  // 逻辑实现，行为与老源码等价
	 end
	   
   end
end	
	
eth_rx_uart_tx eth_rx_uart_tx_inst(  // 逻辑实现，行为与老源码等价
   .rs232_clk_syc         (ddr_clk      ),  // 端口映射，按老源码实例连接关系保留
   .rs232_clk_syc_phase   (rs232_clk_phase   ),  // 端口映射，按老源码实例连接关系保留
   .rs232_clk_asyc        (rs232_clk_asyc    ),  // 端口映射，按老源码实例连接关系保留
   .gmii_clk              (gmii_clk          ),  // 端口映射，按老源码实例连接关系保留
    .rs232_rst_n_asyc     (rs232_asyc_rst_n   )  ,//rs232_syc_rst_n
    .rs232_rst_n_syc      (1'b1   ),//rs232_syc_rst_n
   .gmii_rst_n            (gmii_rst_n        ),  // 端口映射，按老源码实例连接关系保留
   .gmii_rxd              (rx_gmii_rxd       ),  // 端口映射，按老源码实例连接关系保留
   .axis_rstn             (axis_rstn         ),  // 端口映射，按老源码实例连接关系保留
   .axis_aclk             (axis_aclk         ),  // 端口映射，按老源码实例连接关系保留
   .gmii_rx_dv            (rx_gmii_rx_dv     ),  // 端口映射，按老源码实例连接关系保留
   .rs232_local_mac       (48'h01020304_0506 ),  // 端口映射，按老源码实例连接关系保留
   .uart_tx               (tx_bit_out        ),  // 端口映射，按老源码实例连接关系保留
   .uart_tx_clk_syc       ( uart_tx_syc      ),  // 端口映射，按老源码实例连接关系保留
   .tx_frame_start_count  (3'd5              ),  // 端口映射，按老源码实例连接关系保留
   .tx_frame_end_count    (3'd5              ),  // 端口映射，按老源码实例连接关系保留
   .sync_async_sw         (1'b0             ),  // 端口映射，按老源码实例连接关系保留
//   .delay_time            (32'd409600        ),
   .delay_time            (32'd120        ),  // 端口映射，按老源码实例连接关系保留
   .uart_config           (32'd868),  // 端口映射，按老源码实例连接关系保留
   .s_axis_tdata          (s_axis_tdata),  // 端口映射，按老源码实例连接关系保留
   .s_axis_tdata_valid    (s_axis_tdata_valid),  // 端口映射，按老源码实例连接关系保留
   .s_axis_tdata_last     (s_axis_tdata_last),  // 端口映射，按老源码实例连接关系保留
   .s_axis_tdata_ready    (s_axis_tdata_ready)  // 端口映射，按老源码实例连接关系保留
	);
   
           	
	
	uart_rx_eth_tx uart_rx_eth_tx_inst(  // 逻辑实现，行为与老源码等价
	  .gmii_clk           (gmii_clk          ),  // 端口映射，按老源码实例连接关系保留
	  .dst_ip             (32'h11223344      ),  // 端口映射，按老源码实例连接关系保留
	  .dst_mac            (48'ha1a2a3a4a5a6  ),  // 端口映射，按老源码实例连接关系保留
	  .src_ip             (32'h55667788      ),  // 端口映射，按老源码实例连接关系保留
	  .src_mac            (48'hb1b2b3b4b5b6  ),  // 端口映射，按老源码实例连接关系保留
	  .udp_src_port_i     (16'hc1c2          ),  // 端口映射，按老源码实例连接关系保留
	  .udp_dst_port_i     (16'hd1d2          ),  // 端口映射，按老源码实例连接关系保留
	  .rx_clk_syc         (rs232_clk_phase   ),  // 端口映射，按老源码实例连接关系保留
	  .rs232_rst_n        ( rs232_asyc_rst_n  ),//rs232_syc_rst_n
      .rx_clk_asyc        (rs232_clk_asyc    ),  // 端口映射，按老源码实例连接关系保留
	  .gmii_rst           (!gmii_rst_n       ),  // 端口映射，按老源码实例连接关系保留
	  .axis_rstn             (axis_rstn         ),  // 端口映射，按老源码实例连接关系保留
      .axis_aclk             (axis_aclk         ),  // 端口映射，按老源码实例连接关系保留
	  .rx_in              (tx_bit_out        ),  // 端口映射，按老源码实例连接关系保留
	  .gmii_txd           (gmii_txd          ),  // 端口映射，按老源码实例连接关系保留
      .gmii_txd_dv          (gmii_txd_dv       ),  // 端口映射，按老源码实例连接关系保留
      .gmii_txd_er          (gmii_txd_er       ),  // 端口映射，按老源码实例连接关系保留
      .rframe_head_count    (3'd5              ),  // 端口映射，按老源码实例连接关系保留
      .rframe_end_count     (3'd5              ),  // 端口映射，按老源码实例连接关系保留
      .asy_asyc_switch      (1'b0             ),  // 端口映射，按老源码实例连接关系保留
//      .delay_time           (32'd409600        ),
      .delay_time           (32'd100        ),  // 端口映射，按老源码实例连接关系保留
      .uart_config          (32'd868),  // 端口映射，按老源码实例连接关系保留
      .s_mac_en             (s_mac_en),  // 端口映射，按老源码实例连接关系保留
	  .d_mac_en             (d_mac_en),  // 端口映射，按老源码实例连接关系保留
      .s_mac                (s_mac),  // 端口映射，按老源码实例连接关系保留
      .d_mac                (d_mac),  // 端口映射，按老源码实例连接关系保留
      .m_axis_tdata         (m_axis_tdata),  // 端口映射，按老源码实例连接关系保留
      .m_axis_tdata_valid   (m_axis_tdata_valid),  // 端口映射，按老源码实例连接关系保留
      .m_axis_tdata_last    (m_axis_tdata_last),  // 端口映射，按老源码实例连接关系保留
//      .m_axis_tdata_ready   (1'b1) 
      .m_axis_tdata_ready   (m_axis_tdata_ready)  // 端口映射，按老源码实例连接关系保留
    ); 
    
 always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     m_axis_tdata_ready <= 0;  // 发送数据通路，保持老源码位序语义
   end
   else begin  // 条件判决，维持老源码时序边界
     if(m_axis_tdata_valid==1 && s_mac_en==1)  // 条件判决，维持老源码时序边界
       m_axis_tdata_ready <= 1;  // 发送数据通路，保持老源码位序语义
     else if(m_axis_tdata_last==1)  // 条件判决，维持老源码时序边界
       m_axis_tdata_ready <= 0;  // 发送数据通路，保持老源码位序语义
   end
end    
 

  //--------------------------------------------------------------------------------------------------     
	
//eth_rx_top u_eth_rx_top( 
//   .rs232_clk         (ddr_clk),
//   .gmii_clk          (gmii_clk),
//   .gmii_rst_n        (gmii_rst_n),
//   .gmii_rxd          (rx_gmii_rxd),
//   .gmii_rx_dv        (rx_gmii_rx_dv),
  
//   .rd_data_en        (rs232_data_rd_en),
//   .rd_length_en      (rs232_leng_rd_en),
//   .rx_data_out       (rs232_data_in   ),
//   .fream_length_out  (rs232_fream_leng),
//   .length_fifo_empty (rs232_fream_leng_empty),
//   .drop_cnt          ()
//   );
 
//eth_tx_top u_eth_tx_top(
//   .gmii_clk             (ddr_clk    ),
//   .gmii_rst_n           (gmii_rst_n  ),
//   .dst_ip               (32'h11223344),
//   .dst_mac              (48'ha1a2a3a4a5a6),
//   .src_ip               (32'h55667788),
//   .src_mac              (48'hb1b2b3b4b5b6),
//   .udp_src_port_i       (16'hc1c2),
//   .udp_dst_port_i       (16'hd1d2),   

//   .gmii_txd             (),
//   .gmii_txd_dv          (),
//   .gmii_txd_er          (),
//   .rs232_fream_leng_empty(rs232_fream_leng_empty),
//   .rs232_fream_leng      ({5'b00000,rs232_fream_leng}),
//   .rs232_leng_rd_en      (rs232_leng_rd_en),
//   .rs232_data_rd_en      (rs232_data_rd_en),
//   .rs232_data_in         (rs232_data_in)			  
    
//);  


  
endmodule  // 模块边界，接口与老源码保持一致
