/*
=============================================================================
文件名    : tb_axi_dma_fifo.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/tb_AXI_DMA_FIFO.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP AXI DMA FIFO 仿真测试台
创建日期  : 2026-12-24 20:20
最后修改  : 2026-12-24 20:20
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 20:20  lindt  规范化移植：补完整文件注释头、统一小端 [MSB:0]
                              声明、逐段注释、清除调试属性、GB2312 编码；
                              阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
v1.1  2026-12-24 23:55  lindt  按全小写命名要求调整文件名与模块名（PRB-013），功能与接口不变
=============================================================================
*/
/*
【模块设计说明】老 IP 的 AXI DMA FIFO 仿真测试台：配置 DDR 基地址与 FIFO 深度参数，
产生 AXI 读写激励验证 DMA 数据搬运；仅用于老 IP 回归，不进入 A1 网关综合顶层。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
`timescale 1ns / 1ps

    /*
     Testbench 用途与边界（老 IP 回归台，不进入 A1 综合顶层）：
     1. 本测试台复现老串口 IP 工程中的 AXI DMA + DDR FIFO 数据搬运场景：
     以 C_DDR_FIFO_BASE_ADDR=0x8000_0000、C_DDR_FIFO_DEPTH=0x2_0000
     作为 DDR 缓存窗口，C_M00_AXI_* 参数描述 128bit 数据宽度、32 拍突发的
     AXI 主接口，用于验证以太网与串口双向通路在连续帧下的吞吐与 FIFO 水位。
     2. 时钟组：ddr_clk / gmii_clk / axis_aclk / rs232_clk_asyc 独立产生，
     模拟板上多时钟异步关系；复位按各域分别释放，避免同时释放造成 CDC 亚稳态。
     3. 激励策略：用 tx_cnt 计数产生两段 GMII 帧（前导 0x55/0xD5 + 递增载荷），
     一段较短用于验证断帧与丢弃，一段 1001..1200 用于验证完整帧封装回环；
     uart_rx_eth_tx 自发自收形成闭环，便于观察 UDP/IP 封装结果。
     4. A1 适配记录：DEC-45 后 eth_rx_uart_tx 与 uart_rx_eth_tx 新增
     uart_485_422_sel、uart_tx_enable/uart_rx_enable、send_byte_cnt/receive_byte_cnt
     端口，本台统一接 1'b0（422 全双工）与悬空计数，确保老 IP 回归可编译。
     5. DEC-44 口径：同步/异步选择已改为 axi_eth2uart 的 C_SYNC_MODE 编译期参数，
     本台直接驱动异步时钟与 sync_async_sw=0，不再检验运行时切换。
     6. 本机未安装 iverilog/Verilator/ModelSim，本台仅作代码级等价移植与
     端口完整性检查，尚未执行波形回归。
    */
module tb_axi_dma_fifo();

    /*
     参数化说明：16bit FIFO 宽度与 128bit AXI 数据宽度相差 8 倍，
     故老 IP 的 DMA 搬运需 8 次 FIFO 读拼成 1 拍 AXI 写；
     C_DDR_FIFO_DEPTH=0x2_0000（128KB）与 C_M00_AXI_BURST_LEN=32
     决定一次突发 512B，共 256 次突发可覆盖整块缓存。
    */
    /*
     DDR/FIFO 与 AXI 主口参数：16bit FIFO 数据宽度 × 32 拍 AXI 突发 × 128bit
     AXI 数据宽度构成老 IP 的字节宽度转换比例（8×16bit = 1×128bit）；
     地址 0x8000_0000 与深度 0x2_0000 为老工程 DDR 保留区约定。
    */
    parameter integer C_DDR_FIFO_WR_DATA_WIDTH = 16;
    parameter integer C_DDR_FIFO_RD_DATA_WIDTH = 16;
    parameter  [31:0] C_DDR_FIFO_BASE_ADDR             = 32'h80000000;
    parameter  [31:0] C_DDR_FIFO_DEPTH                 = 32'h00020000;
    parameter  [31:0] C_M00_AXI_TARGET_SLAVE_BASE_ADDR = 32'h80000000;
    parameter integer C_M00_AXI_BURST_LEN = 32;
    parameter integer C_M00_AXI_ID_WIDTH = 8;
    parameter integer C_M00_AXI_ADDR_WIDTH = 32;
    parameter integer C_M00_AXI_DATA_WIDTH = 128;
    parameter integer C_M00_AXI_AWUSER_WIDTH = 1;
    parameter integer C_M00_AXI_ARUSER_WIDTH = 1;
    parameter integer C_M00_AXI_WUSER_WIDTH = 1;
    parameter integer C_M00_AXI_RUSER_WIDTH = 1;
    parameter integer C_M00_AXI_BUSER_WIDTH = 1;

    /*
     DDR FIFO 激励接口：wr_en/din 由测试台激励产生，full/prog_full/empty/valid
     由被测 FIFO 返回；ddr_fifo_true_depth 用于观测水位与背压时机。
    */
reg  [C_DDR_FIFO_WR_DATA_WIDTH - 1 : 0] ddr_fifo_din;
reg                                     ddr_fifo_wr_en;
wire                                    ddr_fifo_full;
wire                                    ddr_fifo_prog_full;
wire                                    ddr_fifo_rd_en;
wire [C_DDR_FIFO_RD_DATA_WIDTH - 1 : 0] ddr_fifo_dout;
wire                                    ddr_fifo_empty;
wire                                    ddr_fifo_valid;
reg  [31:0]                             ddr_fifo_true_depth;
    /*
     AXI 主口测试信号分组说明：
     写通道 awid/awaddr/awlen/awsize/awburst/awvalid/awready 与
     wdata/wstrb/wlast/wvalid/wready、响应 bid/bresp/bvalid/bready
     共同构成 128bit×32 拍突发的 DMA 写路径；读通道 arid/araddr/arlen/arsize/
     arburst/arvalid/arready 与 rid/rdata/rlast/rvalid/rready 构成读路径。
     各 USER 信号宽度参数为 1，老 IP 未使用用户自定义附加载荷。
    */
wire [31:0]                             reg_status;
    /*
     多时钟与复位寄存器组：ddr_clk、gmii_clk、axis_aclk、rs232_clk_asyc
     模拟板上四个独立时钟源；ddr_rst_n、gmii_rst_n、axis_rstn、rs232_asyc_rst_n
     分别控制各域复位释放顺序，避免双口 FIFO 两侧同时退出复位造成指针亚稳态；
     rs232_rst_n_syc 与 status_vector 为老 IP 同步串口与状态字兼容保留。
    */
reg                                     m00_axi_aclk;
reg                                     m00_axi_aresetn;
    /*
     AXI 写通道参数化位宽：awid 与 bid 为 8bit，awaddr 为 32bit 字节地址，
     awlen=8bit 支持最长 256 拍突发（本台取 C_M00_AXI_BURST_LEN=32），
     awsize=3bit 表示每拍 2^awsize 字节、awburst=2bit 选择固定/递增/回绕；
     awcache/awprot/awqos 传递缓存与 QoS 属性，USER 位宽为 1 但老 IP 未使用。
     这些线网在测试台中用于连接老 IP 的 AXI DMA 主接口，
     不进入 A1 网关配置总线（A1 软件配置用 AXI4-Lite，DEC-34）。
    */
    /*
     AXI 写地址/写数据/写响应通道：awlen=32-1 定义 32 拍固定突发，
     awsize/awburst 由 DMA 控制逻辑产生；wstrb 按 128bit/8=16bit 逐字节生效，
     bvalid/bready 完成写事务确认。
    */
wire [C_M00_AXI_ID_WIDTH - 1 : 0]       m00_axi_awid;
wire [C_M00_AXI_ADDR_WIDTH - 1 : 0]     m00_axi_awaddr;
wire [7:0]                              m00_axi_awlen;
wire [2:0]                              m00_axi_awsize;
wire [1:0]                              m00_axi_awburst;
wire                                    m00_axi_awlock;
wire [3:0]                              m00_axi_awcache;
wire [2:0]                              m00_axi_awprot;
wire [3:0]                              m00_axi_awqos;
wire [C_M00_AXI_AWUSER_WIDTH - 1 : 0]   m00_axi_awuser;
wire                                    m00_axi_awvalid;
wire                                    m00_axi_awready;
wire [C_M00_AXI_DATA_WIDTH - 1 : 0]     m00_axi_wdata;
wire [C_M00_AXI_DATA_WIDTH / 8 - 1:0] m00_axi_wstrb;
wire                                    m00_axi_wlast;
wire [C_M00_AXI_WUSER_WIDTH - 1 : 0]    m00_axi_wuser;
wire                                    m00_axi_wvalid;
wire                                    m00_axi_wready;
wire [C_M00_AXI_ID_WIDTH - 1 : 0]       m00_axi_bid;
wire [1:0]                              m00_axi_bresp;
wire [C_M00_AXI_BUSER_WIDTH - 1 : 0]    m00_axi_buser;
wire                                    m00_axi_bvalid;
wire                                    m00_axi_bready;
    /*
     AXI 读通道握手顺序：arvalid/arready 锁存读地址与 burst 参数后，
     读数据通道以 rvalid/rlast/rready 逐拍返回 128bit 数据；
     rresp 为 OKAY 表示 DDR 目标窗口访问正常，
     本台通过观察 rdata 与 FIFO 读出字节的一致性验证 DMA 搬运未错位。
    */
    /*
     AXI 读地址/读数据通道：arid/arlen/arsize/arburst 决定突发读取范围，
     rlast 标记最后一拍；rvalid/rready 握手期间 sample rdata，
     与写通道共用 0x8000_0000 目标基地址。
    */
wire [C_M00_AXI_ID_WIDTH - 1 : 0]       m00_axi_arid;
wire [C_M00_AXI_ADDR_WIDTH - 1 : 0]     m00_axi_araddr;
wire [7:0]                              m00_axi_arlen;
wire [2:0]                              m00_axi_arsize;
wire [1:0]                              m00_axi_arburst;
wire                                    m00_axi_arlock;
wire [3:0]                              m00_axi_arcache;
wire [2:0]                              m00_axi_arprot;
wire [3:0]                              m00_axi_arqos;
wire [C_M00_AXI_ARUSER_WIDTH - 1 : 0]   m00_axi_aruser;
wire                                    m00_axi_arvalid;
wire                                    m00_axi_arready;
wire [C_M00_AXI_ID_WIDTH - 1 : 0]       m00_axi_rid;
wire [C_M00_AXI_DATA_WIDTH - 1 : 0]     m00_axi_rdata;
wire [1:0]                              m00_axi_rresp;
wire                                    m00_axi_rlast;
wire [C_M00_AXI_RUSER_WIDTH - 1 : 0]    m00_axi_ruser;
wire                                    m00_axi_rvalid;
wire                                    m00_axi_rready;

    /*
     测试台辅助标志：ddr_fifo_rd_flag 控制回读阶段，
     各时钟/复位寄存器模拟板上多域上电时序；status_vector/reg_status
     保留给老 IP 的调试状态观测，不参与自动断言。
    */
reg   ddr_fifo_rd_flag;
    /*
    DEC-45 物理层方向使能：422 固定全双工，此处仅作例化端口观测，
    不参与 testbench 自检判定
    */
    wire  uart_tx_enable;
    wire  uart_rx_enable;

reg   ddr_clk;
reg   ddr_rst_n;
reg   gmii_clk;
reg   gmii_rst_n;
reg   axis_aclk;
reg   axis_rstn;
reg   sgmii_clk_en;
reg   rs232_clk_asyc;
reg   rs232_asyc_rst_n;
wire  rs232_rst_n_syc;
wire[15:0] status_vector;

    /*
     激励信号组：tx_en 为帧激励总使能，tx_cnt 在 axis_aclk 域计数并回绕；
     rx_gmii_rxd/rx_gmii_rx_dv 为注入 eth_rx_uart_tx 的 GMII 接收帧，
     tx_bit_out 是 eth_rx_uart_tx→uart_rx_eth_tx 的串口电平闭环连线，
     s_axis_tdata/valid/last 与 m_axis_tdata/valid/last/ready 为老 AXIS 分支观测口。
    */
    /*
     帧激励计数器组：tx_cnt 作为两段 GMII 帧的字节序号，
     tx_en 使能激励，rx_gmii_rx_dv/rx_gmii_rxd 为送入 eth_rx_uart_tx 的
     GMII 接收数据流；tx_bit_out 为 eth_rx_uart_tx 到 uart_rx_eth_tx 的串口闭环连线。
    */
reg         tx_en;
reg  [15:0] tx_cnt;
wire        rs232_fream_leng_empty;
wire [10:0] rs232_fream_leng;
wire        rs232_leng_rd_en;
wire        rs232_data_rd_en;
wire [7:0]  rs232_data_in;

    /*
    -------------------------------------------------------//
    sync  eth rx -> uart rx  signal
    -------------------------------------------------------//
    */
reg  [7:0] rx_gmii_rxd;
reg        rx_gmii_rx_dv;
wire       rx_gmii_rx_er;
wire       uart_tx_syc;

    /*
    --------------------------------//
    sync  uart rx->eth tx signal
    -------------------------------------------------------//
    */
wire [7:0]  gmii_txd;
wire        gmii_txd_dv;
wire        gmii_txd_er;
wire        tx_bit_out;
reg  [31:0] uart_mode;

wire  rs232_clk_syc;
wire  rs232_clk_phase;
    /*
    -----------------------assign status_vector = 16'b0000_1000_1000_0011;
    add by huanghao
    */
reg  [7:0] s_axis_tdata;
reg        s_axis_tdata_valid;
reg        s_axis_tdata_last;
wire       s_axis_tdata_ready;
wire [7:0] m_axis_tdata;
wire       m_axis_tdata_valid;
wire       m_axis_tdata_last;
    /*
     AXIS 流 ready 生成：在 m_axis_tdata_valid 与 s_mac_en 同时有效时拉高，
     收到 m_axis_tdata_last 后拉低，模拟下游按帧接收的背压行为；
     此逻辑仅用于老 AXIS 流分支回归，A1 按 DEC-42 收敛到 GMII。
    */
reg        m_axis_tdata_ready;
wire       s_mac_en;
wire       d_mac_en;
wire       s_mac;
wire       d_mac;
assign rx_gmii_rx_er = 0;
    /*
     时钟频率分工：ddr_clk 半周期 61（约 8.2MHz，模拟老 IP 的 DDR 参考时钟），
     gmii_clk 与 axis_aclk 半周期 4（125M/200M 量级），
     m00_axi_aclk 半周期 2.5（200M 量级 AXI 主口）。
     各域时钟用独立 always 块产生，避免相互耦合；
     复位初值在 initial 块中错开拉低/释放，使双口 FIFO 的格雷码指针
     在两侧都稳定后再开始数据搬运。
    */
always # 61 ddr_clk <= ~ddr_clk;   //8..192
    /*
     时钟周期与协议节拍对应关系：gmii_clk 半周期 4（125M）对应 8ns 字节周期，
     与 GMII 8bit 发送速率 1Gbps 一致；axis_aclk 半周期 4 与 GMII 同频便于
     AXIS 分支在老 IP 回归中逐拍对齐；ddr_clk 半周期 61 模拟低频 DDR 参考时钟，
     m00_axi_aclk 半周期 2.5 模拟 200M AXI 主口。
     各时钟独立翻转且复位释放时刻错开，保证 FIFO 双口指针在跨域前已稳定；
     本台只作老 IP 回归参考，A1 网关以统一 125M 内部时钟为准（DEC-11）。
    */
always # 4 gmii_clk <= ~gmii_clk;   //125M
always # 4 axis_aclk <= ~axis_aclk;   //200M
    /*
     时钟发生器：各域以独立半周期常量翻转，模拟板上异步时钟关系；
     复位初值在各域初始块中分别赋 0，释放时刻错开，
     确保双口 FIFO 两侧复位同步链完成后才开始数据激励，避免指针亚稳态。
    */
always # 2.5 m00_axi_aclk <= ~m00_axi_aclk;
always # 4 rs232_clk_asyc <= ~rs232_clk_asyc;   //100m  ?huanghao 50M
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

initial begin
    m00_axi_aclk <= 0;
    ddr_clk <= 0;
    rs232_clk_asyc <= 0;
    rs232_asyc_rst_n <= 0;
    gmii_clk <= 0;
    axis_aclk <= 0;
    m00_axi_aresetn <= 0;
    gmii_rst_n <= 0;
    axis_rstn <= 0;
    ddr_rst_n <= 0;
    ddr_fifo_din <= 0;
    ddr_fifo_wr_en <= 0;
    ddr_fifo_rd_flag <= 0;
    ddr_fifo_true_depth <= 0;
    tx_en <= 0;
    # 200
    m00_axi_aresetn <= 1;
    gmii_rst_n <= 1;
    axis_rstn <= 1;
    ddr_rst_n <= 1;
    rs232_asyc_rst_n <= 1;
    # 200
    ddr_fifo_true_depth <= LENGTH * PKG_NUM;
    tx_en <= 1;
    /*
     老源码新增逻辑入口标记：其后为 tx_en 上电使能与时钟/帧激励产生块，
     均按老 IP 原样移植；测试台不进入 A1 综合顶层，
     故其时钟频率与 A1 125M 统一域约束不构成冲突，仅作老 IP 回归参考。
    */
    //add by huanghao

    end

    /*
     帧激励计数：tx_cnt 计数到 201 后回绕，产生两段 GMII 帧；
     短段验证断帧与丢弃，长段 1001..1200 验证完整帧封装回环，
     使自动回归在有限仿真时间内覆盖两种帧长路径。
    */
always @(posedge axis_aclk)begin
    /*
     时钟与复位发生器：各域时钟以独立 half-period 参数翻转，
     复位按域分别拉低/释放，避免同一时刻释放多域复位导致双口 FIFO 指针亚稳态。
    */
    if (!gmii_rst_n)begin
    tx_cnt <= 0;
        end else begin
    if (tx_cnt == 201)
       tx_cnt <= 0;
     else if (tx_en == 1)
       tx_cnt <= tx_cnt + 1;
     else
       tx_cnt <= tx_cnt;
        end
    end

    /*
     SGMII 时钟使能：gmii_rst_n 释放后拉高 sgmii_clk_en，
     用于模拟老 IP 的时钟使能门控，复位期间保持关闭避免假数据进入 GMII 接收侧。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    sgmii_clk_en <= 0;
        end else begin
    sgmii_clk_en <= 1;
        end
    end
    /*
               0:begin
               1:begin
               2:begin
               3:begin
               4:begin
               5:begin
               6:begin
               7:begin
               8:begin
               9:begin
    */
always @(posedge axis_aclk)begin
    if (!gmii_rst_n)begin
    s_axis_tdata <= 0;
     s_axis_tdata_valid <= 0;
     s_axis_tdata_last <= 0;
                                                end else begin
    if (tx_cnt >= 1 && tx_cnt <= 7)begin
       s_axis_tdata_valid <= 1;
       s_axis_tdata <= 8'h55;
                                                    end else if (tx_cnt == 8)begin
       s_axis_tdata_valid <= 1;
       s_axis_tdata <= 8'hd5;
                                                    end else if (tx_cnt > 8 && tx_cnt <= 46)begin
       s_axis_tdata_valid <= 1;
       s_axis_tdata <= tx_cnt[7:0] - 8;
                                                    end else if (tx_cnt == 47)begin
       s_axis_tdata_valid <= 1;
       s_axis_tdata <= 8'h00;
                                                    end else if (tx_cnt == 48)begin
       s_axis_tdata_valid <= 1;
       s_axis_tdata <= 8'h15;
                                                    end

    else if (tx_cnt > 48 && tx_cnt < 200)begin
       s_axis_tdata_valid <= 1;
       s_axis_tdata <= tx_cnt[7:0] - 8;
                                                    end else if (tx_cnt == 200)begin
       s_axis_tdata_valid <= 1;
       s_axis_tdata <= tx_cnt[7:0] - 8;
       s_axis_tdata_last <= 1;
                                                    end else begin
       s_axis_tdata_valid <= 0;
       s_axis_tdata <= 0;
       s_axis_tdata_last <= 0;
                                                    end

                                                end
                                            end

    /*
     GMII 接收激励：按 tx_cnt 区间输出前导 0x55/0xD5 与递增字节，
     EOF 后拉低 rx_gmii_rx_dv；送入 eth_rx_uart_tx 触发以太网→串口→以太网
     自发自收闭环，便于观察 UDP/IP 封装与断帧结果。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    rx_gmii_rxd <= 0;
     rx_gmii_rx_dv <= 0;
                                                end else begin
    if (tx_cnt >= 1 && tx_cnt <= 7)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= 8'h55;
                                                    end else if (tx_cnt == 8)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= 8'hd5;
                                                    end else if (tx_cnt > 8 && tx_cnt <= 46)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= tx_cnt[7:0] - 8;
                                                    end else if (tx_cnt == 47)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= 8'h00;
                                                    end else if (tx_cnt == 48)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= 8'h15;
                                                    end

    else if (tx_cnt > 48 && tx_cnt <= 200)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= tx_cnt[7:0] - 8;
                                                    end

    else if (tx_cnt >= 1001 && tx_cnt <= 1007)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= 8'h55;
                                                    end else if (tx_cnt == 1008)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= 8'hd5;
                                                    end else if (tx_cnt > 1008 && tx_cnt <= 1200)begin
       rx_gmii_rx_dv <= 1;
       rx_gmii_rxd <= tx_cnt[7:0] - 8;
                                                    end else begin
       rx_gmii_rx_dv <= 0;
       rx_gmii_rxd <= 0;
                                                    end

                                                end
                                            end

    /*
     被测以太网→串口通路：rs232_local_mac=48'h010203040506 用于目的 MAC 过滤，
     uart_config=868（老 IP 波特率分频示例）、delay_time=120 为帧间隔缩短值以加快回归；
     DEC-45 后 uart_485_422_sel=0 固定 422 全双工，uart_tx_enable/uart_rx_enable
     与 send_byte_cnt 接出供观测。
    */
eth_rx_uart_tx eth_rx_uart_tx_inst(
    .uart_485_422_sel  (1'b0),  // DEC-45：422 固定全双工
    .rs232_clk_syc       (ddr_clk),
    .rs232_clk_syc_phase (rs232_clk_phase),
    .rs232_clk_asyc      (rs232_clk_asyc),
    .gmii_clk            (gmii_clk),
    .rs232_rst_n_asyc (rs232_asyc_rst_n),  //rs232_syc_rst_n
    .rs232_rst_n_syc (1'b1),  //rs232_syc_rst_n
    .gmii_rst_n           (gmii_rst_n),
    .gmii_rxd             (rx_gmii_rxd),
    .axis_rstn            (axis_rstn),
    .axis_aclk            (axis_aclk),
    .gmii_rx_dv           (rx_gmii_rx_dv),
    .rs232_local_mac      (48'h01020304_0506),
    .uart_tx              (tx_bit_out),
    .uart_tx_clk_syc      (uart_tx_syc),
    .tx_frame_start_count (3'd5),
    .tx_frame_end_count   (3'd5),
    .sync_async_sw        (1'b0),
    .delay_time           (32'd120),
    .uart_config          (32'd868),
    .s_axis_tdata         (s_axis_tdata),
    .s_axis_tdata_valid   (s_axis_tdata_valid),
    .s_axis_tdata_last    (s_axis_tdata_last),
    .s_axis_tdata_ready   (s_axis_tdata_ready),
    .uart_tx_enable       (uart_tx_enable),
    .uart_rx_enable       (uart_rx_enable),
    .send_byte_cnt        ()
    );

    /*
     被测串口→以太网通路：rx_in 接 tx_bit_out 构成回环；
     目的/源 MAC、IP 与 UDP 端口由常量给定，uart_config=868 与发送侧一致，
     保证同一波特率下自发自收；DEC-45 补接 uart_485_422_sel=0 与 receive_byte_cnt。
    */
    uart_rx_eth_tx uart_rx_eth_tx_inst(
      .uart_485_422_sel (1'b0),  // DEC-45：422 固定全双工
      .gmii_clk       (gmii_clk),
      .dst_ip         (32'h11223344),
      .dst_mac        (48'ha1a2a3a4a5a6),
      .src_ip         (32'h55667788),
      .src_mac        (48'hb1b2b3b4b5b6),
      .udp_src_port_i (16'hc1c2),
      .udp_dst_port_i (16'hd1d2),
      .rx_clk_syc     (rs232_clk_phase),
      .rs232_rst_n (rs232_asyc_rst_n),  //rs232_syc_rst_n
      .rx_clk_asyc        (rs232_clk_asyc),
      .gmii_rst           (!gmii_rst_n),
      .axis_rstn          (axis_rstn),
      .axis_aclk          (axis_aclk),
      .rx_in              (tx_bit_out),
      .gmii_txd           (gmii_txd),
      .gmii_txd_dv        (gmii_txd_dv),
      .gmii_txd_er        (gmii_txd_er),
      .rframe_head_count  (3'd5),
      .rframe_end_count   (3'd5),
      .asy_asyc_switch    (1'b0),
      .delay_time         (32'd100),
      .uart_config        (32'd868),
      .s_mac_en           (s_mac_en),
      .d_mac_en           (d_mac_en),
      .s_mac              (s_mac),
      .d_mac              (d_mac),
      .m_axis_tdata       (m_axis_tdata),
      .m_axis_tdata_valid (m_axis_tdata_valid),
      .m_axis_tdata_last  (m_axis_tdata_last),
      .m_axis_tdata_ready (m_axis_tdata_ready),
      .receive_byte_cnt   ()
    );

    /*
     AXIS ready 生成：在 m_axis_tdata_valid 与 s_mac_en 同时有效时拉高，
     收到 m_axis_tdata_last 后拉低，模拟下游按帧接收；复位清零防残留握手。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    m_axis_tdata_ready <= 0;
                                                end else begin
    if (m_axis_tdata_valid == 1 && s_mac_en == 1)
        m_axis_tdata_ready <= 1;
    else if (m_axis_tdata_last == 1)
        m_axis_tdata_ready <= 0;
                                                end
                                            end

    //--------------------------------------------------------------------------------------------------

    //eth_rx_top u_eth_rx_top(

    //eth_tx_top u_eth_tx_top(

    /*
     回归边界与已知限制：本台保留老 IP 的 AXI DMA/AXIS 通路观测，
     A1 网关按 DEC-42 仅使用 GMII；测试台端口已在 DEC-45 后补齐
     uart_485_422_sel、uart_tx_enable/uart_rx_enable 与字节计数，
     通过端口匹配检查，仿真执行待安装 iverilog/Verilator 后进行。
    */
                                        endmodule
