/*
=============================================================================
文件名    : axi_eth2uart.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/axi_eth2uart.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老串口 IP 顶层（AXI4-Lite + 以太网 + UART 集成）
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
=============================================================================
*/
/*
【模块设计说明】老串口 IP 顶层：集成 AXI4-Lite 寄存器从接口、GMII 以太网收发与 8 路 UART 通道例化。
本文件为 B 方案逐份移植后的阶段二改动载体：时钟统一到 125M，RS-422 固定全双工（DEC-45），
同步/异步选择由 generate if C_SYNC_MODE 在编译期裁剪（DEC-44），C_SYNC_MODE=1 综合期报错。
AXIS 相关端口为老 IP 兼容保留，A1 仅使用 GMII 通路（DEC-42）。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
`timescale 1 ns / 1 ps
/*
 顶层集成与时钟域边界（为什么这样组织）：
 1. 本文件是老串口 IP 的顶层包装，集成 AXI4-Lite 寄存器从接口 axi_eth2uart_reg、
 以太网接收→UART 发送通路 eth_rx_uart_tx、以及 UART 接收→以太网发送通路 uart_rx_eth_tx；
 两条通路共享同一套由寄存器文件输出的 IP 配置字，避免软件重复配置两处。
 2. AXI 配置总线运行在 s_axi_aclk（A1 统一 125M，DEC-34/41 的软件侧为 100M AXI4-Lite，
 由顶层 reg_ctrl 完成跨时钟域分发）；寄存器输出的配置字只在协议空闲时被采样，
 因此本层不需要为每个配置字加握手信号。
 3. 时钟分工：s_axi_aclk 同时作为异步串口 125M 工作时钟 rs232_clk_asyc；
 axis_aclk 为老 IP 的流接口读时钟；gmii_clk 为 GMII 收发时钟。
 跨域数据全部由双口 FIFO 传递，单比特控制信号在目的域两级同步，避免亚稳态扩散。
 4. DEC-44 落实：C_SYNC_MODE 编译期选择同步/异步通路。老源码 syc_asyc_switch 是
 只写不读的悬空假开关，同步采样从未接通；A1 取 C_SYNC_MODE=0，只生成异步通路，
 取 1 时在综合展开阶段用 initial/$finish 显式报错，防止静默生成无功能的空硬件。
 5. DEC-45 落实：uart_485_422_sel 只送到发送侧做 RS-485 半双工方向控制；
 RS-422 固定全双工，uart_tx_enable 与 uart_rx_enable 在 422 模式下恒为 1，
 不再由寄存器 slv_reg21 的 [1:0] 方向位控制（保留读写兼容位）。
 6. DEC-42/43 口径：本文件为 B 方案老串口源码规范化移植后的阶段二改动载体，
 A1 最终以太网侧只使用 GMII，AXIS 端口仅因老 IP 接口兼容而保留；
 CAN 侧不复用本文件，按规范另行重写。
 7. 计数器语义：send_byte_cnt 与 receive_byte_cnt 为 32 位回绕计数，
 分别由 eth_rx_uart_tx 与 uart_rx_eth_tx 累加，经寄存器文件供软件读清零（DEC-20）。
*/
    module axi_eth2uart #
    (
        parameter integer C_S_AXI_DATA_WIDTH = 32,
        parameter integer C_S_AXI_ADDR_WIDTH = 7,
        parameter integer C_PIF_TYPE_GMII_AXIS = 0,
        parameter integer C_SYNC_MODE = 0   // DEC-44：0=异步串口（A1 取 0）；1=同步协议未定义，综合期报错
    )
    (
    /*
     AXI4-Lite 从接口：对齐 32bit 数据宽度与 7bit 字节地址（128B 寄存器窗口），
     所有握手信号由 axi_eth2uart_reg 产生，本层仅做直通，保证寄存器偏移与老源码一致。
    */
        input  wire                                     s_axi_aclk        ,
        input  wire                                     s_axi_aresetn     ,
        input  wire  [C_S_AXI_ADDR_WIDTH - 1 : 0]       s_axi_awaddr      ,
        input  wire  [2:0]                              s_axi_awprot      ,
        input  wire                                     s_axi_awvalid     ,
        output wire                                     s_axi_awready     ,
        input  wire  [C_S_AXI_DATA_WIDTH - 1 : 0]       s_axi_wdata       ,
        input  wire  [(C_S_AXI_DATA_WIDTH / 8) - 1 : 0] s_axi_wstrb       ,
        input  wire                                     s_axi_wvalid      ,
        output wire                                     s_axi_wready      ,
        output wire  [1:0]                              s_axi_bresp       ,
        output wire                                     s_axi_bvalid      ,
        input  wire                                     s_axi_bready      ,
        input  wire  [C_S_AXI_ADDR_WIDTH - 1 : 0]       s_axi_araddr      ,
        input  wire  [2:0]                              s_axi_arprot      ,
        input  wire                                     s_axi_arvalid     ,
        output wire                                     s_axi_arready     ,
        output wire  [C_S_AXI_DATA_WIDTH - 1 : 0]       s_axi_rdata       ,
        output wire  [1:0]                              s_axi_rresp       ,
        output wire                                     s_axi_rvalid      ,
        input  wire                                     s_axi_rready      ,
    /*
     物理串口与 GMII 接口：uart_rx/uart_tx 为异步串行电平，uart_tx_enable/uart_rx_enable
     为 DEC-45 后输出的方向使能；gmii_rxd/txd 为 8bit 数据 + DV/ER 标准 GMII 信号。
    */
        input  wire                                     rx_rs232_clk_syc  ,
        input  wire                                     uart_rx           ,
        output wire                                     uart_tx           ,
        output wire                                     uart_tx_enable    ,
        output wire                                     uart_rx_enable    ,
        output wire                                     uart_tx_clk_syc   ,
        input  wire                                     axis_aclk         ,
        input  wire                                     axis_rstn         ,
        input  wire                                     gmii_clk          ,
    /*
     GMII 物理接口复位低有效，与 s_axi_aresetn 可异步释放；
     eth_rx_uart_tx 与 uart_rx_eth_tx 均只用 gmii_rst_n 复位 GMII 侧状态机，
     串口侧由 s_axi_aresetn 复位，避免单一复位网络扇出过大（§7.3.2）。
    */
        input  wire                                     gmii_rst_n        ,
        input  wire  [7:0]                              gmii_rxd          ,
        input  wire                                     gmii_rx_dv        ,
        output wire  [7:0]                              gmii_txd          ,
        output wire                                     gmii_txd_dv       ,
        output wire                                     gmii_txd_er       ,
    //axi port

    /*
     AXIS/MAC 旁路端口：老 IP 顶层保留用于与原软件驱动兼容；
     A1 仅使用 GMII 通路，这些端口在顶层按 DEC-42 裁剪时统一收口。
    */
        input  wire                                     m_axis_tdata_ready,
        output wire  [7:0]                              m_axis_tdata      ,
        output wire                                     m_axis_tdata_last ,
        output wire                                     m_axis_tdata_valid,
        output wire  [47:0]                             d_mac             ,
        output wire  [47:0]                             s_mac             ,
        output wire                                     d_mac_en          ,
        output wire                                     s_mac_en          ,
        input  wire  [7:0]                              s_axis_tdata      ,
        input  wire                                     s_axis_tdata_valid,
        input  wire                                     s_axis_tdata_last ,
        output wire                                     s_axis_tdata_ready
    );

    /*
     寄存器文件到两条数据通路的派生配置：IP/MAC/端口用于封装 UDP 帧与过滤接收帧，
     这些值由软件经 AXI 写入后长期保持，仅在复位时恢复默认。
    */
    wire [31:0] src_ip;
    wire [47:0] src_mac;
    wire [31:0] dst_ip;
    wire [47:0] dst_mac;
    wire [15:0] src_port;
    wire [15:0] dst_port;

/*
---------------------------------------------------------------------
发送端
---------------------------------------------------------------------
*/
    /*
     发送侧配置字：syc_clk_cnt/delay_time/uart_config 与 tx_frame_*_count
     均来自寄存器文件；同步时钟在 DEC-44 后不再用于采样，仅参数接口留作兼容。
    */
    wire [31:0] syc_clk_cnt;
    wire [31:0] delay_time;
    wire        sync_async_sw;
    wire [2:0]  tx_frame_start_count;
    wire [2:0]  tx_frame_end_count;
    wire [31:0] uart_config;

/*
---------------------------------------------------------------------
接收端
---------------------------------------------------------------------
*/
    wire [2:0] rx_frame_start_count;
    wire [2:0] rx_frame_end_count;

    /*
     复位与模式选择：rs232_rst_n_syc 在异步模式下直接跟随 s_axi_aresetn，
     使同步/异步两条分支的复位释放时刻一致； uart_485_422_sel 从寄存器透传至两个发送核心。
    */
    wire  rs232_rst_n_syc;
    wire  tx_rs232_clk_syc;
    wire  tx_rs232_clk_syc_phase;

    /*
     统计与物理模式：send_byte_cnt/receive_byte_cnt 为 32 位回绕计数，回送寄存器文件供读取；
     uart_485_422_sel 来自 slv_reg22[0]，仅控制 RS-485 半双工方向，422 固定全双工（DEC-45）。
    */
        wire [31:0] send_byte_cnt;
        wire [31:0] receive_byte_cnt;
        wire uart_485_422_sel;   //1=RS-485 半双工  0=RS-422 全双工（DEC-45）

    /*
     AXI 寄存器从接口例化：把软件下发的波特率分频、帧间隔、MAC/IP/端口与模式选择
     展开为并行控制字，同时回收两个方向的字节计数供状态寄存器读取。
    */
// Instantiation of Axi Bus 接口 S_AXI
    axi_eth2uart_reg # (
        .C_S_AXI_DATA_WIDTH (C_S_AXI_DATA_WIDTH),
        .C_S_AXI_ADDR_WIDTH (C_S_AXI_ADDR_WIDTH)
    ) axi_eth2uart_reg_inst (
        .s_axi_aclk           (s_axi_aclk),
        .s_axi_aresetn        (s_axi_aresetn),
        .s_axi_awaddr         (s_axi_awaddr),
        .s_axi_awprot         (s_axi_awprot),
        .s_axi_awvalid        (s_axi_awvalid),
        .s_axi_awready        (s_axi_awready),
        .s_axi_wdata          (s_axi_wdata),
        .s_axi_wstrb          (s_axi_wstrb),
        .s_axi_wvalid         (s_axi_wvalid),
        .s_axi_wready         (s_axi_wready),
        .s_axi_bresp          (s_axi_bresp),
        .s_axi_bvalid         (s_axi_bvalid),
        .s_axi_bready         (s_axi_bready),
        .s_axi_araddr         (s_axi_araddr),
        .s_axi_arprot         (s_axi_arprot),
        .s_axi_arvalid        (s_axi_arvalid),
        .s_axi_arready        (s_axi_arready),
        .s_axi_rdata          (s_axi_rdata),
        .s_axi_rresp          (s_axi_rresp),
        .s_axi_rvalid         (s_axi_rvalid),
        .s_axi_rready         (s_axi_rready),
        .syc_asyc_switch      (sync_async_sw),
        .tx_frame_start_count (tx_frame_start_count),
        .tx_frame_end_count   (tx_frame_end_count),
        .rx_frame_start_count (rx_frame_start_count),
        .rx_frame_end_count   (rx_frame_end_count),
        .src_ip               (src_ip),
        .src_mac              (src_mac),
        .dst_ip               (dst_ip),
        .dst_mac              (dst_mac),
        .src_port             (src_port),
        .dst_port             (dst_port),
        .uart_config          (uart_config),
        .delay_time           (delay_time),
        .syc_clk_cnt          (syc_clk_cnt),
        .send_byte_cnt        (send_byte_cnt),
        .receive_byte_cnt     (receive_byte_cnt),
        .uart_485_422_sel (uart_485_422_sel)   // 端口映射：0x58 bit0 模式选择（DEC-45）

    );

    /*
    DEC-44：老源码 syc_asyc_switch 为悬空假开关，clk_generator 产生的同步时钟
    从未接入同步采样逻辑。同步/异步选择改为编译期参数 C_SYNC_MODE：
    A1 顶层固定 0，仅保留异步通路；取 1 时在综合展开阶段报错，避免静默生成无效硬件。
    */
    generate
    /*
     编译期模式裁剪：A1 未定义同步串口的帧格式与时钟恢复策略，宁可综合期失败
     也不生成静默丢弃数据的硬件；异步分支将未使用的同步时钟固定为 0 以便综合优化。
    */
    /*
     编译期裁剪的工程理由：老源码靠 syc_asyc_switch 运行时切换
     却从未接通同步采样路径，属于静默功能缺口（DEC-44）。
     改为 parameter 后，综合器在 elaboration 阶段即可展开单一分支：
     A1 取 0 时同步时钟线被优化为常量 0，不占用任何逻辑；
     取 1 时 initial/$finish 显式中断综合，杜绝生成无功能硬件。
    */
        if (C_SYNC_MODE == 1) begin : GEN_SYNC_UNSUPPORTED   // 同步串口协议未在 A1 定义
        initial begin   // 综合期检查，禁止例化未定义同步协议
            $display("ERROR: C_SYNC_MODE=1 同步串口协议未定义，禁止实例化（DEC-44）");   // 报错说明
            $finish;   // 终止展开，避免生成无功能逻辑
                end
            end else begin : GEN_ASYNC_ONLY   // A1 默认异步模式
        assign tx_rs232_clk_syc = 1'b0;   // 异步模式不产生同步采样时钟
        assign tx_rs232_clk_syc_phase = 1'b0;   // 异步模式不产生同步相位时钟
        assign rs232_rst_n_syc = s_axi_aresetn;   // 同步复位线直接跟随系统复位
            end
        endgenerate

    /*
     以太网接收→UART 发送通路：eth_rx_top 在 gmii_clk 域解析帧并写入双口 FIFO，
     frame_tx_asyc 按帧长从 FIFO 取字节，asy_uart_tx 按 uart_config 的波特率逐位发出；
     三级流水通过字节/帧长 FIFO 解耦 gmii_clk 与 rs232_clk_asyc 两个时钟域。
    */
    // Add user 逻辑 here
    eth_rx_uart_tx # (
        .C_S_AXI_DATA_WIDTH   (C_S_AXI_DATA_WIDTH),
        .C_S_AXI_ADDR_WIDTH   (C_S_AXI_ADDR_WIDTH),
        .C_PIF_TYPE_GMII_AXIS (C_PIF_TYPE_GMII_AXIS)
    )
    eth_rx_uart_tx_inst(
        .uart_485_422_sel (uart_485_422_sel),

        .rs232_clk_syc        (tx_rs232_clk_syc),
        .rs232_clk_syc_phase  (tx_rs232_clk_syc_phase),
        .rs232_clk_asyc       (s_axi_aclk),
        .rs232_rst_n_asyc     (s_axi_aresetn),
        .rs232_rst_n_syc      (rs232_rst_n_syc),
        .axis_aclk            (axis_aclk),
        .axis_rstn            (axis_rstn),
        .gmii_clk             (gmii_clk),
        .gmii_rst_n           (gmii_rst_n),
        .gmii_rxd             (gmii_rxd),
        .gmii_rx_dv           (gmii_rx_dv),
        .rs232_local_mac      (src_mac),
        .tx_frame_start_count (tx_frame_start_count),
        .tx_frame_end_count   (tx_frame_end_count),
        .sync_async_sw        (sync_async_sw),
        .uart_tx              (uart_tx),
        .uart_tx_enable       (uart_tx_enable),
        .uart_rx_enable       (uart_rx_enable),
        .uart_tx_clk_syc      (uart_tx_clk_syc),
        .delay_time           (delay_time),
        .uart_config          (uart_config),
        .s_axis_tdata         (s_axis_tdata),
        .s_axis_tdata_valid   (s_axis_tdata_valid),
        .s_axis_tdata_last    (s_axis_tdata_last),
        .s_axis_tdata_ready   (s_axis_tdata_ready),
        .send_byte_cnt        (send_byte_cnt)
    );

    /*
     UART 接收→以太网发送通路：asy_uart_rx 按 3.5 字符自适应断帧把字节与帧长写入
     双口 FIFO，eth_tx_top 或 stream_eth_tx_top 按目的 IP/MAC/端口封装 UDP 帧；
     与上行通路共用 uart_config 与 delay_time，保证同一通道收发参数一致。
    */
    uart_rx_eth_tx uart_rx_eth_tx_inst(
        .uart_485_422_sel (uart_485_422_sel),

        .gmii_clk       (gmii_clk),
        .axis_aclk      (axis_aclk),
        .axis_rstn      (axis_rstn),
        .dst_ip         (dst_ip),
        .dst_mac        (dst_mac),
        .src_ip         (src_ip),
        .src_mac        (src_mac),
        .udp_src_port_i (src_port),
        .udp_dst_port_i (dst_port),
        .rx_clk_syc (rx_rs232_clk_syc),  //接收端外部给的同步时钟
//        .rx_clk_asyc         (s_axi_aclk             ),   //异步没有时钟和tx异步多个时钟 算计数器就行
        .rx_clk_asyc (s_axi_aclk),  //异步没有时钟和tx异步多个时钟 算计数器就行
        .rs232_rst_n       (s_axi_aresetn),
        .gmii_rst          (!gmii_rst_n),
        .rx_in             (uart_rx),
        .gmii_txd          (gmii_txd),
        .gmii_txd_dv       (gmii_txd_dv),
        .gmii_txd_er       (gmii_txd_er),
        .rframe_head_count (rx_frame_start_count),
        .rframe_end_count  (rx_frame_end_count),
        .asy_asyc_switch   (sync_async_sw),
        .delay_time        (delay_time),
        .uart_config       (uart_config),
        //MAC port
        .s_mac_en (s_mac_en),
        .d_mac_en (d_mac_en),
        .s_mac    (s_mac),
        .d_mac    (d_mac),

        .m_axis_tdata       (m_axis_tdata),
        .m_axis_tdata_valid (m_axis_tdata_valid),
        .m_axis_tdata_last  (m_axis_tdata_last),
        .m_axis_tdata_ready (m_axis_tdata_ready),
        .receive_byte_cnt   (receive_byte_cnt)
    );

    endmodule
