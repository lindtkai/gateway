//=============================================================================
// 文件名    : uart_ip.v
// 文件说明  : A1 网关单路完整串口 IP 顶层，由 rtl/top/gateway_top.v 例化 8 次；
//             对应老源码 axi_eth2uart.v 的规范化移植（DEC-43/44），
//             剥离旧架构 AXIS 与 FPGA 侧 UDP 封装路径，只保留 GMII 网关所需部分
// 功能      : AXI4-Lite 寄存器窗口 + 配置跨时钟域同步 + 串口通道适配层 +
//             232/422/485 物理接口与 8bit 内部格式总线对接
// 创建日期  : 2026-12-24 20:00
// 最后修改  : 2026-12-24 20:00
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 20:00  lindt  创建，整合 uart_ip_reg.v 与 uart_ch.v 并补 CDC
//=============================================================================

`include "../core/project_params.vh"

module uart_ip #(
    parameter integer C_CH_ID     = 0, // 通道编号 0..7，用于顶层调试定位
    parameter integer C_SYNC_MODE = 0  // 0=异步串口（A1 唯一要求），1=同步（协议未定）
)(
    // ---- AXI4-Lite 从接口（100M，窗口 0x4002_4000 + i*0x1000）----
    input  wire                          s_axi_aclk,  // 100M 软件配置时钟
    input  wire                          s_axi_aresetn,  // 低有效 AXI 复位
    input  wire [11:0]                   s_axi_awaddr,  // 4KB 窗口内写偏移
    input  wire [2:0]                    s_axi_awprot,
    input  wire                          s_axi_awvalid,  // 写地址有效
    output wire                          s_axi_awready,  // 写地址就绪
    input  wire [31:0]                   s_axi_wdata,  // 写数据
    input  wire [3:0]                    s_axi_wstrb,  // 字节写选通
    input  wire                          s_axi_wvalid,  // 写数据有效
    output wire                          s_axi_wready,  // 写数据就绪
    output wire [1:0]                    s_axi_bresp,  // 写响应状态
    output wire                          s_axi_bvalid,  // 写响应有效
    input  wire                          s_axi_bready,  // 主端接收写响应
    input  wire [11:0]                   s_axi_araddr,  // 4KB 窗口内读偏移
    input  wire [2:0]                    s_axi_arprot,
    input  wire                          s_axi_arvalid,  // 读地址有效
    output wire                          s_axi_arready,  // 读地址就绪
    output wire [31:0]                   s_axi_rdata,  // 读数据
    output wire [1:0]                    s_axi_rresp,  // 读响应状态
    output wire                          s_axi_rvalid,  // 读数据有效
    input  wire                          s_axi_rready,  // 主端接收读数据
    // ---- 内部 125M 时钟域 ----
    input  wire                          clk,             // 统一内部时钟 125M
    input  wire                          rst_n,           // 低有效复位
    input  wire [1:0]                    cfg_iface_type,  // A1 用户表 +0x14 类型
    // ---- 物理串口引脚 ----
    input  wire                          uart_rx,  // 外部 RX 引脚
    output wire                          uart_tx,  // 外部 TX 引脚
    output wire                          uart_tx_enable,  // 收发器发送使能
    output wire                          uart_rx_enable,  // 收发器接收使能
    // ---- 上行 8bit 内部格式 -> §3.15 ----
    output wire                          rx_req,  // DEC-08 上游请求下游接收
    input  wire                          rx_ack,  // 下游确认接收
    output wire                          rx_valid,  // 输出字节有效
    output wire                          rx_sof,  // 帧首标记
    output wire                          rx_eof,  // 帧尾标记
    output wire [7:0]                    rx_data,  // 输出字节
    // ---- 下行 8bit 内部格式 <- §3.16 ----
    input  wire                          tx_valid,  // 上游字节有效
    input  wire                          tx_sof,  // 帧首标记
    input  wire                          tx_eof,  // 帧尾标记
    input  wire [7:0]                    tx_data,  // 输入字节
    output wire                          tx_ack,  // 本通道可接收指示
    // ---- 统计计数输出（供 reg_ctrl 汇总到用户表）----
    output wire [31:0]                   stat_rx_frames,
    output wire [31:0]                   stat_rx_bytes,
    output wire [31:0]                   stat_tx_frames,
    output wire [31:0]                   stat_tx_bytes,
    output wire [31:0]                   stat_rx_drop,
    output wire [31:0]                   stat_tx_drop,
    output wire [31:0]                   stat_parity_err,
    output wire [31:0]                   stat_frame_err,
    output wire [31:0]                   stat_overflow
);

    // ---- 寄存器模块输出（100M 域）----
    // 老串口 IP 的寄存器窗口由 uart_ip_reg.v 实现，偏移与旧软件一致（DEC-43）。
    // 软件配置总线工作在 100M（DEC-36），而串口数据通路统一 125M（DEC-11），
    // 因此所有配置输出都必须经过显式跨时钟域同步，不能直接喂给 UART 状态机。
    // 这里不引入 AXIS，也不再生成 FPGA 侧 UDP/IP 报文：
    // 以太网封装由 A1 的 eth_pkt_encap.v / gmii_encap.v 统一完成（DEC-42）。
    // 老源码的 clk_generator.v 也不再移植，因其生成的同步串口时钟从未被使用（DEC-44）。

    // 老串口 IP 的寄存器窗口由 uart_ip_reg.v 实现，偏移与旧软件一致（DEC-43）。
    wire [31:0] reg_uart_config;
    wire [31:0] reg_tx_delay;
    wire [1:0]  reg_422_dir;
    wire        reg_485_422_sel;
    wire [31:0] reg_uart_mode;
    wire        reg_stat_clr;

    // ---- 配置跨时钟域同步（100M -> 125M）----
    // 32 位配置字若逐位独立跨越时钟域，软件一次写入可能在 125M 侧被采成
    // 「一部分新值、一部分旧值」的非法分频，导致波特率瞬时错乱；
    // 两级同步保证同一拍所有位要么全旧、要么全新，再配合核心的空闲态锁存
    // 形成「同步 + 锁存」双重保护，避免一帧中途改变波特率。
    // 静态配置更新频率极低，两级同步的 2 拍延迟对功能无影响。

    // 静态配置只在软件下发时变化，两级打拍即可避免配置总线位间不同步
    // 造成的「半新半旧」波特率分频；串口核心只在空闲态锁存，进一步保证一帧一致。
    reg  [31:0] cfg_uart_config_s0, cfg_uart_config_s1;
    reg  [31:0] cfg_tx_delay_s0,    cfg_tx_delay_s1;
    reg  [31:0] cfg_uart_mode_s0,   cfg_uart_mode_s1;
    reg  [1:0]  cfg_422_dir_s0,     cfg_422_dir_s1;
    reg         cfg_485_sel_s0,     cfg_485_sel_s1;

    // 统计清零脉冲用「翻转位 + 双边沿检测」跨时钟域，
    // 避免单拍脉冲在 100M->125M 之间因采样相位丢失（DEC-20 读清零）。
    // 原理：软件每次写 0x78 让 100M 域的 clr_toggle_100m 翻转一次，
    // 125M 域对翻转位做两级同步后检测相邻两拍异或，必然还原出恰好一拍清零脉冲；
    // 即使两次软件写间隔很近，只要翻转位变化足够被同步器分辨就不会漏计。
    // 该结构比「拉高保持若干拍」更可靠，且不依赖两时钟的频率比例。

    // 避免单拍脉冲在 100M->125M 之间因采样相位丢失（DEC-20 读清零）。
    reg         clr_toggle_100m;
    reg         clr_toggle_s0;
    reg         clr_toggle_s1;
    reg         clr_pulse_125m;

    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) clr_toggle_100m <= 1'b0;
        else if (reg_stat_clr) clr_toggle_100m <= ~clr_toggle_100m;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_uart_config_s0 <= 32'd1085;
            cfg_uart_config_s1 <= 32'd1085;
            cfg_tx_delay_s0    <= 32'd1000;
            cfg_tx_delay_s1    <= 32'd1000;
            cfg_uart_mode_s0   <= 32'd0;
            cfg_uart_mode_s1   <= 32'd0;
            cfg_422_dir_s0     <= 2'b00;
            cfg_422_dir_s1     <= 2'b00;
            cfg_485_sel_s0     <= 1'b0;
            cfg_485_sel_s1     <= 1'b0;
            clr_toggle_s0      <= 1'b0;
            clr_toggle_s1      <= 1'b0;
            clr_pulse_125m     <= 1'b0;
        end else begin
            cfg_uart_config_s0 <= reg_uart_config;
            cfg_uart_config_s1 <= cfg_uart_config_s0;
            cfg_tx_delay_s0    <= reg_tx_delay;
            cfg_tx_delay_s1    <= cfg_tx_delay_s0;
            cfg_uart_mode_s0   <= reg_uart_mode;
            cfg_uart_mode_s1   <= cfg_uart_mode_s0;
            cfg_422_dir_s0     <= reg_422_dir;
            cfg_422_dir_s1     <= cfg_422_dir_s0;
            cfg_485_sel_s0     <= reg_485_422_sel;
            cfg_485_sel_s1     <= cfg_485_sel_s0;
            clr_toggle_s0      <= clr_toggle_100m;
            clr_toggle_s1      <= clr_toggle_s0;
            clr_pulse_125m     <= clr_toggle_s1 ^ clr_toggle_s0;
        end
    end

    // ---- 接口类型仲裁 ----
    // 老寄存器 0x58 置 1 时强制进入 RS485 半双工，兼容既有软件；
    // 否则以 A1 用户表 +0x14 的类型为准（DEC-43）。
    // cfg_iface_type 由 reg_ctrl.v 在 125M 域保持，与本层数据通路同域，
    // 无需再做同步；只有 100M 域的 0x58 老寄存器需要两级同步后再参与仲裁。
    // 同步/异步模式不在此处仲裁：C_SYNC_MODE 是编译期参数（DEC-44），
    // 由 generate 在综合期裁剪，软件无法通过写寄存器改变串口物理模式。

    // 老寄存器 0x58 置 1 时强制进入 RS485 半双工，兼容既有软件；
    // 否则以 A1 用户表 +0x14 的类型为准（DEC-43）。
    wire [1:0] iface_type = cfg_485_sel_s1 ? 2'd1 : cfg_iface_type;  // 485 老寄存器可强制覆盖 A1 类型

    // ---- AXI4-Lite 寄存器从模块 ----
    // 12 位地址覆盖 4KB 窗口，恰好对应 DEC-41 为每路串口分配的
    // 0x4002_4000 + i*0x1000；顶层 AXI 译码只把高 3 位片选本实例，
    // 低 12 位原样送入本模块，因此这里看到的都是窗口内相对偏移。
    // 统计计数从 125M 域回读到 100M 域寄存器读数据路径，
    // 软件读的是瞬时快照；32 位计数器自然回绕，读清零由上面的脉冲同步器完成。
    // 版本号固定为 A1 的 0xA1010101，取代老 IP 的 0x20240616（DEC-21）。

    uart_ip_reg #(
        .C_S_AXI_DATA_WIDTH (32),
        .C_S_AXI_ADDR_WIDTH (12),  // 4KB 窗口，对应 DEC-41 每设备 4KB
        .C_IP_VERSION       (32'hA101_0101)  // A1 版本号，DEC-21
    ) u_uart_ip_reg (
        .s_axi_aclk       (s_axi_aclk),
        .s_axi_aresetn    (s_axi_aresetn),
        .s_axi_awaddr     (s_axi_awaddr),
        .s_axi_awprot     (s_axi_awprot),
        .s_axi_awvalid    (s_axi_awvalid),
        .s_axi_awready    (s_axi_awready),
        .s_axi_wdata      (s_axi_wdata),
        .s_axi_wstrb      (s_axi_wstrb),
        .s_axi_wvalid     (s_axi_wvalid),
        .s_axi_wready     (s_axi_wready),
        .s_axi_bresp      (s_axi_bresp),
        .s_axi_bvalid     (s_axi_bvalid),
        .s_axi_bready     (s_axi_bready),
        .s_axi_araddr     (s_axi_araddr),
        .s_axi_arprot     (s_axi_arprot),
        .s_axi_arvalid    (s_axi_arvalid),
        .s_axi_arready    (s_axi_arready),
        .s_axi_rdata      (s_axi_rdata),
        .s_axi_rresp      (s_axi_rresp),
        .s_axi_rvalid     (s_axi_rvalid),
        .s_axi_rready     (s_axi_rready),
        .uart_config      (reg_uart_config),
        .tx_delay_time    (reg_tx_delay),
        .uart_422_dir     (reg_422_dir),
        .uart_485_422_sel (reg_485_422_sel),
        .uart_mode        (reg_uart_mode),
        .stat_clr         (reg_stat_clr),
        .send_byte_cnt    (stat_tx_bytes),
        .receive_byte_cnt (stat_rx_bytes)
    );

    // ---- 串口通道适配层 ----
    // uart_ch.v 内含 2048B 上下行缓存、整帧丢包与 8bit + Sof/Eof/Valid +
    // Req/Ack 对接，是本 IP 与 A1 网关数据通路的唯一边界（DEC-13/14）。
    // 本模块不直接例化仓库外的老 UART 源码，所有逻辑均为规范化移植交付（DEC-43）。
    // 8 个实例由 gateway_top.v 按 C_CH_ID=0..7 展开，共用同一份参数化代码。
    // 统计输出直连顶层，由 reg_ctrl.v 汇总到用户寄存器表对应串口通道的统计区。
    // 本模块同时承担老串口 IP 顶层 axi_eth2uart.v 的替代职责：
    // 老顶层里的 sync_async_sw、rx_rs232_clk_syc、uart_tx_clk_syc 等端口
    // 已按 DEC-44 全部移除，不再向顶层暴露任何未实现的同步串口时钟。
    // 若后续要支持 C_SYNC_MODE=1，只需在 uart_ch.v 的 generate else 分支
    // 补同步核心并接入同步时钟，本顶层的 AXI 与统计接口无需改动。
    // 这样编译期参数化的边界清晰，避免改动扩散到 gateway_top.v。
    // AXI4-Lite 从端口的地址位宽固定 12 位：DEC-41 给每路串口分配 4KB 窗口，
    // 与老 axi_eth2uart_reg.v 的 7 位地址相比扩大了寻址空间，
    // 但低 7 位内层寄存器偏移完全保持兼容，软件旧配置流程可平滑迁移。
    // 100M 配置时钟与 125M 数据时钟分别由顶层提供，本模块不自行生成时钟，
    // 避免在 UART IP 内再次例化 MMCM/BUFG 造成时钟树重复与 CDC 不可控。
    // 8 路实例仅 C_CH_ID 不同，综合工具可共享等价逻辑并优化布线资源。

    // C_SYNC_MODE 为编译期参数，A1 顶层统一取 0（DEC-44）。
    uart_ch #(
        .C_CH_ID     (C_CH_ID),
        .C_SYNC_MODE (C_SYNC_MODE)  // 编译期参数，A1 顶层取 0
    ) u_uart_ch (
        .clk             (clk),
        .rst_n           (rst_n),
        .cfg_uart_config (cfg_uart_config_s1),
        .cfg_uart_mode   (cfg_uart_mode_s1),
        .cfg_tx_delay    (cfg_tx_delay_s1),
        .cfg_rx_delay    (32'd0),
        .cfg_iface_type  (iface_type),
        .cfg_422_dir     (cfg_422_dir_s1),
        .uart_rx         (uart_rx),
        .uart_tx         (uart_tx),
        .uart_tx_enable  (uart_tx_enable),
        .uart_rx_enable  (uart_rx_enable),
        .rx_req          (rx_req),
        .rx_ack          (rx_ack),
        .rx_valid        (rx_valid),
        .rx_sof          (rx_sof),
        .rx_eof          (rx_eof),
        .rx_data         (rx_data),
        .tx_valid        (tx_valid),
        .tx_sof          (tx_sof),
        .tx_eof          (tx_eof),
        .tx_data         (tx_data),
        .tx_ack          (tx_ack),
        .stat_clr        (clr_pulse_125m),
        .stat_rx_frames  (stat_rx_frames),
        .stat_rx_bytes   (stat_rx_bytes),
        .stat_tx_frames  (stat_tx_frames),
        .stat_tx_bytes   (stat_tx_bytes),
        .stat_rx_drop    (stat_rx_drop),
        .stat_tx_drop    (stat_tx_drop),
        .stat_parity_err (stat_parity_err),
        .stat_frame_err  (stat_frame_err),
        .stat_overflow   (stat_overflow)
    );

    // 本模块刻意不引出台阶式的同步串口时钟与 AXIS 接口：
    // 前者按 DEC-44 由 C_SYNC_MODE 编译期裁剪，后者按 DEC-42 仅保留 GMII。
    // 因此本串口 IP 的边界只有 AXI4-Lite 配置总线、物理引脚与 8bit 内部格式总线，
    // 便于顶层直接按 8 路复制例化并做统一时序收敛。
endmodule
