/*
=============================================================================
文件名    : gateway_top.v
文件说明  : A1 网关顶层封装，接入 AXI4-Lite 解码器、寄存器控制模块与 UART IP
            寄存器窗口；对应《寄存器手册》v5.0 §一、§九与 A1 §3.18
功能      : 软件配置总线端口、8 路 UART IP 寄存器窗口分发、ICB 配置分发接口，
            并预留 GMII 与 CAN/UART 数据通路端口
创建日期  : 2026-12-24 22:20
最后修改  : 2026-12-24 22:20
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 22:20  lindt  创建，按用户要求先完成 top 文件与串口寄存器读写，
                              CAN 部分与数据通路留待后续阶段集成
=============================================================================
*/
/*
【顶层设计说明】
1. 实现范围（按用户要求「先做 top 文件和串口寄存器读写，can 的部分可以先不做」）：
   本层例化 axi_lite_decoder.v、reg_ctrl.v、uart_ip_reg_array.v 三个子模块，
   构成完整的软件配置与寄存器读写子系统；AXI4-Lite 单一基地址 0x4000_0000
   （DEC-41），用户表窗口 0x4000_0000~0x4000_11FF 返回 OKAY/SLVERR，
   UART IP 窗口 0x4002_4000~0x4002_BFFF 分发到 8 个老串口 IP 寄存器从接口，
   CAN FD IP 窗口 0x4000_4000~0x4002_3FFF 本阶段返回 SLVERR。
2. 顶层职责边界：仅做端口定义、子模块例化与连线，不含计数器、状态机或 FIFO
   等功能逻辑（目录结构说明 §rtl/top/）；未例化数据通路的 GMII/UART 输出端口
   显式接到安全空闲电平，避免综合推断悬空或三态。
3. 时钟域：AXI 配置接口 s_axi_aclk 为 100M（DEC-36），reg_ctrl.v 内部的
   125M 核心域由 clk_core 提供（DEC-11/DEC-13），两域间 CDC 收敛在 reg_ctrl.v；
   GMII 与 UART 物理端口为数据通路预留，本阶段不参与寄存器读写。
4. ICB 分发：reg_ctrl.v 输出的 CFG/TBL/RLY 与输入的 CNT 事件接口在顶层引出，
   供后续 18 个 A1 模块（§3.1~§3.17）接入；CAN 侧按 DEC-42 重写后再挂接。
*/
module gateway_top #(
    parameter integer C_CAN_PORT = 8,
    parameter integer C_UART_PORT = 8
    )(
    input  wire                  s_axi_aclk,     // AXI 配置时钟 100M（DEC-36）
    input  wire                  s_axi_aresetn,  // AXI 域低有效复位
    input  wire                  clk_core,       // 内部统一时钟 125M（DEC-11）
    input  wire                  rst_core_n,     // 核心域低有效复位
    /*
    AXI4-Lite 软件配置端口：32bit 数据 / 32bit 字节地址，单一基地址 0x4000_0000。
    */
    input  wire  [31:0]          s_axi_awaddr,   // AXI 主机 字节地址
    input  wire  [2:0]           s_axi_awprot,   // AXI 主机 保护属性
    input  wire                  s_axi_awvalid,  // AXI 主机 地址有效
    output wire                  s_axi_awready,  // AXI 主机 地址就绪
    input  wire  [31:0]          s_axi_wdata,    // AXI 主机 写数据
    input  wire  [3:0]           s_axi_wstrb,    // AXI 主机 字节选通
    input  wire                  s_axi_wvalid,   // AXI 主机 写数据有效
    output wire                  s_axi_wready,   // AXI 主机 写数据就绪
    output wire  [1:0]           s_axi_bresp,    // AXI 主机 写响应码
    output wire                  s_axi_bvalid,   // AXI 主机 写响应有效
    input  wire                  s_axi_bready,   // AXI 主机 写响应就绪
    input  wire  [31:0]          s_axi_araddr,   // AXI 主机 字节地址
    input  wire  [2:0]           s_axi_arprot,   // AXI 主机 保护属性
    input  wire                  s_axi_arvalid,  // AXI 主机 读地址有效
    output wire                  s_axi_arready,  // AXI 主机 读地址就绪
    output wire  [31:0]          s_axi_rdata,    // AXI 主机 读数据
    output wire  [1:0]           s_axi_rresp,    // AXI 主机 读响应码
    output wire                  s_axi_rvalid,   // AXI 主机 读数据有效
    input  wire                  s_axi_rready,   // AXI 主机 读数据就绪
    /*
    GMII 端口（P5 网口，A1 §3.8/§3.11）：预留给后续以太网封装与解包数据通路。
    */
    input  wire                  gmii_clk,    // GMII 接收时钟，预留
    input  wire                  gmii_rst_n,  // GMII 低有效复位，预留
    input  wire  [7:0]           gmii_rxd,    // GMII 接收数据，预留
    input  wire                  gmii_rx_dv,  // GMII 接收有效，预留
    input  wire                  gmii_rx_er,  // GMII 接收错误，预留
    output wire  [7:0]           gmii_txd,    // GMII 发送数据，空闲为 0
    output wire                  gmii_tx_en,  // GMII 发送使能，空闲为 0
    output wire                  gmii_tx_er,  // GMII 发送错误，空闲为 0
    /*
    8 路 UART 物理引脚与方向使能：DEC-45 下 RS-422 固定全双工，RS-485 半双工自动方向。
    */
    input  wire  [C_UART_PORT-1:0] uart_rxd,        // 8 路串口接收引脚，预留
    output wire  [C_UART_PORT-1:0] uart_txd,        // 8 路串口发送引脚，空闲为高
    output wire  [C_UART_PORT-1:0] uart_tx_enable,  // 8 路发送方向使能，空闲关闭
    output wire  [C_UART_PORT-1:0] uart_rx_enable,  // 8 路接收方向使能，空闲关闭
    /*
    ICB TBL/CNT 输入：由后续数据通路在 125M 域发起查表与统计事件上报。
    */
    input  wire                  tbl_req_valid,                  // ICB 查表请求有效，125M
    input  wire  [6:0]           tbl_req_index,                  // ICB 查表项编号 0..127
    input  wire                  cnt_event_valid,                // ICB 统计事件有效，125M
    input  wire  [4:0]           cnt_event_target,               // 0..7=CAN 8..15=串口 16=全局
    input  wire  [3:0]           cnt_event_id,                   // 统计计数器编号 0..11
    input  wire  [31:0]          cnt_event_value,                // 帧数或字节数增量
    input  wire  [C_UART_PORT*32-1:0] uart_ip_send_byte_cnt,     // 8 路发送字节计数输入
    input  wire  [C_UART_PORT*32-1:0] uart_ip_receive_byte_cnt,  // 8 路接收字节计数输入
    /*
    ICB CFG/TBL/RLY 输出：125M 域集中保持的配置向量与转发表/中继表查表结果。
    */
    output wire  [1:0]           cfg_gateway_mode,          // 全局互斥模式 1=标准 2=中继
    output wire  [47:0]          cfg_local_mac,             // 本机 48bit MAC
    output wire  [31:0]          cfg_local_ip,              // 全局单一源 IP
    output wire  [15:0]          cfg_can_bcast_port,        // CAN 广播 Dport
    output wire  [15:0]          cfg_uart_bcast_port,       // 串口广播 Dport
    output wire  [C_CAN_PORT*16-1:0]  cfg_can_src_port,     // 8 路 CAN 源端口号
    output wire  [C_CAN_PORT*2-1:0]   cfg_can_match_mode,   // 8 路 CAN 匹配模式
    output wire  [C_CAN_PORT*16-1:0]  cfg_can_pack_len,     // 8 路 CAN 集合帧长
    output wire  [C_CAN_PORT*32-1:0]  cfg_can_timeout,      // 8 路 CAN 超时时间
    output wire  [C_UART_PORT*16-1:0] cfg_uart_src_port,    // 8 路串口源端口号
    output wire  [C_UART_PORT*2-1:0]  cfg_uart_match_mode,  // 8 路串口匹配模式
    output wire  [C_UART_PORT*16-1:0] cfg_uart_pack_len,    // 8 路串口集合帧长
    output wire  [C_UART_PORT*2-1:0]  cfg_uart_work_mode,   // 8 路串口工作模式
    output wire  [C_UART_PORT*2-1:0]  cfg_uart_type,        // 8 路串口物理类型
    output wire  [C_UART_PORT*24-1:0] cfg_uart_baud_div,    // 8 路串口波特率分频
    output wire  [C_UART_PORT*32-1:0] cfg_uart_frame_gap,   // 8 路串口帧间隔
    output wire  [150:0]         tbl_rsp_data,              // ICB 查表结果 151bit
    output wire  [16*8-1:0]      rly_mask,                  // ICB 中继 16 行目的掩码
    /*
    老串口 IP 配置汇总输出：供后续 UART 数据通路例化时连接，保留老 IP 偏移语义。
    */
    output wire  [C_UART_PORT-1:0]    uart_ip_syc_switch,   // 老兼容位，DEC-44 不生效
    output wire  [C_UART_PORT*32-1:0] uart_ip_config,       // 老 IP 波特率分频等配置
    output wire  [C_UART_PORT*32-1:0] uart_ip_delay,        // 老 IP 帧间隔配置
    output wire  [C_UART_PORT-1:0]    uart_ip_485_422_sel,  // 0x58 bit0 物理模式选择
    output wire  [C_UART_PORT*32-1:0] uart_ip_syc_clk_cnt,  // 老 IP 同步时钟计数
    output wire  [C_UART_PORT*32-1:0] uart_ip_src_ip,       // 老 IP 源 IP 配置
    output wire  [C_UART_PORT*48-1:0] uart_ip_src_mac,      // 老 IP 源 MAC 配置
    output wire  [C_UART_PORT*32-1:0] uart_ip_dst_ip,       // 老 IP 目的 IP 配置
    output wire  [C_UART_PORT*48-1:0] uart_ip_dst_mac,      // 老 IP 目的 MAC 配置
    output wire  [C_UART_PORT*16-1:0] uart_ip_src_port,     // 老 IP 源 UDP 端口
    output wire  [C_UART_PORT*16-1:0] uart_ip_dst_port,     // 老 IP 目的 UDP 端口
    output wire  [C_UART_PORT*12-1:0] uart_ip_frame_count
    );

    //-------------------------------------------------------------------------
    // 1. 内部解码器到从模块的连线
    //-------------------------------------------------------------------------
    wire [12:0]    dec_m0_awaddr;   // 用户表从口 0 字节地址
    wire [2:0]     dec_m0_awprot;   // 用户表从口 0 保护属性
    wire           dec_m0_awvalid;  // 用户表从口 0 地址有效
    wire           dec_m0_awready;  // 用户表从口 0 地址就绪
    wire [31:0]    dec_m0_wdata;    // 用户表从口 0 写数据
    wire [3:0]     dec_m0_wstrb;    // 用户表从口 0 字节选通
    wire           dec_m0_wvalid;   // 用户表从口 0 写数据有效
    wire           dec_m0_wready;   // 用户表从口 0 写数据就绪
    wire [1:0]     dec_m0_bresp;    // 用户表从口 0 写响应码
    wire           dec_m0_bvalid;   // 用户表从口 0 写响应有效
    wire           dec_m0_bready;   // 用户表从口 0 写响应就绪
    wire [12:0]    dec_m0_araddr;   // 用户表从口 0 字节地址
    wire [2:0]     dec_m0_arprot;   // 用户表从口 0 保护属性
    wire           dec_m0_arvalid;  // 用户表从口 0 读地址有效
    wire           dec_m0_arready;  // 用户表从口 0 读地址就绪
    wire [31:0]    dec_m0_rdata;    // 用户表从口 0 读数据
    wire [1:0]     dec_m0_rresp;    // 用户表从口 0 读响应码
    wire           dec_m0_rvalid;   // 用户表从口 0 读数据有效
    wire           dec_m0_rready;   // 用户表从口 0 读数据就绪

    wire [14:0]    dec_m1_awaddr;   // UART IP 从口 1 字节地址
    wire [2:0]     dec_m1_awprot;   // UART IP 从口 1 保护属性
    wire           dec_m1_awvalid;  // UART IP 从口 1 地址有效
    wire           dec_m1_awready;  // UART IP 从口 1 地址就绪
    wire [31:0]    dec_m1_wdata;    // UART IP 从口 1 写数据
    wire [3:0]     dec_m1_wstrb;    // UART IP 从口 1 字节选通
    wire           dec_m1_wvalid;   // UART IP 从口 1 写数据有效
    wire           dec_m1_wready;   // UART IP 从口 1 写数据就绪
    wire [1:0]     dec_m1_bresp;    // UART IP 从口 1 写响应码
    wire           dec_m1_bvalid;   // UART IP 从口 1 写响应有效
    wire           dec_m1_bready;   // UART IP 从口 1 写响应就绪
    wire [14:0]    dec_m1_araddr;   // UART IP 从口 1 字节地址
    wire [2:0]     dec_m1_arprot;   // UART IP 从口 1 保护属性
    wire           dec_m1_arvalid;  // UART IP 从口 1 读地址有效
    wire           dec_m1_arready;  // UART IP 从口 1 读地址就绪
    wire [31:0]    dec_m1_rdata;    // UART IP 从口 1 读数据
    wire [1:0]     dec_m1_rresp;    // UART IP 从口 1 读响应码
    wire           dec_m1_rvalid;   // UART IP 从口 1 读数据有效
    wire           dec_m1_rready;   // UART IP 从口 1 读数据就绪

    //-------------------------------------------------------------------------
    // 2. 未例化数据通路的物理输出安全态
    //-------------------------------------------------------------------------
    /*
    GMII 与 UART 发送/方向使能在数据通路例化前保持空闲电平：
    串口 TX 空闲为高，方向使能关闭，GMII 发送关闭，避免板上误发有效帧。
    */
    assign gmii_txd        = 8'd0; // 数据通路未例化，保持空闲
    assign gmii_tx_en      = 1'b0;
    assign gmii_tx_er      = 1'b0;
    assign uart_txd        = {C_UART_PORT{1'b1}};  // UART 空闲为高电平
    assign uart_tx_enable  = {C_UART_PORT{1'b0}};  // 方向使能空闲关闭
    assign uart_rx_enable  = {C_UART_PORT{1'b0}};  // 方向使能空闲关闭

    //-------------------------------------------------------------------------
    // 3. AXI4-Lite 地址解码器（1→2）
    //-------------------------------------------------------------------------
    axi_lite_decoder #(
        .C_USER_WIN_BASE                 (32'h4000_0000),   // 用户表窗口起始绝对地址
        .C_USER_WIN_END                   (32'h4000_11FF),  // 用户表窗口末地址
        .C_UART_WIN_BASE                 (32'h4002_4000),   // UART IP 窗口起始绝对地址
        .C_UART_WIN_END                   (32'h4002_BFFF)   // UART IP 窗口末地址
    ) u_axi_decoder (
        .s_axi_aclk                        (s_axi_aclk),      // 100M AXI 配置时钟
        .s_axi_aresetn                  (s_axi_aresetn),      // AXI 域低有效复位
        .s_axi_awaddr                    (s_axi_awaddr),      // AXI 写地址
        .s_axi_awprot                    (s_axi_awprot),      // AXI 写保护
        .s_axi_awvalid                  (s_axi_awvalid),      // AXI 写地址有效
        .s_axi_awready                  (s_axi_awready),      // AXI 写地址就绪
        .s_axi_wdata                      (s_axi_wdata),      // AXI 写数据
        .s_axi_wstrb                      (s_axi_wstrb),      // AXI 字节选通
        .s_axi_wvalid                    (s_axi_wvalid),      // AXI 写数据有效
        .s_axi_wready                    (s_axi_wready),      // AXI 写数据就绪
        .s_axi_bresp                      (s_axi_bresp),      // AXI 写响应码
        .s_axi_bvalid                    (s_axi_bvalid),      // AXI 写响应有效
        .s_axi_bready                    (s_axi_bready),      // AXI 写响应就绪
        .s_axi_araddr                    (s_axi_araddr),      // AXI 读地址
        .s_axi_arprot                    (s_axi_arprot),      // AXI 读保护
        .s_axi_arvalid                  (s_axi_arvalid),      // AXI 读地址有效
        .s_axi_arready                  (s_axi_arready),      // AXI 读地址就绪
        .s_axi_rdata                      (s_axi_rdata),      // AXI 读数据
        .s_axi_rresp                      (s_axi_rresp),      // AXI 读响应码
        .s_axi_rvalid                    (s_axi_rvalid),      // AXI 读数据有效
        .s_axi_rready                    (s_axi_rready),      // AXI 读数据就绪
        .m0_awaddr                          (dec_m0_awaddr),  // 从口 0 字节地址
        .m0_awprot                          (dec_m0_awprot),  // 从口 0 保护属性
        .m0_awvalid                        (dec_m0_awvalid),  // 从口 0 地址有效
        .m0_awready                        (dec_m0_awready),  // 从口 0 地址就绪
        .m0_wdata                            (dec_m0_wdata),  // 从口 0 写数据
        .m0_wstrb                            (dec_m0_wstrb),  // 从口 0 字节选通
        .m0_wvalid                          (dec_m0_wvalid),  // 从口 0 写数据有效
        .m0_wready                          (dec_m0_wready),  // 从口 0 写数据就绪
        .m0_bresp                            (dec_m0_bresp),  // 从口 0 写响应码
        .m0_bvalid                          (dec_m0_bvalid),  // 从口 0 写响应有效
        .m0_bready                          (dec_m0_bready),  // 从口 0 写响应就绪
        .m0_araddr                          (dec_m0_araddr),  // 从口 0 字节地址
        .m0_arprot                          (dec_m0_arprot),  // 从口 0 保护属性
        .m0_arvalid                        (dec_m0_arvalid),  // 从口 0 读地址有效
        .m0_arready                        (dec_m0_arready),  // 从口 0 读地址就绪
        .m0_rdata                            (dec_m0_rdata),  // 从口 0 读数据
        .m0_rresp                            (dec_m0_rresp),  // 从口 0 读响应码
        .m0_rvalid                          (dec_m0_rvalid),  // 从口 0 读数据有效
        .m0_rready                          (dec_m0_rready),  // 从口 0 读数据就绪
        .m1_awaddr                          (dec_m1_awaddr),  // 从口 1 字节地址
        .m1_awprot                          (dec_m1_awprot),  // 从口 1 保护属性
        .m1_awvalid                        (dec_m1_awvalid),  // 从口 1 地址有效
        .m1_awready                        (dec_m1_awready),  // 从口 1 地址就绪
        .m1_wdata                            (dec_m1_wdata),  // 从口 1 写数据
        .m1_wstrb                            (dec_m1_wstrb),  // 从口 1 字节选通
        .m1_wvalid                          (dec_m1_wvalid),  // 从口 1 写数据有效
        .m1_wready                          (dec_m1_wready),  // 从口 1 写数据就绪
        .m1_bresp                            (dec_m1_bresp),  // 从口 1 写响应码
        .m1_bvalid                          (dec_m1_bvalid),  // 从口 1 写响应有效
        .m1_bready                          (dec_m1_bready),  // 从口 1 写响应就绪
        .m1_araddr                          (dec_m1_araddr),  // 从口 1 字节地址
        .m1_arprot                          (dec_m1_arprot),  // 从口 1 保护属性
        .m1_arvalid                        (dec_m1_arvalid),  // 从口 1 读地址有效
        .m1_arready                        (dec_m1_arready),  // 从口 1 读地址就绪
        .m1_rdata                            (dec_m1_rdata),  // 从口 1 读数据
        .m1_rresp                            (dec_m1_rresp),  // 从口 1 读响应码
        .m1_rvalid                          (dec_m1_rvalid),  // 从口 1 读数据有效
        .m1_rready                          (dec_m1_rready)   // 从口 1 读数据就绪
    );

    //-------------------------------------------------------------------------
    // 4. 用户表寄存器控制模块（A1 §3.18）
    //-------------------------------------------------------------------------
    reg_ctrl #(
        .C_S_AXI_DATA_WIDTH              (32),                  // 32bit 数据宽度
        .C_S_AXI_ADDR_WIDTH              (13),                  // 窗口内地址宽度
        .C_CAN_PORT                              (C_CAN_PORT),  // 8 路 CAN 通道
        .C_UART_PORT                            (C_UART_PORT),  // 8 路串口通道
        .C_FWD_ENTRY                            (128)           // 128 项转发表
    ) u_reg_ctrl (
        .s_axi_aclk                             (s_axi_aclk),   // 100M AXI 配置时钟
        .s_axi_aresetn                       (s_axi_aresetn),   // AXI 域低有效复位
        .clk_core                                 (clk_core),   // 125M 核心时钟
        .rst_core_n                             (rst_core_n),   // 核心域低有效复位
        .s_axi_awaddr                         (dec_m0_awaddr),  // AXI 写地址
        .s_axi_awprot                         (dec_m0_awprot),  // AXI 写保护
        .s_axi_awvalid                       (dec_m0_awvalid),  // AXI 写地址有效
        .s_axi_awready                       (dec_m0_awready),  // AXI 写地址就绪
        .s_axi_wdata                           (dec_m0_wdata),  // AXI 写数据
        .s_axi_wstrb                           (dec_m0_wstrb),  // AXI 字节选通
        .s_axi_wvalid                         (dec_m0_wvalid),  // AXI 写数据有效
        .s_axi_wready                         (dec_m0_wready),  // AXI 写数据就绪
        .s_axi_bresp                           (dec_m0_bresp),  // AXI 写响应码
        .s_axi_bvalid                         (dec_m0_bvalid),  // AXI 写响应有效
        .s_axi_bready                         (dec_m0_bready),  // AXI 写响应就绪
        .s_axi_araddr                         (dec_m0_araddr),  // AXI 读地址
        .s_axi_arprot                         (dec_m0_arprot),  // AXI 读保护
        .s_axi_arvalid                       (dec_m0_arvalid),  // AXI 读地址有效
        .s_axi_arready                       (dec_m0_arready),  // AXI 读地址就绪
        .s_axi_rdata                           (dec_m0_rdata),  // AXI 读数据
        .s_axi_rresp                           (dec_m0_rresp),  // AXI 读响应码
        .s_axi_rvalid                         (dec_m0_rvalid),  // AXI 读数据有效
        .s_axi_rready                         (dec_m0_rready),  // AXI 读数据就绪
        .cfg_gateway_mode                 (cfg_gateway_mode),   // 全局模式配置
        .cfg_local_mac                       (cfg_local_mac),   // 本机 MAC
        .cfg_local_ip                         (cfg_local_ip),   // 本机 IP
        .cfg_can_bcast_port             (cfg_can_bcast_port),   // CAN 广播端口
        .cfg_uart_bcast_port            (cfg_uart_bcast_port),  // 串口广播端口
        .cfg_can_src_port                 (cfg_can_src_port),   // CAN 源端口向量
        .cfg_can_match_mode             (cfg_can_match_mode),   // CAN 匹配模式向量
        .cfg_can_pack_len                 (cfg_can_pack_len),   // CAN 集合帧长向量
        .cfg_can_timeout                   (cfg_can_timeout),   // CAN 超时向量
        .cfg_uart_src_port               (cfg_uart_src_port),   // 串口源端口向量
        .cfg_uart_match_mode            (cfg_uart_match_mode),  // 串口匹配模式向量
        .cfg_uart_pack_len               (cfg_uart_pack_len),   // 串口集合帧长向量
        .cfg_uart_work_mode             (cfg_uart_work_mode),   // 串口工作模式向量
        .cfg_uart_type                       (cfg_uart_type),   // 串口物理类型向量
        .cfg_uart_baud_div               (cfg_uart_baud_div),   // 串口波特率分频向量
        .cfg_uart_frame_gap             (cfg_uart_frame_gap),   // 串口帧间隔向量
        .tbl_req_valid                       (tbl_req_valid),   // 查表请求有效
        .tbl_req_index                       (tbl_req_index),   // 查表项编号
        .tbl_rsp_data                         (tbl_rsp_data),   // 查表结果
        .rly_mask                                 (rly_mask),   // 中继掩码总线
        .cnt_event_valid                   (cnt_event_valid),   // 统计事件有效
        .cnt_event_target                 (cnt_event_target),   // 统计目标编号
        .cnt_event_id                         (cnt_event_id),   // 统计计数器编号
        .cnt_event_value                   (cnt_event_value)    // 统计增量
    );

    //-------------------------------------------------------------------------
    // 5. UART IP 寄存器窗口 1→8 分发
    //-------------------------------------------------------------------------
    uart_ip_reg_array #(
        .C_UART_PORT                     (C_UART_PORT) // 8 路串口通道
    ) u_uart_ip_reg_array (
        .s_axi_aclk                                  (s_axi_aclk),   // 100M AXI 配置时钟
        .s_axi_aresetn                            (s_axi_aresetn),   // AXI 域低有效复位
        .s_axi_awaddr                              (dec_m1_awaddr),  // AXI 写地址
        .s_axi_awprot                              (dec_m1_awprot),  // AXI 写保护
        .s_axi_awvalid                            (dec_m1_awvalid),  // AXI 写地址有效
        .s_axi_awready                            (dec_m1_awready),  // AXI 写地址就绪
        .s_axi_wdata                                (dec_m1_wdata),  // AXI 写数据
        .s_axi_wstrb                                (dec_m1_wstrb),  // AXI 字节选通
        .s_axi_wvalid                              (dec_m1_wvalid),  // AXI 写数据有效
        .s_axi_wready                              (dec_m1_wready),  // AXI 写数据就绪
        .s_axi_bresp                                (dec_m1_bresp),  // AXI 写响应码
        .s_axi_bvalid                              (dec_m1_bvalid),  // AXI 写响应有效
        .s_axi_bready                              (dec_m1_bready),  // AXI 写响应就绪
        .s_axi_araddr                              (dec_m1_araddr),  // AXI 读地址
        .s_axi_arprot                              (dec_m1_arprot),  // AXI 读保护
        .s_axi_arvalid                            (dec_m1_arvalid),  // AXI 读地址有效
        .s_axi_arready                            (dec_m1_arready),  // AXI 读地址就绪
        .s_axi_rdata                                (dec_m1_rdata),  // AXI 读数据
        .s_axi_rresp                                (dec_m1_rresp),  // AXI 读响应码
        .s_axi_rvalid                              (dec_m1_rvalid),  // AXI 读数据有效
        .s_axi_rready                              (dec_m1_rready),  // AXI 读数据就绪
        .uart_ip_syc_switch                  (uart_ip_syc_switch),   // 老兼容位
        .uart_ip_config                          (uart_ip_config),   // 老 IP 配置总线
        .uart_ip_delay                            (uart_ip_delay),   // 老 IP 帧间隔总线
        .uart_ip_485_422_sel                (uart_ip_485_422_sel),   // 485/422 模式位
        .uart_ip_syc_clk_cnt                (uart_ip_syc_clk_cnt),   // 同步时钟计数总线
        .uart_ip_src_ip                          (uart_ip_src_ip),   // 老 IP 源 IP
        .uart_ip_src_mac                        (uart_ip_src_mac),   // 老 IP 源 MAC
        .uart_ip_dst_ip                          (uart_ip_dst_ip),   // 老 IP 目的 IP
        .uart_ip_dst_mac                        (uart_ip_dst_mac),   // 老 IP 目的 MAC
        .uart_ip_src_port                      (uart_ip_src_port),   // 老 IP 源端口
        .uart_ip_dst_port                      (uart_ip_dst_port),   // 老 IP 目的端口
        .uart_ip_frame_count                (uart_ip_frame_count),   // 老 IP 帧计数总线
        .uart_ip_send_byte_cnt            (uart_ip_send_byte_cnt),   // 发送字节计数输入
        .uart_ip_receive_byte_cnt       (uart_ip_receive_byte_cnt)   // 接收字节计数输入
    );

endmodule
