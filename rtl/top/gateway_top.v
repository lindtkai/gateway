/*
=============================================================================
文件名    : gateway_top.v
文件说明  : A1 网关顶层封装，接入 AXI4-Lite 解码器、寄存器控制模块与 UART IP
            寄存器窗口；对应《寄存器手册》v5.0 §一、§九与 A1 §3.18
功能      : 软件配置总线端口、8 路 UART IP 寄存器窗口分发、ICB 配置分发与
            A1 §1.1/§1.2 全链路 GMII 数据通路集成
创建日期  : 2026-12-24 22:20
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.2
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 22:20  lindt  创建，按用户要求先完成 top 文件与串口寄存器读写，
                              CAN 部分与数据通路留待后续阶段集成
v1.1  2026-12-25 10:00  lindt  PRB-030：按 A1 流程图接入 8 路 uart_channel，
                              串口物理链路与内部格式总线接通，GMII 仍保持安全空闲
v1.2  2026-12-25 10:00  lindt  PRB-031：接入 gateway_data_path 全链，ICB TBL/CNT
                              与 P5 GMII 收发接通，CAN 侧按用户要求暂缓
=============================================================================
*/
/*
【顶层设计说明】
1. 实现范围（按用户要求「先做 top 文件和串口寄存器读写，can 的部分可以先不做」）：
   本层例化 axi_lite_decoder.v、reg_ctrl.v、rtl/uart/src/uart_ip_reg_array.v 三个子模块，
   构成完整的软件配置与寄存器读写子系统；AXI4-Lite 单一基地址 0x4000_0000
   （DEC-41），用户表窗口 0x4000_0000~0x4000_11FF 返回 OKAY/SLVERR，
   UART IP 窗口 0x4002_4000~0x4002_BFFF 分发到 8 个老串口 IP 寄存器从接口，
   CAN FD IP 窗口 0x4000_4000~0x4002_3FFF 本阶段返回 SLVERR。
2. 顶层职责边界：仅做端口定义、子模块例化与连线，不含计数器、状态机或 FIFO
   等功能逻辑（目录结构说明 §rtl/top/）；8 路 uart_channel 与 gateway_data_path
   按 A1 §1.1/§1.2 流程图接入，P5 GMII 收发全链已接通，CAN 侧暂缓。
3. 时钟域：AXI 配置接口 s_axi_aclk 为 100M（DEC-36），reg_ctrl.v 内部的
   125M 核心域由 clk_core 提供（DEC-11/DEC-13），两域间 CDC 收敛在 reg_ctrl.v；
   GMII 与内部数据通路统一运行在 clk_core 125M（DEC-11）。
4. ICB 分发：reg_ctrl.v 输出的 CFG/TBL/RLY 送入 gateway_data_path，
   数据通路发起的 TBL 查表与 CNT 统计事件回送 reg_ctrl.v 集中累计；
   CAN 侧按 DEC-42 重写后再挂接同一内部格式总线。
*/
module gateway_top #(
    parameter integer C_CAN_PORT = 8,
    parameter integer C_UART_PORT = 8,
    parameter integer C_SYNC_MODE = 0  // DEC-44 编译期同步/异步选择，0=异步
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
    GMII 端口（P5 网口，A1 §3.8/§3.11）：已接入 §3.9 发送汇聚与 §3.10 接收解析。
    */
    input  wire                  gmii_clk,     // GMII 接收时钟，来自 P5 PHY
    input  wire                  gmii_rst_n,   // GMII 低有效复位，来自 P5 PHY
    input  wire  [7:0]           gmii_rxd,     // GMII 接收数据
    input  wire                  gmii_rx_dv,   // GMII 接收有效
    input  wire                  gmii_rx_er,   // GMII 接收错误
    input  wire                  gmii_rx_sof,  // P5 MAC 提供的接收帧首
    input  wire                  gmii_rx_eof,  // P5 MAC 提供的接收帧尾
    output wire  [7:0]           gmii_txd,     // GMII 发送数据
    output wire                  gmii_tx_en,   // GMII 发送使能
    output wire                  gmii_tx_er,   // GMII 发送错误
    /*
    8 路 UART 物理引脚与方向使能：DEC-45 下 RS-422 固定全双工，RS-485 半双工自动方向。
    */
    /*
    PTP 时间戳与内部格式数据通路：对接 A1 §1.1 数据填包头之后的 8 合 1、
    §1.2 1 分 8 之后的内部格式分发，全部工作在 clk_core 125M 域（DEC-37）
    */
    input  wire  [63:0] ptp_ts,                              // PTP 时间戳，供 §3.15 格式转换打时标
    input  wire         ptp_ts_valid,                        // PTP 时间戳有效
    output wire  [C_UART_PORT*8-1:0]  rx_internal_data,      // 1 分 8 输出内部格式数据
    output wire  [C_UART_PORT*3-1:0]  rx_internal_ctrl,      // 1 分 8 输出 {sof,eof,valid}
    output wire  [C_UART_PORT-1:0]    tx_internal_ready,     // 8 合 1 模块逐通道就绪
    output wire  [C_UART_PORT*8-1:0]  tx_internal_data,      // 填包头后内部格式数据
    output wire  [C_UART_PORT*3-1:0]  tx_internal_ctrl,      // 填包头后 {sof,eof,valid}
    input  wire  [C_UART_PORT-1:0]    rx_internal_ready,     // 给 1 分 8 的帧边界背压
    output wire  [C_UART_PORT*32-1:0] uart_rx_fmt_drop_cnt,  // §3.15 整帧丢弃计数
    output wire  [C_UART_PORT*32-1:0] uart_hdr_drop_cnt,     // 数据填包头丢弃计数
    output wire  [C_UART_PORT*32-1:0] uart_tx_fmt_drop_cnt,  // §3.16 整帧丢弃计数
    output wire  [C_UART_PORT*32-1:0] uart_parity_err_cnt,   // 8 路奇偶校验错误计数
    output wire  [C_UART_PORT*32-1:0] uart_frame_err_cnt,    // 8 路帧错误计数
    output wire  [C_UART_PORT*32-1:0] uart_overrun_err_cnt,  // 8 路溢出错误计数
    output wire  [C_UART_PORT*32-1:0] uart_break_err_cnt     // 8 路 Break 检测计数
    input  wire  [C_UART_PORT-1:0] uart_rxd,                 // 8 路串口接收引脚
    output wire  [C_UART_PORT-1:0] uart_txd,                 // 8 路串口发送引脚，空闲为高
    output wire  [C_UART_PORT-1:0] uart_tx_enable,           // 8 路发送方向使能，空闲关闭
    output wire  [C_UART_PORT-1:0] uart_rx_enable,           // 8 路接收方向使能，空闲关闭
    /*
    ICB TBL/CNT 输出：由 gateway_data_path 在 125M 域发起查表与统计事件上报。
    */
    output wire                  tbl_req_valid,     // ICB 查表请求有效，125M
    output wire  [6:0]           tbl_req_index,     // ICB 查表项编号 0..127
    output wire                  cnt_event_valid,   // ICB 统计事件有效，125M
    output wire  [4:0]           cnt_event_target,  // 0..7=CAN 8..15=串口 16=全局
    output wire  [3:0]           cnt_event_id,      // 统计计数器编号 0..11
    output wire  [31:0]          cnt_event_value,   // 帧数或字节数增量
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

    /*
     8 路串口链统计计数内部汇合线：由 uart_channel 驱动，送 uart_ip_reg_array
     映射至 UART IP 窗口 0x70/0x74 寄存器，供软件按 DEC-20 读清零。
    */
    wire [C_UART_PORT*32-1:0] uart_ip_send_byte_cnt;     // 8 路发送字节计数
    wire [C_UART_PORT*32-1:0] uart_ip_receive_byte_cnt;  // 8 路接收字节计数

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
    wire           dec_m1_arvalid;  // 从口 1 读地址有效
    wire           dec_m1_arready;  // UART IP 从口 1 读地址就绪
    wire [31:0]    dec_m1_rdata;    // UART IP 从口 1 读数据
    wire [1:0]     dec_m1_rresp;    // UART IP 从口 1 读响应码
    wire           dec_m1_rvalid;   // UART IP 从口 1 读数据有效
    wire           dec_m1_rready;   // UART IP 从口 1 读数据就绪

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


    //-------------------------------------------------------------------------
    // 6. 8 路 A1 流程图串口数据通路（§3.14~§3.17 与数据填包头）
    //-------------------------------------------------------------------------
    /*
     每路 uart_channel 串联：串口数据接收 -> 串口数据接收格式转换 -> 数据填包头
     （发送方向）以及 串口数据发送格式转换 -> 串口数据发送（接收方向）。
     8 合 1 与 1 分 8 模块按实施方案后续批次实现，本层引出对应内部格式总线。
     通道号取 1..8（A1 附.3 报文通道），发送帧间隔与物理类型由 UART IP 配置窗口提供。
    */
    genvar uart_i;
    generate
        for (uart_i = 0; uart_i < C_UART_PORT; uart_i = uart_i + 1) begin : g_uart_channel
            uart_channel #(
                .C_INITIAL_CONFIG (32'd1085),
                .C_SYNC_MODE      (C_SYNC_MODE)
            ) u_uart_channel (
                .sys_clk            (clk_core),
                .sys_rst_n          (rst_core_n),
                .uart_rxd           (uart_rxd[uart_i]),
                .uart_485_422_sel   (uart_ip_485_422_sel[uart_i]),
                .uart_config        (uart_ip_config[uart_i*32 +: 32]),
                .tx_delay_time      (uart_ip_delay[uart_i*32 +: 32]),
                .pack_len           (cfg_uart_pack_len[uart_i*16 +: 16]),
                .uart_type          (cfg_uart_type[uart_i*2 +: 2]),
                .channel_id         (uart_i + 1),
                .ptp_ts             (ptp_ts),
                .ptp_ts_valid       (ptp_ts_valid),
                .tx_internal_ready  (tx_internal_ready[uart_i]),
                .rx_internal_data   (rx_internal_data[uart_i*8 +: 8]),
                .rx_internal_ctrl   (rx_internal_ctrl[uart_i*3 +: 3]),
                .tx_internal_data   (tx_internal_data[uart_i*8 +: 8]),
                .tx_internal_ctrl   (tx_internal_ctrl[uart_i*3 +: 3]),
                .rx_internal_ready  (rx_internal_ready[uart_i]),
                .uart_txd           (uart_txd[uart_i]),
                .uart_tx_enable     (uart_tx_enable[uart_i]),
                .uart_rx_enable     (uart_rx_enable[uart_i]),
                .receive_byte_cnt   (uart_ip_receive_byte_cnt[uart_i*32 +: 32]),
                .send_byte_cnt      (uart_ip_send_byte_cnt[uart_i*32 +: 32]),
                .rx_fmt_drop_cnt    (uart_rx_fmt_drop_cnt[uart_i*32 +: 32]),
                .hdr_drop_cnt       (uart_hdr_drop_cnt[uart_i*32 +: 32]),
                .tx_fmt_drop_cnt    (uart_tx_fmt_drop_cnt[uart_i*32 +: 32]),
                .parity_err_cnt     (uart_parity_err_cnt[uart_i*32 +: 32]),
                .frame_err_cnt      (uart_frame_err_cnt[uart_i*32 +: 32]),
                .overrun_err_cnt    (uart_overrun_err_cnt[uart_i*32 +: 32]),
                .break_err_cnt      (uart_break_err_cnt[uart_i*32 +: 32])
            );
        end
    endgenerate

    //-------------------------------------------------------------------------
    // 7. A1 §1.1/§1.2 全链路数据通路（PRB-031）
    //-------------------------------------------------------------------------
    /*
     发送方向：8 路串口内部格式 -> 8 合 1 -> 通道选择 -> 2 合 1 ->
     以太网报文封装 -> GMII 封装 -> GMII 2 合 1 -> P5 网口。
     接收方向：P5 网口 -> GMII 1 分 2 -> GMII 转内部格式 -> 1 分 8 -> 8 路串口发送。
     ICB TBL 查表与 CNT 统计事件由数据通路发起，在 reg_ctrl 中集中译码累计。
    */
    gateway_data_path u_data_path (
        .sys_clk               (clk_core),                  // 125M 核心时钟
        .sys_rst_n             (rst_core_n),                // 核心域低有效复位
        .cfg_gateway_mode      (cfg_gateway_mode),          // 全局互斥模式
        .cfg_local_mac         (cfg_local_mac),             // 本机 MAC
        .cfg_local_ip          (cfg_local_ip),              // 本机 IP
        .cfg_uart_src_port     (cfg_uart_src_port),         // 8 路串口源端口
        .cfg_can_src_port      (cfg_can_src_port),          // 8 路 CAN 源端口
        .cfg_uart_match_mode   (cfg_uart_match_mode),       // 解包方式配置
        .rly_mask              (rly_mask),                  // 16 行中继目的掩码
        .tx_internal_data      (tx_internal_data),          // 8 路填包头后数据
        .tx_internal_ctrl      (tx_internal_ctrl),          // 8 路帧边界控制
        .tx_internal_ready     (tx_internal_ready),         // 8 合 1 逐路就绪
        .rx_internal_data      (rx_internal_data),          // 1 分 8 输出数据
        .rx_internal_ctrl      (rx_internal_ctrl),          // 1 分 8 输出控制
        .rx_internal_ready     (rx_internal_ready),         // 串口链逐路就绪
        .uart_recv_byte_cnt    (uart_ip_receive_byte_cnt),  // 8 路接收字节计数
        .uart_send_byte_cnt    (uart_ip_send_byte_cnt),     // 8 路发送字节计数
        .uart_rx_fmt_drop_cnt  (uart_rx_fmt_drop_cnt),      // 8 路接收格式丢包
        .uart_hdr_drop_cnt     (uart_hdr_drop_cnt),         // 8 路填包头丢包
        .uart_tx_fmt_drop_cnt  (uart_tx_fmt_drop_cnt),      // 8 路发送格式丢包
        .uart_parity_err_cnt   (uart_parity_err_cnt),       // 8 路奇偶校验错误
        .uart_frame_err_cnt    (uart_frame_err_cnt),        // 8 路帧错误
        .uart_overrun_err_cnt  (uart_overrun_err_cnt),      // 8 路溢出错误
        .uart_break_err_cnt    (uart_break_err_cnt),        // 8 路 Break 检测
        .gmii_rxd              (gmii_rxd),                  // P5 接收数据
        .gmii_rx_dv            (gmii_rx_dv),                // P5 接收有效
        .gmii_rx_er            (gmii_rx_er),                // P5 接收错误
        .gmii_rx_sof           (gmii_rx_sof),               // P5 接收帧首
        .gmii_rx_eof           (gmii_rx_eof),               // P5 接收帧尾
        .gmii_txd              (gmii_txd),                  // P5 发送数据
        .gmii_tx_en            (gmii_tx_en),                // P5 发送有效
        .gmii_tx_er            (gmii_tx_er),                // P5 发送错误
        .tbl_req_valid         (tbl_req_valid),             // ICB 查表请求
        .tbl_req_index         (tbl_req_index),             // ICB 表项编号
        .tbl_rsp_data          (tbl_rsp_data),              // ICB 表项响应
        .cnt_event_valid       (cnt_event_valid),           // ICB 统计事件
        .cnt_event_target      (cnt_event_target),          // ICB 目标编号
        .cnt_event_id          (cnt_event_id),              // ICB 计数器编号
        .cnt_event_value       (cnt_event_value),           // ICB 增量值
        .dp_tx_frame_cnt       (),                          // 出口帧计数观测留空
        .dp_rx_frame_cnt       (),                          // 入口帧计数观测留空
        .dp_drop_cnt           ()                           // 全链丢包观测留空
    );

endmodule
