/*
=============================================================================
文件名    : tb_gateway_top.v
文件说明  : A1 网关顶层集成回归测试台，例化 gateway_top 并提供 AXI4-Lite 主机激励
功能      : 产生三路时钟与复位、校验 AXI 地址窗口译码与寄存器读写、
            验证 UART 物理引脚到接收字节计数的顶层连线与空闲安全态
创建日期  : 2026-12-25 15:40
最后修改  : 2026-12-25 22:15
语言      : Verilog-2005
版本      : v1.1
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 15:40  lindt  按 PRB-034 新建顶层 testbench，放于 sim/tb/，
                              覆盖 DEC-36/40/41/46 顶层地址与 UART 通路验证
v1.1  2026-12-25 22:15  lindt  PRB-039 新增 0x1C/0x20 端口数只读读回与写保护断言；
                              AXI 主机改在时钟沿后 #1 驱动并持续保持 bready/rready，
                              消除与解码器片选及响应握手之间的 delta 竞争
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 时钟与复位：s_axi_aclk 为 100M，clk_core 与 gmii_clk 为 125M，
   三路复位低有效，先共同保持 10 拍再释放，模拟上电复位序列。
2. AXI4-Lite 主机任务：axi_write 与 axi_read 按单拍 AW/W/AR 握手实现，
   等待 bvalid/rvalid 后取回响应码与读数据，覆盖用户表窗口、
   UART IP 窗口与未定义窗口，校验 OKAY 与 SLVERR（DEC-36/41）。
3. 回归项：版本号 0xA1010101、0x1C/0x20 端口数只读读回与写保护、
   模式寄存器读写、本机 IP 读写、只读寄存器写保护、CAN 窗口未实现 SLVERR、
   UART IP 版本读回、8N1 字节流经 uart_rxd[0] 注入后接收字节计数为 4 且无丢包。
4. 自检口径：逐项比对期望值并累计 err_cnt，末尾打印 PASS/FAIL 与 $finish；
   后续 CAN 侧实现后只需在本测试台追加 CAN 窗口与 GMII 帧激励。
5. 本机未安装 iverilog/Verilator/ModelSim，回归需在具备仿真器的环境执行。
=============================================================================
*/
`timescale 1ns / 1ps

module tb_gateway_top;

    /*
     时钟周期与关键绝对地址：均取自《寄存器手册》v5.0 与 DEC-41。
    */
    localparam real    CLK_AXI_NS    = 10.0;            // AXI 配置时钟 100M 周期
    localparam real    CLK_CORE_NS   = 8.0;             // 核心时钟 125M 周期
    localparam real    CLK_GMII_NS   = 8.0;             // GMII 时钟 125M 周期
    localparam integer CLKS_PER_BAUD = 1085;            // 115200bps 分频
    localparam [31:0]  C_VERSION     = 32'hA101_0101;   // A1 设计版本号
    localparam [31:0]  C_REG_VER     = 32'h4000_0000;   // 用户表版本只读
    localparam [31:0]  C_REG_MODE    = 32'h4000_0004;   // 网关模式寄存器
    localparam [31:0]  C_REG_IP      = 32'h4000_0010;   // 本机源 IP 寄存器
    localparam [31:0]  C_REG_CANPORT  = 32'h4000_001C;  // CAN 端口数只读
    localparam [31:0]  C_REG_UARTPORT = 32'h4000_0020;  // 串口端口数只读
    localparam [31:0]  C_CAN_WIN     = 32'h4000_4000;   // CAN 窗口暂未实现
    localparam [31:0]  C_UART_VER    = 32'h4002_4000;   // 串口 1 IP 版本寄存器
    localparam [31:0]  C_UART_RXCNT  = 32'h4002_4074;   // 串口 1 接收字节计数
    localparam [1:0]   C_RESP_OKAY   = 2'b00;           // AXI OKAY 响应码
    localparam [1:0]   C_RESP_ERROR  = 2'b10;           // AXI SLVERR 响应码

    /*
     三路时钟与复位激励：分别对应 AXI 域、核心域与 P5 PHY 域。
    */
    reg                       s_axi_aclk;               // AXI 配置时钟 100M
    reg                       s_axi_aresetn;            // AXI 域低有效复位
    reg                       clk_core;                 // 核心统一时钟 125M
    reg                       rst_core_n;               // 核心域低有效复位
    reg                       gmii_clk;                 // P5 PHY 接收时钟 125M
    reg                       gmii_rst_n;               // GMII 域低有效复位

    /*
     AXI4-Lite 主机激励与响应观测：32bit 字节地址与数据。
    */
    reg  [31:0]               s_axi_awaddr;             // 写地址
    reg  [2:0]                s_axi_awprot;             // 写保护属性
    reg                       s_axi_awvalid;            // 写地址有效
    wire                      s_axi_awready;            // 写地址就绪
    reg  [31:0]               s_axi_wdata;              // 写数据
    reg  [3:0]                s_axi_wstrb;              // 写字节选通
    reg                       s_axi_wvalid;             // 写数据有效
    wire                      s_axi_wready;             // 写数据就绪
    wire [1:0]                s_axi_bresp;              // 写响应码
    wire                      s_axi_bvalid;             // 写响应有效
    reg                       s_axi_bready;             // 写响应就绪
    reg  [31:0]               s_axi_araddr;             // 读地址
    reg  [2:0]                s_axi_arprot;             // 读保护属性
    reg                       s_axi_arvalid;            // 读地址有效
    wire                      s_axi_arready;            // 读地址就绪
    wire [31:0]               s_axi_rdata;              // 读数据
    wire [1:0]                s_axi_rresp;              // 读响应码
    wire                      s_axi_rvalid;             // 读数据有效
    reg                       s_axi_rready;             // 读数据就绪

    /*
     GMII 接口激励与观测：P5 网口收发，本阶段仅核查发送空闲安全态。
    */
    reg  [7:0]                gmii_rxd;                 // GMII 接收数据
    reg                       gmii_rx_dv;               // GMII 接收有效
    reg                       gmii_rx_er;               // GMII 接收错误
    reg                       gmii_rx_sof;              // 接收帧首
    reg                       gmii_rx_eof;              // 接收帧尾
    wire [7:0]                gmii_txd;                 // GMII 发送数据
    wire                      gmii_tx_en;               // GMII 发送使能
    wire                      gmii_tx_er;               // GMII 发送错误

    /*
     PTP 时间戳、8 路 UART 物理引脚与内部格式通路观测。
    */
    reg  [63:0]               ptp_ts;                   // PTP 时间戳
    reg                       ptp_ts_valid;             // 时间戳有效
    reg  [7:0]                uart_rxd;                 // 8 路串口接收引脚激励
    wire [7:0]                uart_txd;                 // 8 路串口发送引脚
    wire [7:0]                uart_tx_enable;           // 8 路发送方向使能
    wire [7:0]                uart_rx_enable;           // 8 路接收方向使能
    wire [63:0]               rx_internal_data;         // 1 分 8 输出数据
    wire [23:0]               rx_internal_ctrl;         // 1 分 8 输出控制
    reg  [7:0]                rx_internal_ready;        // 1 分 8 帧边界背压
    wire [7:0]                tx_internal_ready;        // 8 合 1 逐通道就绪
    wire [63:0]               tx_internal_data;         // 填包头后输出数据
    wire [23:0]               tx_internal_ctrl;         // 填包头后输出控制

    /*
     8 路串口链各级丢包与错误分类计数：只观测通道 0 的顶层贯通结果。
    */
    wire [255:0]              uart_rx_fmt_drop_cnt;     // 格式转换整帧丢包
    wire [255:0]              uart_hdr_drop_cnt;        // 填包头丢包
    wire [255:0]              uart_tx_fmt_drop_cnt;     // 发送格式转换丢包
    wire [255:0]              uart_parity_err_cnt;      // 奇偶校验错误
    wire [255:0]              uart_frame_err_cnt;       // 帧错误
    wire [255:0]              uart_overrun_err_cnt;     // 溢出错误
    wire [255:0]              uart_break_err_cnt;       // Break 检测

    /*
     ICB 内部配置总线与老串口 IP 配置观测：用于后续扩展断言。
    */
    wire                      tbl_req_valid;            // 查表请求有效
    wire [6:0]                tbl_req_index;            // 查表项编号
    wire [150:0]              tbl_rsp_data;             // 151bit 查表结果
    wire [127:0]              rly_mask;                 // 16 行中继目的掩码
    wire                      cnt_event_valid;          // 统计事件有效
    wire [4:0]                cnt_event_target;         // 统计事件目标
    wire [3:0]                cnt_event_id;             // 统计事件编号
    wire [31:0]               cnt_event_value;          // 统计事件增量
    wire [1:0]                cfg_gateway_mode;         // 全局互斥模式
    wire [47:0]               cfg_local_mac;            // 本机 MAC
    wire [31:0]               cfg_local_ip;             // 本机源 IP
    wire [15:0]               cfg_can_bcast_port;       // CAN 广播端口
    wire [15:0]               cfg_uart_bcast_port;      // 串口广播端口
    wire [127:0]              cfg_can_src_port;         // 8 路 CAN 源端口
    wire [15:0]               cfg_can_match_mode;       // 8 路 CAN 匹配模式
    wire [127:0]              cfg_can_pack_len;         // 8 路 CAN 集合帧长
    wire [255:0]              cfg_can_timeout;          // 8 路 CAN 超时时间
    wire [127:0]              cfg_uart_src_port;        // 8 路串口源端口
    wire [15:0]               cfg_uart_match_mode;      // 8 路串口匹配模式
    wire [127:0]              cfg_uart_pack_len;        // 8 路串口集合帧长
    wire [15:0]               cfg_uart_work_mode;       // 8 路串口工作模式
    wire [15:0]               cfg_uart_type;            // 8 路串口物理类型
    wire [191:0]              cfg_uart_baud_div;        // 8 路串口波特率分频
    wire [255:0]              cfg_uart_frame_gap;       // 8 路串口帧间隔

    /*
     老串口 IP 配置汇总观测：保持窗口寄存器读回语义可见。
    */
    wire [7:0]                uart_ip_syc_switch;       // 老兼容位不生效
    wire [255:0]              uart_ip_config;           // 老 IP 波特率配置
    wire [255:0]              uart_ip_delay;            // 老 IP 帧间隔配置
    wire [7:0]                uart_ip_485_422_sel;      // 物理模式选择
    wire [255:0]              uart_ip_syc_clk_cnt;      // 同步时钟计数
    wire [255:0]              uart_ip_src_ip;           // 老 IP 源 IP
    wire [383:0]              uart_ip_src_mac;          // 老 IP 源 MAC
    wire [255:0]              uart_ip_dst_ip;           // 老 IP 目的 IP
    wire [383:0]              uart_ip_dst_mac;          // 老 IP 目的 MAC
    wire [127:0]              uart_ip_src_port;         // 老 IP 源 UDP 端口
    wire [127:0]              uart_ip_dst_port;         // 老 IP 目的 UDP 端口
    wire [95:0]               uart_ip_frame_count;      // 老 IP 帧计数

    /*
     被测顶层：8 路 CAN/CANFD + 8 路串口 + P5 GMII，CAN 侧按用户要求暂缓。
    */
    gateway_top #(
        .C_CAN_PORT          (8),                           // CAN 通道数
        .C_UART_PORT         (8),                           // 串口通道数
        .C_SYNC_MODE         (0)                            // DEC-44 编译期异步模式
        ) dut (
        .s_axi_aclk          (s_axi_aclk),                  // AXI 配置时钟 100M
        .s_axi_aresetn       (s_axi_aresetn),               // AXI 域复位
        .clk_core            (clk_core),                    // 核心时钟 125M
        .rst_core_n          (rst_core_n),                  // 核心域复位
        .s_axi_awaddr        (s_axi_awaddr),                // AXI 写地址
        .s_axi_awprot        (s_axi_awprot),                // AXI 写保护属性
        .s_axi_awvalid       (s_axi_awvalid),               // AXI 写地址有效
        .s_axi_awready       (s_axi_awready),               // AXI 写地址就绪
        .s_axi_wdata         (s_axi_wdata),                 // AXI 写数据
        .s_axi_wstrb         (s_axi_wstrb),                 // AXI 写字节选通
        .s_axi_wvalid        (s_axi_wvalid),                // AXI 写数据有效
        .s_axi_wready        (s_axi_wready),                // AXI 写数据就绪
        .s_axi_bresp         (s_axi_bresp),                 // AXI 写响应码
        .s_axi_bvalid        (s_axi_bvalid),                // AXI 写响应有效
        .s_axi_bready        (s_axi_bready),                // AXI 写响应就绪
        .s_axi_araddr        (s_axi_araddr),                // AXI 读地址
        .s_axi_arprot        (s_axi_arprot),                // AXI 读保护属性
        .s_axi_arvalid       (s_axi_arvalid),               // AXI 读地址有效
        .s_axi_arready       (s_axi_arready),               // AXI 读地址就绪
        .s_axi_rdata         (s_axi_rdata),                 // AXI 读数据
        .s_axi_rresp         (s_axi_rresp),                 // AXI 读响应码
        .s_axi_rvalid        (s_axi_rvalid),                // AXI 读数据有效
        .s_axi_rready        (s_axi_rready),                // AXI 读数据就绪
        .gmii_clk            (gmii_clk),                    // GMII 接收时钟
        .gmii_rst_n          (gmii_rst_n),                  // GMII 复位
        .gmii_rxd            (gmii_rxd),                    // GMII 接收数据
        .gmii_rx_dv          (gmii_rx_dv),                  // GMII 接收有效
        .gmii_rx_er          (gmii_rx_er),                  // GMII 接收错误
        .gmii_rx_sof         (gmii_rx_sof),                 // GMII 接收帧首
        .gmii_rx_eof         (gmii_rx_eof),                 // GMII 接收帧尾
        .gmii_txd            (gmii_txd),                    // GMII 发送数据
        .gmii_tx_en          (gmii_tx_en),                  // GMII 发送使能
        .gmii_tx_er          (gmii_tx_er),                  // GMII 发送错误
        .ptp_ts              (ptp_ts),                      // PTP 时间戳
        .ptp_ts_valid        (ptp_ts_valid),                // 时间戳有效
        .rx_internal_data    (rx_internal_data),            // 1 分 8 数据
        .rx_internal_ctrl    (rx_internal_ctrl),            // 1 分 8 控制
        .tx_internal_ready   (tx_internal_ready),           // 8 合 1 就绪
        .tx_internal_data    (tx_internal_data),            // 填包头后数据
        .tx_internal_ctrl    (tx_internal_ctrl),            // 填包头后控制
        .rx_internal_ready   (rx_internal_ready),           // 1 分 8 背压
        .uart_rx_fmt_drop_cnt (uart_rx_fmt_drop_cnt),       // 格式转换丢包
        .uart_hdr_drop_cnt    (uart_hdr_drop_cnt),          // 填包头丢包
        .uart_tx_fmt_drop_cnt (uart_tx_fmt_drop_cnt),       // 发送格式丢包
        .uart_parity_err_cnt  (uart_parity_err_cnt),        // 奇偶校验错误
        .uart_frame_err_cnt   (uart_frame_err_cnt),         // 帧错误
        .uart_overrun_err_cnt (uart_overrun_err_cnt),       // 溢出错误
        .uart_break_err_cnt   (uart_break_err_cnt),         // Break 检测
        .uart_rxd            (uart_rxd),                    // 串口接收引脚
        .uart_txd            (uart_txd),                    // 串口发送引脚
        .uart_tx_enable      (uart_tx_enable),              // 发送方向使能
        .uart_rx_enable      (uart_rx_enable),              // 接收方向使能
        .tbl_req_valid       (tbl_req_valid),               // 查表请求有效
        .tbl_req_index       (tbl_req_index),               // 查表项编号
        .cnt_event_valid     (cnt_event_valid),             // 统计事件有效
        .cnt_event_target    (cnt_event_target),            // 统计事件目标
        .cnt_event_id        (cnt_event_id),                // 统计事件编号
        .cnt_event_value     (cnt_event_value),             // 统计事件增量
        .cfg_gateway_mode    (cfg_gateway_mode),            // 全局互斥模式
        .cfg_local_mac       (cfg_local_mac),               // 本机 MAC
        .cfg_local_ip        (cfg_local_ip),                // 本机 IP
        .cfg_can_bcast_port  (cfg_can_bcast_port),          // CAN 广播端口
        .cfg_uart_bcast_port (cfg_uart_bcast_port),         // 串口广播端口
        .cfg_can_src_port    (cfg_can_src_port),            // CAN 源端口总线
        .cfg_can_match_mode  (cfg_can_match_mode),          // CAN 匹配模式
        .cfg_can_pack_len    (cfg_can_pack_len),            // CAN 集合帧长
        .cfg_can_timeout     (cfg_can_timeout),             // CAN 超时时间
        .cfg_uart_src_port   (cfg_uart_src_port),           // 串口源端口总线
        .cfg_uart_match_mode (cfg_uart_match_mode),         // 串口匹配模式
        .cfg_uart_pack_len   (cfg_uart_pack_len),           // 串口集合帧长
        .cfg_uart_work_mode  (cfg_uart_work_mode),          // 串口工作模式
        .cfg_uart_type       (cfg_uart_type),               // 串口物理类型
        .cfg_uart_baud_div   (cfg_uart_baud_div),           // 串口波特率分频
        .cfg_uart_frame_gap  (cfg_uart_frame_gap),          // 串口帧间隔
        .tbl_rsp_data        (tbl_rsp_data),                // 151bit 查表结果
        .rly_mask            (rly_mask),                    // 中继目的掩码
        .uart_ip_syc_switch  (uart_ip_syc_switch),          // 老兼容位
        .uart_ip_config      (uart_ip_config),              // 老 IP 配置
        .uart_ip_delay       (uart_ip_delay),               // 老 IP 帧间隔
        .uart_ip_485_422_sel (uart_ip_485_422_sel),         // 物理模式选择
        .uart_ip_syc_clk_cnt (uart_ip_syc_clk_cnt),         // 同步时钟计数
        .uart_ip_src_ip      (uart_ip_src_ip),              // 老 IP 源 IP
        .uart_ip_src_mac     (uart_ip_src_mac),             // 老 IP 源 MAC
        .uart_ip_dst_ip      (uart_ip_dst_ip),              // 老 IP 目的 IP
        .uart_ip_dst_mac     (uart_ip_dst_mac),             // 老 IP 目的 MAC
        .uart_ip_src_port    (uart_ip_src_port),            // 老 IP 源端口
        .uart_ip_dst_port    (uart_ip_dst_port),            // 老 IP 目的端口
        .uart_ip_frame_count (uart_ip_frame_count)          // 老 IP 帧计数
        );

    /*
     三路独立时钟产生：100M AXI、125M 核心与 125M GMII，50% 占空比。
    */
    always #(CLK_AXI_NS / 2.0)  s_axi_aclk = ~s_axi_aclk;
    always #(CLK_CORE_NS / 2.0) clk_core   = ~clk_core;
    always #(CLK_GMII_NS / 2.0) gmii_clk   = ~gmii_clk;

    /*
     AXI4-Lite 单拍写任务：AW/W 同拍握手，等 bvalid 后回传写响应码。
    */
    task axi_write (
        input  [31:0] addr,
        input  [31:0] wdata,
        output [1:0]  resp
        ); begin
        @(posedge s_axi_aclk);
        #1; // 时钟沿后驱动，避免与 DUT 组合片选 aw_sel 形成 delta 竞争
        s_axi_awaddr  = addr;
        s_axi_awprot  = 3'b000;
        s_axi_awvalid = 1'b1;
        s_axi_wdata   = wdata;
        s_axi_wstrb   = 4'hF;
        s_axi_wvalid  = 1'b1;
        s_axi_bready  = 1'b1;
        @(posedge s_axi_aclk);
        while (!(s_axi_awready && s_axi_wready)) begin
            @(posedge s_axi_aclk);
        end
        @(posedge s_axi_aclk);
        while (!s_axi_bvalid) begin
            @(posedge s_axi_aclk);
        end
        resp          = s_axi_bresp;
        #1;
        s_axi_awvalid = 1'b0;
        s_axi_wvalid  = 1'b0;
        @(posedge s_axi_aclk);
        /*
         bready 保持为 1：不能在响应握手同一拍用阻塞赋值拉低，
         否则与解码器状态机采样形成竞争，导致解码器漏采握手而停在 WRITE_RESP。
        */
    end
    endtask

    /*
     AXI4-Lite 单拍读任务：AR 握手后等 rvalid，回传读数据与读响应码。
    */
    task axi_read (
        input  [31:0] addr,
        output [31:0] rdata,
        output [1:0]  resp
        ); begin
        @(posedge s_axi_aclk);
        #1; // 时钟沿后驱动，避免与 DUT 组合片选 ar_sel 形成 delta 竞争
        s_axi_araddr  = addr;
        s_axi_arprot  = 3'b000;
        s_axi_arvalid = 1'b1;
        s_axi_rready  = 1'b1;
        @(posedge s_axi_aclk);
        while (!s_axi_arready) begin
            @(posedge s_axi_aclk);
        end
        @(posedge s_axi_aclk);
        while (!s_axi_rvalid) begin
            @(posedge s_axi_aclk);
        end
        rdata         = s_axi_rdata;
        resp          = s_axi_rresp;
        #1;
        s_axi_arvalid = 1'b0;
        @(posedge s_axi_aclk);
        /*
         rready 保持为 1：不能在 rvalid 握手同一拍用阻塞赋值拉低，
         否则与解码器状态机采样形成竞争，导致解码器漏采握手而停在 READ_RESP，
         后续所有读事务都会挂在 arready=0。
        */
    end
    endtask

    /*
     8N1 字节注入任务：起始位 + 8 数据位（低位先发）+ 停止位，
     按 115200bps 节拍驱动 uart_rxd[0]，覆盖顶层串口物理连线。
    */
    task uart_send_byte (input [7:0] tx_data); begin : t_send_byte
        integer bit_i;
        uart_rxd[0] = 1'b0;
        #(CLKS_PER_BAUD * CLK_CORE_NS);
        for (bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
            uart_rxd[0] = tx_data[bit_i];
            #(CLKS_PER_BAUD * CLK_CORE_NS);
        end
        uart_rxd[0] = 1'b1;
        #(CLKS_PER_BAUD * CLK_CORE_NS);
    end
    endtask

    /*
     自检登记任务：比对实际值与期望值，不一致时打印 FAIL 并累计错误数。
    */
    integer err_cnt;
    task check_value (
        input [31:0] actual,
        input [31:0] expect,
        input [255:0] tag
        ); begin
        if (actual !== expect) begin
            err_cnt = err_cnt + 1;
            $display("FAIL: %0s actual=%08h expect=%08h", tag, actual, expect);
        end else begin
            $display("PASS: %0s = %08h", tag, actual);
        end
    end
    endtask

    /*
     主激励流程：三域复位 -> 版本与配置读写 -> 错误响应 ->
     UART 8N1 注入与计数读回 -> 汇总自检并结束仿真。
    */
    reg [31:0] rd_data;
    reg [1:0]  axi_resp;
    initial begin
        s_axi_aclk       = 1'b0;
        s_axi_aresetn    = 1'b0;
        clk_core         = 1'b0;
        rst_core_n       = 1'b0;
        gmii_clk         = 1'b0;
        gmii_rst_n       = 1'b0;
        s_axi_awaddr     = 32'd0;
        s_axi_awprot     = 3'd0;
        s_axi_awvalid    = 1'b0;
        s_axi_wdata      = 32'd0;
        s_axi_wstrb      = 4'd0;
        s_axi_wvalid     = 1'b0;
        s_axi_bready     = 1'b0;
        s_axi_araddr     = 32'd0;
        s_axi_arprot     = 3'd0;
        s_axi_arvalid    = 1'b0;
        s_axi_rready     = 1'b0;
        gmii_rxd         = 8'd0;
        gmii_rx_dv       = 1'b0;
        gmii_rx_er       = 1'b0;
        gmii_rx_sof      = 1'b0;
        gmii_rx_eof      = 1'b0;
        ptp_ts           = 64'h0102_0304_0506_0708;
        ptp_ts_valid     = 1'b1;
        uart_rxd         = 8'hFF;
        rx_internal_ready = 8'hFF;
        err_cnt          = 0;
        /*
         复位序列：三域共同保持 10 拍低有效后释放，再等待 CDC 同步稳定。
        */
        repeat (10) @(posedge s_axi_aclk);
        s_axi_aresetn = 1'b1;
        rst_core_n    = 1'b1;
        gmii_rst_n    = 1'b1;
        repeat (20) @(posedge s_axi_aclk);
        /*
         复位默认标准网关模式与发送空闲安全态：DEC-19 与 GMII 空闲要求。
        */
        check_value({30'd0, cfg_gateway_mode}, 32'd1, "reset gateway mode");
        check_value({7'd0, gmii_tx_en, gmii_tx_er, gmii_txd},
                    32'd0, "gmii idle after reset");
        check_value({24'd0, uart_txd}, 32'h0000_00FF, "uart txd idle high");
        /*
         用户表窗口：版本号只读、模式与本机 IP 可读写。
        */
        axi_read(C_REG_VER, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, C_VERSION}, "user version");
        axi_read(C_REG_CANPORT, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, 32'd8}, "can port count");
        axi_read(C_REG_UARTPORT, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, 32'd8}, "uart port count");
        axi_write(C_REG_MODE, 32'd2, axi_resp);
        check_value({30'd0, axi_resp}, 32'd0, "mode write resp");
        axi_read(C_REG_MODE, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, 32'd2}, "mode readback");
        axi_write(C_REG_MODE, 32'd1, axi_resp);
        axi_write(C_REG_IP, 32'hC0A8_0101, axi_resp);
        axi_read(C_REG_IP, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, 32'hC0A8_0101}, "local ip");
        /*
         只读写保护与未实现 CAN 窗口：返回 SLVERR，不挂起 AXI 主机。
        */
        axi_write(C_REG_VER, 32'd0, axi_resp);
        check_value({30'd0, axi_resp}, {30'd0, C_RESP_ERROR}, "readonly write");
        axi_write(C_REG_CANPORT, 32'd0, axi_resp);
        check_value({30'd0, axi_resp}, {30'd0, C_RESP_ERROR}, "can port readonly");
        axi_write(C_REG_UARTPORT, 32'd0, axi_resp);
        check_value({30'd0, axi_resp}, {30'd0, C_RESP_ERROR}, "uart port readonly");
        axi_read(C_CAN_WIN, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_ERROR, 32'd0}, "can win slverr");
        /*
         UART IP 窗口：版本寄存器读回 0xA1010101，接收计数初值为 0。
        */
        axi_read(C_UART_VER, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, C_VERSION}, "uart ip version");
        axi_read(C_UART_RXCNT, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, 32'd0}, "uart rx cnt init");
        /*
         串口 1 注入 4 字节 8N1，经 3.5 字符断帧与合包超时后读回计数。
        */
        uart_send_byte(8'hAA);
        uart_send_byte(8'hBB);
        uart_send_byte(8'hCC);
        uart_send_byte(8'hDD);
        #(CLKS_PER_BAUD * 40 * CLK_CORE_NS);
        axi_read(C_UART_RXCNT, rd_data, axi_resp);
        check_value({axi_resp, rd_data}, {C_RESP_OKAY, 32'd4}, "uart rx cnt 4");
        check_value(uart_rx_fmt_drop_cnt[31:0], 32'd0, "uart rx fmt drops");
        check_value(uart_hdr_drop_cnt[31:0], 32'd0, "uart hdr drops");
        /*
         汇总结论：全部断言通过打印 PASS，否则打印错误条数；随后结束仿真。
        */
        if (err_cnt == 0) begin
            $display("PASS: tb_gateway_top all checks passed");
        end else begin
            $display("FAIL: tb_gateway_top %0d checks failed", err_cnt);
        end
        $finish;
    end

endmodule
