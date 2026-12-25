`timescale 1ns / 1ps

/*
=============================================================================
文件名    : uart_ip_reg_array.v
文件说明  : A1 网关 UART IP 寄存器窗口 1→8 分发模块，位于 rtl/uart/src/，
            由 rtl/top/gateway_top.v 例化；
            对应《寄存器手册》v5.0 §一、§九（DEC-41/DEC-43/DEC-45）
功能      : 将 0x4002_4000 + i*0x1000（i=0..7）窗口访问分发到 8 个老串口 IP
            寄存器从接口 axi_eth2uart_reg.v，并汇总输出各串口配置向量
创建日期  : 2026-12-24 22:00
最后修改  : 2026-12-25 16:10
语言      : Verilog-2005
版本      : v1.2
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 22:00  lindt  创建，按《寄存器手册》v5.0 实现 8 路 UART IP
                              窗口片选、AXI4-Lite 响应合并与老 IP 配置总线汇总
v1.1  2026-12-25 15:30  lindt  PRB-033 由 rtl/core/ 迁入 rtl/uart/src/，
                              模块名与接口语义不变，仅归位 UART 子系统专属目录
v1.2  2026-12-25 16:10  lindt  PRB-035 改为共享单套 32bit 绝对地址 AXI 总线，
                                新增 s_axi_sel 片选门控，内部减窗口基地址译码
=============================================================================
*/
/*
【模块设计说明】
1. 窗口口径（PRB-035）：8 个 UART IP 窗口绝对地址为 0x4002_4000 + i*0x1000，
    每设备 4KB。本模块与用户表 reg_ctrl.v 共享单套 32bit 绝对地址 AXI 总线，
    仅在 s_axi_sel=2 时响应；内部减 0x4002_4000 得 15bit 窗口内地址，其中
    [14:12] 片选串口 1~8，[6:0] 送入老串口 IP 寄存器从接口 axi_eth2uart_reg.v，
    窗口内 [11:7] 保留不参与译码（保留老 IP 行为）。
2. 响应路由：AXI4-Lite 写/读事务按单拍串行处理，地址握手拍锁存 wr_ch/rd_ch，
   避免 b/r 通道滞后一拍时因主机下一拍改地址而串通道；所有 8 路从机共享同一
   100M 时钟 s_axi_aclk，无跨时钟域问题。
3. DEC-45 口径：各串口 IP 的 slv_reg21（0x54）原 422 方向位保留读写兼容但
   不再生效，slv_reg22[0]（0x58）选择 RS-485 半双工 / RS-422 全双工。
   本模块只负责寄存器窗口访问与配置汇总，不改动老 IP 内部逻辑。
4. 与用户表串口通道的关系：软件按《寄存器手册》§六写入 0x0A00+n*0x100 波特率
   等参数，同时按 §九直写本窗口的 uart_config[23:0] 等老 IP 兼容寄存器，
   逻辑不代理写 IP（DEC-31/39/40）。
*/
module uart_ip_reg_array #(
    parameter integer C_UART_PORT = 8
    )(
    input  wire                 s_axi_aclk,     // AXI 配置时钟 100M
    input  wire                 s_axi_aresetn,  // AXI 域低有效复位
    input  wire  [1:0]          s_axi_sel,      // 高位片选，2=UART IP 窗口才响应
    /*
        PRB-035 单总线口径：与用户表模块共享 32bit 绝对地址，内部减窗口基地址
        0x4002_4000 得到 15bit 窗口地址：[14:12] 片选 8 个串口，[11:0] 设备内偏移。
    */
    input  wire  [31:0]         s_axi_awaddr,   // 32bit 绝对写地址
    input  wire  [2:0]          s_axi_awprot,   // 写保护属性透传
    input  wire                 s_axi_awvalid,  // 写地址有效
    output wire                 s_axi_awready,  // 写地址就绪
    input  wire  [31:0]         s_axi_wdata,    // 32bit 写数据
    input  wire  [3:0]          s_axi_wstrb,    // 4bit 字节选通
    input  wire                 s_axi_wvalid,   // 写数据有效
    output wire                 s_axi_wready,   // 写数据就绪
    output wire  [1:0]          s_axi_bresp,    // 写响应 OKAY/SLVERR
    output wire                 s_axi_bvalid,   // 写响应有效
    input  wire                 s_axi_bready,   // 主机写响应就绪
    input  wire  [31:0]         s_axi_araddr,   // 32bit 绝对读地址
    input  wire  [2:0]          s_axi_arprot,   // 读保护属性透传
    input  wire                 s_axi_arvalid,  // 读地址有效
    output wire                 s_axi_arready,  // 读地址就绪
    output wire  [31:0]         s_axi_rdata,    // 32bit 读数据
    output wire  [1:0]          s_axi_rresp,    // 读响应 OKAY/SLVERR
    output wire                 s_axi_rvalid,   // 读数据有效
    input  wire                 s_axi_rready,   // 主机读数据就绪
    /*
    老串口 IP 配置与计数汇总输出：打包总线按通道号低位在前排列，供后续 UART 数据通路例化。
    */
    output wire  [C_UART_PORT-1:0]    uart_ip_syc_switch,     // 老兼容位，DEC-44 不生效
    output wire  [C_UART_PORT*32-1:0] uart_ip_config,         // uart_config[31:0]，含波特率分频
    output wire  [C_UART_PORT*32-1:0] uart_ip_delay,          // delay_time[31:0]，帧间隔
    output wire  [C_UART_PORT-1:0]    uart_ip_485_422_sel,    // 0x58 bit0，1=485 0=422
    output wire  [C_UART_PORT*32-1:0] uart_ip_syc_clk_cnt,    // syc_clk_cnt[31:0] 同步计数
    output wire  [C_UART_PORT*32-1:0] uart_ip_src_ip,         // 老 IP 源 IP 配置
    output wire  [C_UART_PORT*48-1:0] uart_ip_src_mac,        // 老 IP 源 MAC 配置
    output wire  [C_UART_PORT*32-1:0] uart_ip_dst_ip,         // 老 IP 目的 IP 配置
    output wire  [C_UART_PORT*48-1:0] uart_ip_dst_mac,        // 老 IP 目的 MAC 配置
    output wire  [C_UART_PORT*16-1:0] uart_ip_src_port,       // 老 IP 源 UDP 端口
    output wire  [C_UART_PORT*16-1:0] uart_ip_dst_port,       // 老 IP 目的 UDP 端口
    output wire  [C_UART_PORT*12-1:0] uart_ip_frame_count,    // 4 组 3bit 帧头尾计数
    input  wire  [C_UART_PORT*32-1:0] uart_ip_send_byte_cnt,  // 发送字节计数，软件读清零
    input  wire  [C_UART_PORT*32-1:0] uart_ip_receive_byte_cnt
    );

    //-------------------------------------------------------------------------
    // 1. 状态编码与片选信号
    //-------------------------------------------------------------------------
    localparam [1:0] UART_WIN_STATE_IDLE       = 2'd0;  // 窗口解码空闲态
    localparam [1:0] UART_WIN_STATE_WRITE_RESP = 2'd1;  // 等待从机写响应
    localparam [1:0] UART_WIN_STATE_READ_RESP  = 2'd2;  // 等待从机读响应

    /*
        绝对地址减窗口基地址 0x4002_4000，得到 15bit 窗口内地址；
        [14:12] 片选 8 个串口，[6:0] 转发给老串口 IP 寄存器从接口。
    */
    wire [14:0] aw_win = s_axi_awaddr - 32'h4002_4000;  // 写窗口内地址
    wire [14:0] ar_win = s_axi_araddr - 32'h4002_4000;  // 读窗口内地址
    wire [2:0]  aw_ch  = aw_win[14:12];                 // 写地址高 3 位片选串口
    wire [2:0]  ar_ch  = ar_win[14:12];                 // 读地址高 3 位片选串口
    wire        sel_uart = (s_axi_sel == 2'd2);         // 本窗口被片选

    reg  [1:0] win_state;  // 窗口事务状态寄存器
    reg  [2:0] wr_ch;      // 锁存的写事务通道号
    reg  [2:0] rd_ch;      // 锁存的读事务通道号

    //-------------------------------------------------------------------------
    // 2. 8 路从机打包接口总线
    //-------------------------------------------------------------------------
    wire [C_UART_PORT*7-1:0]  m_awaddr;   // 8 路从机写地址打包
    wire [C_UART_PORT*3-1:0]  m_awprot;   // 8 路从机写保护打包
    wire [C_UART_PORT-1:0]    m_awvalid;  // 8 路从机写地址有效
    wire [C_UART_PORT-1:0]    m_awready;  // 8 路从机写地址就绪
    wire [C_UART_PORT*32-1:0] m_wdata;    // 8 路从机写数据打包
    wire [C_UART_PORT*4-1:0]  m_wstrb;    // 8 路从机字节选通打包
    wire [C_UART_PORT-1:0]    m_wvalid;   // 8 路从机写数据有效
    wire [C_UART_PORT-1:0]    m_wready;   // 8 路从机写数据就绪
    wire [C_UART_PORT*2-1:0]  m_bresp;    // 8 路从机写响应打包
    wire [C_UART_PORT-1:0]    m_bvalid;   // 8 路从机写响应有效
    wire [C_UART_PORT-1:0]    m_bready;   // 8 路从机写响应就绪
    wire [C_UART_PORT*7-1:0]  m_araddr;   // 8 路从机读地址打包
    wire [C_UART_PORT*3-1:0]  m_arprot;   // 8 路从机读保护打包
    wire [C_UART_PORT-1:0]    m_arvalid;  // 8 路从机读地址有效
    wire [C_UART_PORT-1:0]    m_arready;  // 8 路从机读地址就绪
    wire [C_UART_PORT*32-1:0] m_rdata;    // 8 路从机读数据打包
    wire [C_UART_PORT*2-1:0]  m_rresp;    // 8 路从机读响应打包
    wire [C_UART_PORT-1:0]    m_rvalid;   // 8 路从机读数据有效
    wire [C_UART_PORT-1:0]    m_rready;   // 8 路从机读数据就绪

    //-------------------------------------------------------------------------
    // 3. 事务选路状态机
    //-------------------------------------------------------------------------
    /*
    IDLE 拍完成 AXI 地址/数据或读地址握手并锁存通道号，响应拍按锁存通道号
    回传 b/r 通道；从机无 outstanding 事务，读写严格串行。
    */
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            win_state <= UART_WIN_STATE_IDLE; // 响应握手后回到空闲态
            wr_ch     <= 3'd0;
            rd_ch     <= 3'd0;
        end else begin
            case (win_state)
                UART_WIN_STATE_IDLE: begin
                    if (s_axi_awvalid && s_axi_awready && s_axi_wvalid && s_axi_wready) begin
                        wr_ch     <= aw_ch; // 锁存写事务目标串口
                        win_state <= UART_WIN_STATE_WRITE_RESP;
                    end else if (s_axi_arvalid && s_axi_arready) begin
                        rd_ch     <= ar_ch; // 锁存读事务目标串口
                        win_state <= UART_WIN_STATE_READ_RESP;
                    end
                end
                UART_WIN_STATE_WRITE_RESP: begin
                    if (s_axi_bvalid && s_axi_bready) begin
                        win_state <= UART_WIN_STATE_IDLE; // 响应握手后回到空闲态
                    end
                end
                UART_WIN_STATE_READ_RESP: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        win_state <= UART_WIN_STATE_IDLE; // 响应握手后回到空闲态
                    end
                end
                default: begin
                    win_state <= UART_WIN_STATE_IDLE; // 响应握手后回到空闲态
                end
            endcase
        end
    end

    //-------------------------------------------------------------------------
    // 4. 主机侧响应合并
    //-------------------------------------------------------------------------
    /*
        PRB-035 单总线片选门控：仅当 s_axi_sel=2 时本窗口从机驱动握手与响应，
        其余片选下输出 0，与用户表 reg_ctrl.v 共享下游总线而不冲突。
    */
    assign s_axi_awready = sel_uart && m_awready[aw_ch];
    assign s_axi_wready  = sel_uart && m_wready[aw_ch];
    assign s_axi_arready = sel_uart && m_arready[ar_ch];
    assign s_axi_bvalid  = sel_uart && (win_state == UART_WIN_STATE_WRITE_RESP) &&
                            m_bvalid[wr_ch];
    assign s_axi_bresp   = sel_uart ? m_bresp[wr_ch*2 +: 2] : 2'b00;
    assign s_axi_rvalid  = sel_uart && (win_state == UART_WIN_STATE_READ_RESP) &&
                            m_rvalid[rd_ch];
    assign s_axi_rdata   = sel_uart ? m_rdata[rd_ch*32 +: 32] : 32'd0;
    assign s_axi_rresp   = sel_uart ? m_rresp[rd_ch*2 +: 2] : 2'b00;

    //-------------------------------------------------------------------------
    // 5. 逐通道信号分发与 8 个老串口 IP 寄存器从接口例化
    //-------------------------------------------------------------------------
    generate
        genvar ch_i;
        for (ch_i = 0; ch_i < C_UART_PORT; ch_i = ch_i + 1) begin : gen_uart_ip
    /*
            仅当前片选通道收到 AXI valid，其余从机 valid 恒 0；
            主机 ready 由 aw_ch/ar_ch 动态索引对应从机回传。
    */
            assign m_awaddr[ch_i*7 +: 7]   = aw_win[6:0];                           // 老 IP 7bit 地址，
            assign m_awprot[ch_i*3 +: 3]   = s_axi_awprot;                          // 保护属性逐通道透传
            assign m_awvalid[ch_i]         = (win_state == UART_WIN_STATE_IDLE) &&  // 仅当前片选通道拉高
                                                (aw_ch == ch_i) && s_axi_awvalid; // 仅当前片选通道拉高
            assign m_wdata[ch_i*32 +: 32]  = s_axi_wdata;                           // 写数据广播至各从机
            assign m_wstrb[ch_i*4 +: 4]    = s_axi_wstrb;                           // 字节选通广播至各从机
            assign m_wvalid[ch_i]          = (win_state == UART_WIN_STATE_IDLE) &&  // 仅当前片选通道拉高
                                                (aw_ch == ch_i) && s_axi_wvalid; // 仅当前片选通道拉高
            assign m_bready[ch_i]          = (win_state == UART_WIN_STATE_WRITE_RESP) && // 仅写响应通道回传
                                                (wr_ch == ch_i) && s_axi_bready; // 仅写响应通道回传主机就绪
            assign m_araddr[ch_i*7 +: 7]   = ar_win[6:0];                           // 老 IP 7bit 地址，
            assign m_arprot[ch_i*3 +: 3]   = s_axi_arprot;                          // 保护属性逐通道透传
            assign m_arvalid[ch_i]         = (win_state == UART_WIN_STATE_IDLE) &&  // 仅当前片选通道拉高
                                                (ar_ch == ch_i) && s_axi_arvalid; // 仅当前片选通道拉高
            assign m_rready[ch_i]          = (win_state == UART_WIN_STATE_READ_RESP) && // 仅读响应通道回传主
                                                (rd_ch == ch_i) && s_axi_rready; // 仅读响应通道回传主机就绪

    /*
            老串口 IP 寄存器从接口逐通道例化：保留 slv_reg0~slv_reg27 偏移与
            DEC-45 兼容位语义，参数 C_SYNC_MODE 由后续 UART 核心例化时固化。
    */
            axi_eth2uart_reg #(
                .C_S_AXI_DATA_WIDTH (32),
                .C_S_AXI_ADDR_WIDTH (7)
            ) u_uart_reg (
                .s_axi_aclk           (s_axi_aclk),                              // 100M 配置时钟
                .s_axi_aresetn        (s_axi_aresetn),                           // 低有效复位
                .s_axi_awaddr         (m_awaddr[ch_i*7 +: 7]),                   // 窗口内 7bit 字节地址
                .s_axi_awprot         (m_awprot[ch_i*3 +: 3]),                   // 写保护属性
                .s_axi_awvalid        (m_awvalid[ch_i]),                         // 写地址有效
                .s_axi_awready        (m_awready[ch_i]),                         // 写地址就绪
                .s_axi_wdata          (m_wdata[ch_i*32 +: 32]),                  // 32bit 写数据
                .s_axi_wstrb          (m_wstrb[ch_i*4 +: 4]),                    // 4bit 字节选通
                .s_axi_wvalid         (m_wvalid[ch_i]),                          // 写数据有效
                .s_axi_wready         (m_wready[ch_i]),                          // 写数据就绪
                .s_axi_bresp          (m_bresp[ch_i*2 +: 2]),                    // 写响应码
                .s_axi_bvalid         (m_bvalid[ch_i]),                          // 写响应有效
                .s_axi_bready         (m_bready[ch_i]),                          // 写响应就绪
                .s_axi_araddr         (m_araddr[ch_i*7 +: 7]),                   // 窗口内 7bit 字节地址
                .s_axi_arprot         (m_arprot[ch_i*3 +: 3]),                   // 读保护属性
                .s_axi_arvalid        (m_arvalid[ch_i]),                         // 读地址有效
                .s_axi_arready        (m_arready[ch_i]),                         // 读地址就绪
                .s_axi_rdata          (m_rdata[ch_i*32 +: 32]),                  // 32bit 读数据
                .s_axi_rresp          (m_rresp[ch_i*2 +: 2]),                    // 读响应码
                .s_axi_rvalid         (m_rvalid[ch_i]),                          // 读数据有效
                .s_axi_rready         (m_rready[ch_i]),                          // 读数据就绪
                .syc_asyc_switch      (uart_ip_syc_switch[ch_i]),                // 老兼容位，不生效
                .tx_frame_start_count (uart_ip_frame_count[ch_i*12 +: 3]),       // 发送帧头计数
                .tx_frame_end_count   (uart_ip_frame_count[ch_i*12 + 3 +: 3]),   // 发送帧尾计数
                .rx_frame_start_count (uart_ip_frame_count[ch_i*12 + 6 +: 3]),   // 接收帧头计数
                .rx_frame_end_count   (uart_ip_frame_count[ch_i*12 + 9 +: 3]),   // 接收帧尾计数
                .src_ip               (uart_ip_src_ip[ch_i*32 +: 32]),           // 老 IP 源 IP
                .src_mac              (uart_ip_src_mac[ch_i*48 +: 48]),          // 老 IP 源 MAC
                .dst_ip               (uart_ip_dst_ip[ch_i*32 +: 32]),           // 老 IP 目的 IP
                .dst_mac              (uart_ip_dst_mac[ch_i*48 +: 48]),          // 老 IP 目的 MAC
                .src_port             (uart_ip_src_port[ch_i*16 +: 16]),         // 老 IP 源端口
                .dst_port             (uart_ip_dst_port[ch_i*16 +: 16]),         // 老 IP 目的端口
                .uart_config          (uart_ip_config[ch_i*32 +: 32]),           // 波特率分频等配置
                .delay_time           (uart_ip_delay[ch_i*32 +: 32]),            // 帧间隔配置
                .syc_clk_cnt          (uart_ip_syc_clk_cnt[ch_i*32 +: 32]),      // 同步时钟计数
                .uart_485_422_sel     (uart_ip_485_422_sel[ch_i]),               // 485/422 物理模式
                .send_byte_cnt        (uart_ip_send_byte_cnt[ch_i*32 +: 32]),    // 发送字节统计
                .receive_byte_cnt     (uart_ip_receive_byte_cnt[ch_i*32 +: 32])  // 接收字节统计
            );
        end
    endgenerate

endmodule
