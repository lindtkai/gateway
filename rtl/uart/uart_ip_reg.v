//=============================================================================
// 文件名    : uart_ip_reg.v
// 文件说明  : A1 网关单路串口 IP 的 AXI4-Lite 寄存器从接口，由rtl/uart/uart_ip.v例化；
//             由老源码 C:\Users\lindt\Desktop\uart\ip\src\defaultlib\axi_eth2uart_reg.v
//             规范化移植而来（DEC-43），仓库外原件未修改
// 功能      : 4KB 窗口内寄存器读写、字节选通、读清零触发、版本只读；
//             保留老串口 IP 寄存器偏移以兼容软件，删除同步/异步假开关（DEC-44）
// 创建日期  : 2026-12-24 19:55
// 最后修改  : 2026-12-24 19:55
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 19:55  lindt  规范化移植：补文件头、统一小端声明、逐段注释、
//                               删除悬空同步/异步与旧 UDP 寄存器、补统计清零
//=============================================================================

module uart_ip_reg #(
    parameter integer C_S_AXI_DATA_WIDTH = 32, // AXI 数据位宽固定 32bit
    parameter integer C_S_AXI_ADDR_WIDTH = 12, // 4KB 窗口，对应 0x4002_4000+i*0x1000
    parameter [31:0]  C_IP_VERSION       = 32'hA101_0101 // A1 网关版本号（DEC-21）
)(
    // ---- AXI4-Lite 从接口 ----
    input  wire                          s_axi_aclk,    // 软件配置时钟 100M
    input  wire                          s_axi_aresetn, // 低有效复位
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_awaddr,  // 写地址（窗口内偏移）
    input  wire [2:0]                    s_axi_awprot,  // 保留保护域
    input  wire                          s_axi_awvalid, // 写地址有效
    output wire                          s_axi_awready, // 写地址就绪
    input  wire [C_S_AXI_DATA_WIDTH-1:0] s_axi_wdata,   // 写数据
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0] s_axi_wstrb, // 字节选通
    input  wire                          s_axi_wvalid,  // 写数据有效
    output wire                          s_axi_wready,  // 写数据就绪
    output wire [1:0]                    s_axi_bresp,   // 写响应
    output wire                          s_axi_bvalid,  // 写响应有效
    input  wire                          s_axi_bready,  // 主端接收写响应
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] s_axi_araddr,  // 读地址（窗口内偏移）
    input  wire [2:0]                    s_axi_arprot,  // 保留保护域
    input  wire                          s_axi_arvalid, // 读地址有效
    output wire                          s_axi_arready, // 读地址就绪
    output wire [C_S_AXI_DATA_WIDTH-1:0] s_axi_rdata,   // 读数据
    output wire [1:0]                    s_axi_rresp,   // 读响应
    output wire                          s_axi_rvalid,  // 读数据有效
    input  wire                          s_axi_rready,  // 主端接收读数据
    // ---- 到串口核心的配置输出 ----
    output wire [31:0]                   uart_config,      // 0x44 波特率与帧格式
    output wire [31:0]                   tx_delay_time,    // 0x48 发送帧间间隔
    output wire [1:0]                    uart_422_dir,     // 0x54 单通道 422 方向
    output wire                          uart_485_422_sel, // 0x58 485 半双工选择
    output wire [31:0]                   uart_mode,        // 0x5C bit0=1 关闭通道
    output wire                          stat_clr,         // 0x78 写任意值触发统计清零
    // ---- 从串口核心回读的统计 ----
    input  wire [31:0]                   send_byte_cnt,    // 0x70 发送字节数
    input  wire [31:0]                   receive_byte_cnt  // 0x74 接收字节数
);

    // ---- 寄存器偏移地址 ----
    // 保留老串口 IP 的字节偏移，便于既有软件按原地址表访问（DEC-43）。
    // 偏移 0x44/0x48/0x54/0x58 是软件真正需要写的四个配置寄存器，
    // 其余老地址在 A1 架构中已无对应实体，统一读 0 且写忽略，
    // 这样不会因删除旧字段而导致后续寄存器偏移错位。
    // 新增 0x5C 通道关闭位与 0x78 统计清零触发，不占用老有效寄存器地址。

    // 保留老串口 IP 的字节偏移，便于既有软件按原地址表访问（DEC-43）。
    localparam [11:0] C_OFF_VERSION     = 12'h000; // RO 版本号
    localparam [11:0] C_OFF_UART_CONFIG = 12'h044; // RW 波特率/帧格式
    localparam [11:0] C_OFF_DELAY_TIME  = 12'h048; // RW 帧间间隔
    localparam [11:0] C_OFF_422_DIR     = 12'h054; // RW 422 方向
    localparam [11:0] C_OFF_485_422_SEL = 12'h058; // RW 485 半双工选择
    localparam [11:0] C_OFF_UART_MODE   = 12'h05C; // RW 通道关闭位
    localparam [11:0] C_OFF_SEND_CNT    = 12'h070; // RO 发送字节数
    localparam [11:0] C_OFF_RECV_CNT    = 12'h074; // RO 接收字节数
    localparam [11:0] C_OFF_STAT_CLR    = 12'h078; // WO 统计清零触发

    // ---- AXI4-Lite 握手寄存器 ----
    // 地址与数据各自一拍就绪，写响应与读数据在下一拍给出（OKAY）。
    reg                          axi_awready;
    reg                          axi_wready;
    reg  [1:0]                   axi_bresp;
    reg                          axi_bvalid;
    reg  [C_S_AXI_ADDR_WIDTH-1:0] axi_awaddr;
    reg                          axi_arready;
    reg  [C_S_AXI_ADDR_WIDTH-1:0] axi_araddr;
    reg  [1:0]                   axi_rresp;
    reg                          axi_rvalid;
    reg  [C_S_AXI_DATA_WIDTH-1:0] axi_rdata;

    // ---- 可写寄存器 ----
    // 复位分频取 1085，对应 125M/115200（DEC-11/31），
    // 取代老源码 100M 下的 868/409600 默认值。
    reg  [31:0] uart_config_r;
    reg  [31:0] tx_delay_time_r;
    reg  [1:0]  uart_422_dir_r;
    reg         uart_485_422_sel_r;
    reg  [31:0] uart_mode_r;
    reg         stat_clr_r;

    // 写地址与写数据同时有效才接受一次写操作，避免半握手状态机。
    wire        slv_reg_wren = axi_wready && s_axi_wvalid &&
                              axi_awready && s_axi_awvalid;
    // 读地址有效且尚无未交付读响应时产生一拍读使能。
    wire        slv_reg_rden = axi_arready && s_axi_arvalid && !axi_rvalid;

    // ---- 配置输出 ----
    assign uart_config      = uart_config_r;
    assign tx_delay_time    = tx_delay_time_r;
    assign uart_422_dir     = uart_422_dir_r;
    assign uart_485_422_sel = uart_485_422_sel_r;
    assign uart_mode        = uart_mode_r;
    assign stat_clr         = stat_clr_r;

    // ---- 写地址接受 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            axi_awready <= 1'b0;
            axi_awaddr  <= {(C_S_AXI_ADDR_WIDTH){1'b0}};
        end else if (!axi_awready && s_axi_awvalid) begin
            // 锁存窗口内偏移，供后续写数据拍译码。
            axi_awready <= 1'b1;
            axi_awaddr  <= s_axi_awaddr;
        end else begin
            axi_awready <= 1'b0;
        end
    end

    // ---- 写数据接受 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) axi_wready <= 1'b0;
        else                axi_wready <= s_axi_wvalid;
    end

    // ---- 写响应 ----
    // 仅在写事务完成且主端尚未接收上一次响应时拉高 bvalid。
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            axi_bvalid <= 1'b0;
            axi_bresp  <= 2'b00;
        end else if (slv_reg_wren && !axi_bvalid) begin
            axi_bvalid <= 1'b1;
            axi_bresp  <= 2'b00; // OKAY
        end else if (s_axi_bready && axi_bvalid) begin
            axi_bvalid <= 1'b0;
        end
    end

    // ---- 读地址接受 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            axi_arready <= 1'b0;
            axi_araddr  <= {(C_S_AXI_ADDR_WIDTH){1'b0}};
        end else if (!axi_arready && s_axi_arvalid) begin
            axi_arready <= 1'b1;
            axi_araddr  <= s_axi_araddr;
        end else begin
            axi_arready <= 1'b0;
        end
    end

    // ---- 读响应 ----
    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            axi_rvalid <= 1'b0;
            axi_rresp  <= 2'b00;
        end else if (slv_reg_rden) begin
            axi_rvalid <= 1'b1;
            axi_rresp  <= 2'b00; // OKAY
        end else if (axi_rvalid && s_axi_rready) begin
            axi_rvalid <= 1'b0;
        end
    end

    // ---- 寄存器写译码 ----
    // wstrb 按字节生效，兼容软件部分字节写；未定义偏移写入忽略。
    // 0x04/0x08/0x0C/0x10/0x1C/0x20 的同步串口与帧头尾寄存器按 DEC-44 删除，
    // 0x24~0x40 的旧 UDP 地址端口按 DEC-43 删除，均只读 0 且写入忽略。
    // 写译码使用 [11:2] 字索引，与 AXI4-Lite 32 位对齐地址语义一致；
    // 复位值按 125M 时钟重新计算，不再沿用老源码 100M 的 868/409600。
    // 对只读寄存器（0x00/0x70/0x74）的写同样被 default 分支忽略，
    // 不会覆盖软件可见的版本号或统计快照。

    // wstrb 按字节生效，兼容软件部分字节写；未定义偏移写入忽略。
    // 0x04/0x08/0x0C/0x10/0x1C/0x20 的同步串口与帧头尾寄存器按 DEC-44 删除，
    // 0x24~0x40 的旧 UDP 地址端口按 DEC-43 删除，均只读 0 且写入忽略。
    integer byte_idx; // 字节选通循环索引

    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            uart_config_r      <= 32'd1085;  // 125M/115200
            tx_delay_time_r    <= 32'd1000;  // 默认帧间隔
            uart_422_dir_r     <= 2'b00;     // 全双工
            uart_485_422_sel_r <= 1'b0;      // 默认全双工（422/232）
            uart_mode_r        <= 32'd0;     // 收发均使能
            stat_clr_r         <= 1'b0;
        end else begin
            // 统计清零为单拍脉冲，避免持续拉高导致计数永远为 0。
            stat_clr_r <= 1'b0;
            if (slv_reg_wren) begin
                case (axi_awaddr[11:2])
                    10'h011: begin // 0x44 UART_CONFIG
                        for (byte_idx = 0; byte_idx < 4; byte_idx = byte_idx + 1) begin
                            if (s_axi_wstrb[byte_idx])
                                uart_config_r[byte_idx*8 +: 8] <= s_axi_wdata[byte_idx*8 +: 8];
                        end
                    end
                    10'h012: begin // 0x48 DELAY_TIME
                        for (byte_idx = 0; byte_idx < 4; byte_idx = byte_idx + 1) begin
                            if (s_axi_wstrb[byte_idx])
                                tx_delay_time_r[byte_idx*8 +: 8] <= s_axi_wdata[byte_idx*8 +: 8];
                        end
                    end
                    10'h015: begin // 0x54 UART_422_DIR
                        if (s_axi_wstrb[0]) uart_422_dir_r <= s_axi_wdata[1:0];
                    end
                    10'h016: begin // 0x58 UART_485_422_SEL
                        if (s_axi_wstrb[0]) uart_485_422_sel_r <= s_axi_wdata[0];
                    end
                    10'h017: begin // 0x5C UART_MODE
                        for (byte_idx = 0; byte_idx < 4; byte_idx = byte_idx + 1) begin
                            if (s_axi_wstrb[byte_idx])
                                uart_mode_r[byte_idx*8 +: 8] <= s_axi_wdata[byte_idx*8 +: 8];
                        end
                    end
                    10'h01E: stat_clr_r <= 1'b1; // 0x78 写触发统计清零
                    default: begin /* 保留偏移写入忽略 */ end
                endcase
            end
        end
    end

    // ---- 只读数据与读译码 ----
    // 老 IP 的 0x00 版本号为 0x20240616；A1 统一为 0xA1010101（DEC-21）。
    // 读数据为纯组合译码，在 arvalid/arready 握手当拍即稳定，
    // 由 axi_rvalid 寄存一拍后交给主端，符合 AXI4-Lite 单拍读时序。
    // 0x70/0x74 直接引用 125M 域统计寄存器的当前值，
    // 跨时钟域读取可能出现一位亚稳态；由于统计只作软件观测与对账，
    // 且在清零时由同步脉冲保证原子性，故不额外增加全总线同步器。

    // 老 IP 的 0x00 版本号为 0x20240616；A1 统一为 0xA1010101（DEC-21）。
    always @(*) begin
        case (axi_araddr[11:2])
            10'h000: axi_rdata = C_IP_VERSION;    // 0x00 版本
            10'h011: axi_rdata = uart_config_r;   // 0x44 波特率/帧格式
            10'h012: axi_rdata = tx_delay_time_r; // 0x48 帧间间隔
            10'h015: axi_rdata = {30'd0, uart_422_dir_r};     // 0x54
            10'h016: axi_rdata = {31'd0, uart_485_422_sel_r}; // 0x58
            10'h017: axi_rdata = uart_mode_r;     // 0x5C
            10'h01C: axi_rdata = send_byte_cnt;   // 0x70 发送字节数
            10'h01D: axi_rdata = receive_byte_cnt;// 0x74 接收字节数
            default: axi_rdata = 32'd0;           // 保留与已删除寄存器读 0
        endcase
    end

    // 输出握手信号直连寄存器状态，避免组合环；
    // 所有响应固定 OKAY，地址译码合法性由顶层 AXI 交叉矩阵负责（DEC-41）。
    assign s_axi_awready = axi_awready;
    assign s_axi_wready  = axi_wready;
    assign s_axi_bresp   = axi_bresp;
    assign s_axi_bvalid  = axi_bvalid;
    assign s_axi_arready = axi_arready;
    assign s_axi_rdata   = axi_rdata;
    assign s_axi_rresp   = axi_rresp;
    assign s_axi_rvalid  = axi_rvalid;

endmodule
