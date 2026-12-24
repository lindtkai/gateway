/*
=============================================================================
文件名    : axi_eth2uart_reg.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/axi_eth2uart_reg.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老串口 IP 的 AXI4-Lite 寄存器从接口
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
【模块设计说明】AXI4-Lite 寄存器从接口：软件按基地址 0x4000_0000 + 偏移下发配置，读回端口计数与错误统计。
slv_reg21（0x54）保留老偏移读写兼容，但其 [1:0] 原 RS-422 方向位已废止（DEC-45）；
slv_reg22[0]（0x58）选择 RS-485 半双工 / RS-422 全双工；版本寄存器上报 0xA1010101，
默认分频 1085、帧间隔 512000（4.096ms@125M）。地址口径详见《寄存器手册》v5.0。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
/*
 寄存器窗口与 AXI4-Lite 时序说明（B 方案老源码规范化移植）：
 1. 本模块是老串口 IP 的 32 个 32bit 寄存器从接口（偏移 0x00~0x7C），
 地址由 AXI4-Lite 字节地址经 addr_lsb 右移后取 5bit 索引；
 A1 全局基地址 0x4000_0000 的窗口映射见《寄存器手册》v5.0，
 本文件保持老 IP 内部偏移不变以确保软件兼容。
 2. 写通道用 aw_en 保证地址与数据同时有效才响应 awready/wready，
 写完一拍后给出 bvalid，bready 握手后释放 aw_en；读通道在 arready&arvalid
 且 rvalid 为 0 时采样地址，组合译码 reg_data_out 后在下一拍输出 rdata。
 3. 字节选通 s_axi_wstrb 逐字节生效，允许软件只改写 32bit 寄存器中的部分字节；
 默认 32bit 全写由上层 AXI 主设备保证。
 4. 复位默认值边界：slv_reg0 写入 A1 版本号 0xA1010101（DEC-21）且读回为只读常量；
 slv_reg17=1085 对应 115200bps、slv_reg18=512000 对应 4.096ms 帧间隔，
 使 IP 在软件未下发配置前就能按 A1 默认参数工作（DEC-11/31/32）。
 5. DEC-44/45 兼容位：slv_reg1[0]（syc_asyc_switch）与 slv_reg21[1:0]（原 422 方向）
 均保留读写兼容，但不再参与运行期模式切换；RS-422 固定全双工，
 仅 slv_reg22[0] 选择 RS-485/RS-422 物理模式。
 6. 计数寄存器 0x70/0x74 直接引用发送/接收核心的 32 位回绕字节计数，
 由软件读清零（DEC-20）；未定义偏移读回 0，不返回 SLVERR，
 符合老 IP 行为（A1 顶层未定义地址由 reg_ctrl 统一产生 SLVERR）。
*/
module axi_eth2uart_reg #(
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    // width of s_axi address bus
    parameter integer C_S_AXI_ADDR_WIDTH = 7
    )(
    input  wire                                     s_axi_aclk,
    input  wire                                     s_axi_aresetn,
    input  wire  [C_S_AXI_ADDR_WIDTH - 1 : 0]       s_axi_awaddr,
    input  wire  [2:0]                              s_axi_awprot,
    input  wire                                     s_axi_awvalid,
    output wire                                     s_axi_awready,
    input  wire  [C_S_AXI_DATA_WIDTH - 1 : 0]       s_axi_wdata,
    input  wire  [(C_S_AXI_DATA_WIDTH / 8) - 1 : 0] s_axi_wstrb,
    input  wire                                     s_axi_wvalid,
    output wire                                     s_axi_wready,
    output wire  [1:0]                              s_axi_bresp,
    output wire                                     s_axi_bvalid,
    input  wire                                     s_axi_bready,
    input  wire  [C_S_AXI_ADDR_WIDTH - 1 : 0]       s_axi_araddr,
    input  wire  [2:0]                              s_axi_arprot,
    input  wire                                     s_axi_arvalid,
    output wire                                     s_axi_arready,
    output wire  [C_S_AXI_DATA_WIDTH - 1 : 0]       s_axi_rdata,
    output wire  [1:0]                              s_axi_rresp,
    /*
     读数据有效指示由 axi_rvalid 寄存驱动，读地址握手后的下一拍才拉高，
     与组合译码 reg_data_out 的寄存器输出时序对齐；
     未定义地址返回 0，A1 顶层 reg_ctrl 对全局未定义地址另行返回 SLVERR。
    */
    output wire                                     s_axi_rvalid,
    input  wire                                     s_axi_rready,
    output wire syc_asyc_switch,  // 老寄存器兼容位，DEC-44 不作为运行期同步/异步开关
    output wire  [2:0]                              tx_frame_start_count,
    output wire  [2:0]                              tx_frame_end_count,
    output wire  [2:0]                              rx_frame_start_count,
    output wire  [2:0]                              rx_frame_end_count,
    output wire  [31:0]                             src_ip,
    output wire  [47:0]                             src_mac,
    output wire  [31:0]                             dst_ip,
    output wire  [47:0]                             dst_mac,
    output wire  [15:0]                             src_port,
    output wire  [15:0]                             dst_port,
    output wire  [31:0]                             uart_config,
    output wire  [31:0]                             delay_time,
    output wire  [31:0]                             syc_clk_cnt,
    output wire uart_485_422_sel,  //0x58 bit0: 1=RS-485 半双工  0=RS-422 全双工（DEC-45）

    input  wire  [31:0]                             send_byte_cnt,
    input  wire  [31:0]                             receive_byte_cnt

    );

    /*
     AXI4-Lite 握手寄存器：awready/wready 在地址与数据同时有效时置 1，
     bvalid 在写完成后拉高并等待 bready；arready/rvalid 成对握手读地址与读数据，
     全程单拍事务，不做突发或缓存，符合软件配置总线定位（DEC-34）。
    */
    // axi4lite signals
    reg  [C_S_AXI_ADDR_WIDTH - 1 : 0] axi_awaddr;
    /*
     AXI 写地址/写数据握手状态机（三步顺序）：
     1) awready 在 awvalid&wvalid&aw_en 同时成立时置 1，锁存 awaddr；
     2) wready 在数据握手后置 1，bvalid 给出 OKAY 响应并清 aw_en；
     3) bready 握手后拉低 bvalid，完成一次单拍写事务。
     aw_en 的引入避免地址与数据不同拍到达时误响应，
     这正是 AXI4-Lite 与 AXI4 突发写的关键区别。
    */
    reg                               axi_awready;
    reg                               axi_wready;
    reg  [1:0]                        axi_bresp;
    reg                               axi_bvalid;
    reg  [C_S_AXI_ADDR_WIDTH - 1 : 0] axi_araddr;
    /*
     AXI 读通道握手：arready 在 arvalid 且 rvalid=0 时置 1 并锁存 araddr，
     下一拍拉高 rvalid 输出 reg_data_out；rready 握手后清 rvalid
     并拉低 arready，保证连续读事务逐拍串行、不会覆盖尚未被采样的 rdata。
     读 0x00 恒返回 A1 版本号 0xA1010101（DEC-21），未定义偏移返回 0。
    */
    reg                               axi_arready;
    reg  [C_S_AXI_DATA_WIDTH - 1 : 0] axi_rdata;
    reg  [1:0]                        axi_rresp;
    reg                               axi_rvalid;

    /*
    example-specific design signals
    local parameter for addressing 32 bit / 64 bit C_S_AXI_DATA_WIDTH
    addr_lsb is used for addressing 32/64 bit registers/memories
    */
    /*
     地址切分参数：addr_lsb=2 跳过 32bit 总线的 2bit 字节偏移，
     opt_mem_addr_bits=4 选中 5bit 寄存器索引中的低 4 位，与例化时 addr_lsb
     共同构成 32 个寄存器地址；两种参数化写法保持 Vivado 生成 IP 的兼容习惯。
    */
    localparam integer addr_lsb = (C_S_AXI_DATA_WIDTH / 32) + 1;
    localparam integer opt_mem_addr_bits = 4;
    /*
    ----------------------------------------------
    -- signals for user 逻辑 register space example
    ------------------------------------------------
    -- number of slave registers 30
    */
    /*
     32 个配置寄存器：0x00 版本号只读，0x04~0x20 为帧头/帧尾/MAC/IP/端口配置，
     0x44~0x50 为波特率分频与帧间隔，0x54 为废止方向位兼容，0x58 为 485/422 模式选择，
     0x70/0x74 为端口字节计数。
    */
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg0;   // 0x00 版本号只读 0xA1010101（DEC-21）
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg1;   // 0x04 老同步/异步兼容位，不参与异步通路（DEC-44）
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg2;   // 0x08 帧头计数配置
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg3;   // 0x0C 帧尾计数配置
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg4;   // 0x10 保留帧头/识别参数
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg5;   // 0x14 保留长度参数
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg6;   // 0x18 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg7;   // 0x1C 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg8;   // 0x20 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg9;   // 0x24 dst_mac[31:0]
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg10;  // 0x28 dst_mac[47:32]
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg11;  // 0x2C dst_ip
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg12;  // 0x30 dst_udp_port
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg13;  // 0x34 src_mac[47:32]
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg14;  // 0x38 src_mac[31:0]
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg15;  // 0x3C src_ip
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg16;  // 0x40 src_udp_port
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg17;  // 0x44 uart_config 波特率/帧格式，默认 1085
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg18;  // 0x48 delay_time 帧间隔，默认 512000（4.096ms@125M）
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg19;  // 0x4C 第二路分频默认 1085
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg20;  // 0x50 保留帧间隔参数
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg21;  // 0x54 原 422 方向位，保留读写兼容但已废止（DEC-45）
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg22;  // 0x58 bit0=uart_485_422_sel（1=485 半双工，0=422 全双工）
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg23;  // 0x5C 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg24;  // 0x60 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg25;  // 0x64 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg26;  // 0x68 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg27;  // 0x6C 保留
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg28;  // 0x70 send_byte_cnt 只读字节统计
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg29;  // 0x74 receive_byte_cnt 只读字节统计
    wire                            slv_reg_rden;
    wire                            slv_reg_wren;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] reg_data_out;
    integer byte_index;
    /*
     aw_en 是 AXI4-Lite 单拍写事务的门闩：写完一拍并发出 bvalid 后清零，
     直到 bready 握手才允许下一次写地址锁存；
     该机制保证软件连续写不同寄存器时不会出现地址与数据错配。
    */
    reg   aw_en;

    /*
     AXI 输出直连：内部寄存器仅作为握手状态机保存，端口直接.assign 输出，
     避免多一级时序导致 ready/valid  handshake 延迟增加。
    */
    // i/o connections assignments

    /*
     寄存器默认值语义（续）：slv_reg9~16 给出目的/源 MAC、IP 与 UDP 端口，
     slv_reg19=1085 为第二路分频默认；slv_reg20=100000 为保留帧间隔参数，
     与 slv_reg18=512000 的老双路配置共存，A1 主用 slv_reg18。
    */
    assign s_axi_awready = axi_awready;
    assign s_axi_wready  = axi_wready;
    assign s_axi_bresp   = axi_bresp;
    assign s_axi_bvalid  = axi_bvalid;
    assign s_axi_arready = axi_arready;
    assign s_axi_rdata   = axi_rdata;
    assign s_axi_rresp   = axi_rresp;
    assign s_axi_rvalid  = axi_rvalid;
    /*
    implement axi_awready generation
    axi_awready is asserted for one s_axi_aclk clock cycle when both
    s_axi_awvalid and s_axi_wvalid are asserted. axi_awready is
    de-asserted when reset is low.
    */

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_awready <= 1'b0;
            aw_en <= 1'b1;
        end else begin
            if (~axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
                /*
                slave is ready to accept write address when
                there is a valid write address and write data
                on the write address and data bus. this design
                expects no outstanding transactions.
                */
                axi_awready <= 1'b1;
                aw_en <= 1'b0;
            end else if (s_axi_bready && axi_bvalid) begin
                aw_en <= 1'b1;
                axi_awready <= 1'b0;
            end else begin
                axi_awready <= 1'b0;
            end
        end
    end

    /*
    implement axi_awaddr latching
    this process is used to latch the address when both
    s_axi_awvalid and s_axi_wvalid are valid.
    */

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_awaddr <= 0;
        end else begin
            if (~axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
                // write address latching
                axi_awaddr <= s_axi_awaddr;
            end
        end
    end

    /*
    implement axi_wready generation
    axi_wready is asserted for one s_axi_aclk clock cycle when both
    s_axi_awvalid and s_axi_wvalid are asserted. axi_wready is
    de-asserted when reset is low.
    */

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_wready <= 1'b0;
        end else begin
            if (~axi_wready && s_axi_wvalid && s_axi_awvalid && aw_en) begin
                /*
                slave is ready to accept write data when
                there is a valid write address and write data
                on the write address and data bus. this design
                expects no outstanding transactions.
                */
                axi_wready <= 1'b1;
            end else begin
                axi_wready <= 1'b0;
            end
        end
    end

    /*
    implement memory mapped register select and write 逻辑 generation
    the write data is accepted and written to memory mapped registers when
    axi_awready, s_axi_wvalid, axi_wready and s_axi_wvalid are asserted. write strobes are used to
    select byte enables of slave registers while writing.
    these registers are cleared when reset (active low) is applied.
    slave register write enable is asserted when valid address and data are available
    and the slave is ready to accept the write address and write data.
    */
    /*
     写使能判据：AXI4-Lite 要求写地址与写数据同时握手才算一次有效写入，
     四个信号相与才打开寄存器写端口，防止地址已锁存但数据未到时误写默认值。
    */
    assign slv_reg_wren = axi_wready && s_axi_wvalid && axi_awready && s_axi_awvalid;

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            /*
             寄存器复位与写入：复位值全部为 A1 默认参数，使软件可在只写必要寄存器后
             即建立通信；写通道按字节选通逐字节覆盖，保持与 Xilinx AXI 模板一致的字节粒度。
            */
            slv_reg0 <= 32'hA1010101;  // A1 版本号（DEC-21），软件只读识别网关设计版本
            slv_reg1 <= 32'd0;
            slv_reg2 <= 32'd4;
            slv_reg3 <= 32'd1;  //sync tx head num
            slv_reg4 <= 32'd1;  //sync tx end num
            slv_reg5 <= 0;
            slv_reg6 <= 0;
            slv_reg7 <= 32'd1;  //sync rx head num
            slv_reg8 <= 32'd1;  //sync rx end num
            slv_reg9 <= 32'h33445566;  //dst mac[47:32]
            slv_reg10 <= 32'h00001122;  //dst mac[31:0]
            slv_reg11 <= 32'h10101010;  //dst ip[31:0]
            slv_reg12 <= 32'd1;  //dst udp port
            slv_reg13 <= 32'h03040506;  //src mac[47:32]
            slv_reg14 <= 32'h00000102;  //src mac[31:0]
            slv_reg15 <= 32'h10101020;  //src ip[31:0]
            slv_reg16 <= 32'd2;  //src udp port
            slv_reg17 <= 32'd1085;  // 异步串口波特率分频默认值 125M/115200=1085（DEC-11/31）
            slv_reg18 <= 32'd512000;  // 发送帧间隔默认值 4.096ms @125M（DEC-32）
            slv_reg19 <= 32'd1085;  // 异步串口另一路分频默认值 125M/115200=1085
            slv_reg20 <= 32'd100000;
            slv_reg21 <= 32'd0;  // 保留老偏移 0x54 读写兼容，原 422 方向位已废止（DEC-45）
            slv_reg22 <= 0;
            slv_reg23 <= 0;
            slv_reg24 <= 0;
            slv_reg25 <= 0;
            slv_reg26 <= 0;
            slv_reg27 <= 0;
        end else begin
            if (slv_reg_wren) begin
                case (axi_awaddr[addr_lsb + opt_mem_addr_bits:addr_lsb])
                    5'h00:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                                           respective byte enables are asserted as per write strobes
                                           slave register 0
                        */
                        slv_reg0[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h01:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 1
                        */
                        slv_reg1[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h02:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 2
                        */
                        slv_reg2[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h03:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 3
                        */
                        slv_reg3[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h04:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 4
                        */
                        slv_reg4[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h05:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 5
                        */
                        slv_reg5[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h06:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 6
                        */
                        slv_reg6[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h07:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 7
                        */
                        slv_reg7[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h08:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 8
                        */
                        slv_reg8[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h09:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 9
                        */
                        slv_reg9[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h0a:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 10
                        */
                        slv_reg10[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h0b:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 11
                        */
                        slv_reg11[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h0c:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 12
                        */
                        slv_reg12[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h0d:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 13
                        */
                        slv_reg13[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h0e:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 14
                        */
                        slv_reg14[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h0f:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 15
                        */
                        slv_reg15[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h10:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 16
                        */
                        slv_reg16[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h11:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 17
                        */
                        slv_reg17[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h12:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 18
                        */
                        slv_reg18[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h13:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 19
                        */
                        slv_reg19[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h14:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 20
                        */
                        slv_reg20[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h15:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 21
                        */
                        slv_reg21[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h16:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 22
                        */
                        slv_reg22[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h17:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 23
                        */
                        slv_reg23[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h18:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 24
                        */
                        slv_reg24[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h19:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 25
                        */
                        slv_reg25[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h1a:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 26
                        */
                        slv_reg26[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h1b:
                    for (byte_index = 0;
                         byte_index <= (C_S_AXI_DATA_WIDTH / 8) - 1;
                    byte_index = byte_index + 1)
                    if (s_axi_wstrb[byte_index] == 1) begin
                        /*
                        respective byte enables are asserted as per write strobes
                        slave register 27
                        */
                        slv_reg27[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    end
                    5'h1c:
                    /*
                    respective byte enables are asserted as per write strobes
                    slave register 28
                    */
                    slv_reg28[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    5'h1d:
                    /*
                    respective byte enables are asserted as per write strobes
                    slave register 29
                    */
                    slv_reg29[(byte_index * 8) +: 8] <= s_axi_wdata[(byte_index * 8) +: 8];
                    */
                    default: begin
                        slv_reg0 <= slv_reg0;
                        slv_reg1 <= slv_reg1;
                        slv_reg2 <= slv_reg2;
                        slv_reg3 <= slv_reg3;
                        slv_reg4 <= slv_reg4;
                        slv_reg5 <= slv_reg5;
                        slv_reg6 <= slv_reg6;
                        slv_reg7 <= slv_reg7;
                        slv_reg8 <= slv_reg8;
                        slv_reg9 <= slv_reg9;
                        slv_reg10 <= slv_reg10;
                        slv_reg11 <= slv_reg11;
                        slv_reg12 <= slv_reg12;
                        slv_reg13 <= slv_reg13;
                        slv_reg14 <= slv_reg14;
                        slv_reg15 <= slv_reg15;
                        slv_reg16 <= slv_reg16;
                        slv_reg17 <= slv_reg17;
                        slv_reg18 <= slv_reg18;
                        slv_reg19 <= slv_reg19;
                        slv_reg20 <= slv_reg20;
                        slv_reg21 <= slv_reg21;
                        slv_reg22 <= slv_reg22;
                        slv_reg23 <= slv_reg23;
                        slv_reg24 <= slv_reg24;
                        slv_reg25 <= slv_reg25;
                        slv_reg26 <= slv_reg26;
                        slv_reg27 <= slv_reg27;
                    end
                endcase
            end
        end
    end

    /*
    implement write response 逻辑 generation
    the write response and response valid signals are asserted by the slave
    when axi_wready, s_axi_wvalid, axi_wready and s_axi_wvalid are asserted.
    this marks the acceptance of address and indicates the status of
    write transaction.
    */

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_bvalid <= 0;
            axi_bresp <= 2'b0;
        end else begin
            if (axi_awready && s_axi_awvalid && ~axi_bvalid && axi_wready && s_axi_wvalid) begin
                // indicates a valid write response is available
                axi_bvalid <= 1'b1;
                axi_bresp <= 2'b0;  // 'okay' response
            // work error responses in future
            end else begin
                if (s_axi_bready && axi_bvalid) begin
                    //check if bready is asserted while bvalid is high)
                    axi_bvalid <= 1'b0;
                end
            end
        end
    end

    /*
    implement axi_arready generation
    axi_arready is asserted for one s_axi_aclk clock cycle when
    s_axi_arvalid is asserted. axi_awready is
    de-asserted when reset (active low) is asserted.
    the read address is also latched when s_axi_arvalid is
    asserted. axi_araddr is reset to zero on reset assertion.
    */

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_arready <= 1'b0;
            axi_araddr <= 32'b0;
        end else begin
            if (~axi_arready && s_axi_arvalid) begin
                // indicates that the slave has acceped the valid read address
                axi_arready <= 1'b1;
                // read address latching
                axi_araddr <= s_axi_araddr;
            end else begin
                axi_arready <= 1'b0;
            end
        end
    end

    /*
    implement axi_arvalid generation
    axi_rvalid is asserted for one s_axi_aclk clock cycle when both
    s_axi_arvalid and axi_arready are asserted. the slave registers
    data are available on the axi_rdata bus at this instance. the
    assertion of axi_rvalid marks the validity of read data on the
    bus and axi_rresp indicates the status of read transaction.axi_rvalid
    is deasserted on reset (active low). axi_rresp and axi_rdata are
    cleared to zero on reset (active low).
    */
    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_rvalid <= 0;
            axi_rresp <= 0;
        end else begin
            if (axi_arready && s_axi_arvalid && ~axi_rvalid) begin
                // valid read data is available at the read data bus
                axi_rvalid <= 1'b1;
                axi_rresp <= 2'b0;  // 'okay' response
            end else if (axi_rvalid && s_axi_rready) begin
                // read data is accepted by the master
                axi_rvalid <= 1'b0;
            end
        end
    end

    /*
    implement memory mapped register select and read 逻辑 generation
    slave register read enable is asserted when valid address is available
    and the slave is ready to accept the read address.
    */
    /*
     读译码：组合复用各寄存器与两个计数端口，rvalid 为 1 期间不再响应新读地址，
     保证 AXI4-Lite 单拍读事务不重叠；读 0x00 恒返回 A1 版本号常量（DEC-21）。
    */
    assign slv_reg_rden = axi_arready & s_axi_arvalid & ~axi_rvalid;
    always @(*) begin
        // address decoding for reading registers
        case (axi_araddr[addr_lsb + opt_mem_addr_bits:addr_lsb])
            5'h00 : reg_data_out = 32'hA1010101;  // DEC-21：A1 版本号只读，与复位值一致
            5'h01 : reg_data_out = slv_reg1;
            5'h02 : reg_data_out = slv_reg2;
            5'h03 : reg_data_out = slv_reg3;
            5'h04 : reg_data_out = slv_reg4;
            5'h05 : reg_data_out = slv_reg5;
            5'h06 : reg_data_out = slv_reg6;
            5'h07 : reg_data_out = slv_reg7;
            5'h08 : reg_data_out = slv_reg8;
            5'h09 : reg_data_out = slv_reg9;
            5'h0a : reg_data_out = slv_reg10;
            5'h0b : reg_data_out = slv_reg11;
            5'h0c : reg_data_out = slv_reg12;
            5'h0d : reg_data_out = slv_reg13;
            5'h0e : reg_data_out = slv_reg14;
            5'h0f : reg_data_out = slv_reg15;
            5'h10 : reg_data_out = slv_reg16;
            5'h11 : reg_data_out = slv_reg17;
            5'h12 : reg_data_out = slv_reg18;
            5'h13 : reg_data_out = slv_reg19;
            5'h14 : reg_data_out = slv_reg20;
            5'h15 : reg_data_out = slv_reg21;
            5'h16 : reg_data_out = slv_reg22;
            5'h17 : reg_data_out = slv_reg23;
            5'h18 : reg_data_out = slv_reg24;
            5'h19 : reg_data_out = slv_reg25;
            5'h1a : reg_data_out = slv_reg26;
            5'h1b : reg_data_out = slv_reg27;
            5'h1c : reg_data_out = send_byte_cnt;
            5'h1d : reg_data_out = receive_byte_cnt;
            default: reg_data_out = 0;
        endcase
    end

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_rdata <= 0;
        end else begin
            /*
            when there is a valid read address (s_axi_arvalid) with
            acceptance of read address by the slave (axi_arready),
            */
            if (slv_reg_rden) begin
                axi_rdata <= reg_data_out;  // register read data
            end
        end
    end

    /*
    寄存器位到数据通路控制字的展开：全部在 s_axi_aclk 域直接组合输出，
    由各模块在协议空闲态采样；DEC-44/45 后 syc_asyc_switch 与 slv_reg21[1:0]
    均只保留读写兼容位，不参与运行期模式切换
    */
    assign syc_asyc_switch = slv_reg1[0];  // 保留老寄存器位兼容软件；DEC-44 起由 C_SYNC_MODE 编译期决定，此位不参与运行期切换
    assign syc_clk_cnt = slv_reg2;

    assign tx_frame_start_count = slv_reg3[2:0];
    assign tx_frame_end_count   = slv_reg4[2:0];
    assign rx_frame_start_count = slv_reg7[2:0];
    assign rx_frame_end_count   = slv_reg8[2:0];
    assign dst_mac              = {slv_reg10[15:0], slv_reg9};
    assign dst_ip               = slv_reg11;
    assign dst_port             = slv_reg12;
    assign src_mac              = {slv_reg14[15:0], slv_reg13};
    assign src_ip               = slv_reg15;
    assign src_port             = slv_reg16;
    assign uart_config          = slv_reg17;
    assign delay_time           = slv_reg18;
    // slv_reg21[1:0] 原 RS-422 方向选择已废止（DEC-45）：422 固定全双工，寄存器保留读写兼容
    assign uart_485_422_sel = slv_reg22[0];  //0x58 1=RS-485 半双工  0=RS-422 全双工

endmodule
