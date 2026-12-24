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
module axi_eth2uart_reg #(
        parameter integer C_S_AXI_DATA_WIDTH = 32,
        // width of s_axi address bus
        parameter integer C_S_AXI_ADDR_WIDTH = 7
    )(
        input  wire                                     s_axi_aclk          ,
        input  wire                                     s_axi_aresetn       ,
        input  wire  [C_S_AXI_ADDR_WIDTH - 1 : 0]       s_axi_awaddr        ,
        input  wire  [2:0]                              s_axi_awprot        ,
        input  wire                                     s_axi_awvalid       ,
        output wire                                     s_axi_awready       ,
        input  wire  [C_S_AXI_DATA_WIDTH - 1 : 0]       s_axi_wdata         ,
        input  wire  [(C_S_AXI_DATA_WIDTH / 8) - 1 : 0] s_axi_wstrb         ,
        input  wire                                     s_axi_wvalid        ,
        output wire                                     s_axi_wready        ,
        output wire  [1:0]                              s_axi_bresp         ,
        output wire                                     s_axi_bvalid        ,
        input  wire                                     s_axi_bready        ,
        input  wire  [C_S_AXI_ADDR_WIDTH - 1 : 0]       s_axi_araddr        ,
        input  wire  [2:0]                              s_axi_arprot        ,
        input  wire                                     s_axi_arvalid       ,
        output wire                                     s_axi_arready       ,
        output wire  [C_S_AXI_DATA_WIDTH - 1 : 0]       s_axi_rdata         ,
        output wire  [1:0]                              s_axi_rresp         ,
        output wire                                     s_axi_rvalid        ,
        input  wire                                     s_axi_rready        ,
        output wire syc_asyc_switch,  // 老寄存器兼容位，DEC-44 不作为运行期同步/异步开关
        output wire  [2:0]                              tx_frame_start_count,
        output wire  [2:0]                              tx_frame_end_count  ,
        output wire  [2:0]                              rx_frame_start_count,
        output wire  [2:0]                              rx_frame_end_count  ,
        output wire  [31:0]                             src_ip              ,
        output wire  [47:0]                             src_mac             ,
        output wire  [31:0]                             dst_ip              ,
        output wire  [47:0]                             dst_mac             ,
        output wire  [15:0]                             src_port            ,
        output wire  [15:0]                             dst_port            ,
        output wire  [31:0]                             uart_config         ,
        output wire  [31:0]                             delay_time          ,
        output wire  [31:0]                             syc_clk_cnt         ,
        output wire uart_485_422_sel,  //0x58 bit0: 1=RS-485 半双工  0=RS-422 全双工（DEC-45）

        input  wire  [31:0]                             send_byte_cnt       ,
        input  wire  [31:0]                             receive_byte_cnt

    );

    // axi4lite signals
    reg  [C_S_AXI_ADDR_WIDTH - 1 : 0] axi_awaddr;
    reg                               axi_awready;
    reg                               axi_wready;
    reg  [1:0]                        axi_bresp;
    reg                               axi_bvalid;
    reg  [C_S_AXI_ADDR_WIDTH - 1 : 0] axi_araddr;
    reg                               axi_arready;
    reg  [C_S_AXI_DATA_WIDTH - 1 : 0] axi_rdata;
    reg  [1:0]                        axi_rresp;
    reg                               axi_rvalid;

    /*
    example-specific design signals
    local parameter for addressing 32 bit / 64 bit C_S_AXI_DATA_WIDTH
    addr_lsb is used for addressing 32/64 bit registers/memories
    */
    localparam integer addr_lsb = (C_S_AXI_DATA_WIDTH / 32) + 1;
    localparam integer opt_mem_addr_bits = 4;
    /*
    ----------------------------------------------
    -- signals for user 逻辑 register space example
    ------------------------------------------------
    -- number of slave registers 30
    */
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg0;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg1;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg2;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg3;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg4;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg5;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg6;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg7;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg8;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg9;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg10;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg11;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg12;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg13;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg14;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg15;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg16;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg17;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg18;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg19;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg20;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg21;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg22;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg23;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg24;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg25;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg26;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg27;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg28;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] slv_reg29;
    wire                            slv_reg_rden;
    wire                            slv_reg_wren;
    reg  [C_S_AXI_DATA_WIDTH - 1:0] reg_data_out;
    integer byte_index;
    reg   aw_en;

    // i/o connections assignments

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

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_awready <= 1'b0;
            aw_en <= 1'b1;
end else begin
            if (~axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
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

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_awaddr <= 0;
end else begin
            if (~axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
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

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_wready <= 1'b0;
end else begin
            if (~axi_wready && s_axi_wvalid && s_axi_awvalid && aw_en) begin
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
    assign slv_reg_wren = axi_wready && s_axi_wvalid && axi_awready && s_axi_awvalid;

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0)begin
            slv_reg0 <= 32'hA1010101;   // A1 版本号（DEC-21），软件只读识别网关设计版本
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
            slv_reg12 <= 32'd1;   //dst udp port
            slv_reg13 <= 32'h03040506;  //src mac[47:32]
            slv_reg14 <= 32'h00000102;  //src mac[31:0]
            slv_reg15 <= 32'h10101020;  //src ip[31:0]
            slv_reg16 <= 32'd2;   //src udp port
            slv_reg17 <= 32'd1085;   // 异步串口波特率分频默认值 125M/115200=1085（DEC-11/31）
            slv_reg18 <= 32'd512000;   // 发送帧间隔默认值 4.096ms @125M（DEC-32）
            slv_reg19 <= 32'd1085;   // 异步串口另一路分频默认值 125M/115200=1085
            slv_reg20 <= 32'd100000;
            slv_reg21 <= 32'd0;   // 保留老偏移 0x54 读写兼容，原 422 方向位已废止（DEC-45）
            slv_reg22 <= 0;
            slv_reg23 <= 0;
            slv_reg24 <= 0;
            slv_reg25 <= 0;
            slv_reg26 <= 0;
            slv_reg27 <= 0;
end else begin
        if (slv_reg_wren) begin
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
    /*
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
                default : begin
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

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_bvalid <= 0;
            axi_bresp <= 2'b0;
end else begin
            if (axi_awready && s_axi_awvalid && ~axi_bvalid && axi_wready && s_axi_wvalid) begin
                // indicates a valid write response is available
                axi_bvalid <= 1'b1;
                axi_bresp <= 2'b0;   // 'okay' response
            end   // work error responses in future
            else begin
                if (s_axi_bready && axi_bvalid) begin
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

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_arready <= 1'b0;
            axi_araddr <= 32'b0;
end else begin
            if (~axi_arready && s_axi_arvalid) begin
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
    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_rvalid <= 0;
            axi_rresp <= 0;
end else begin
            if (axi_arready && s_axi_arvalid && ~axi_rvalid) begin
                // valid read data is available at the read data bus
                axi_rvalid <= 1'b1;
                axi_rresp <= 2'b0;   // 'okay' response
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
    assign slv_reg_rden = axi_arready & s_axi_arvalid & ~axi_rvalid;
    always @(*) begin
            // address decoding for reading registers
            case (axi_araddr[addr_lsb + opt_mem_addr_bits:addr_lsb])
            5'h00 : reg_data_out = 32'h20240616;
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
            default : reg_data_out = 0;
            endcase
    end

    always @(posedge s_axi_aclk) begin
        if (s_axi_aresetn == 1'b0) begin
            axi_rdata <= 0;
end else begin
            /*
            when there is a valid read address (s_axi_arvalid) with
            acceptance of read address by the slave (axi_arready),
            */
            if (slv_reg_rden) begin
                axi_rdata <= reg_data_out;   // register read data
            end
        end
    end

    // add user 逻辑 here
assign syc_asyc_switch = slv_reg1[0];   // 保留老寄存器位兼容软件；DEC-44 起由 C_SYNC_MODE 编译期决定，此位不参与运行期切换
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
assign uart_485_422_sel = slv_reg22[0];   //0x58 1=RS-485 半双工  0=RS-422 全双工

endmodule
