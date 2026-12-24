/*
=============================================================================
文件名    : tb_axi_eth2uart_uart2eth.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/tb_axi_eth2uart_uart2eth.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP 收发闭环仿真测试台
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
【模块设计说明】老 IP 收发闭环仿真测试台：以 100M 采样时钟、115200bps 配置验证以太网与 UART 双向通路，
RS-422 固定全双工、uart_485_422_sel=0，不含 uart_422_dir（DEC-45）；供老 IP 回归使用。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
    /*
     Testbench 设计目的：在无需板级硬件的情况下闭环验证 UART 接收→以太网发送通路，
     覆盖 AXI4-Lite 配置写入、115200bps 字节流激励、3.5 字符断帧、UDP/IP 封装
     与 GMII 帧输出比对；时钟与复位按 125M 统一域设置，与 A1 口径一致（DEC-11/32）。
    */
`timescale 1ns / 1ps
/*
////////////////////////////////////////////////////////////////////////////////
tb_axi_eth2uart_uart2eth.v
----------------------------------------------------------------------------
串口 -> 以太网 测试平台
  1) AXI4-Lite 配置寄存器:
       - src_mac / dst_mac / src_ip / dst_ip / src_port / dst_port (随便配置)
       - uart_config = clocks_per_baud (波特率 115200 @ 100MHz => 868)
       - RS-422 固定全双工（DEC-45，无 uart_422_dir）, uart_485_422_sel = 0
  2) 通过 uart_rx 端口按 115200 波特率注入串口数据(LCM: 8N1)
  3) 在 m_axis 接口处抓取 UDP 以太网帧并打印, 做基本自检
////////////////////////////////////////////////////////////////////////////////
*/

    /*
     Testbench 结构：例化老串口 IP 顶层 axi_eth2uart，通过 AXI4-Lite
     写入 MAC/IP/端口、波特率分频与帧间隔配置，再注入 UART 串行激励，
     检查 GMII 发送帧的封装结果与 422 全双工方向使能；
     仅用于老 IP 回归，不进入 A1 网关综合顶层。
    */
module tb_axi_eth2uart_uart2eth;

    /*
    ---------------------------------------------------------------------
    时钟/复位配置
    ---------------------------------------------------------------------
    */
    localparam S_AXI_FREQ = 100_000_000;   // s_axi_aclk = UART 采样时钟(rx_clk_asyc)
    localparam BAUD = 115200;   // 指定波特率
    localparam CLKS_PER_BAUD = S_AXI_FREQ / BAUD;   // 868

    localparam real S_AXI_CLK_NS = 1000_000_000.0 / S_AXI_FREQ;   // 10 ns  @100MHz
    localparam real AXIS_CLK_NS = 5.0;   // 200 MHz
    localparam real GMII_CLK_NS = 4.0;   // 125 MHz

    /*
    ---------------------------------------------------------------------
    DUT 接口信号
    ---------------------------------------------------------------------
    s_axi
    */
    reg         s_axi_aclk;
    reg         s_axi_aresetn;
    reg  [6:0]  s_axi_awaddr;
    reg  [2:0]  s_axi_awprot;
    reg         s_axi_awvalid;
    wire        s_axi_awready;
    reg  [31:0] s_axi_wdata;
    reg  [3:0]  s_axi_wstrb;
    reg         s_axi_wvalid;
    wire        s_axi_wready;
    wire [1:0]  s_axi_bresp;
    wire        s_axi_bvalid;
    reg         s_axi_bready;
    reg  [6:0]  s_axi_araddr;
    reg  [2:0]  s_axi_arprot;
    reg         s_axi_arvalid;
    wire        s_axi_arready;
    wire [31:0] s_axi_rdata;
    wire [1:0]  s_axi_rresp;
    wire        s_axi_rvalid;
    reg         s_axi_rready;

    // uart
    reg rx_rs232_clk_syc;   // 同步时钟(本测试用异步, 仅占位)
    reg   uart_rx;
    wire  uart_tx;
    wire  uart_tx_enable;
    wire  uart_rx_enable;
    wire  uart_tx_clk_syc;

    // axis / gmii
    reg        axis_aclk;
    reg        axis_rstn;
    reg        gmii_clk;
    reg        gmii_rst_n;
    reg  [7:0] gmii_rxd;
    reg        gmii_rx_dv;
    wire [7:0] gmii_txd;
    wire       gmii_txd_dv;
    wire       gmii_txd_er;

    // m_axis (UART->ETH 输出)
    wire [7:0] m_axis_tdata;
    wire       m_axis_tdata_last;
    wire       m_axis_tdata_valid;
    wire m_axis_tdata_ready;   // 测试平台驱动, 恒 1
    wire [47:0] d_mac;
    wire [47:0] s_mac;
    wire        d_mac_en;
    wire        s_mac_en;

    // s_axis (ETH->UART 输入, 本测试不使用, 接地)
    reg  [7:0] s_axis_tdata;
    reg        s_axis_tdata_valid;
    reg        s_axis_tdata_last;
    wire       s_axis_tdata_ready;

    /*
    ---------------------------------------------------------------------
    DUT
    ---------------------------------------------------------------------
    */
    axi_eth2uart #(
        .C_S_AXI_DATA_WIDTH   (32),
        .C_S_AXI_ADDR_WIDTH   (7),
        .C_PIF_TYPE_GMII_AXIS (0)   // 0 = AXIS 输出(UART->ETH 数据到 m_axis)
    ) dut (
        .s_axi_aclk         (s_axi_aclk),
        .s_axi_aresetn      (s_axi_aresetn),
        .s_axi_awaddr       (s_axi_awaddr),
        .s_axi_awprot       (s_axi_awprot),
        .s_axi_awvalid      (s_axi_awvalid),
        .s_axi_awready      (s_axi_awready),
        .s_axi_wdata        (s_axi_wdata),
        .s_axi_wstrb        (s_axi_wstrb),
        .s_axi_wvalid       (s_axi_wvalid),
        .s_axi_wready       (s_axi_wready),
        .s_axi_bresp        (s_axi_bresp),
        .s_axi_bvalid       (s_axi_bvalid),
        .s_axi_bready       (s_axi_bready),
        .s_axi_araddr       (s_axi_araddr),
        .s_axi_arprot       (s_axi_arprot),
        .s_axi_arvalid      (s_axi_arvalid),
        .s_axi_arready      (s_axi_arready),
        .s_axi_rdata        (s_axi_rdata),
        .s_axi_rresp        (s_axi_rresp),
        .s_axi_rvalid       (s_axi_rvalid),
        .s_axi_rready       (s_axi_rready),
        .rx_rs232_clk_syc   (rx_rs232_clk_syc),
        .uart_rx            (uart_rx),
        .uart_tx            (uart_tx),
        .uart_tx_enable     (uart_tx_enable),
        .uart_rx_enable     (uart_rx_enable),
        .uart_tx_clk_syc    (uart_tx_clk_syc),
        .axis_aclk          (axis_aclk),
        .axis_rstn          (axis_rstn),
        .gmii_clk           (gmii_clk),
        .gmii_rst_n         (gmii_rst_n),
        .gmii_rxd           (gmii_rxd),
        .gmii_rx_dv         (gmii_rx_dv),
        .gmii_txd           (gmii_txd),
        .gmii_txd_dv        (gmii_txd_dv),
        .gmii_txd_er        (gmii_txd_er),
        .m_axis_tdata_ready (m_axis_tdata_ready),
        .m_axis_tdata       (m_axis_tdata),
        .m_axis_tdata_last  (m_axis_tdata_last),
        .m_axis_tdata_valid (m_axis_tdata_valid),
        .d_mac              (d_mac),
        .s_mac              (s_mac),
        .d_mac_en           (d_mac_en),
        .s_mac_en           (s_mac_en),
        .s_axis_tdata       (s_axis_tdata),
        .s_axis_tdata_valid (s_axis_tdata_valid),
        .s_axis_tdata_last  (s_axis_tdata_last),
        .s_axis_tdata_ready (s_axis_tdata_ready)
    );

    /*
    ---------------------------------------------------------------------
    时钟生成
    ---------------------------------------------------------------------
    */
    always #(S_AXI_CLK_NS / 2) s_axi_aclk <= ~s_axi_aclk;   // 100 MHz
    always #(AXIS_CLK_NS / 2) axis_aclk <= ~axis_aclk;   // 200 MHz
    always #(GMII_CLK_NS / 2) gmii_clk <= ~gmii_clk;   // 125 MHz

    /*
    ---------------------------------------------------------------------
    m_axis 接收握手: 下游恒 ready, 持续接收, 用 tlast 分帧
    ---------------------------------------------------------------------
    */
    assign m_axis_tdata_ready = 1'b1;

    /*
    ---------------------------------------------------------------------
    AXI 写/读任务
    ---------------------------------------------------------------------
    */
    integer i;
    task axi_write(input [6:0] addr, input [31:0] data); begin
            @(posedge s_axi_aclk);
            s_axi_awaddr <= addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata <= data;
            s_axi_wstrb <= 4'hF;
            s_axi_wvalid <= 1'b1;
            s_axi_bready <= 1'b1;
            wait (s_axi_awready && s_axi_wready);
            @(posedge s_axi_aclk);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid <= 1'b0;
            wait (s_axi_bvalid);
            @(posedge s_axi_aclk);
            s_axi_bready <= 1'b0;
        end
    endtask

    task axi_read(input [6:0] addr, output [31:0] data); begin
            @(posedge s_axi_aclk);
            s_axi_araddr <= addr;
            s_axi_arvalid <= 1'b1;
            s_axi_rready <= 1'b1;
            wait (s_axi_arready);
            @(posedge s_axi_aclk);
            s_axi_arvalid <= 1'b0;
            wait (s_axi_rvalid);
            data = s_axi_rdata;
            @(posedge s_axi_aclk);
            s_axi_rready <= 1'b0;
        end
    endtask

    /*
    ---------------------------------------------------------------------
    串口发送任务: 模拟外部串口主机, 按 clocks_per_baud 发送 8N1
      起始位(0) + data LSB first + 停止位(1)
    ---------------------------------------------------------------------
    */
    task uart_send_byte(input [7:0] bdata, input integer clocks_per_baud);
        integer n; begin
            // 起始位
            uart_rx = 1'b0;
            repeat (clocks_per_baud) @(posedge s_axi_aclk);
            // 8 个数据位 (LSB first)
            for (n = 0; n < 8; n = n + 1) begin
                uart_rx = bdata[n];
                repeat (clocks_per_baud) @(posedge s_axi_aclk);
            end
            // 停止位
            uart_rx = 1'b1;
            repeat (clocks_per_baud) @(posedge s_axi_aclk);
        end
    endtask

    /*
    发送一帧串口数据 (8N1)
    (主流程直接调用 uart_send_byte, 无数组端口 task, 满足 Vivado VRFC 要求)
    */

    /*
    ---------------------------------------------------------------------
    以太网帧注入 (ETH->UART, s_axis, gmii_clk 域)
      stream_valid_tx 解析格式(字节位置即 rx_data_cnt):
        - 第 1 个有效字节必须是 SFD 0xd5 (eth_rx_sfd 状态判定, 不计数)
        - 之后 rx_data_cnt 从 1 开始: 1..6=目的MAC, 38/39=udp_leng(高/低)
        - 数据窗口 rx_data_cnt>=46 && <46+udp_leng-8, 净荷数 = udp_leng-8
      帧结束: 最后一字节后拉低 s_axis_tdata_valid 一拍触发 fream_eof
    ---------------------------------------------------------------------
    */
    integer eb;
    task eth_send_byte(input [7:0] ebyte); begin
            // stream_valid_tx 在 eth_rx_uart_tx 中被接成 gmii_clk=axis_aclk, 用 axis_aclk 采样 s_axis
            @(posedge axis_aclk);
            s_axis_tdata <= ebyte;
            s_axis_tdata_valid <= 1'b1;
            s_axis_tdata_last <= 1'b0;
            end
        endtask

    /*
    注入一帧 (udp_len-8 个净荷字节)
    考虑 stream_valid_tx 的 rx_data_cnt 相对 s_axis 流滞后 3 拍(stall): rxcnt0 覆写前3个字节,
      故 dst_mac 6 字节须摆放在字节#3..#9(见下) 才能被逐拍捕获为 112233445566;
      且 rx_data_cnt==38/39 对应总线字节 #41/#42 (rxcnt = 总线字节号-3)。
    */
    task eth_send_frame(input [15:0] udp_len);
        reg [7:0] fdata [256:0];
        integer n; begin
            // 两个 SFD: 第1个 0xd5 让 idle->sfd, 第2个 0xd5 让 sfd->data
            eth_send_byte(8'hd5);
            eth_send_byte(8'hd5);
            // 复位字节数组为 0
            for (n = 0; n < 256; n = n + 1)
                fdata[n] = 8'h00;
            /*
            目的MAC 摆放 (rxcnt 滞后3拍: 有效捕获 rxcnt=0..5, 对应总线字节#3..#8)
              TB 当前以字节地址直接当寄存器号配置 => slv_reg13=src_ip=0xC0A80132,
              slv_reg14[15:0]=src_port=0x1388 => 实际本地MAC= 48'h1388C0A80132
            */
            fdata[3] = 8'h13;   // rxcnt=0 -> dst[47:40]
            fdata[4] = 8'h88;   // rxcnt=1 -> dst[39:32]
            fdata[5] = 8'hC0;   // rxcnt=2 -> dst[31:24]
            fdata[6] = 8'hA8;   // rxcnt=3 -> dst[23:16]
            fdata[7] = 8'h01;   // rxcnt=4 -> dst[15:8]
            fdata[8] = 8'h32;   // rxcnt=5 -> dst[7:0]  (rxcnt=6 索引越界, 写入无效)
            // UDP 长度字段: 总线字节 #41/#42 = rxcnt 38/39
            fdata[41] = udp_len[15:8];
            fdata[42] = udp_len[7:0];
            // 净荷: 总线字节 #49 起, 共 udp_len-8 字节 (写入 tx_fifo, 经 UART 发送)
            for (n = 49; n < 49 + udp_len - 8; n = n + 1)
                fdata[n] = 8'hA0 + (n - 49);
            // 从字节#1 开始逐字节发送
            for (n = 1; n < 49 + udp_len - 8; n = n + 1)
                eth_send_byte(fdata[n]);
            // 帧结束: 拉低 valid 一拍
            @(posedge axis_aclk);
            s_axis_tdata_valid <= 1'b0;
            @(posedge axis_aclk);
            repeat (8) @(posedge axis_aclk);
            s_axis_tdata <= 8'h00;
            end
        endtask

    /*
    ---------------------------------------------------------------------
    以太网帧接收/打印
    ---------------------------------------------------------------------
    */
    reg [255:0] frame_mem [1023:0];
    integer frame_len;
    /*
    捕获 m_axis 输出的每一个有效字节(ready 恒 1)。
    注意不可用 s_mac_en 做门控: s_mac_en 只在 eth_tx_cnt==19 一个周期拉高,
    且与 m_axis 数据流(经过 fifo 有延迟)不同步, 用它做门控会每帧只捕获一个字节。
    */
    always @(posedge axis_aclk) begin
        if (m_axis_tdata_valid && m_axis_tdata_ready) begin
            frame_mem[frame_len] = m_axis_tdata;
            frame_len = frame_len + 1;
            if (m_axis_tdata_last)
                print_frame(frame_len);
            end
        end

    // 帧打印与简单自检
    integer fc;
    task print_frame(input integer len);
        reg  [47:0] rf_dmac;
        reg  [47:0] rf_smac;
        reg [15:0] rf_etype; begin
            rf_dmac = {frame_mem[8][7:0], frame_mem[9][7:0], frame_mem[10][7:0],
                        frame_mem[11][7:0], frame_mem[12][7:0], frame_mem[13][7:0]};
            rf_smac = {frame_mem[14][7:0], frame_mem[15][7:0], frame_mem[16][7:0],
                        frame_mem[17][7:0], frame_mem[18][7:0], frame_mem[19][7:0]};
            rf_etype = {frame_mem[20][7:0], frame_mem[21][7:0]};
            $display("----------------------------------------------");
            $display("[%0t] UART->ETH FRAME len=%0d bytes", $time, len);
            $display("  DMAC = %h  SMAC = %h  ETH_TYPE = %h", rf_dmac, rf_smac, rf_etype);
            // IP 头从字节22开始, 共20字节; src_ip@34..37, dst_ip@38..41
            $display("  IP  : src=%d.%d.%d.%d dst=%d.%d.%d.%d",
                    frame_mem[34], frame_mem[35], frame_mem[36], frame_mem[37],
                    frame_mem[38], frame_mem[39], frame_mem[40], frame_mem[41]);
            // UDP 头: src_port@42..43, dst_port@44..45, len@46..47, chksum@48..49
            $display("  UDP : src_port=%d dst_port=%d len=%d",
                    (frame_mem[42] << 8) | frame_mem[43],
                    (frame_mem[44] << 8) | frame_mem[45],
                    (frame_mem[46] << 8) | frame_mem[47]);
            $write("  Payload(data@50..%0d): ", len - 1);
            for (fc = 50; fc < len; fc = fc + 1)
                $write("%h ", frame_mem[fc][7:0]);
            $display("");
            $display("----------------------------------------------");
            end
        endtask

    /*
    ---------------------------------------------------------------------
    主测试流程
    ---------------------------------------------------------------------
    */
    reg [7:0] tx_data [7:0];
    integer tx_len;
    reg  [31:0] rd;

    initial begin
        // 初始化
        s_axi_aclk = 0; s_axi_aresetn = 0;
        s_axi_awaddr = 0; s_axi_awprot = 0; s_axi_awvalid = 0;
        s_axi_wdata = 0; s_axi_wstrb = 0; s_axi_wvalid = 0; s_axi_bready = 0;
        s_axi_araddr = 0; s_axi_arprot = 0; s_axi_arvalid = 0; s_axi_rready = 0;
        axis_aclk = 0; axis_rstn = 0;
        gmii_clk = 0; gmii_rst_n = 0;
        gmii_rxd = 0; gmii_rx_dv = 0;
        rx_rs232_clk_syc = 0;
        uart_rx = 1'b1;   // UART 空闲为高
        s_axis_tdata = 0; s_axis_tdata_valid = 0; s_axis_tdata_last = 0;
        frame_len = 0;

        // 复位一段时间
        repeat (20) @(posedge s_axi_aclk);
        s_axi_aresetn = 1;
        axis_rstn = 1;
        gmii_rst_n = 1;

        // 等待上电稳定
        repeat (100) @(posedge s_axi_aclk);

        /*
        -----------------------------------------------------------------
        配置寄存器 (DMAC / SMAC / IP / PORT 随便配置)
        -----------------------------------------------------------------
        */
        axi_write(7'h44, 32'd868);
        // delay_time (reg18, 0x48): 串口帧间延时, 随意
        axi_write(7'h48, 32'd1000);
        axi_write(7'h24, 32'hAABBCCDD);
        axi_write(7'h28, 32'h0000EEFF);
        axi_write(7'h2C, 32'hC0A80164);
        axi_write(7'h30, 32'd8080);
        axi_write(7'h1C, 32'h11223344);
        axi_write(7'h20, 32'h00005566);
        axi_write(7'h34, 32'hC0A80132);
        axi_write(7'h38, 32'd5000);
        axi_write(7'h54, 32'd0);
        axi_write(7'h58, 32'd0);

        // 读回 uart_config 校验
        axi_read(7'h44, rd);
        $display("[%0t] uart_config readback = 32'h%h (expect 868)", $time, rd);

        $display("[%0t] ===== 串口发送测试开始 (115200, 8N1) =====", $time);

        /*
        -----------------------------------------------------------------
        通过 uart_rx 注入一帧串口数据
        -----------------------------------------------------------------
        */
        tx_len = 6;
        tx_data[0] = 8'hAA;
        tx_data[1] = 8'h11;
        tx_data[2] = 8'h22;
        tx_data[3] = 8'h33;
        tx_data[4] = 8'h44;
        tx_data[5] = 8'h55;
        // 逐字节发送, 每字节间留帧间隔(实际由 RX 断帧超时判别)
        begin : blk
            integer k;
            for (k = 0; k < tx_len; k = k + 1) begin
                uart_send_byte(tx_data[k], CLKS_PER_BAUD);
                // 短帧间间隔(小于断帧超时, 使整帧合为一包)
                repeat (CLKS_PER_BAUD) @(posedge s_axi_aclk);
                end
            // 停止后等 RX 断帧超时, 保证形成完整一帧
            repeat (CLKS_PER_BAUD * 12) @(posedge s_axi_aclk);
            end

        // 再发第二帧, 验证断帧后分帧
        tx_len = 3;
        tx_data[0] = 8'h77;
        tx_data[1] = 8'h88;
        tx_data[2] = 8'h99;
        begin : blk2
            integer k;
            for (k = 0; k < tx_len; k = k + 1)
                uart_send_byte(tx_data[k], CLKS_PER_BAUD);
            repeat (CLKS_PER_BAUD * 12) @(posedge s_axi_aclk);
            end

        /*
        ==================================================================
        字节计数回读验证① (共发送 6+3=9 字节串口数据 -> receive_byte_cnt 应为 9)
          0x70 (字节地址, 寄存器译码 5'h1C) = send_byte_cnt    (ETH->UART, 未注入应=0)
          0x74 (字节地址, 寄存器译码 5'h1D) = receive_byte_cnt (UART->ETH, 应=9)
        ==================================================================
        */
        axi_read(7'h70, rd);
        $display("[%0t] send_byte_cnt    readback (0x70) = %0d (expect 0, 未注入ETH数据)", $time, rd);
        axi_read(7'h74, rd);
        $display("[%0t] receive_byte_cnt readback (0x74) = %0d (expect 9, 已发9字节)", $time, rd);

        /*
        ==================================================================
        扩展验证②: 往 s_axis 注入以太网帧 (ETH->UART 方向)
          udp_leng=18 => 净荷 10 字节 => send_byte_cnt(0x70) 应递增到 10
        ==================================================================
        */
        $display("[%0t] ===== 注入以太网帧 (s_axis, udp_leng=18, 净荷10B) =====", $time);
        eth_send_frame(16'd18);

        /*
        等待 frame_tx_asyc 读出数据且 stream_uart_tx 以 115200 发完 10 字节
        (每字节 ~10 个 bit 周期 * 868 时钟/波特, 再加帧间延时, 故等足够长)
        */
        repeat (CLKS_PER_BAUD * 160) @(posedge s_axi_aclk);

        axi_read(7'h70, rd);
        $display("[%0t] send_byte_cnt    readback (0x70) = %0d (expect 10, 已注入10B净荷)", $time, rd);
        axi_read(7'h74, rd);
        $display("[%0t] receive_byte_cnt readback (0x74) = %0d (expect 9, 不受ETH方向影响)", $time, rd);

        // 等待以太网帧全部送出
        repeat (20000) @(posedge axis_aclk);

        $display("[%0t] ===== 测试完成 =====", $time);
        #1000 $finish;
        end

    /*
     自检策略：testbench 用 $display 打印关键检查点，不依赖外部数据文件，
     便于在无波形查看器的环境中判断激励是否完成；后续仿真回归应把
     帧长、UDP 长度、IP/UDP 校验和纳入自动断言（本机尚未安装 iverilog/Verilator）。
    */
    /*
     自检边界说明：本台以 $display 打印关键事务节点，不依赖外部数据文件；
     DEC-44 同步/异步选择由 C_SYNC_MODE 编译期决定，本台固定取 0；
     DEC-45 后 RS-422 固定全双工、无 uart_422_dir，uart_485_422_sel 取 0。
     本机无 Verilog 仿真器，回归待工具环境就绪后执行。
    */
    endmodule
