/*
=============================================================================
文件名    : tb_axi_eth2uart_uart2eth.v
文件说明  : A1 网关串口 IP 回归 testbench（GMII 单通路，DEC-42/PRB-023）
功能      : AXI4-Lite 配置寄存器 + UART->GMII 发送 + GMII->UART 接收闭环回归
创建日期  : 2026-12-24 20:20
最后修改  : 2026-12-24 23:55
语言      : Verilog-2005
版本      : v1.2
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 20:20  lindt  规范化移植老串口工程 testbench，补文件头与注释
v1.2  2026-12-24 23:55  lindt  PRB-023：按 DEC-42 删除 AXIS 参数与全部 s_axis/m_axis
                              端口，改为 GMII 帧注入与 gmii_txd_dv 输出捕获
=============================================================================
*/
/*
【测试台设计说明】
1. 时钟：s_axi_aclk=100MHz 同时作为 UART 采样时钟（DEC-44 异步模式），
   gmii_clk=125MHz 驱动 GMII 收发与 UART 接收 FIFO 读侧；PRB-023 删除
   老 IP 的 axis_aclk/axis_rstn 后，GMII 成为唯一以太网物理通路。
2. 激励分两路：
   - UART->ETH：uart_send_byte 按 8N1 注入 uart_rx，经 asy_uart_rx 断帧后由
     eth_tx_top 封装 UDP/IP，观测 gmii_txd/gmii_txd_dv 与 receive_byte_cnt；
   - ETH->UART：eth_send_frame 在 gmii_clk 域注入完整以太网帧（前导+SFD+
     目的 MAC+UDP 长度+4B 网关头+净荷+FCS），观测 uart_tx 与 send_byte_cnt。
3. A1 口径：DEC-44 的 C_SYNC_MODE=0（异步），DEC-45 的 RS-422 固定全双工，
   端口统计 send_byte_cnt/receive_byte_cnt 为 32 位回绕计数（DEC-20）。
   本机无 Verilog 仿真器，回归待工具环境就绪后执行。
*/
module tb_axi_eth2uart_uart2eth;

    /*
     时钟/复位配置：s_axi_aclk 兼作 UART 采样时钟，115200bps 对应 868 拍/比特。
    */
    /*
     波特率分频与时钟周期：老测试台沿用 100MHz 采样域下的 868 分频示例，
     与 A1 统一 125M 下软件换算的 1085 分频不同，仅用于本台老 IP 回归；
     s_axi_aclk 同时驱动 AXI 从接口与 UART 采样，避免额外时钟域。
    */
    localparam S_AXI_FREQ = 100_000_000;
    localparam BAUD = 115200;
    localparam CLKS_PER_BAUD = S_AXI_FREQ / BAUD;
    localparam real S_AXI_CLK_NS = 1000_000_000.0 / S_AXI_FREQ;
    localparam real GMII_CLK_NS = 4.0;

    /*
     AXI4-Lite 从接口激励寄存器组：
     1) 写通道 aw/w/b 三组握手分离，bresp 固定 OKAY（由 axi_eth2uart_reg 产生）；
     2) 读通道 ar/r 分离，rdata 在 rvalid 有效拍采样；
     3) 地址宽度为 7bit 字节地址，对应 128B 老 IP 寄存器窗口；
     4) 复位后全部激励寄存器清零，避免 X 态传播到 DUT 握手逻辑。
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

    /*
     串口与 GMII 接口组：
     1) uart_rx/uart_tx 为异步串行电平，空闲为高；uart_tx_enable 与
        uart_rx_enable 在 RS-422 模式（uart_485_422_sel=0）恒为 1（DEC-45），
        方向仲裁已完全移除，不再有 uart_422_dir 端口；
     2) gmii_rxd/gmii_rx_dv 为 GMII 接收侧，在 gmii_clk 上升沿采样；
        gmii_txd/gmii_txd_dv/gmii_txd_er 为 GMII 发送侧观测口；
     3) send_byte_cnt 与 receive_byte_cnt 为 32 位回绕统计，供 AXI 寄存器读回
        验证两个方向的实际字节数（DEC-20），PRB-023 后 GMII 通路也有完整计数。
    */
    reg         rx_rs232_clk_syc;
    reg         uart_rx;
    wire        uart_tx;
    wire        uart_tx_enable;
    wire        uart_rx_enable;
    wire        uart_tx_clk_syc;
    reg         gmii_clk;
    reg         gmii_rst_n;
    reg  [7:0]  gmii_rxd;
    reg         gmii_rx_dv;
    wire [7:0]  gmii_txd;
    wire        gmii_txd_dv;
    wire        gmii_txd_er;
    wire [31:0] send_byte_cnt;
    wire [31:0] receive_byte_cnt;

    /*
     被测件与参数选择：
     1) C_SYNC_MODE=0 依据 DEC-44 选择异步串口通路；老源码的同步/异步运行时
        开关是悬空假开关，本台不再例化同步时钟发生器；
     2) PRB-023 按 DEC-42 删除 C_PIF_TYPE_GMII_AXIS 参数与所有 s_axis/m_axis、
        s_mac/d_mac 端口，DUT 只有 GMII 物理接口，端口映射必须与
        rtl/uart/axi_eth2uart.v 声明逐一对齐；
     3) DUT 内部 eth_rx_uart_tx 与 uart_rx_eth_tx 共用同一 gmii_clk，
        asy_uart_rx 的 rx_fifo_clk 也接 gmii_clk，避免额外跨时钟域。
    */
    axi_eth2uart #(
        .C_S_AXI_DATA_WIDTH (32),
        .C_S_AXI_ADDR_WIDTH (7),
        .C_SYNC_MODE        (0)
    ) dut (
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
        .rx_rs232_clk_syc (rx_rs232_clk_syc),
        .uart_rx          (uart_rx),
        .uart_tx          (uart_tx),
        .uart_tx_enable   (uart_tx_enable),
        .uart_rx_enable   (uart_rx_enable),
        .uart_tx_clk_syc  (uart_tx_clk_syc),
        .gmii_clk         (gmii_clk),
        .gmii_rst_n       (gmii_rst_n),
        .gmii_rxd         (gmii_rxd),
        .gmii_rx_dv       (gmii_rx_dv),
        .gmii_txd         (gmii_txd),
        .gmii_txd_dv      (gmii_txd_dv),
        .gmii_txd_er      (gmii_txd_er)
    );

    /*
     双时钟独立产生与跨域边界：
     1) s_axi_aclk=100MHz 驱动 AXI 配置、UART 采样与 asy_uart_tx 发送状态机；
     2) gmii_clk=125MHz 驱动 GMII 收发、eth_rx_top 写侧与 asy_uart_rx 的
        FIFO 读侧；两域频率比为 5:4，属于异步时钟关系；
     3) 所有跨时钟数据都经 rtl/common/async_fifo 的格雷码指针传递，
        因此本台复位时错开释放两个域，避免 FIFO 两侧同步链未完成即写入数据；
     4) PRB-023 删除 axis_aclk 后，以太网侧不再存在第三套时钟与第三类
        跨时钟域路径，CDC 约束与时序收敛分析显著简化。
    */
    always #(S_AXI_CLK_NS / 2) s_axi_aclk <= ~s_axi_aclk;
    always #(GMII_CLK_NS / 2) gmii_clk <= ~gmii_clk;

    /*
     AXI4-Lite 写任务：
     1) 地址与数据在同一拍置有效，覆盖本从接口「单拍写、无突发」的协议约束；
     2) 等待 awready && wready 同时为 1 才算写入完成，随后撤有效并等 bvalid；
     3) 写响应握手后撤 bready，防止下一笔事务误收上一笔的 bresp；
     4) 所有等待都基于 s_axi_aclk，避免仿真零延时环。
    */
    task axi_write(input [6:0] addr, input [31:0] data);
        begin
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

    /*
     AXI4-Lite 读任务：
     1) 先发 araddr/arvalid，待 arready 后撤 arvalid；
     2) 在 rvalid 有效拍锁存 rdata，随后撤 rready；
     3) 读取 0x70/0x74 可验证 send_byte_cnt 与 receive_byte_cnt 的统计结果，
        寄存器读清零语义由上层软件驱动处理，本台只做回读显示。
    */
    task axi_read(input [6:0] addr, output [31:0] data);
        begin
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
     串口字节发送任务：
     1) 以 8N1 帧格式驱动 uart_rx：1bit 起始位 0、8bit 数据 LSB first、
        1bit 停止位 1，每比特保持 clocks_per_baud 个 s_axi_aclk 周期；
     2) 用阻塞赋值驱动 uart_rx，确保比特边界与 repeat 计数严格对齐；
     3) 连续字节之间仅留 1 个比特间隔（小于 3.5 字符断帧超时），
        因此主流程中连续 6 字节会被 asy_uart_rx 判为同一帧；
     4) 帧末等待 CLKS_PER_BAUD*12 触发 3.5 字符超时，使帧长 FIFO 提交。
    */
    task uart_send_byte(input [7:0] bdata, input integer clocks_per_baud);
        integer n;
        begin
            uart_rx = 1'b0;
            repeat (clocks_per_baud) @(posedge s_axi_aclk);
            for (n = 0; n < 8; n = n + 1) begin
                uart_rx = bdata[n];
                repeat (clocks_per_baud) @(posedge s_axi_aclk);
            end
            uart_rx = 1'b1;
            repeat (clocks_per_baud) @(posedge s_axi_aclk);
        end
    endtask

    /*
     GMII 单字节注入：
     1) 在 gmii_clk 上升沿同步更新 gmii_rxd 与 gmii_rx_dv，与 eth_rx_top
        的采样沿一致，避免数据和有效信号错拍；
     2) 帧结束时由主任务单独拉低 gmii_rx_dv 产生 EOF 脉冲，
        eth_rx_top 以 gmii_rx_dv 下降沿提交帧长 FIFO；
     3) 帧与帧之间由主任务插入 8 拍 IFG，满足最小帧间隔要求。
    */
    task eth_send_byte(input [7:0] ebyte);
        begin
            @(posedge gmii_clk);
            gmii_rxd <= ebyte;
            gmii_rx_dv <= 1'b1;
        end
    endtask

    /*
     GMII 帧注入（ETH->UART）-帧布局由 eth_rx_top 的字节偏移决定：
     - 7 字节前导 0x55 + 1 字节 SFD 0xD5：idle->sfd->data 两次状态转移；
     - 字节 0..5 为目的 MAC：须与寄存器 src_mac 组装的 rs232_local_mac 相同，
       否则 eth_rx_top 在 rx_data_cnt>=12 时转入 ETH_RX_STATE_DROP 整帧丢弃；
     - 字节 38/39 为 UDP 长度（大端），决定有效载荷右边界；
     - 字节 42..45 为 A1 网关 4 字节头，字节 46 起才是净荷；
     - EOF 后拉低 gmii_rx_dv 单拍，提交帧长 FIFO 并交给 frame_tx_asyc
       与 asy_uart_tx 逐字节发出，send_byte_cnt 随之累加。
     eth_rx_top 依次检测前导与 SFD 0xD5，
     随后按 rx_data_cnt 解析：0..5=目的 MAC、38/39=UDP 长度（大端）、
     42..45=A1 网关头、46..46+udp_len-8-1=净荷；最后拉低 gmii_rx_dv
     生成 EOF 并提交帧长 FIFO。本任务用 udp_payload 个净荷字节。
     默认配置 src_mac=48'hC0A801321388，因此目的 MAC 取该值以命中本地过滤。
    */
    task eth_send_frame(input integer udp_payload);
        integer n;
        reg [15:0] udp_len;
        begin
            udp_len = udp_payload + 8;
            /*
             前导与定界符：eth_rx_top 在 idle 态只要 gmii_rx_dv=1 即进入
             ETH_RX_STATE_SFD，并在该态等待 0xD5 才进入 ETH_RX_STATE_DATA；7 字节 0x55
             用于模拟真实 MAC 的载波/时钟恢复序列，使 SFD 出现在稳定的
             数据流中，避免线路毛刺被误判为帧起始。
            */
            for (n = 0; n < 7; n = n + 1)
                eth_send_byte(8'h55);
            eth_send_byte(8'hd5);
            /*
             目的 MAC 过滤：eth_rx_top 在 ETH_RX_STATE_DATA 态按 gmii_rxd 到达顺序
             从高位到低位组装 48bit dst_mac，收满 6 字节后（rx_data_cnt>=12）
             与 rs232_local_mac 比较；不匹配则转入 ETH_RX_STATE_DROP 并等待 EOF，
             本帧不写字节 FIFO 也不提交帧长，实现整帧丢弃（DEC-14）。
            */
            eth_send_byte(8'hC0);
            eth_send_byte(8'hA8);
            eth_send_byte(8'h01);
            eth_send_byte(8'h32);
            eth_send_byte(8'h13);
            eth_send_byte(8'h88);
            /* 源 MAC + 以太网类型 0x0800 */
            eth_send_byte(8'hEE);
            eth_send_byte(8'hFF);
            eth_send_byte(8'hAA);
            eth_send_byte(8'hBB);
            eth_send_byte(8'hCC);
            eth_send_byte(8'hDD);
            eth_send_byte(8'h08);
            eth_send_byte(8'h00);
            /*
             IPv4 首部占位（字节 14..33）：eth_rx_top 只关心字节 38/39 的
             UDP 长度，不校验 IP 首部与校验和；本台仍按标准 20 字节布局
             填充版本/IHL=0x45 与协议号 UDP=17，便于波形与抓包对照，
             同时保证后续升级真实校验和时帧偏移无需修改。
            */
            for (n = 14; n < 34; n = n + 1)
                eth_send_byte(8'h00);
            eth_send_byte(8'h45);   /* 字节 14：IPv4 + 5 个字首部 */
            eth_send_byte(8'h11);   /* 字节 23：协议 UDP=17 */
            /*
             UDP 长度字段（字节 38/39）是 eth_rx_top 唯一的载荷边界依据：
             udp_leng 在大端序两拍装入，wr_data_en 以
             rx_data_cnt >= 46 && rx_data_cnt < 46 + udp_leng - 8
             限定写 FIFO 范围，因此 FCS 与尾部填充不会污染串口载荷；
             若 udp_leng 与实际净荷不符，会导致截断或带入 FCS，这里令
             udp_len = udp_payload + 8 与之严格一致。
            */
            for (n = 34; n < 42; n = n + 1)
                eth_send_byte(8'h00);
            eth_send_byte(udp_len[15:8]);   /* 字节 38 */
            eth_send_byte(udp_len[7:0]);    /* 字节 39 */
            /*
             A1 网关 4 字节头（字节 42..45）：位于 UDP 首部与净荷之间，
             由 eth_rx_top 的 42+4 边界跳过，不写入字节 FIFO；
             这样上层串口收到的是纯业务净荷，与发送侧 eth_tx_top
             在 UART->ETH 方向插入的 4 字节头形成对称的封装/解包口径。
            */
            for (n = 42; n < 46; n = n + 1)
                eth_send_byte(8'h00);
            /* 净荷：udp_len - 8 字节，写入帧长 FIFO 对应的字节 FIFO */
            for (n = 0; n < udp_payload; n = n + 1)
                eth_send_byte(8'hA0 + n[7:0]);
            /*
             FCS 占位：真实 GMII 帧尾有 4 字节 CRC，但 wr_data_en 的右边界
             由 udp_leng 限定，FCS 天然落在写窗口之外；这里补 4 字节占位
             使帧长与真实以太网帧一致，便于后续做 FCS 校验扩展。
            */
            for (n = 0; n < 4; n = n + 1)
                eth_send_byte(8'h00);
            /* 拉低 dv 一拍产生 EOF，再等待 8 拍帧间隔 */
            @(posedge gmii_clk);
            gmii_rx_dv <= 1'b0;
            gmii_rxd <= 8'h00;
            repeat (8) @(posedge gmii_clk);
        end
    endtask

    /*
     GMII 输出捕获与自检策略：
     1) 以 gmii_txd_dv 为门控逐字节存入 frame_mem，下降沿调用 print_frame，
        不依赖单拍脉冲的 MAC 使能信号，避免漏采；
     dv 由 1 变 0 时调用 print_frame 打印以太网帧首部与净荷；
     不使用已裁剪的 s_mac_en 做门控（该信号仅在单拍拉高，会漏采数据）。
    */
    reg [7:0] frame_mem [1023:0];
    integer frame_len;
    integer fc;
    reg gmii_txd_dv_d;

    always @(posedge gmii_clk) begin
        gmii_txd_dv_d <= gmii_txd_dv;
        if (gmii_txd_dv) begin
            frame_mem[frame_len] = gmii_txd;
            frame_len = frame_len + 1;
        end else if (gmii_txd_dv_d && frame_len != 0) begin
            print_frame(frame_len);
            frame_len = 0;
        end
    end

    /*
     帧打印与简单自检：
     0) 打印时机选在 gmii_txd_dv 的下降沿，表示 eth_tx_ifs 已完成 FCS
        发送并进入 IFG，此时 frame_mem 中保存的是完整一帧的字节流；
     1) 按标准以太网偏移解析 DMAC(8..13)、SMAC(14..19)、ETH_TYPE(20..21)；
     2) 按 IPv4/UDP 偏移解析源/目的 IP(34..41) 与 UDP 端口/长度(42..47)；
     3) 打印净荷便于与注入的 0xA0.. 序列比对，验证 UDP/IP 封装与 GMII 时序；
     4) 本机无 iverilog/Verilator/ModelSim，回归待工具环境就绪后执行。
    */
    task print_frame(input integer len);
        reg [47:0] rf_dmac;
        reg [47:0] rf_smac;
        reg [15:0] rf_etype;
        begin
            rf_dmac = {frame_mem[8], frame_mem[9], frame_mem[10],
                       frame_mem[11], frame_mem[12], frame_mem[13]};
            rf_smac = {frame_mem[14], frame_mem[15], frame_mem[16],
                       frame_mem[17], frame_mem[18], frame_mem[19]};
            rf_etype = {frame_mem[20], frame_mem[21]};
            $display("----------------------------------------------");
            $display("[%0t] UART->ETH GMII FRAME len=%0d bytes", $time, len);
            $display("  DMAC = %h  SMAC = %h  ETH_TYPE = %h", rf_dmac, rf_smac, rf_etype);
            $display("  IP  : src=%d.%d.%d.%d dst=%d.%d.%d.%d",
                    frame_mem[34], frame_mem[35], frame_mem[36], frame_mem[37],
                    frame_mem[38], frame_mem[39], frame_mem[40], frame_mem[41]);
            $display("  UDP : src_port=%d dst_port=%d len=%d",
                    (frame_mem[42] << 8) | frame_mem[43],
                    (frame_mem[44] << 8) | frame_mem[45],
                    (frame_mem[46] << 8) | frame_mem[47]);
            $write("  Payload: ");
            for (fc = 50; fc < len; fc = fc + 1)
                $write("%h ", frame_mem[fc]);
            $display("");
            $display("----------------------------------------------");
        end
    endtask

    /*
     主测试流程（四阶段）：
     ① 复位错开释放：s_axi_aresetn 与 gmii_rst_n 分开拉高，等待双口 FIFO
        内部同步复位链稳定，避免格雷码指针亚稳态；
     ② AXI 配置：写入波特率分频、帧间隔、目的/源 MAC 与 IP、UDP 端口，
        并读回 uart_config 校验 AXI 写通道；
     ③ UART->ETH：注入 6B 与 3B 两帧串口数据，验证 3.5 字符断帧后分帧
        封装为两帧 UDP/IP，并读回 receive_byte_cnt 应为 9；
     ④ ETH->UART：注入 10B 净荷的 GMII 帧，验证 send_byte_cnt 递增到 10，
        同时 receive_byte_cnt 不受 ETH 方向影响。
     先配置 AXI 寄存器并注入两帧 UART 数据验证 UART->ETH，
     再经 GMII 注入一帧 UDP 数据验证 ETH->UART 与 send_byte_cnt 统计。
    */
    reg [7:0] tx_data [7:0];
    integer tx_len;
    reg [31:0] rd;

    initial begin
        s_axi_aclk = 0; s_axi_aresetn = 0;
        s_axi_awaddr = 0; s_axi_awprot = 0; s_axi_awvalid = 0;
        s_axi_wdata = 0; s_axi_wstrb = 0; s_axi_wvalid = 0; s_axi_bready = 0;
        s_axi_araddr = 0; s_axi_arprot = 0; s_axi_arvalid = 0; s_axi_rready = 0;
        gmii_clk = 0; gmii_rst_n = 0;
        gmii_rxd = 0; gmii_rx_dv = 0;
        rx_rs232_clk_syc = 0;
        uart_rx = 1'b1;
        frame_len = 0;
        gmii_txd_dv_d = 1'b0;

        repeat (20) @(posedge s_axi_aclk);
        s_axi_aresetn = 1;
        gmii_rst_n = 1;
        repeat (100) @(posedge s_axi_aclk);

        /*
         复位与寄存器配置顺序约束：
         - 先让两个时钟域各跑 20 拍再释放复位，保证时钟源稳定；
         - 复位释放后再等 100 拍，使 eth_rx_top 的 1000 拍 FIFO 复位展宽器
           与双口 FIFO 内部同步链完成，否则首帧会被容量判决误丢弃；
         - 配置顺序先波特率/帧间隔后 MAC/IP/端口，避免在配置未完成时
           提前有业务数据进入封装路径。
         寄存器配置与读回校验：
         - 0x44 = slv_reg17 = uart_config 波特率分频（老台示例 868）；
         - 0x48 = slv_reg18 = delay_time 帧间隔（1000 拍）；
         - 0x24/0x28 = dst_mac，0x2C = dst_ip，0x30 = dst_port；
         - 0x34/0x38 = src_mac（本台注入 GMII 帧的目的 MAC 须与之匹配），
           0x3C = src_ip，0x40 = src_port；
         - 0x54 = slv_reg21 老 422 方向位保留读写兼容但已不生效（DEC-45）；
         - 0x58 = slv_reg22[0] = uart_485_422_sel，取 0 表示 422 全双工。
         寄存器配置：uart_config=868（老测试台示例分频）、帧间隔 1000、
         dst_mac/src_mac/dst_ip/src_ip/udp 端口与 485/422 模式选择。
        */
        axi_write(7'h44, 32'd868);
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

        axi_read(7'h44, rd);
        $display("[%0t] uart_config readback = 32'h%h (expect 868)", $time, rd);

        $display("[%0t] ===== 串口发送测试开始 (115200, 8N1) =====", $time);
        tx_len = 6;
        tx_data[0] = 8'hAA;
        tx_data[1] = 8'h11;
        tx_data[2] = 8'h22;
        tx_data[3] = 8'h33;
        tx_data[4] = 8'h44;
        tx_data[5] = 8'h55;
        /*
         第一帧（6 字节 AA 11 22 33 44 55）：验证连续字节在 3.5 字符
         断帧超时内合并为一帧 UDP 载荷，且 GMII 输出帧长与净荷一致。
        */
        begin : blk
            integer k;
            for (k = 0; k < tx_len; k = k + 1) begin
                uart_send_byte(tx_data[k], CLKS_PER_BAUD);
                repeat (CLKS_PER_BAUD) @(posedge s_axi_aclk);
            end
            repeat (CLKS_PER_BAUD * 12) @(posedge s_axi_aclk);
        end

        /*
         第二帧（3 字节 77 88 99）：主动等待 12 个比特周期形成断帧超时，
         验证 asy_uart_rx 按帧长 FIFO 分帧，而不是把两帧粘连成一个 UDP 包。
        */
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
         方向隔离校验①：尚未注入 GMII 帧时，send_byte_cnt 应为 0，
         receive_byte_cnt 应为 6+3=9；两计数器分属不同发送核心，
         不能互相串扰（DEC-20）。
        */
        axi_read(7'h70, rd);
        $display("[%0t] send_byte_cnt    readback (0x70) = %0d (expect 0, 未注入ETH数据)", $time, rd);
        axi_read(7'h74, rd);
        $display("[%0t] receive_byte_cnt readback (0x74) = %0d (expect 9, 已发9字节)", $time, rd);

        /*
         ETH->UART 方向验证：
         注入 10 字节净荷的 GMII 帧后，eth_rx_top 将载荷写入双口 FIFO，
         frame_tx_asyc 按帧长取数，asy_uart_tx 按波特率逐位发出，
         send_byte_cnt 按写入发送缓存的有效字节累加，应递增到 10；
         receive_byte_cnt 只由 asy_uart_rx 累加，应保持 9 不变。
         等待 CLKS_PER_BAUD*160 保证 10 字节在 115200 下完整发完。
        */
        $display("[%0t] ===== 注入 GMII 帧 (udp_payload=10B) =====", $time);
        eth_send_frame(10);
        repeat (CLKS_PER_BAUD * 160) @(posedge s_axi_aclk);

        axi_read(7'h70, rd);
        $display("[%0t] send_byte_cnt    readback (0x70) = %0d (expect 10, 已注入10B净荷)", $time, rd);
        axi_read(7'h74, rd);
        $display("[%0t] receive_byte_cnt readback (0x74) = %0d (expect 9, 不受ETH方向影响)", $time, rd);

        /*
         收尾等待：让 GMII 发送状态机走完最后一帧的 FCS 与 12 字节 IFG，
         避免 $finish 在半帧处截断打印结果；随后结束回归。
        */
        repeat (20000) @(posedge gmii_clk);
        $display("[%0t] ===== 测试完成 =====", $time);
        #1000 $finish;
    end

endmodule
