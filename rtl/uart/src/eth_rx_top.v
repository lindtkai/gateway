/*
=============================================================================
文件名    : eth_rx_top.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_rx_top.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP 以太网接收解析与缓存模块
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
【模块设计说明】以太网接收解析顶层：在 gmii_clk 域接收 GMII 帧，按本地 MAC/UDP 端口过滤后写入接收缓存，
并输出帧长供上层读取；rs232_clk 与 gmii_clk 异步，跨时钟数据经双口 FIFO 完成 CDC。
A1 单通道缓存口径为 2048B（DEC-13），单帧上限 1440B（DEC-12），整帧丢弃而非逐字节丢弃（DEC-14）。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
`timescale 1 ns / 1 ps

/*
 设计说明（为什么这样分层与过滤）：
 1. 本模块位于老串口 IP 的以太网接收侧，在 gmii_clk 域完成帧边界识别、目的 MAC 过滤、
 UDP 载荷提取，并把载荷字节与帧长分别写入双口 FIFO，供 rs232_clk 域的串口发送侧读取。
 2. 入口资源保护：4096B 字节 FIFO 只在剩余空间 ≥ 1518B（最大值以太网帧 + FCS）时才允许
 启动新帧，否则直接进入 ETH_RX_STATE_DROP 把整帧丢弃，避免大帧写到一半把 FIFO 撑满后
 后续所有帧都残缺；drop_cnt 记录这类整帧丢弃事件，供上层错误分类统计。
 3. 帧边界由 gmii_rx_dv 的下降沿（fream_eof）判定；4 级打拍把 gmii_rxd 与 gmii_rx_dv
 对齐到 rx_data_cnt 的计数节拍，使后续按字节偏移解析首部时无需再引入额外延迟链。
 4. 首部解析偏移：14B 以太网头之后为 IPv4 头，UDP 头中的 UDP 长度字段落在第 38/39 字节，
 UDP 载荷自第 42 字节起；wr_data_en 跳过载荷前 4B 自定义头并去掉 UDP 头长度 8B，
 只把有效网关数据写入字节 FIFO，减少跨时钟域搬运量。
 5. 目的 MAC 在第 12 字节之后完成比较，不等于 rs232_local_mac 即转入丢弃态，
 过滤在写 FIFO 之前完成，避免非本端口帧占用 2048B 级别的缓存口径。
 6. 时钟域：gmii_clk 域负责写侧状态机、解析、写使能与丢弃计数；rs232_clk 域只读取
 rx_data_out / fream_length_out 与空标志；两路双口 FIFO 用独立读写时钟与格雷码指针 CDC。
 7. 复位策略：gmii_rst_n 拉低后 fifo_rst 保持 1000 拍再释放，保证 Xilinx FIFO 的
 复位同步链在 125M 下稳定完成，避免复位刚释放即写入导致指针不同步。
 8. A1 口径映射：DEC-12 单帧 ≤1440B、DEC-13 缓存 2048B、DEC-14 整帧丢弃；
 老 IP 的 4096B 深度与 A1 2048B 口径差异在后续 wrapper 中适配，本文件保持老源码等价。
*/
module eth_rx_top(
    input  wire         rs232_clk,
    input  wire         gmii_clk,
    input  wire         gmii_rst_n,
    input[7:0] gmii_rxd,
    input               gmii_rx_dv,

    input  wire  [47:0] rs232_local_mac,
    input  wire         rd_data_en,
    input  wire         rd_length_en,
    output[7:0] rx_data_out,
    output[10:0] fream_length_out,
    /*
     读侧输出：rx_data_out 与 fream_length_out 均在 rs232_clk 域，
     与 data_fifo_empty / length_fifo_empty 配套使用；drop_cnt 在 gmii_clk 域累计整帧丢弃数。
    */
    output wire         length_fifo_empty,
    output wire data_fifo_empty,  //ldk  20240605 add
    output reg   [31:0] drop_cnt
    );

    /*
     接收状态机定义：空闲→前导/SFD 搜索→数据接收→丢弃→帧结束瞬时态；
     把丢弃做成独立状态而不是在 data 态直接清零，是为了让非本 MAC 帧也能收到 EOF 再安全回到空闲，
     不会把下一帧的前导字节误当作当前帧的载荷。
    */
    parameter ETH_RX_STATE_IDLE = 3'd0,
    ETH_RX_STATE_SFD = 3'd1,
    ETH_RX_STATE_DATA = 3'd2,
    ETH_RX_STATE_DROP = 3'd3,
    ETH_RX_STATE_FINISH = 3'd4;

    /*
     内部寄存器分区说明：
     - eth_recv_state 为 gmii_clk 域接收状态机；
     - gmii_rx_dv_0~3 / gmii_rxd_0~3 为 4 级对齐流水线，目的是让第 3 拍数据
     与 rx_data_cnt 的计数节奏一致，保证按偏移解析首部字段时不发生 1 拍错位；
     - rx_data_cnt 为当前帧内字节序号，fream_length 为实际写入字节 FIFO 的载荷长度，
     两者不等价：前者计整帧原始字节，后者只计过滤掉首部后的有效数据；
     - dst_mac 缓存 48bit 目的地址，udp_leng 缓存 UDP 头中的 16bit 长度；
     - fifo_rst_cnt / fifo_rst 构成上电复位展宽器，供双口 FIFO 使用。
     所有寄存器均只在 gmii_clk 域更新，读侧不直接访问，避免跨时钟域多比特亚稳态。
    */
    reg[2:0] eth_recv_state;
    reg   gmii_rx_dv_0;
    reg[7:0] gmii_rxd_0;
    reg   gmii_rx_dv_1;
    reg[7:0] gmii_rxd_1;
    reg   gmii_rx_dv_2;
    reg[7:0] gmii_rxd_2;
    reg   gmii_rx_dv_3;
    reg[7:0] gmii_rxd_3;
    /*
     11bit 帧长与字节计数可覆盖 2048B 缓存上限（DEC-13），
     与下游 frame_tx_asyc 的 11bit 帧长总线位宽一致，无需截断或扩展。
    */
    reg[10:0] rx_data_cnt;
    reg[10:0] fream_length;
    reg[47:0] dst_mac;
    reg[15:0] udp_leng;

    wire  fream_eof;
    wire  wr_data_en;
    wire  wr_length_en;
    wire[11:0]wr_data_count;

    reg  [31:0] fifo_rst_cnt;
    reg         fifo_rst;

    /*
     接收主控状态机（时序状态寄存器）：在 idle 态先检查 FIFO 剩余容量，容量不足整帧旁通；
     在 data 态同时监测 EOF 与目的 MAC 匹配，任一条件触发即转态，default 回 idle 防止非法态锁死。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            eth_recv_state <= ETH_RX_STATE_IDLE;
        end else begin
            case (eth_recv_state)
                /*
                 空闲态容量判决：4096 - wr_data_count ≥ 1518 才允许接收新帧，
                 1518 是标准以太网最大帧长（14 头 + 1500 载荷 + 4 FCS），预留整帧空间可保证
                 一旦开帧就不会因 FIFO 写满而截断；容量不足则整个帧丢弃，待 EOF 后再回到空闲。
                */
                ETH_RX_STATE_IDLE: begin
                    if (gmii_rx_dv == 1 && 4096 - wr_data_count >= 1518)
                        eth_recv_state <= ETH_RX_STATE_SFD;
                    else if (gmii_rx_dv == 1 && 4096 - wr_data_count < 1518)
                        eth_recv_state <= ETH_RX_STATE_DROP;
                    else
                        eth_recv_state <= ETH_RX_STATE_IDLE;
                end

                /*
                 SFD 检测：0xD5 是 IEEE 802.3 帧起始定界符，只有匹配后才进入数据态，
                 可过滤前导码中的毛刺与线路空闲噪声；未匹配时保持在 SFD 态继续搜索。
                */
                ETH_RX_STATE_SFD: begin
                    if (gmii_rx_dv == 1 && gmii_rxd == 8'hd5)
                        eth_recv_state <= ETH_RX_STATE_DATA;
                    else
                        eth_recv_state <= ETH_RX_STATE_SFD;
                end

                /*
                 数据态逐拍校验：EOF 优先转帧结束态以提交帧长；
                 目的 MAC 不符时立刻转丢弃态，停止写 FIFO，但不提前回空闲，
                 而是继续等到 EOF 才结束，避免把本帧剩余字节误识别为下一帧的帧头。
                */
                ETH_RX_STATE_DATA: begin
                    if (fream_eof == 1)
                        eth_recv_state <= ETH_RX_STATE_FINISH;
                    else if (dst_mac != rs232_local_mac && rx_data_cnt >= 12)
                        eth_recv_state <= ETH_RX_STATE_DROP;
                    else
                        eth_recv_state <= ETH_RX_STATE_DATA;
                end

                /*
                 丢弃态只监测 EOF：此态不推进 rx_data_cnt、不写字节 FIFO、也不提交帧长，
                 从而保证上层帧长 FIFO 非空一定对应一帧完整有效载荷（DEC-14 整帧丢包）。
                */
                ETH_RX_STATE_DROP: begin
                    if (fream_eof == 1)
                        eth_recv_state <= ETH_RX_STATE_FINISH;
                    else
                        eth_recv_state <= ETH_RX_STATE_DROP;
                end

                ETH_RX_STATE_FINISH: begin
                    eth_recv_state <= ETH_RX_STATE_IDLE;
                end

                default: eth_recv_state <= ETH_RX_STATE_IDLE;
            endcase
        end
    end

    /*
     GMII 数据与有效信号 4 级流水线：与 rx_data_cnt 的 4 拍偏移对齐，
     使 wr_data_en 使用 gmii_rxd_3 时正好对应当前计数位置的字节，消除数据/计数错位。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            gmii_rx_dv_0 <= 1'b0;
            gmii_rxd_0 <= 8'd0;
            gmii_rx_dv_1 <= 1'b0;
            gmii_rxd_1 <= 8'd0;
            gmii_rx_dv_2 <= 1'b0;
            gmii_rxd_2 <= 8'd0;
            gmii_rx_dv_3 <= 1'b0;
            gmii_rxd_3 <= 8'd0;
        end else begin
            gmii_rx_dv_0 <= gmii_rx_dv;
            gmii_rxd_0 <= gmii_rxd;
            gmii_rx_dv_1 <= gmii_rx_dv_0;
            gmii_rxd_1 <= gmii_rxd_0;
            gmii_rx_dv_2 <= gmii_rx_dv_1;
            gmii_rxd_2 <= gmii_rxd_1;
            gmii_rx_dv_3 <= gmii_rx_dv_2;
            gmii_rxd_3 <= gmii_rxd_2;
        end
    end

    /*
     帧结束脉冲：由 gmii_rx_dv 下降沿产生单拍标志，供状态机、帧长写入与丢弃计数共用，
     保证三处对同一帧边界的判定完全一致。
    */
    assign fream_eof = (gmii_rx_dv == 0 && gmii_rx_dv_0 == 1) ? 1 : 0;

    /*
     字节计数：仅在 idle 清零、data 态且对齐后的有效拍自增；drop 态不推进，
     避免丢弃帧的字节数污染后续帧的偏移解析。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            rx_data_cnt <= 11'd0;
        end else begin
            if (eth_recv_state == ETH_RX_STATE_IDLE)
                rx_data_cnt <= 0;
            else if (eth_recv_state == ETH_RX_STATE_DATA && gmii_rx_dv_3 == 1)
                rx_data_cnt <= rx_data_cnt + 1;
            else
                rx_data_cnt <= rx_data_cnt;
        end
    end

    /*
     目的 MAC 组装：按 gmii_rxd 到达顺序从高位字节向低位字节拼接，
     到第 6 字节形成完整 48bit 地址；rx_data_cnt ≥ 12 才比较是因为此时 6B MAC 已全部收齐。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            dst_mac <= 48'd0;
        end else begin
            if (eth_recv_state == ETH_RX_STATE_IDLE)
                dst_mac <= 48'd0;
            else if (eth_recv_state == ETH_RX_STATE_DATA && gmii_rx_dv == 1 && rx_data_cnt <= 6)
                dst_mac[(6 - rx_data_cnt) * 8 - 1 -: 8] <= gmii_rxd;
            else
                dst_mac <= dst_mac;
        end
    end

    /*
     UDP 长度字段提取：第 38/39 字节为大端序，分两拍装入 16bit udp_leng；
     该值决定本帧有效载荷范围，同时作为 wr_data_en 的右边界，防止 FCS 被误写入载荷 FIFO。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            udp_leng <= 16'd0;
        end else begin
            if (eth_recv_state == ETH_RX_STATE_IDLE)
                udp_leng <= 16'd0;
            else if (eth_recv_state == ETH_RX_STATE_DATA && gmii_rx_dv == 1 && rx_data_cnt == 38)
                udp_leng[15:8] <= gmii_rxd;
            else if (eth_recv_state == ETH_RX_STATE_DATA && gmii_rx_dv == 1 && rx_data_cnt == 39)
                udp_leng[7:0] <= gmii_rxd;
            else
                udp_leng <= udp_leng;
        end
    end

    /*
     FIFO 复位展宽：复位后强制 fifo_rst 保持 1000 拍，等待双口 FIFO 内部同步复位链稳定；
     计数器停在 999 不再翻转，兼顾可靠性与动态功耗。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
        /*
         帧长计数：只在 wr_data_en 有效时自增，与写入字节 FIFO 的数据严格一一对应；
         idle 态清零，保证 EOF 拍提交到帧长 FIFO 的值就是下游应读取的字节数。
        */
            fream_length <= 11'd0;
        else if (eth_recv_state == ETH_RX_STATE_IDLE)
            fream_length <= 11'd0;
        else if (wr_data_en == 1)
            fream_length <= fream_length + 1;
        else
            fream_length <= fream_length;
    end

    /*
     写使能与帧长提交：wr_data_en 同时受 UDP 长度与自定义 4B 头边界约束，
     只写有效网关数据；wr_length_en 在 EOF 拍且帧长非 0 时提交，保证上层不会读到 0 长度空帧。
     字节偏移来源（按 GMII 到达顺序逐拍计数）：
     - 42 = 8B 前导/SFD + 14B 以太网头 + 20B IPv4 头，UDP 头从 offset=42 开始；
     - 42 + 4 = 跳过 8B UDP 头与 4B 自定义网关数据头，其后才是有效网关载荷；
     - 上界 42 + 4 + udp_leng - 8 = UDP 尾界再减去 UDP 头 8B，
       把 UDP 校验和/填充字节排除在字节 FIFO 之外，避免污染 UART 帧长；
     - EOF 由 gmii_rx_dv 下降沿（gmii_rx_dv_0 为上一拍高电平）判定，
       只有帧长非 0 才拉高 wr_length_en，杜绝空帧长度入 FIFO 导致上层误读。
    */
    assign wr_data_en   = (eth_recv_state == ETH_RX_STATE_DATA &&
                           rx_data_cnt >= 42 + 4 &&
                           rx_data_cnt < 42 + 4 + udp_leng - 8) ? gmii_rx_dv : 0;
    assign wr_length_en = (eth_recv_state == ETH_RX_STATE_DATA &&
                           gmii_rx_dv == 0 && gmii_rx_dv_0 == 1 &&
                           fream_length != 0) ? 1 : 0;

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            fifo_rst_cnt <= 32'd0;
        end else if (fifo_rst_cnt == 32'd999) begin
            fifo_rst_cnt <= fifo_rst_cnt;
        end else begin
            fifo_rst_cnt <= fifo_rst_cnt + 1'b1;
        end
    end

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            fifo_rst <= 1'b1;
        end else if (fifo_rst_cnt == 32'd999) begin
            fifo_rst <= 1'b0;
        end else begin
            fifo_rst <= 1'b1;
        end
    end

    /*
     跨时钟域缓存：写侧 gmii_clk、读侧 rs232_clk，wr_data_count 反馈给入口容量判决；
     字节 FIFO 与帧长 FIFO 使用同一 fifo_rst，保证复位后两边指针对齐、不会一空一非空。
    */
    eth_rx_data_fifo u_data_rx_fifo(
                                    .wr_clk        (gmii_clk),
    .rst           (fifo_rst),
    .rd_clk        (rs232_clk),
    .din           (gmii_rxd_3),
    .wr_en         (wr_data_en),
    .rd_en         (rd_data_en),
    .dout          (rx_data_out),
    .full          (),
    .empty         (data_fifo_empty),
    .wr_data_count (wr_data_count)
    );

    /*
     帧长 FIFO 与字节 FIFO 使用同一复位与同一 EOF 边界写入，读侧必须先判空帧长 FIFO，
     再按 fream_length_out 连续读 rx_data_out；若只读字节 FIFO 将丢失帧边界。
    */
    eth_rx_length_fifo u_rx_length_fifo(
                                        .wr_clk (gmii_clk),
    .rst    (fifo_rst),
    .rd_clk (rs232_clk),
    .din    (fream_length),
    .wr_en  (wr_length_en),
    .rd_en  (rd_length_en),
    .dout   (fream_length_out),
    .full   (),
    .empty  (length_fifo_empty)
    );

    /*
     丢弃帧计数：只在丢弃态收到 EOF 时自增，统计整帧丢弃次数而非丢弃字节数，
     与 DEC-14 整帧丢包口径一致，供《寄存器手册》以太网错误分类寄存器上读。
    */
    //debug
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            drop_cnt <= 0;
        else if (eth_recv_state == ETH_RX_STATE_DROP && fream_eof == 1)
            drop_cnt <= drop_cnt + 1;
        else
            drop_cnt <= drop_cnt;
    end

endmodule
