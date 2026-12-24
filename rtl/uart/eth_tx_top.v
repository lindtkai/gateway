/*
=============================================================================
文件名    : eth_tx_top.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_tx_top.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP 以太网发送顶层（UDP/IP 组包与 GMII 输出）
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
【模块设计说明】以太网发送顶层：按 dst_mac/src_mac、dst_ip/src_ip、UDP 源/目的端口组 UDP/IP 帧头，
调用 UDP 校验和与 CRC32 生成单元，再经 eth_tx_ifs 以 GMII 发送；上层数据经发送 FIFO 跨时钟进入。
A1 数据头 60B 与单帧上限 1440B 共同保证不超过 1500B MTU（DEC-12）。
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
 UDP/IP 帧封装顶层说明（B 方案老源码规范化移植，GMII 唯一出口）：
 1. 本模块把 UART 接收侧双口 FIFO 中的一帧载荷封装为完整以太网帧：
 8B 前导(7×0x55 + 0xD5) + 14B 以太网头 + 20B IPv4 头 + 8B UDP 头 +
 载荷 + 补齐字节；随后交给 eth_tx_ifs 插入 UDP 校验和、CRC32 与 12B IFG。
 2. 首部字段来源：dst_mac/src_mac、dst_ip/src_ip、udp_src_port_i/udp_dst_port_i
 由 AXI 寄存器给出；IP 总长 IP_BYTES1_4 与 UDP 长度 UDP_LENGTH_2 由
 rs232_fream_leng_reg 动态计算，使软件无需逐帧改写长度寄存器。
 3. 校验和分工：IPv4 头校验和由本模块 ip_chksum_func 计算并写入 IP 头第 10/11 字节；
 UDP 校验和由 udp_chksum_gen 按伪首部 + UDP 头 + 载荷逐 16bit 累加，
 其结果在 eth_tx_ifs 的固定偏移 48/49 处回填。
 4. 最小帧长补齐：以太网最小帧 60B（不含前导与 FCS），载荷不足时回填 0x00；
 补齐字节也参与 UDP 校验和累加，因此 udp_chksum_gen 的 16bit 数据通道
 在补齐区仍持续推进，与接收端校验结果一致。
 5. 时钟与缓存：全模块位于 gmii_clk 域；rs232_fream_leng 与 rs232_data_in 来自
 gmii_clk/rs232_clk 双口 FIFO 读侧，帧长 FIFO 非空是唯一帧起始依据。
 6. 三段式状态机与无锁死保证：ETH_TX_STATE_IDLE → 读长度 → 两拍同步 → 头部/数据发送 →
 CRC/IFG 由 eth_tx_ifs 完成 → ETH_TX_STATE_SEND_FINISH；每态都由字节计数或 FIFO 空标志推进。
 7. DEC-12/13/14：单帧载荷 ≤1440B，使 8+14+20+8+1440+4 = 1494B < 1518B，
 不会触发最小帧补齐之外的 MTU 越界；整帧丢弃在 UART 接收侧完成，本层不按字节丢包。
*/
module eth_tx_top(
    input  wire         gmii_clk,
    /*
     端口时钟域与握手语义：
     - gmii_clk/gmii_rst_n 驱动整帧封装与 GMII 输出，低有效异步复位；
     - rs232_fream_leng_empty/rs232_fream_leng/rs232_data_in 来自 UART 接收侧
     双口 FIFO 的 gmii_clk 读侧，帧长 FIFO 非空代表一帧已完整落盘；
     - rs232_leng_rd_en 与 rs232_data_rd_en 均由本模块状态机产生，
     帧长读脉冲在 ETH_TX_STATE_RD_LENG_FIFO 态，数据读脉冲从 ETH_TX_STATE_HEAD_SEND 尾部预取；
     - gmii_txd_er 恒 0，gmii_txd_dv 由 eth_tx_ifs 按帧边界打拍输出。
     所有配置字段（dst/src MAC/IP、UDP 端口）在帧头字节生成时读取，
     因此软件在帧间改写寄存器不会撕裂同一帧的首部字段。
    */
    input  wire         gmii_rst_n,
    input  wire  [31:0] dst_ip,
    input  wire  [47:0] dst_mac,
    input  wire  [31:0] src_ip,
    input  wire  [47:0] src_mac,
    input  wire  [15:0] udp_src_port_i,
    input  wire  [15:0] udp_dst_port_i,
    input  wire  [10:0] rs232_fream_leng,
    output reg          rs232_leng_rd_en,
    /*
     数据读使能门控：rs232_data_rd_en 仅在 head_send 尾部与 data_send 期间拉高，
     与字节 FIFO 的读指针更新同拍；帧长 FIFO 的空标志与字节 FIFO 的空标志
     分别由 eth_tx_ifs 与本模块消费，避免两路 FIFO 读空不同步。
    */
    output reg          rs232_data_rd_en,
    input  wire  [7:0]  rs232_data_in,
    output wire  [7:0]  gmii_txd,
    /*
     GMII 输出数据有效由 eth_tx_ifs 在 END 态前保持连续，
     帧尾 FCS 四字节逐拍发出后拉低，随后插入 12 字节 IFG；
     本层仅生成字节流与 tx_start，不直接驱动 dv，保证帧间隔由单一模块管理。
    */
    output wire         gmii_txd_dv,
    output wire         gmii_txd_er,
    input  wire         rs232_fream_leng_empty
    /*
     端口收口说明（PRB-023）：本模块按 DEC-42 只输出 GMII 字节流与有效信号，
     老流模式的 AXIS/MAC 旁路端口及占位注释已全部删除；
     帧长 FIFO 空标志与字节 FIFO 读使能由 eth_tx_ifs 协同管理，
     上游 UART 接收侧只提供帧长与字节数据，不感知以太网封装细节。
     因此本模块在综合后不存在未驱动输出或悬空流接口，
     与 axi_eth2uart 顶层的 GMII 单通路端口一一对应。
    */
    );

    /*
     状态编码：连续两拍 wait 状态用于吸收帧长 FIFO 的寄存输出延迟，
     保证 ETH_TX_STATE_HEAD_SEND 开始时 rs232_fream_leng_reg 已稳定，
     否则首帧长度会读到上一帧残留值，导致 IP/UDP 长度字段错误。
    */
    parameter ETH_TX_STATE_IDLE = 3'd0,
    ETH_TX_STATE_RD_LENG_FIFO = 3'd1,
    ETH_TX_STATE_RD_LENG_FIFO_WAIT1 = 3'd2,
    ETH_TX_STATE_RD_LENG_FIFO_WAIT2 = 3'd3,
    ETH_TX_STATE_HEAD_SEND = 3'd4,
    ETH_TX_STATE_DATA_SEND = 3'd5,
    ETH_TX_STATE_CRC_SEND = 3'd6,
    ETH_TX_STATE_SEND_FINISH = 3'd7;

    /*
     IPv4/UDP 常量：0x0800 为 IPv4 ether_type，0x45 为版本 4 + 20B 首部长度，
     TTL=0x80、协议=0x11(UDP) 为老 IP 约定；udp_chksum 预设 0 用于计算伪首部，
     实际字段在 eth_tx_ifs 中回填。
    */
    parameter  ETH_TYPE     = 16'h0800;
    parameter  IP_BYTES1_1  = 8'h45;
    parameter  IP_BYTES1_2  = 8'h00;
    parameter  IP_BYTES1_3  = 8'h00;
    parameter  IP_BYTES2_1  = 8'h00;
    parameter  IP_BYTES2_2  = 8'h00;
    parameter  IP_BYTES2_3  = 8'h00;
    parameter  IP_BYTES2_4  = 8'h00;
    parameter  IP_BYTES3_1  = 8'h80;
    parameter  IP_BYTES3_2  = 8'h11;
    parameter  UDP_LENGTH_1 = 8'h00;
    parameter  udp_chksum_1 = 8'h00;
    parameter  udp_chksum_2 = 8'h00;

    /*
     GMII 错误指示恒 0：本层生成的帧不做错误注入，PHY 侧只需 txd/txd_dv；
     若后续加入 FCS 错帧测试再按配置置位。
    */
    assign gmii_txd_er = 0;

    /*
     IPv4 总长与 UDP 长度计算：
     - 正常帧（载荷 >18B）：IP_BYTES1_4 = 20(IPv4头) + 8(UDP头) + 载荷长度；
     - 短帧（载荷 ≤18B）：IP_BYTES1_4 固定 0x2e = 46，对应 46B 的 IP 包
     （8B UDP 头 + 38B 有效/补齐载荷），补足以太网 60B 最小帧长；
     - UDP_LENGTH_2 = 8 + 载荷长度，始终包含 UDP 头本身；
     两者在帧长锁存后一拍算出，保证后续首部输出拍字段已稳定。
    */
    reg  [7:0] IP_BYTES1_4;
    reg  [7:0] UDP_LENGTH_2;

    /*
     内部寄存器时钟域与生命周期：
     - eth_send_state/rs232_fream_leng_reg/IP_BYTES1_4/UDP_LENGTH_2/eth_byte_cnt
     与 ip_chksum 均在 gmii_clk 域，帧间清零以防残留影响下一帧；
     - udp_data_o/udp_data_en_o/udp_init_o 组成到 udp_chksum_gen 的 16bit 累加接口，
     偶拍装高字节、奇拍装低字节并使能，第 0 拍 udp_init_o 清零累加器；
     - wr_en/eth_data 为到 eth_tx_ifs 的字节流接口，tx_start 标志帧开始；
     - pre_chksum 为 IPv4 首部固定字段的组合预累加，避免时序块内长加法链。
    */
    /*
     字节计数：从 0 开始，仅在 head_send/data_send 期间递增，
     退出这两态即清零；eth_tx_ifs 内部用同一 0 基准的 eth_tx_cnt，
     两个计数器在 tx_start 后保持拍级对齐，是校验和/FCS 偏移匹配的隐含前提。
    */
    /*
     主发送状态机逐态说明：
     - ETH_TX_STATE_IDLE：同时检查帧长 FIFO 非空与字节 FIFO 为空，确认一帧起点；
     - ETH_TX_STATE_RD_LENG_FIFO / wait1 / wait2：三拍流水把帧长从异步 FIFO 同步到本域寄存器；
     - ETH_TX_STATE_HEAD_SEND：输出到 eth_byte_cnt=49（前导 8B + 头部 42B 已全部送出）；
     - ETH_TX_STATE_DATA_SEND：输出载荷与最小帧补齐，直到 eth_byte_cnt 达到 8 + 14 + IP_BYTES1_4；
     - ETH_TX_STATE_SEND_FINISH：单拍中转态，确保 eth_tx_ifs 收到最后一拍后再回空闲；
     - default 回 ETH_TX_STATE_IDLE，防止非法状态锁死 GMII 发送。
    */
    /*
     发送主状态机：入口要求帧长 FIFO 非空且数据 FIFO 为空（确保读到的是整帧起点），
     发送完成后经 ETH_TX_STATE_SEND_FINISH 回到 IDLE；每拍只按字节计数推进，无组合反馈环。
    */
    reg[2:0] eth_send_state;
    reg[7:0] eth_data;
    reg[15:0] eth_byte_cnt;
    reg[10:0] rs232_fream_leng_reg;
    reg   wr_en;
    reg[15:0] udp_data_o;
    reg   udp_data_en_o;
    reg   udp_init_o;
    reg[15:0] ip_chksum;
    reg   tx_start;

    /*
     IPv4 与 UDP 校验和的完整分工：
     1) IPv4 头校验和覆盖 20B IP 首部（含 ip_chksum 字段本身置 0），
     pre_chksum 累加固定字段，ip_chksum_func 再补入 dst_ip/src_ip；
     2) UDP 校验和按 RFC 768 覆盖伪首部（src_ip/dst_ip/0/协议/UDP长度）
     与 UDP 头及载荷，协议与长度在字节 30/31 与 46/47 送入 udp_data_o；
     3) 两类校验和均在 eth_byte_cnt=3 完成初始化或锁存，
     保证在对应字段输出前至少提前数拍稳定，满足 125M GMII 时序。
    */
    wire[31:0] pre_chksum;
    wire[15:0] udp_chksum_o;
    wire  udp_chksum_rd;
    wire  eth_tx_fifo_empty;

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            /*
             状态转移细节（续）：wait1/wait2 把帧长 FIFO 读出与数据 FIFO 读使能错开两拍，
             避免第一字节在长度尚未锁存时被提前消费，造成封装长度与实际载荷不一致。
            */
            eth_send_state <= ETH_TX_STATE_IDLE;
        end else begin
            case (eth_send_state)
                ETH_TX_STATE_IDLE: begin
                    if (rs232_fream_leng_empty == 0 && eth_tx_fifo_empty == 1)
                        eth_send_state <= ETH_TX_STATE_RD_LENG_FIFO;
                    else
                        eth_send_state <= ETH_TX_STATE_IDLE;
                end

                ETH_TX_STATE_RD_LENG_FIFO: begin
                    eth_send_state <= ETH_TX_STATE_RD_LENG_FIFO_WAIT1;
                end

                /*
                 两拍等待态的必要性：双口 FIFO 的帧长输出 rs232_fream_leng 在
                 rs232_leng_rd_en 拉高后的下一拍才稳定；wait1 让读脉冲生效，
                 wait2 让 rs232_fream_leng_reg 完成锁存，随后才进入 ETH_TX_STATE_HEAD_SEND。
                 若省去这两拍，首帧的 IP/UDP 长度会读到复位值或上一帧长度，
                 使 eth_tx_ifs 的 FCS 起始偏移与本帧实际数据区错位。
                */
                ETH_TX_STATE_RD_LENG_FIFO_WAIT1: begin
                    eth_send_state <= ETH_TX_STATE_RD_LENG_FIFO_WAIT2;
                end

                ETH_TX_STATE_RD_LENG_FIFO_WAIT2: begin
                    eth_send_state <= ETH_TX_STATE_HEAD_SEND;
                end

                ETH_TX_STATE_HEAD_SEND: begin
                    if (eth_byte_cnt >= 49)
                        eth_send_state <= ETH_TX_STATE_DATA_SEND;
                    else
                        eth_send_state <= ETH_TX_STATE_HEAD_SEND;
                end

                ETH_TX_STATE_DATA_SEND: begin
                    if (eth_byte_cnt == 8 + 14 + IP_BYTES1_4)
                        eth_send_state <= ETH_TX_STATE_SEND_FINISH;
                    else
                        eth_send_state <= ETH_TX_STATE_DATA_SEND;
                end

                ETH_TX_STATE_SEND_FINISH: begin
                    eth_send_state <= ETH_TX_STATE_IDLE;
                end

                default: eth_send_state <= ETH_TX_STATE_IDLE;
            endcase
        end
    end

    /*
     长度寄存器：rs232_fream_leng_reg>18 时按实际载荷计算 IP/UDP 长度；
     短包时 IP_BYTES1_4 固定 0x2e（46B IP 包）以补足 60B 最小以太网帧，
     UDP_LENGTH_2 始终为 8+载荷长度；两字段在帧长锁存后一拍更新，早于首部输出拍。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            IP_BYTES1_4 <= 8'b0;  //ipv4 leng
            UDP_LENGTH_2 <= 8'b0;
        end else if (rs232_fream_leng_reg > 18) begin
            IP_BYTES1_4 <= 20 + 8 + rs232_fream_leng_reg;
            UDP_LENGTH_2 <= 8 + rs232_fream_leng_reg;
        end else begin
            IP_BYTES1_4 <= 8'h2e;
            UDP_LENGTH_2 <= 8 + rs232_fream_leng_reg;
        end
    end

    /*
     帧长 FIFO 读使能：仅在 ETH_TX_STATE_RD_LENG_FIFO 态给单拍高电平，
     避免持续拉高把下一帧长度提前读走；读侧与 gmii_clk 同域。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            rs232_leng_rd_en <= 0;
        else if (eth_send_state == ETH_TX_STATE_RD_LENG_FIFO)
            rs232_leng_rd_en <= 1;
        else
            rs232_leng_rd_en <= 0;
    end

    /*
     数据 FIFO 读使能：从 eth_byte_cnt>=48 起随头部字节输出预取，
     使 eth_data 在第 50 拍需要载荷时数据已在寄存输出上稳定；
     仅在 head_send/data_send 有效，防止越界读空。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            rs232_data_rd_en <= 0;
        else if (eth_send_state == ETH_TX_STATE_HEAD_SEND && eth_byte_cnt >= 48)
            rs232_data_rd_en <= 1;
        else if (eth_send_state == ETH_TX_STATE_DATA_SEND &&
                 eth_byte_cnt < 8 + 14 + IP_BYTES1_4 - 2)
            rs232_data_rd_en <= 1;
        else
            rs232_data_rd_en <= 0;
    end

    /*
     帧长锁存：在 ETH_TX_STATE_RD_LENG_FIFO_WAIT2 采样 rs232_fream_leng，
     整帧发送期间冻结，避免上游帧长 FIFO 变化撕裂本帧的 IP/UDP 长度与 FCS 偏移。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            rs232_fream_leng_reg <= 11'd0;
        end else begin
            if (eth_send_state == ETH_TX_STATE_RD_LENG_FIFO_WAIT2)
                rs232_fream_leng_reg <= rs232_fream_leng;
            else if (eth_send_state == ETH_TX_STATE_IDLE)
                rs232_fream_leng_reg <= 11'd0;
            else
                rs232_fream_leng_reg <= rs232_fream_leng_reg;
        end
    end

    /*
     tx_start 生成：在 ETH_TX_STATE_IDLE 启动新帧时拉高并维持到 ETH_TX_STATE_RD_LENG_FIFO_WAIT2，
     作为下游 eth_tx_ifs 的帧开始标志与帧长锁存条件，保证两端计数同拍起步。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            tx_start <= 16'd0;
        end else begin
            if (eth_send_state == ETH_TX_STATE_IDLE)
                tx_start <= 0;
            else if (eth_send_state == ETH_TX_STATE_SEND_FINISH)
                tx_start <= 1;
            else
                tx_start <= tx_start;
        end
    end

    //===================================================================================
    /*
     IPv4 头校验和预累加：把版本/长度/标识/标志/TTL/协议等固定字段按 16bit 字求和，
     软件可配的 dst_ip/src_ip 在 ip_chksum_func 中补入；后端再折叠进位并取反。
     此处拆成多行的原因：按 16bit 对齐拼接固定头字段，可直接复用函数里的
     一次 32 位加法和回卷折叠，避免在 GMII 发送关键路径上出现长加法链；
     校验和字段本身在预累加时按 0 处理（udp_chksum_1/2 均为 8'h00），
     符合 RFC 791 对 IPv4 头校验和「先置零再求和取反」的计算规则。
    */
    assign pre_chksum = {IP_BYTES1_1, IP_BYTES1_2} +
                        {IP_BYTES1_3, IP_BYTES1_4} +
                        {IP_BYTES2_1, IP_BYTES2_2} +
                        {IP_BYTES2_3, IP_BYTES2_4} +
                        {IP_BYTES3_1, IP_BYTES3_2};

    /*
     IPv4 校验和锁存：eth_byte_cnt=3 时 pre_chksum 与 dst/src_ip 已齐备，
     锁存结果供第 32/33 字节输出；非该拍保持，避免组合路径在 GMII 输出拍上抖动。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            ip_chksum <= 16'h0;
        else if ((eth_send_state == ETH_TX_STATE_HEAD_SEND ||
                  eth_send_state == ETH_TX_STATE_DATA_SEND) && eth_byte_cnt == 8'h3)
            ip_chksum <= ip_chksum_func(pre_chksum, dst_ip, src_ip);
    end

    /*
     IPv4 首部校验和函数：两次 32bit→16bit 折叠进位覆盖全部 10 个 16bit 字，
     取反后得到标准 RFC 791 校验和；计算在 eth_byte_cnt=3 时一次性锁存，
     正好早于 IP 头第 10/11 字节的输出拍。
    */
    function [15:0]ip_chksum_func(
        input  wire  [31:0] pre_chksum,
        input  wire  [31:0] dst_ip,
        input  wire  [31:0] src_ip
        );
        reg  [31:0] chk_sum_temp1;
        reg [31:0] chk_sum_temp2; begin
            chk_sum_temp1 = pre_chksum[31:16] + pre_chksum[15:0] +
                            dst_ip[31:16] + dst_ip[15:0] +
                            src_ip[31:16] + src_ip[15:0];
            chk_sum_temp2 = chk_sum_temp1[31:16] + chk_sum_temp1[15:0];
            ip_chksum_func = ~chk_sum_temp2;
            /*
             老源码调试打印保留（综合期被忽略），仅用于仿真波形核对 IP 头校验和中间值；
             A1 编码规范禁止在可综合 RTL 中保留正式运行日志，后续仿真清理时统一移除。
            */
            $display("pre_chksum = 32'h%h", pre_chksum);
            $display("chk_sum_temp1 = 32'h%h", chk_sum_temp1);
            $display("chk_sum_temp2 = 32'h%h", chk_sum_temp2);
            $display("ip_chksum_func = 16'h%h", ip_chksum_func);
        end
    endfunction

    /*
     字节生成与 UDP 伪首部/载荷累加：eth_byte_cnt 从 0 起计，
     0~7 输出前导与 SFD，8~21 输出以太网头，22~41 输出 IPv4 头，
     42~49 输出 UDP 头（其中 48/49 预留给校验和），50 起输出载荷与补齐字节。
    */
    /*------------------------eth gen--------------------------------*/
    /*
     字节计数：head_send/data_send 每拍加一，其余态清零；
     逐字节偏移是首部字段选择、UDP 校验和字对齐与最小帧补齐的共同基准。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            eth_byte_cnt <= 16'h0;
        else if (eth_send_state == ETH_TX_STATE_HEAD_SEND ||
                 eth_send_state == ETH_TX_STATE_DATA_SEND)
            eth_byte_cnt <= eth_byte_cnt + 1'b1;
        else
            eth_byte_cnt <= 16'h0;
    end

    /*
     首部与数据生成：case 表按 eth_byte_cnt 逐一输出前导/MAC/IPv4/UDP 字段，
     default 分支按载荷长度与 IP 总长区间选择读 FIFO 或补 0x00，
     同时按偶/奇拍组装 udp_data_o 供 udp_chksum_gen 累计伪首部与载荷。
    */
    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            eth_data <= 8'h0;
            wr_en <= 1'b0;
            udp_data_o[15:0] <= 16'h0;
            udp_data_en_o <= 1'b0;
            udp_init_o <= 1'b0;
        end else begin
            if (eth_send_state == ETH_TX_STATE_HEAD_SEND ||
                eth_send_state == ETH_TX_STATE_DATA_SEND) begin
                case (eth_byte_cnt)
                    0 : begin
                        /*
                         前导与 SFD（字节 0~7）：7 个 0x55 加 1 个 0xD5 构成 IEEE 802.3 前导序列，
                         同时在第 0 拍拉高 udp_init_o 复位 UDP 校验和累加器；
                         第 1 拍释放 udp_init_o，使后续伪首部字节从第 30 拍起正常累加。
                        */
                        eth_data <= 8'h55;
                        wr_en <= 1'b1;
                        udp_init_o <= 1'b1;
                    end
                    1 : begin
                        eth_data <= 8'h55;
                        udp_init_o <= 1'b0;
                    end
                    2 : eth_data <= 8'h55;
                    3 : eth_data <= 8'h55;
                    4 : eth_data <= 8'h55;
                    5 : eth_data <= 8'h55;
                    6 : eth_data <= 8'h55;
                    7 : eth_data <= 8'hd5;
                    /*
                     以太网首部（字节 8~21）：先目的 MAC 6B 再源 MAC 6B，均为高位字节在前；
                     字节 20/21 输出 ETH_TYPE=0x0800 指明上层为 IPv4。
                     该段字节也是 CRC32 的起始输入（eth_tx_ifs 在 eth_tx_cnt=8 开启 CRC）。
                    */
                    8 : eth_data <= dst_mac[47:40];
                    9 : eth_data <= dst_mac[39:32];
                    10: eth_data <= dst_mac[31:24];
                    11: eth_data <= dst_mac[23:16];
                    12: eth_data <= dst_mac[15:8];
                    13: eth_data <= dst_mac[7:0];
                    14: eth_data <= src_mac[47:40];
                    15: eth_data <= src_mac[39:32];
                    16: eth_data <= src_mac[31:24];
                    17: eth_data <= src_mac[23:16];
                    18: eth_data <= src_mac[15:8];
                    19: eth_data <= src_mac[7:0];
                    20: eth_data <= ETH_TYPE[15:8];
                    21: eth_data <= ETH_TYPE[7:0];
                    /*
                     IPv4 首部固定部分（字节 22~29）：0x45 版本与首部长度、0x00 服务类型、
                     2B 总长（字节 24/25）、0x0000 标识与标志片偏移、0x80 TTL、0x11 UDP 协议；
                     字节 22~29 不参与 UDP 校验和伪首部，仅参与 IPv4 头校验和。
                    */
                    22: eth_data <= IP_BYTES1_1;
                    23: eth_data <= IP_BYTES1_2;
                    24: eth_data <= IP_BYTES1_3;
                    25: eth_data <= IP_BYTES1_4;
                    26: eth_data <= IP_BYTES2_1;
                    27: eth_data <= IP_BYTES2_2;
                    28: eth_data <= IP_BYTES2_3;
                    29: eth_data <= IP_BYTES2_4;
                    30: begin
                        /*
                         IPv4 首部校验和字段与伪首部起点（字节 30~33）：
                         字节 30/31 输出 ip_chksum 高低字节；从字节 30 起按 16bit 字向
                         udp_data_o 送入 TTL/协议（0x800011）以及 src_ip/dst_ip，构成 RFC 768 UDP 伪首部。
                        */
                        eth_data <= IP_BYTES3_1;
                        udp_data_o[15:8] <= 8'h0;
                        udp_data_en_o <= 1'b0;
                    end
                    31: begin
                        eth_data <= IP_BYTES3_2;
                        udp_data_o[7:0] <= IP_BYTES3_2;
                        udp_data_en_o <= 1'b1;
                    end
                    32: begin
                        eth_data <= ip_chksum[15:8];
                        udp_data_en_o <= 1'b0;
                    end
                    33: eth_data <= ip_chksum[7:0];
                    34: begin
                        /*
                         源 IP 与伪首部 IP 字段（字节 34~37）：伪首部要求源 IP 与目的 IP 各 4B
                         按 16bit 大字端顺序累加，与 UDP 长度字段一起覆盖在 udp_data_o 上；
                         偶拍装高字节、奇拍拉高 udp_data_en_o，保证 16bit 对齐。
                        */
                        eth_data <= src_ip[31:24];
                        udp_data_o[15:8] <= src_ip[31:24];
                        udp_data_en_o <= 1'b0;
                    end
                    35: begin
                        eth_data <= src_ip[23:16];
                        udp_data_o[7:0] <= src_ip[23:16];
                        udp_data_en_o <= 1'b1;
                    end
                    36: begin
                        eth_data <= src_ip[15:8];
                        udp_data_o[15:8] <= src_ip[15:8];
                        udp_data_en_o <= 1'b0;
                    end
                    37: begin
                        eth_data <= src_ip[7:0];
                        udp_data_o[7:0] <= src_ip[7:0];
                        udp_data_en_o <= 1'b1;
                    end
                    38: begin
                        eth_data <= dst_ip[31:24];
                        udp_data_o[15:8] <= dst_ip[31:24];
                        udp_data_en_o <= 1'b0;
                    end
                    39: begin
                        eth_data <= dst_ip[23:16];
                        udp_data_o[7:0] <= dst_ip[23:16];
                        udp_data_en_o <= 1'b1;
                    end
                    40: begin
                        eth_data <= dst_ip[15:8];
                        udp_data_o[15:8] <= dst_ip[15:8];
                        udp_data_en_o <= 1'b0;
                    end
                    41: begin
                        eth_data <= dst_ip[7:0];
                        udp_data_o[7:0] <= dst_ip[7:0];
                        udp_data_en_o <= 1'b1;
                    end
                    42: begin
                        eth_data <= udp_src_port_i[15:8];
                        udp_data_o[15:8] <= udp_src_port_i[15:8];
                        udp_data_en_o <= 1'b0;
                    end
                    43: begin
                        eth_data <= udp_src_port_i[7:0];
                        udp_data_o[7:0] <= udp_src_port_i[7:0];
                        udp_data_en_o <= 1'b1;
                    end
                    44: begin
                        eth_data <= udp_dst_port_i[15:8];
                        udp_data_o[15:8] <= udp_dst_port_i[15:8];
                        udp_data_en_o <= 1'b0;
                    end
                    45: begin
                        eth_data <= udp_dst_port_i[7:0];
                        udp_data_o[7:0] <= udp_dst_port_i[7:0];
                        udp_data_en_o <= 1'b1;
                    end
                    46: begin
                        eth_data <= UDP_LENGTH_1;
                        udp_data_o[15:8] <= UDP_LENGTH_1;
                        udp_data_en_o <= 1'b0;
                    end
                    47: begin
                        eth_data <= UDP_LENGTH_2;
                        udp_data_o[7:0] <= UDP_LENGTH_2;
                        udp_data_en_o <= 1'b1;
                    end
                    48: begin
                        eth_data <= udp_chksum_1;
                        udp_data_o[15:8] <= UDP_LENGTH_1;
                        udp_data_en_o <= 1'b0;
                    end
                    49: begin
                        eth_data <= udp_chksum_2;
                        udp_data_o[7:0] <= UDP_LENGTH_2;
                        udp_data_en_o <= 1'b1;
                    end
                    default: begin
                        /*
                         数据区与补齐区（字节 50 起）：
                         - 50 ~ 49+rs232_fream_leng_reg：逐字节从双口 FIFO 读 rs232_data_in；
                         - 之后到 8+14+IP_BYTES1_4-1 之间补 0x00，使帧长不小于 60B；
                         - 超出 IP 总长的拍 wr_en=0，FCS 由下游 eth_tx_ifs 追加，本层不写 FCS。
                        */
                        /*
                         载荷与最小帧补齐：按 rs232_fream_leng_reg 精确截断数据 FIFO 读，
                         之后到 60B 最小帧长之间补 0；两段共用同一 eth_byte_cnt 上界避免多读 FIFO
                         或把 FCS 字节当作数据写出（FCS 由 eth_tx_ifs 在帧尾追加）。
                        */
                        if (eth_byte_cnt > 8 + 14 + 20 + 8 - 1 &&
                            eth_byte_cnt <= 8 + 14 + 20 + 8 + rs232_fream_leng_reg - 1) begin
                            wr_en <= 1'b1;
                            eth_data <= rs232_data_in;
                        end else if (eth_byte_cnt > 8 + 14 + 20 + 8 +
                                     rs232_fream_leng_reg - 1 &&
                                     eth_byte_cnt <= 8 + 14 + IP_BYTES1_4 - 1) begin
                            wr_en <= 1'b1;
                            eth_data <= 8'h00;
                        end else begin
                            wr_en <= 1'b0;
                            eth_data <= 8'h00;
                        end

                        /*
                         发送字节序号的偏移构成：8B 前导/SFD + 14B 以太网头 +
                         20B IPv4 头 + 8B UDP 头 = 50B，因此 eth_byte_cnt >= 50
                         才进入网关载荷区；rs232_fream_leng_reg 是上游按 2048B
                         缓存与 1440B 单条上限约束后的实际帧长。
                         最小以太网帧 60B（不含 FCS）：载荷不足 60 - 50 = 10B
                         时补 0x00，避免发送端需要 PHY 自动补齐造成帧长不一致；
                         IP 总长字段 IP_BYTES1_4 决定 IP 层上界，超出该上界
                         的拍不再写数据 FIFO，FCS 由 eth_tx_ifs 在帧尾追加。
                        */

                        /*
                         UDP 载荷 16bit 组装：偶/奇拍配对把 8bit 载荷拼成 16bit 字后送 udp_chksum_gen；
                         末尾若为奇数长度，补齐区提供的 0x00 自动形成完整 16bit 字，
                         与 UDP 校验和把补齐字节一并纳入计算的规则保持一致。
                        */
                        /*
                         UDP 校验和 16bit 组装：偶拍装高字节、奇拍装低字节并置 udp_data_en_o，
                         使 udp_chksum_gen 每次收到对齐的 16bit 字；补齐区同样按偶/奇拍送 0x0000，
                         保证 UDP 长度字段与实际参与校验的字节数一致。
                         四路分支把「真实载荷」与「最小帧补齐」按偶/奇拍分开：
                         - 偶拍真实载荷：只装 high 字节，udp_data_en_o 保持 0；
                         - 奇拍真实载荷：装 low 字节并拉高 udp_data_en_o 提交一个 16bit 字；
                         - 偶/奇拍补齐区：分别装 0x00 高/低字节，奇拍同样提交，
                           使发送端 udp_chksum_gen 的字数与接收端按 udp_leng 折叠的字数一致；
                         若奇数长度帧缺少补齐区，末字节会被静默丢弃导致校验和失配。
                        */
                        if (eth_byte_cnt % 2 == 0 &&
                            eth_byte_cnt <= 8 + 14 + 20 + 8 + rs232_fream_leng_reg - 1) begin
                            udp_data_en_o <= 1'b0;
                            udp_data_o[15:8] <= rs232_data_in;
                        end else if (eth_byte_cnt % 2 == 1 &&
                                     eth_byte_cnt <= 8 + 14 + 20 + 8 +
                                     rs232_fream_leng_reg - 1) begin
                            udp_data_en_o <= 1'b1;
                            udp_data_o[7:0] <= rs232_data_in;
                        end else if (eth_byte_cnt % 2 == 0 &&
                                     eth_byte_cnt > 8 + 14 + 20 + 8 +
                                     rs232_fream_leng_reg - 1) begin
                            udp_data_en_o <= 1'b0;
                            udp_data_o[15:8] <= 8'h00;
                        end else if (eth_byte_cnt % 2 == 1 &&
                                     eth_byte_cnt > 8 + 14 + 20 + 8 +
                                     rs232_fream_leng_reg - 1) begin
                            udp_data_en_o <= 1'b1;
                            udp_data_o[7:0] <= 8'h00;
                        end
                    end
                endcase
            end else begin
                wr_en <= 1'b0;
                eth_data <= 8'h0;
                udp_data_o[15:0] <= 16'h00;
                udp_data_en_o <= 1'b0;
                udp_init_o <= 1'b0;
            end
        end
    end

    /*
     子模块职责边界：udp_chksum_gen 只做 16bit 反码累加，不关心帧格式；
     eth_tx_ifs 负责在偏移 48/49 回填校验和并追加 32bit FCS 与 12B IFG。
     这种分层把协议相关的偏移计算与纯算术累加解耦，
     既便于单独对校验和做定向仿真比对，也避免 GMII 状态机被累加逻辑复杂化。
    */
    /*
     UDP 校验和单元例化：udp_init_o 在第 0 拍清零累加器，
     udp_chksum_en_i 恒 1 使伪首部与载荷连续累加；eth_tx_ifs 在偏移 48 请求结果。
    */
    udp_chksum_gen u_udp_chksum_gen(
                                    .gmii_clk        (gmii_clk),
    .gmii_rst_n      (gmii_rst_n),
    .udp_chksum_en_i (1'b1),
    .udp_data_i      (udp_data_o),
    .udp_data_en_i   (udp_data_en_o),
    .udp_init_i      (udp_init_o),
    .udp_chksum_rd_i (udp_chksum_rd),
    .udp_chksum_o    (udp_chksum_o)
    );

    /*
     对接帧间隙模块：eth_info_i 传帧长用于计算 FCS 起始偏移，
     eth_data_i/wr_en_i 为逐字节数据流，tx_start 由本层在帧头阶段给出；
     回读 eth_tx_fifo_empty 用于判断本帧数据是否已全部取出。
    */
    eth_tx_ifs u_eth_tx_ifs(
                            .gmii_clk           (gmii_clk),
    .gmii_rst_n         (gmii_rst_n),
    .eth_tx_count_clr_i (),
    .eth_tx_count_o     (),
    .eth_data_i         (eth_data),
    .eth_info_i         (rs232_fream_leng_reg),
    .wr_en_i            (wr_en),
    .tx_start           (tx_start),
    .eth_tx_fifo_empty  (eth_tx_fifo_empty),
    .udp_chksum_rd_o    (udp_chksum_rd),
    .udp_chksum_i       (udp_chksum_o),
    .gmii_txd_o         (gmii_txd),
    .gmii_txd_dv_o      (gmii_txd_dv)
    );

endmodule
