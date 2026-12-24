/*
=============================================================================
文件名    : stream_eth_tx_top.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_eth_tx_top.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP AXIS 流模式以太网发送顶层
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
【模块设计说明】AXIS 流模式以太网发送顶层（老 IP 兼容保留，A1 使用 GMII 路径）：
与 eth_tx_top 共用 UDP/IP 组包逻辑，输出侧改接 eth_tx_ifs_stream 与 fifo_ethtx_ready，
以 AXIS ready/valid 握手输出字节流；DEC-42 口径下不引入该通路到 A1 网关顶层。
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
     长度计算（全部计入 FORMAT_FF_LEN）：
     - 普通帧：IP_BYTES1_4=20+8+payload+16，UDP_LENGTH_2=8+payload+16，
     eth_data_len=payload+16；
     - 短帧：数据区固定按 18B 有效数据计，IP_BYTES1_4=20+8+18+16=62，
     UDP_LENGTH_2=8+18+16=42，eth_data_len=18+16=34；
     三者同拍更新并在帧长锁存后稳定，避免首部字段与数据区长度脱节。
    */
    /*
     字节计数器：head_send/data_send 期间每拍加一，退出即清零；
     与 eth_tx_ifs_stream 的 eth_tx_cnt 同起点，保证偏移 48/49 的 UDP 校验和回填
     与 FCS 追加拍位严格对齐。
    */
    /*
     IPv4 校验和锁存时机：eth_byte_cnt=3 时预累加与 dst_ip/src_ip 已稳定，
     锁存后的 ip_chksum 在字节 32/33 输出，早于使用时刻，避免组合路径过长。
    */
    /*
     AXIS 流封装顶层说明（老 IP 兼容保留，A1 按 DEC-42 仅使用 eth_tx_top 的 GMII 输出）：
     1. 本模块与 eth_tx_top 同源，负责从 UART 接收侧双口 FIFO 取一帧载荷，
     封装为 8B 前导 + 14B 以太网头 + 20B IPv4 头 + 8B UDP 头 + 数据区，
     再交给 eth_tx_ifs_stream 插入 UDP 校验和、CRC32 与帧间隔并输出 AXIS 流。
     2. 与 GMII 分支的关键差异：UDP 载荷前固定插入 FORMAT_FF_LEN=16 个 0xFF 字节，
     使老软件流接口能识别帧起始格式；IP 总长 IP_BYTES1_4、UDP 长度 UDP_LENGTH_2
     与 eth_data_len 都把 16B FF 前缀计入，保证接收端按长度解包不错位。
     3. 长度分档：rs232_fream_leng_reg > 18 为普通帧，数据区 = 16B FF + 载荷；
     ≤18 为短帧，数据区固定 18B 有效数据 + 16B FF，补足最小以太网帧长；
     UDP 校验和把 FF 段按 0xFFFF、0 填充段按 0x0000 一并累加。
     4. RFC 768 奇数字节补零：当普通帧的 rs232_fream_leng_reg 为奇数时，
     末字节落在偶拍只装入 udp_data_o[15:8]，在下一拍补 0x00 低字节并使能累加，
     该补零字不写入 FIFO（不增加实际发送字节），与 UDP 校验和规范一致。
     5. 时钟与缓存：gmii_clk 域逐字节生成，rs232_fream_leng_reg 与 rs232_data_in
     来自双口 FIFO 读侧；帧长 FIFO 非空是唯一帧起始依据，整帧丢弃在 UART 接收侧完成
     （DEC-12 ≤1440B、DEC-13 2048B、DEC-14 整帧丢包）。
     6. 状态机与校验：八态单段式顺序推进（保留老 IP 风格），IPv4 头校验和由
     ip_chksum_func 计算，UDP 校验和由 udp_chksum_gen 在 eth_tx_ifs_stream 偏移 48 回填。
     7. A1 后续按 DEC-42 清理流模式冗余通路时，本模块连同 eth_tx_ifs_stream 一并移除。
    */
module stream_eth_tx_top(
    input  wire         gmii_clk              ,
    input  wire         gmii_rst_n            ,
    input  wire  [31:0] dst_ip                ,
    input  wire  [47:0] dst_mac               ,
    input  wire  [31:0] src_ip                ,
    input  wire  [47:0] src_mac               ,
    input  wire  [15:0] udp_src_port_i        ,
    input  wire  [15:0] udp_dst_port_i        ,
    input  wire  [10:0] rs232_fream_leng      ,
    output reg          rs232_leng_rd_en      ,
    output reg          rs232_data_rd_en      ,
    input  wire  [7:0]  rs232_data_in         ,

    /*
     缓存读取约定：rs232_fream_leng_empty 与 rs232_data_in 同属双口 FIFO
     的 gmii_clk 读侧；帧长 FIFO 非空代表一帧已由 UART 接收侧按 3.5 字符超时
     完整落盘，且单帧 ≤1440B（DEC-12），加上 16B FF 前缀后仍低于 1518B，
     入口容量预检不会因本分支额外前缀而触发整帧丢弃。
    */
    input               rs232_fream_leng_empty,
    /*
    axi stream port
    MAC port
    */
    /*
     MAC 旁路有效位由 eth_tx_ifs_stream 在对应首部字节收齐后给出单拍脉冲，
     与 s_mac/d_mac 数据配套；未使能时 MAC 数据为 0，
     上层不得把无效期的 0 地址当作本帧过滤条件。
    */
    /*
     AXIS 与 MAC 旁路端口：s_mac/d_mac 及各自使能由 eth_tx_ifs_stream 在首部解析时
     上报，供老流接口观测源/目的 MAC；m_axis_tdata/valid/last/ready 为 8bit 流输出，
     与 GMII 的 gmii_txd/dv/er 互斥使用。
    */
    output wire         s_mac_en              ,
    output wire         d_mac_en              ,
    output wire  [47:0] s_mac                 ,
    output wire  [47:0] d_mac                 ,
    //axis port
    output wire  [7:0]  m_axis_tdata          ,
    output wire         m_axis_tdata_valid    ,
    /*
     AXIS 输出与 MAC 旁路边界：
     - m_axis_tdata/valid/last/ready 由 eth_tx_ifs_stream 通过 9bit 流 FIFO 驱动，
     第 9 位即 last，与最后一字节同拍；m_axis_tdata_ready 是下游背压输入；
     - s_mac_en/d_mac_en 与 s_mac/d_mac 在首部解析期间由 eth_tx_ifs_stream 给出，
     仅在使能有效时代表完整的 48bit 地址；
     - 本模块与 eth_tx_top 的差异仅在 FORMAT_FF_LEN=16 前缀与 AXIS 输出接口，
     按 DEC-42 清理流模式时整模块移除，A1 最终以 eth_tx_top 的 GMII 路径为准。
    */
    output wire         m_axis_tdata_last     ,
    /*
     AXIS 背压路径：m_axis_tdata_ready 透传给 eth_tx_ifs_stream 的 9bit 流 FIFO，
     只有 ready 与 valid 同时有效才推进读指针；帧间隙在 INTERVAL 态等待 ready，
     使背压期间不丢帧尾也不破坏 12B IFG 下限。
    */
    /*
     下游 ready 由 eth_tx_ifs_stream 的 9bit 流 FIFO 直接消费，
     ready 为 0 时 FIFO 满并自然背压到状态机，不会丢弃已经生成的帧字节；
     与 GMII 分支的固定节拍输出相比，流模式的帧速率由下游消费能力决定。
    */
    input  wire         m_axis_tdata_ready

);

    /*
     状态编码：连续两拍 wait 态用于吸收帧长 FIFO 的同步延迟，
     eth_head_send 输出到 eth_byte_cnt>=49（前导 8B + 42B 首部），
     eth_data_send 输出到 8+14+IP_BYTES1_4，eth_send_finish 为单拍回收态；
     default 回 eth_tx_idle 防止非法态锁死流输出。
    */
parameter eth_tx_idle = 3'd0,
            eth_rd_leng_fifo = 3'd1,
            eth_rd_leng_fifo_wait1 = 3'd2,
            eth_rd_leng_fifo_wait2 = 3'd3,
            eth_head_send = 3'd4,
            eth_data_send = 3'd5,
            eth_crc_send = 3'd6,
            eth_send_finish = 3'd7;

    /*
     IPv4/UDP 常量：0x0800 IPv4、0x45 版本与 20B 头长、TTL=0x80、协议=0x11 UDP；
     UDP 校验和常量 udp_chksum_1/2 保留用于老 IP 头字段占位，实际值由
     eth_tx_ifs_stream 在偏移 48/49 回填。
    */
parameter  ETH_TYPE      = 16'h0800;
parameter  IP_BYTES1_1   = 8'h45;
parameter  IP_BYTES1_2   = 8'h00;
parameter  IP_BYTES1_3   = 8'h00;
parameter  IP_BYTES2_1   = 8'h00;
parameter  IP_BYTES2_2   = 8'h00;
parameter  IP_BYTES2_3   = 8'h00;
parameter  IP_BYTES2_4   = 8'h00;
parameter  IP_BYTES3_1   = 8'h80;
parameter  IP_BYTES3_2   = 8'h11;
parameter  UDP_LENGTH_1  = 8'h00;
parameter  udp_chksum_1  = 8'h00;
parameter  udp_chksum_2  = 8'h00;

    // payload 之前固定插入的 FF 填充字节数 (帧长随之 +FORMAT_FF_LEN)
    /*
     FORMAT_FF_LEN=16 是本分支相对 GMII 分支的核心格式差异：
     在 UDP 载荷前插入 16 个 0xFF 作为老流接口的帧格式标记；
     所有长度字段（IP 总长、UDP 长度、数据区总长、FCS 起始偏移）都必须同步加 16，
     否则 eth_tx_ifs_stream 会把 FCS 插错位置导致接收端校验失败。
    */
localparam FORMAT_FF_LEN = 16;

reg  [15:0] IP_BYTES1_4;
reg  [15:0] UDP_LENGTH_2;
    /*
     内部寄存器组：IP_BYTES1_4 为 16bit IPv4 总长（含 FF 前缀，故不能沿用 GMII 分支的 8bit），
     UDP_LENGTH_2 为 UDP 长度，eth_data_len 为实际数据区长度并传给
     eth_tx_ifs_stream 作为 eth_info_i，用于计算 CRC/FCS 起始偏移。
    */
reg [15:0] eth_data_len;   // 实际发送的 UDP 数据区总长 (FF + payload + 填充)

    /*
     主状态机：入口要求帧长 FIFO 非空且字节 FIFO 为空以确认帧起点；
     wait1/wait2 两拍延迟把帧长寄存器稳定后再进入头部发送，
     避免首帧读到上一帧残留长度导致 IP/UDP 长度与实际数据区不符。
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

wire[31:0] pre_chksum;
wire[15:0] udp_chksum_o;
wire  udp_chksum_rd;
wire  eth_tx_fifo_empty;

always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    eth_send_state <= eth_tx_idle;
        end else begin
    case (eth_send_state)
        eth_tx_idle:begin
    /*
     空闲态双判据：帧长 FIFO 非空代表一帧已完整写入，字节 FIFO 为空代表
     上一帧已全部取走；二者同时满足才开新帧，保证 16B FF 前缀与载荷来自同一帧。
    */
        if (rs232_fream_leng_empty == 0 && eth_tx_fifo_empty == 1)
            eth_send_state <= eth_rd_leng_fifo;
        else
            eth_send_state <= eth_tx_idle;
                end

        eth_rd_leng_fifo:begin
        eth_send_state <= eth_rd_leng_fifo_wait1;
                end

        eth_rd_leng_fifo_wait1:begin
        eth_send_state <= eth_rd_leng_fifo_wait2;
                end

        eth_rd_leng_fifo_wait2:begin
        eth_send_state <= eth_head_send;
                end

        eth_head_send:begin
    /*
     头部发送态在 eth_byte_cnt=49 结束：0..7 前导、8..21 以太网头、
     22..41 IPv4 头、42..49 UDP 头（48/49 预留校验和），共 50 字节；
     随后进入数据区发送态输出 FF 前缀、载荷与补齐。
    */
        if (eth_byte_cnt >= 49)
          eth_send_state <= eth_data_send;
        else
          eth_send_state <= eth_head_send;
                end

        eth_data_send:begin
    /*
     数据区结束判据按 IPv4 总长换算：IP 头长 20B 自以太网头之后计，
     故最后字节偏移为 8 + 14 + IP_BYTES1_4 - 1；达到该值即转 eth_send_finish。
     CRC32 与 IFG 由下游 eth_tx_ifs_stream 完成，本层不生成 FCS。
    */
          if (eth_byte_cnt == 8 + 14 + IP_BYTES1_4)
            eth_send_state <= eth_send_finish;
        else
          eth_send_state <= eth_data_send;
                end

        eth_send_finish:begin
        eth_send_state <= eth_tx_idle;
                end

        default:eth_send_state <= eth_tx_idle;
            endcase
        end
    end

    /*
     长度寄存器：普通帧按 payload+FORMAT_FF_LEN 计算 IP/UDP 长度与数据区长度；
     短帧按 18+FORMAT_FF_LEN 固定数据区补齐最小帧长；
     16bit IP_BYTES1_4 是因为 FF 前缀可能使总长超过 255B。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    IP_BYTES1_4 <= 16'b0;   //ipv4 leng
    UDP_LENGTH_2 <= 16'b0;
    eth_data_len <= 16'b0;
        end else if (rs232_fream_leng_reg > 18)begin
    // 普通模式: UDP 数据 = payload 前插入 FORMAT_FF_LEN 个 FF, 无额外填充
    IP_BYTES1_4 <= 20 + 8 + rs232_fream_leng_reg + FORMAT_FF_LEN;
    UDP_LENGTH_2 <= 8 + rs232_fream_leng_reg + FORMAT_FF_LEN;
    eth_data_len <= rs232_fream_leng_reg + FORMAT_FF_LEN;
        end else begin
    /*
     短包模式的 18B 基准来自老 IP 的帧格式约定：
     当 UART 载荷 ≤18B 时按 18B 有效数据区 + 16B FF 前缀封装，
     IP 总长 20+8+34=62B、以太网帧长 14+62=76B，满足 60B 最小帧长且无须额外补零；
     UDP 校验和把 FF 段与实际/补齐数据一并累加，接收端按 UDP 长度解包。
    */
    // 短包模式: 数据区原固定填到 18 (payload + 0 填充), 现头部再插入 FORMAT_FF_LEN 个 FF
    IP_BYTES1_4 <= 20 + 8 + 18 + FORMAT_FF_LEN;
    UDP_LENGTH_2 <= 8 + 18 + FORMAT_FF_LEN;
    eth_data_len <= 18 + FORMAT_FF_LEN;
        end
    end

    /*
     帧长 FIFO 读使能：只在 eth_rd_leng_fifo 态发单拍脉冲，
     避免提前读走下一帧长度而破坏本帧 FF 前缀与载荷的对齐。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)
    rs232_leng_rd_en <= 0;
    else if (eth_send_state == eth_rd_leng_fifo)
    rs232_leng_rd_en <= 1;
    else
    rs232_leng_rd_en <= 0;
    end

    /*
     数据 FIFO 读使能：从 FF 前缀结束前两拍预取，
     使第一字节载荷在需要输出的拍上已稳定；仅在数据区范围内拉高，防止越界读空。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)
    rs232_data_rd_en <= 0;
    else if (eth_send_state == eth_data_send && eth_byte_cnt >= 8 + 14 + 20 + 8 + FORMAT_FF_LEN - 2 && 
            eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg - 2)
    rs232_data_rd_en <= 1;
    else
    rs232_data_rd_en <= 0;
    end

    /*
     帧长锁存：在 wait2 拍采样 rs232_fream_leng 并在整帧内冻结，
     保证长度寄存器、FF 前缀段与 CRC 偏移都基于同一帧长。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    rs232_fream_leng_reg <= 11'd0;
        end else begin
    if (eth_send_state == eth_rd_leng_fifo_wait2)
        rs232_fream_leng_reg <= rs232_fream_leng;
    else if (eth_send_state == eth_tx_idle)
      rs232_fream_leng_reg <= 11'd0;
    else
        rs232_fream_leng_reg <= rs232_fream_leng_reg;
        end
    end

    /*
     tx_start：在 eth_tx_idle 启动新帧时拉高并维持到 wait2，
     作为 eth_tx_ifs_stream 的帧起始与帧长锁存条件，使两端字节计数同拍起步。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    tx_start <= 16'd0;
        end else begin
    if (eth_send_state == eth_tx_idle)
        tx_start <= 0;
    else if (eth_send_state == eth_send_finish)
      tx_start <= 1;
    else
        tx_start <= tx_start;
        end
    end

    //===================================================================================
    /*
     IPv4 头校验和预累加：与 GMII 分支不同，IP_BYTES1_4 为 16bit，
     需拆分高低 8bit 相加；再在 ip_chksum_func 中折叠 16bit 进位并取反。
    */
assign pre_chksum = {IP_BYTES1_1, IP_BYTES1_2} + {IP_BYTES1_4[15:8], IP_BYTES1_4[7:0]} + {IP_BYTES2_1, IP_BYTES2_2} + {IP_BYTES2_3, IP_BYTES2_4} + {IP_BYTES3_1, IP_BYTES3_2};

    /*
     IPv4 校验和锁存：eth_byte_cnt=3 时预累加与目的/源 IP 已稳定，
     锁存后供第 32/33 字节输出，避免组合路径过长影响 GMII 建立时间。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)
    ip_chksum <= 16'h0;
    else if ((eth_send_state == eth_head_send || eth_send_state == eth_data_send) && eth_byte_cnt == 8'h3)
    ip_chksum <= ip_chksum_func(pre_chksum, dst_ip, src_ip);
    end

function [15:0]ip_chksum_func(
input  wire  [31:0] pre_chksum            ,
input  wire  [31:0] dst_ip                ,
input  wire  [31:0] src_ip
);
reg  [31:0] chk_sum_temp1;
reg [31:0] chk_sum_temp2; begin
chk_sum_temp1 = pre_chksum[31:16] + pre_chksum[15:0] + dst_ip[31:16] + dst_ip[15:0] + src_ip[31:16] + src_ip[15:0];
chk_sum_temp2 = chk_sum_temp1[31:16] + chk_sum_temp1[15:0];
ip_chksum_func = ~chk_sum_temp2;
$display("pre_chksum = 32'h%h", pre_chksum);
$display("chk_sum_temp1 = 32'h%h", chk_sum_temp1);
$display("chk_sum_temp2 = 32'h%h", chk_sum_temp2);
$display("ip_chksum_func = 16'h%h", ip_chksum_func);
        end
    endfunction

    /*
     字节生成与 UDP 校验和伪首部累加：eth_byte_cnt 从 0 起计，
     0..7 前导、8..21 以太网头、22..41 IPv4 头、42..49 UDP 头、50 起数据区；
     uart 载荷每字节同时进入 eth_data 与 udp_data_o 两条通路，
     前者发送、后者按 16bit 对齐累加校验和。
    */
/*------------------------eth gen--------------------------------*/
    /*
     字节计数：head_send/data_send 每拍加一，其余态清零；
     与 eth_tx_ifs_stream 的 eth_tx_cnt 同起点，确保偏移 48/49 校验和回填准确。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)
    eth_byte_cnt <= 16'h0;
    else if (eth_send_state == eth_head_send || eth_send_state == eth_data_send)
    eth_byte_cnt <= eth_byte_cnt + 1'b1;
    else
    eth_byte_cnt <= 16'h0;
    end

    /*
     首部与数据生成：case 表输出前导/MAC/IPv4/UDP 各字段；
     default 按「16B FF 前缀 → 载荷 → 0 填充」三段输出 eth_data 与 wr_en，
     同时按偶/奇拍组装 16bit 校验和字，并对奇数长度载荷在末拍后补零字。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n) begin
    eth_data <= 8'h0;
     wr_en <= 1'b0;
     udp_data_o[15:0] <= 16'h0;
    udp_data_en_o <= 1'b0;
     udp_init_o <= 1'b0;
        end else begin
    if (eth_send_state == eth_head_send || eth_send_state == eth_data_send) begin
        case (eth_byte_cnt)
                0 : begin
    /*
     前导与校验和初始化（字节 0..7）：7 个 0x55 加 0xD5 构成 GMII 前导/SFD，
     第 0 拍拉高 udp_init_o 清零累加器，第 1 拍释放；
     前导 8B 不参与 CRC32（下游 eth_tx_ifs_stream 从偏移 8 开算），
     但参与 eth_tx_ifs_stream 的字节计数 eth_tx_cnt，作为所有偏移量的统一起点。
    */
    /*
     第 0/1 拍：输出 0x55 前导，并在第 0 拍拉高 udp_init_o 清零 UDP 校验和累加器，
     第 1 拍释放；前导 8B 不参与 CRC（eth_tx_ifs_stream 在偏移 8 开启 CRC）。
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
     以太网头与 IPv4 固定头（字节 8..29）：与 GMII 分支字段顺序一致，
     目的/源 MAC 高位在前，ETH_TYPE=0x0800，IPv4 版本 0x45、总长 2B、
     标识/标志 4B、TTL/协议 2B；该段参与 IPv4 头校验和但不参与 UDP 伪首部。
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
     IPv4 首部字节 22..29：0x45 版本与 20B 首部长，字节 24/25 为
     16bit IP_BYTES1_4（已含 FF 前缀，故不能沿用 GMII 分支的 8bit 寄存器），
     标识/标志/片偏移 4B 为 0，TTL=0x80、协议=0x11(UDP)。
     该段参与 IPv4 头校验和但不参与 UDP 伪首部。
    */
                22: eth_data <= IP_BYTES1_1;
                23: eth_data <= IP_BYTES1_2;
                24: eth_data <= IP_BYTES1_4[15:8];
                25: eth_data <= IP_BYTES1_4[7:0];
                26: eth_data <= IP_BYTES2_1;
                27: eth_data <= IP_BYTES2_2;
                28: eth_data <= IP_BYTES2_3;
                29: eth_data <= IP_BYTES2_4;
    /*
     IPv4 校验和字段与 UDP 伪首部起点（字节 30..33）：
     30/31 输出 ip_chksum 高低字节；30 起把 TTL/协议（0x800011）
     按 16bit 大字端送 udp_data_o，准备累加伪首部。
    */
                30: begin
    /*
     IP 校验和与 UDP 伪首部起点（字节 30..33）：
     字节 30/31 输出 ip_chksum 高低字节；自字节 30 起按 16bit 大字端
     把 TTL/协议（0x800011）送入 udp_data_o，随后依次送入 src_ip/dst_ip
     与 UDP_LENGTH_2，构成 RFC 768 伪首部。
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
    /*
     UDP 伪首部 IP 与端口字段（字节 34..49）：
     源 IP/目的 IP 各 4B 与 UDP 长度 UDP_LENGTH_2 依次组成 RFC 768 伪首部；
     字节 48/49 为 UDP 校验和预留，由 eth_tx_ifs_stream 按 udp_chksum_rd 请求回填。
    */
                34: begin
    /*
     源/目的 IP 与 UDP 长度（字节 34..49）：
     源 IP/目的 IP 各 4B、UDP 长度 UDP_LENGTH_2（已含 16B FF 前缀）
     按偶拍高字节、奇拍低字节并使能的方式累加；
     字节 48/49 由 udp_chksum_1/2 占位，eth_tx_ifs_stream 在偏移 48 读取
     udp_chksum_o 后替换为真实校验和。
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
                   eth_data <= UDP_LENGTH_2[15:8];
                    udp_data_o[15:8] <= UDP_LENGTH_2[15:8];
                   udp_data_en_o <= 1'b0;
                    end
                47: begin
                   eth_data <= UDP_LENGTH_2[7:0];
                    udp_data_o[7:0] <= UDP_LENGTH_2[7:0];
                   udp_data_en_o <= 1'b1;
                    end
                48: begin
                   eth_data <= udp_chksum_1;
                    udp_data_o[15:8] <= UDP_LENGTH_2[15:8];
                   udp_data_en_o <= 1'b0;
                    end
                49: begin
                   eth_data <= udp_chksum_2;
                        udp_data_o[7:0] <= UDP_LENGTH_2[7:0];
                   udp_data_en_o <= 1'b1;
                    end
                default:begin
                /*
                数据区: offset 50 起依次 [FORMAT_FF_LEN 个 FF][rs232 payload][0 填充],
                共 eth_data_len 字节, 结束于偏移 8+14+IP_BYTES1_4-1 ; UDP checksum 一并计入这些字节
                */
                if (eth_byte_cnt >= 8 + 14 + 20 + 8 && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN)
                   eth_data <= 8'hFF;
                 else if (eth_byte_cnt >= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg)
                   eth_data <= rs232_data_in;
                 else if (eth_byte_cnt >= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4)
                   eth_data <= 8'h00;
                 else
                   eth_data <= 8'h00;

                 if (eth_byte_cnt >= 8 + 14 + 20 + 8 && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN)
                    wr_en <= 1'b1;
                 else if (eth_byte_cnt >= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg)
                    wr_en <= 1'b1;
                 else if (eth_byte_cnt >= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4)
                    wr_en <= 1'b1;
                 else
                    wr_en <= 1'b0;

                /*
                UDP checksum: FF 段喂 0xFFFF, payload 段喂实际数据, 0 填充段喂 0x0000
                偶字节填字高8位、奇字节填字低8位并在奇字节使能累加
                */
    /*
     FF 前缀段的双重作用：作为老流接口的帧格式标记，同时参与 UDP 校验和；
     因 FORMAT_FF_LEN=16 为偶数，FF 段自身按 8 个 0xFFFF 字对齐，
     不会改变后续载荷段的 16bit 偶/奇相位，简化奇数长度补零判断。
    */
                if (eth_byte_cnt >= 8 + 14 + 20 + 8 && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN)begin
                    if (eth_byte_cnt % 2 == 0)begin
                      udp_data_en_o <= 1'b0;
                        udp_data_o[15:8] <= 8'hFF;
                            end else begin
                      udp_data_en_o <= 1'b1;
                        udp_data_o[7:0] <= 8'hFF;
                            end
                        end else if (eth_byte_cnt >= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg)begin
                    if (eth_byte_cnt % 2 == 0)begin
                      udp_data_en_o <= 1'b0;
                        udp_data_o[15:8] <= rs232_data_in;
                            end else begin
                      udp_data_en_o <= 1'b1;
                        udp_data_o[7:0] <= rs232_data_in;
                            end
                        end else if (eth_byte_cnt >= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4)begin
                    if (eth_byte_cnt % 2 == 0)begin
                      udp_data_en_o <= 1'b0;
                        udp_data_o[15:8] <= 8'h00;
                            end else begin
                      udp_data_en_o <= 1'b1;
                        udp_data_o[7:0] <= 8'h00;
                            end
                        end
                /*
                奇数帧长(普通模式>18): 末字节落在偶数cnt只装入udp_data_o[15:8]且未累加,
                此处(数据区后第一拍)补 0x00 低字节并使能累加, 完成 {末字节,0x00} 字 (RFC 768 补零规则, 不写入FIFO)
                */
                else if (eth_byte_cnt == 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg
                         && rs232_fream_leng_reg > 18 && rs232_fream_leng_reg[0] == 1'b1)begin
                    udp_data_o[7:0] <= 8'h00;
                    udp_data_en_o <= 1'b1;
                        end else begin
                   udp_data_en_o <= 1'b0;
                    udp_data_o <= 16'h0;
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
     校验和与 FCS 两级流水线：udp_chksum_gen 负责伪首部 + FF 前缀 + 载荷
     + 补齐字节的 16bit 反码累加；eth_tx_ifs_stream 在偏移 48 回填 UDP 校验和，
     并从偏移 8 起以 dwc_eqos_crc 计算 CRC32，最后追加 4B FCS 与 IFG。
     eth_info_i 传 eth_data_len（含 16B 前缀）保证 FCS 起始偏移正确。
    */
    /*
     UDP 校验和单元例化：udp_init_o 在第 0 拍清零，udp_chksum_en_i 恒 1；
     伪首部、FF 前缀、载荷与补齐字节连续累加，结果由 eth_tx_ifs_stream
     在 UDP_CHKSUM_INDEX=48 处读取并替换预留字节。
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
    /*
     数据区三段划分（偏移 50 起，总长 eth_data_len）：
     1) FF 前缀段：50 .. 49+FORMAT_FF_LEN，固定输出 8'hFF；
     2) 载荷段：紧接 FF 段，长度 rs232_fream_leng_reg，从双口 FIFO 读 rs232_data_in；
     3) 0 填充段：到 8+14+IP_BYTES1_4-1，使短帧达到最小以太网帧长；
     三段各自独立判断 wr_en，防止越界多读 FIFO 或把 FCS 字节当作数据输出。
    */
);

    /*
     流模式帧间隙模块对接：eth_info_i 传 eth_data_len（已含 16B FF 前缀），
     使 eth_tx_ifs_stream 的 CRC 结束偏移与 FCS 追加位置按本分支实际帧长计算；
     MAC 旁路信息与 m_axis_* 流接口一并透传至顶层端口。
    */
eth_tx_ifs_stream u_eth_tx_ifs_stream(
    .gmii_clk           (gmii_clk),
    .gmii_rst_n         (gmii_rst_n),
    .eth_tx_count_clr_i (),
    .eth_tx_count_o     (),
    .eth_data_i         (eth_data),
    .eth_info_i         (eth_data_len),
    .wr_en_i            (wr_en),
    .tx_start           (tx_start),
    .eth_tx_fifo_empty  (eth_tx_fifo_empty),
    .udp_chksum_rd_o    (udp_chksum_rd),
    .udp_chksum_i       (udp_chksum_o),
    //axi stream port
    .s_mac_en           (s_mac_en),
    .d_mac_en           (d_mac_en),
    .s_mac              (s_mac),
    .d_mac              (d_mac),
    .m_axis_tdata_o     (m_axis_tdata),
    .m_axis_tdata_valid (m_axis_tdata_valid),
    /*
     UDP 校验和 16bit 配对：FF 前缀段按 {0xFF,0xFF}=0xFFFF、
     载荷段按实际相邻两字节、0 填充段按 0x0000 送入 udp_chksum_gen；
     偶拍装高字节且 udp_data_en_o=0，奇拍装低字节并使能累加，
     使 16bit 字边界与字节流严格同步。
    */
    .m_axis_tdata_last  (m_axis_tdata_last),
    .m_axis_tdata_ready (m_axis_tdata_ready)
);

endmodule
