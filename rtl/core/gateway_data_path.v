`timescale 1ns / 1ps

/*
=============================================================================
文件名    : gateway_data_path.v
文件说明  : A1 §1.1/§1.2 网关全链路数据通路，串联 8 合 1 至 GMII 封装及 GMII 解包至 1 分 8
功能      : 内部格式 8bit + Sof/Eof/Valid、125M 单时钟、ICB TBL/CNT 对接、统计汇总
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.1
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 A1 流程图全链（CAN 侧按用户要求暂缓，串口链全通）
v1.1  2026-12-25 15:30  lindt  PRB-032：8 组播/单播与中继回转 1→7 复制，按源通道动态选择 UDP 源端口
                               接通 4 项串口错误分类计数至 ICB CNT
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块把 A1 §1.1 发送方向与 §1.2 接收方向的数据通路模块按流程图顺序串联，
2. 全部运行在 clk_core 125M 统一时钟域（DEC-11/DEC-37），内部格式为 8bit 数据 + {sof,eof,valid}。
3. 发送方向（内部→GMII）：8 路串口内部格式 → internal_mux8（§3.4）→ ch_select（§3.5）
4. → internal_mux2（§3.6）→ eth_pkt_encap（§3.7，ICB TBL 查表 + IP/UDP 校验和）
5. → gmii_encap（§3.8，FCS + 前导码 + 2048B 出口缓存）→ gmii_mux2（§3.9）→ P5 网口。
6. 接收方向（GMII→内部）：P5 网口 → gmii_demux2（§3.10，第一次解包：UDP 目的端口）
7. → gmii_to_internal（§3.11，第二次解包：F1/F2 标志，输出目标通道号）
8. → data_demux8（§3.12，第三次解包分发）→ 8 路串口发送格式转换与发送。
9. CAN 侧按用户要求本阶段暂缓，故 8 合 1/2 合 1/GMII 2 合 1 的 CAN 入口与
10. 中继回转出口按 DEC-26 由 rly_mask 驱动 eth_pkt_encap 的目的掩码实现 1→7 同类复制；
11. CAN 侧仍按 DEC-42 暂缓，待重写后直接挂接同一内部格式总线。
13. cnt_aggregator 把全局 12 项与各串口通道 8 项统计及 4 项错误分类增量上报 reg_ctrl.v（DEC-20/37），
12. 使软件读寄存器清零后不会重复累加历史计数值。
=============================================================================
*/
module gateway_data_path (
    input  wire         sys_clk,               // 125M 统一工作时钟
    input  wire         sys_rst_n,             // 核心域低有效复位
    input  wire [1:0]   cfg_gateway_mode,      // 全局互斥模式 1=标准 2=中继
    input  wire [47:0]  cfg_local_mac,         // 本机 48bit MAC
    input  wire [31:0]  cfg_local_ip,          // 全局单一源 IP
    input  wire [127:0] cfg_uart_src_port,     // 8 路串口源端口，每路 16bit
    input  wire [127:0] cfg_can_src_port,      // 8 路 CAN 源端口，每路 16bit
    input  wire [15:0]  cfg_uart_match_mode,   // 8 路匹配模式，DEC-27 软件置一致
    input  wire [127:0] rly_mask,              // 16 行 8bit 中继目的掩码，DEC-26
    input  wire [63:0]  tx_internal_data,      // 8 路串口填包头后内部格式数据
    input  wire [23:0]  tx_internal_ctrl,      // 8 路 {sof,eof,valid} 输入控制
    output wire [7:0]   tx_internal_ready,     // 8 合 1 入口逐路帧边界就绪
    output wire [63:0]  rx_internal_data,      // 1 分 8 输出 8 路内部格式数据
    output wire [23:0]  rx_internal_ctrl,      // 1 分 8 输出 8 路 {sof,eof,valid}
    input  wire [7:0]   rx_internal_ready,     // 8 路串口发送格式转换就绪
    input  wire [255:0] uart_recv_byte_cnt,    // 8 路串口接收字节计数，每路 32bit
    input  wire [255:0] uart_send_byte_cnt,    // 8 路串口发送字节计数，每路 32bit
    input  wire [255:0] uart_rx_fmt_drop_cnt,  // 8 路 §3.15 整帧丢弃计数
    input  wire [255:0] uart_hdr_drop_cnt,     // 8 路填包头丢弃计数
    input  wire [255:0] uart_tx_fmt_drop_cnt,  // 8 路 §3.16 整帧丢弃计数
    input  wire [255:0] uart_parity_err_cnt,   // 8 路奇偶校验错误计数
    input  wire [255:0] uart_frame_err_cnt,    // 8 路帧错误计数
    input  wire [255:0] uart_overrun_err_cnt,  // 8 路溢出错误计数
    input  wire [255:0] uart_break_err_cnt,    // 8 路 Break 检测计数
    input  wire [7:0]   gmii_rxd,              // P5 网口 GMII 接收数据
    input  wire         gmii_rx_dv,            // P5 网口 GMII 接收有效
    input  wire         gmii_rx_er,            // P5 网口 GMII 接收错误
    input  wire         gmii_rx_sof,           // P5 MAC 提供的接收帧首
    input  wire         gmii_rx_eof,           // P5 MAC 提供的接收帧尾
    output wire [7:0]   gmii_txd,              // P5 网口 GMII 发送数据
    output wire         gmii_tx_en,            // P5 网口 GMII 发送有效
    output wire         gmii_tx_er,            // P5 网口 GMII 发送错误
    output wire         tbl_req_valid,         // ICB TBL 查表请求有效
    output wire [6:0]   tbl_req_index,         // ICB TBL 表项编号 0..127
    input  wire [150:0] tbl_rsp_data,          // ICB TBL 151bit 查表响应
    output wire         cnt_event_valid,       // ICB CNT 统计事件有效
    output wire [4:0]   cnt_event_target,      // ICB CNT 目标编号
    output wire [3:0]   cnt_event_id,          // ICB CNT 计数器编号
    output wire [31:0]  cnt_event_value,       // ICB CNT 本拍增量
    output wire [31:0]  dp_tx_frame_cnt,       // §3.9 出口总帧计数，观测用
    output wire [31:0]  dp_rx_frame_cnt,       // §3.10 入口总帧计数，观测用
    output wire [31:0]  dp_drop_cnt            // 全链整帧丢包合计，观测用
    );

    /*
     发送方向（§1.1）内部连线：8 合 1 -> 通道选择 -> 2 合 1 -> 以太网封装 -> GMII 封装 -> GMII 2 合 1。
    */
    wire [7:0]  mux8_data;         // §3.4 串口 8 合 1 输出数据
    wire [2:0]  mux8_ctrl;         // §3.4 输出 {sof,eof,valid}
    wire [7:0]  mux8_full;         // §3.4 8 路入口缓存满标志
    wire [7:0]  mux8_req;          // §3.4 8 路入口有效请求向量
    wire [2:0]  mux8_active_ch;    // §3.4 当前输出源通道号 0..7
    wire [3:0]  mux8_src_idx;      // 当前帧源端口序号 8..15（UART 域）
    wire        chsel_ready0;      // §3.5 标准网关出口下游就绪
    wire        chsel_ready1;      // §3.5 中继回转出口下游就绪
    wire [31:0] mux8_frame_cnt;    // §3.4 输出帧计数
    wire [7:0]  chsel1_data;       // §3.5 标准网关出口数据
    wire [2:0]  chsel1_ctrl;       // §3.5 标准网关出口控制
    wire [7:0]  chsel2_data;       // §3.5 中继回转出口数据
    wire [2:0]  chsel2_ctrl;       // §3.5 中继回转出口控制
    wire        mode_switch;       // 模式切换脉冲
    wire [7:0]  m2_data;           // §3.6 2 合 1 输出数据
    wire [2:0]  m2_ctrl;           // §3.6 2 合 1 输出控制
    wire [3:0]  m2_src_idx;        // §3.6 随帧输出的源端口序号
    wire [1:0]  m2_full;           // §3.6 2 路入口满标志
    wire [31:0] m2_frame_cnt;      // §3.6 出口帧计数
    wire [7:0]  enc_data;          // §3.7 以太网帧数据
    wire [2:0]  enc_ctrl;          // §3.7 以太网帧控制
    wire        enc_ready;         // §3.7 接收新帧就绪
    wire        enc_in_ready;      // §3.7 空闲可接收，多目的复制阻断上游
    wire        enc_out_ready;     // §3.8 逐字节输出就绪
    wire [31:0] enc_frame_cnt;     // §3.7 封装帧计数
    wire [31:0] enc_err_cnt;       // §3.7 非法帧丢弃计数
    wire [7:0]  enc_dst_mask;      // §3.7 目的序号允许发送掩码
    wire [15:0] enc_src_udp_port;  // §3.7 按源通道动态选择的 UDP 源端口
    wire [7:0]  rly_row;           // 当前源端口对应的中继目的掩码行
    wire [7:0]  rly_self_bit;      // 源端口自身位，中继时自动排除
    wire [7:0]  g2m_txd;           // §3.8 GMII 发送数据
    wire        g2m_en;            // §3.8 GMII 发送有效
    wire        g2m_er;            // §3.8 GMII 发送错误
    wire        g2m_sof;           // §3.8 GMII 帧首指示
    wire        g2m_eof;           // §3.8 GMII 帧尾指示
    wire        g2m_ready;         // §3.9 入口 1 逐字节就绪
    wire        g2m_fifo_full;     // §3.8 2048B 出口缓存满标志
    wire [31:0] g2m_frame_cnt;     // §3.8 GMII 帧计数
    wire [1:0]  gm2_full;          // §3.9 2 路入口缓存满标志

    /*
     接收方向（§1.2）内部连线：GMII 1 分 2 -> GMII 转内部格式 -> 1 分 8。
    */
    wire [15:0] dm2_data;            // §3.10 两路 GMII 输出数据
    wire [1:0]  dm2_en;              // §3.10 两路 GMII 输出有效
    wire [1:0]  dm2_sof;             // §3.10 两路 GMII 帧首
    wire [1:0]  dm2_eof;             // §3.10 两路 GMII 帧尾
    wire [1:0]  dm2_full;            // §3.10 两路出口满标志
    wire [31:0] dm2_in_cnt;          // §3.10 入口帧计数
    wire [31:0] dm2_drop0_cnt;       // §3.10 客户口满丢包计数
    wire [31:0] dm2_drop1_cnt;       // §3.10 管理口满丢包计数
    wire [7:0]  m2i_can_data;        // §3.11 CAN 侧还原数据
    wire [2:0]  m2i_can_ctrl;        // §3.11 CAN 侧还原控制
    wire [7:0]  m2i_uart_data;       // §3.11 串口侧还原数据
    wire [2:0]  m2i_uart_ctrl;       // §3.11 串口侧还原控制
    wire [2:0]  m2i_dst_ch;          // §3.11 计算的目标通道号
    wire [31:0] m2i_err_cnt;         // §3.11 帧头非法或溢出计数
    wire [7:0]  d8_full;             // §3.12 8 路出口满标志
    wire [255:0] d8_out_cnt;         // §3.12 8 出口帧计数
    wire [255:0] d8_drop_cnt;        // §3.12 8 出口丢包计数
    wire [255:0] uart_rx_frame_cnt;  // 8 路串口接收帧计数，由 sof 沿统计
    wire [255:0] uart_tx_frame_cnt;  // 8 路串口发送帧计数，由 sof 沿统计
    wire [3455:0] cnt_src_value;     // 108 路统计源值打包总线
    wire [539:0]  cnt_src_target;    // 108 路统计目标打包总线
    wire [431:0]  cnt_src_id;        // 108 路统计编号打包总线

    /*
     逐通道帧计数：以输入内部格式帧的 sof&valid 作为完整帧到达事件，
     与字节计数分开统计，对应《寄存器手册》§八.2 的 RX/TX 帧计数与字节计数（DEC-20）。
    */
    genvar f_i;
    generate
        for (f_i = 0; f_i < 8; f_i = f_i + 1) begin : g_ch_frame_cnt
            reg [31:0] rx_frame_r;
            reg [31:0] tx_frame_r;
            always @(posedge sys_clk or negedge sys_rst_n) begin
                if (!sys_rst_n) begin
                    rx_frame_r <= 32'd0;
                    tx_frame_r <= 32'd0;
                end else begin
                    if (tx_internal_ctrl[f_i*3 + 2] && tx_internal_ctrl[f_i*3]) begin
                        rx_frame_r <= rx_frame_r + 32'd1;
                    end
                    if (rx_internal_ctrl[f_i*3 + 2] && rx_internal_ctrl[f_i*3]) begin
                        tx_frame_r <= tx_frame_r + 32'd1;
                    end
                end
            end
            assign uart_rx_frame_cnt[f_i*32 +: 32] = rx_frame_r;
            assign uart_tx_frame_cnt[f_i*32 +: 32] = tx_frame_r;
        end
    endgenerate

    /*
     全局接收/发送字节计数：按 GMII 有效字节拍累计，对应全局 RX/TX 字节计数（DEC-20）。
    */
    reg [31:0] glob_rx_bytes;
    reg [31:0] glob_tx_bytes;
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            glob_rx_bytes <= 32'd0;
            glob_tx_bytes <= 32'd0;
        end else begin
            if (gmii_rx_dv) glob_rx_bytes <= glob_rx_bytes + 32'd1;
            if (gmii_tx_en) glob_tx_bytes <= glob_tx_bytes + 32'd1;
        end
    end

    /*
     8 合 1 入口请求：由 8 路内部格式 valid 位拼成，避免出现全空仍进入 FRAME 的死锁；
     每路帧边界就绪取反该路缓存满标志，实现 DEC-14 整帧背压。
    */
    assign tx_internal_ready = ~mux8_full;
    assign chsel_ready0 = ~m2_full[1];
    assign chsel_ready1 = ~m2_full[0];
    assign mux8_req = {tx_internal_ctrl[21], tx_internal_ctrl[18],
        tx_internal_ctrl[15], tx_internal_ctrl[12],
        tx_internal_ctrl[9],  tx_internal_ctrl[6],
        tx_internal_ctrl[3],  tx_internal_ctrl[0]};
    internal_mux8 u_uart_mux8 (
        .sys_clk       (sys_clk),           // 125M 统一时钟
        .sys_rst_n     (sys_rst_n),         // 低有效复位
        .data_in       (tx_internal_data),  // 8 路串口内部格式数据
        .ctrl_in       (tx_internal_ctrl),  // 8 路 {sof,eof,valid}
        .req_in        (mux8_req),          // 8 路入口请求
        .ack_out       (),                  // 读应答观测可留空
        .fifo_full     (mux8_full),         // 8 路满标志供整帧背压
        .out_ready     (chsel_ready0),      // 下游通道选择就绪
        .active_ch     (mux8_active_ch),    // 当前源通道供动态源端口
        .data_out      (mux8_data),         // 汇聚输出数据
        .ctrl_out      (mux8_ctrl),         // 汇聚输出控制
        .frame_cnt     (mux8_frame_cnt)     // 输出帧计数
    );

    /*
     通道选择：模式 1 送标准网关出口，模式 2 仅在中继回转路径上输出给回转查表；
     本阶段 CAN 侧暂缓，中继回转出口不接入 P5 发送链，out_2_ready 置 0。
    */
    ch_select u_uart_chsel (
        .sys_clk       (sys_clk),           // 125M 统一时钟
        .sys_rst_n     (sys_rst_n),         // 低有效复位
        .mode          (cfg_gateway_mode),  // 全局互斥模式
        .data_in       (mux8_data),         // §3.4 输出数据
        .ctrl_in       (mux8_ctrl),         // §3.4 输出控制
        .in_ready      (1'b1),              // 上游已由缓存吸收背压
        .data_out_1    (chsel1_data),       // 标准网关出口数据
        .ctrl_out_1    (chsel1_ctrl),       // 标准网关出口控制
        .out_1_ready   (chsel_ready0),      // 标准网关下游就绪
        .data_out_2    (chsel2_data),       // 中继回转出口数据
        .ctrl_out_2    (chsel2_ctrl),       // 中继回转出口控制
        .out_2_ready   (chsel_ready1),      // 中继回转支路送 2 合 1 入口 0
        .mode_switch   (mode_switch)        // 模式切换脉冲
    );

    /*
     2 合 1：入口 0 接中继回转出口，入口 1 接标准网关出口（DEC-26/DEC-42）。
    */
    assign g2m_ready = ~gm2_full[1];
    assign enc_out_ready = g2m_ready && !g2m_fifo_full;
    assign enc_ready     = enc_out_ready && enc_in_ready;
    internal_mux2 u_m2 (
        .sys_clk       (sys_clk),                           // 125M 统一时钟
        .sys_rst_n     (sys_rst_n),                         // 低有效复位
        .data_in       ({chsel2_data, chsel1_data}),        // 入口 0=中继 1=标准网关
        .ctrl_in       ({chsel2_ctrl, chsel1_ctrl}),        // 2 路帧边界控制
        .req_in        ({chsel2_ctrl[0], chsel1_ctrl[0]}),  // 2 路入口请求
        .ack_out       (),                                  // 读应答观测留空
        .fifo_full     (m2_full),                           // 2 路入口满标志
        .src_port_idx_in  ({mux8_src_idx, mux8_src_idx}),   // 2 路同源端口序号
        .out_ready        (enc_ready),                      // §3.7 空闲可接收新帧
        .data_out         (m2_data),                        // 汇聚输出数据
        .ctrl_out         (m2_ctrl),                        // 汇聚输出控制
        .src_port_idx_out (m2_src_idx),                     // 随帧携带源端口序号
        .frame_cnt        (m2_frame_cnt)                    // 出口帧计数
    );

    /*
     源端口动态选择：mux8 轮询仲裁的源通道作为源端口序号 8..15，经 2 合 1 随帧同传，
     保证一帧在 2048B 缓存中排队后仍能取回本通道软件配置的 UDP 源端口号。
     目的掩码：标准网关模式 8'hFF（表项有效决定最多 8 组播/单播），
     中继回转模式取 rly_mask 对应源行并清除自身位（最多 7 个同类目的，DEC-26）。
    */
    assign mux8_src_idx     = {1'b1, mux8_active_ch};
    assign rly_row          = rly_mask[m2_src_idx*8 +: 8];
    assign rly_self_bit     = 8'h01 << m2_src_idx[2:0];
    assign enc_dst_mask     = (cfg_gateway_mode == 2'd1) ? 8'hFF :
        (cfg_gateway_mode == 2'd2) ? (rly_row & ~rly_self_bit) : 8'h00;
    assign enc_src_udp_port = m2_src_idx[3] ?
        cfg_uart_src_port[m2_src_idx[2:0]*16 +: 16] :
        cfg_can_src_port[m2_src_idx[2:0]*16 +: 16];
    eth_pkt_encap u_enc (
        .sys_clk        (sys_clk),           // 125M 统一时钟
        .sys_rst_n      (sys_rst_n),         // 低有效复位
        .data_in        (m2_data),           // §3.6 Payload 内部格式
        .ctrl_in        (m2_ctrl),           // 输入帧边界
        .src_port_idx   (m2_src_idx),        // 随帧动态源端口序号
        .src_udp_port   (enc_src_udp_port),  // 按源端口查配置源 UDP 端口
        .dst_mask       (enc_dst_mask),      // 标准 8 目的/中继 7 目的掩码
        .local_mac      (cfg_local_mac),     // 本机 MAC
        .local_ip       (cfg_local_ip),      // 本机 IP
        .in_ready       (enc_in_ready),      // 复制期间阻断上游
        .out_ready      (enc_out_ready),     // 下游 §3.8 就绪
        .tbl_req_valid  (tbl_req_valid),     // ICB 查表请求
        .tbl_req_index  (tbl_req_index),     // ICB 表项编号
        .tbl_rsp_data   (tbl_rsp_data),      // ICB 查表响应
        .data_out       (enc_data),          // 以太网帧字节
        .ctrl_out       (enc_ctrl),          // 以太网帧边界
        .pkt_cnt        (enc_frame_cnt),     // 封装成功帧数
        .err_cnt        (enc_err_cnt)        // 非法帧丢弃数
    );

    gmii_encap u_g2m (
        .sys_clk        (sys_clk),        // 125M 统一时钟
        .sys_rst_n      (sys_rst_n),      // 低有效复位
        .data_in        (enc_data),       // §3.7 以太网帧字节
        .ctrl_in        (enc_ctrl),       // 输入帧边界
        .gmii_ready     (g2m_ready),      // §3.9 逐字节就绪
        .in_ready       (),               // 本模块内部已做整帧背压
        .fifo_full      (g2m_fifo_full),  // 出口缓存满反压 §3.7
        .gmii_txd       (g2m_txd),        // GMII 数据
        .gmii_tx_en     (g2m_en),         // GMII 有效
        .gmii_tx_er     (g2m_er),         // GMII 错误
        .gmii_sof       (g2m_sof),        // GMII 帧首指示
        .gmii_eof       (g2m_eof),        // GMII 帧尾指示
        .frame_cnt      (g2m_frame_cnt)   // GMII 发送帧计数
    );

    gmii_mux2 u_gm2 (
        .sys_clk        (sys_clk),           // 125M 统一时钟
        .sys_rst_n      (sys_rst_n),         // 低有效复位
        .gmii_data_in   ({8'h00, g2m_txd}),  // 入口 1 接 §3.8 输出
        .gmii_en_in     ({1'b0, g2m_en}),    // 入口 1 有效
        .gmii_sof_in    ({1'b0, g2m_sof}),   // 入口 1 帧首由 §3.8 提供
        .gmii_eof_in    ({1'b0, g2m_eof}),   // 入口 1 帧尾由 §3.8 提供
        .req_in         ({1'b0, g2m_en}),    // 入口 1 请求
        .out_ready      (1'b1),              // P5 网口恒就绪
        .ack_out        (),                  // 读应答留空
        .fifo_full      (gm2_full),          // 2 路入口满标志
        .gmii_txd       (gmii_txd),          // P5 GMII 发送数据
        .gmii_tx_en     (gmii_tx_en),        // P5 GMII 发送有效
        .gmii_tx_er     (gmii_tx_er),        // P5 GMII 发送错误
        .in0_frame_cnt  (),                  // CAN 入口计数留空
        .in1_frame_cnt  (),                  // 串口入口计数留空
        .out_frame_cnt  (dp_tx_frame_cnt)    // 出口总帧计数
    );

    /*
     P5 接收链：第一次解包按 16 个源端口（CAN 0..7 + 串口 8..15）区分客户帧与管理帧。
     管理帧出口本阶段不处理，out_ready[1] 置 0；客户帧送 §3.11 剥头还原内部格式。
    */
    gmii_demux2 u_demux2 (
        .sys_clk        (sys_clk),                                // 125M 统一时钟
        .sys_rst_n      (sys_rst_n),                              // 低有效复位
        .gmii_rxd       (gmii_rxd),                               // P5 GMII 接收字节
        .gmii_rx_dv     (gmii_rx_dv),                             // 接收有效
        .gmii_rx_er     (gmii_rx_er),                             // 接收错误
        .gmii_sof       (gmii_rx_sof),                            // 接收帧首
        .gmii_eof       (gmii_rx_eof),                            // 接收帧尾
        .cfg_src_ports  ({cfg_can_src_port, cfg_uart_src_port}),  // 16 个源端口
        .out_ready      ({1'b0, 1'b1}),                           // 仅客户帧出口就绪
        .gmii_data_out  (dm2_data),                               // 2 路输出数据
        .gmii_en_out    (dm2_en),                                 // 2 路输出有效
        .gmii_sof_out   (dm2_sof),                                // 2 路输出帧首
        .gmii_eof_out   (dm2_eof),                                // 2 路输出帧尾
        .fifo_full      (dm2_full),                               // 2 路出口满标志
        .in_frame_cnt   (dm2_in_cnt),                             // 入口帧计数
        .out0_frame_cnt (),                                       // 客户口帧计数留空
        .out1_frame_cnt (),                                       // 管理口帧计数留空
        .drop0_cnt      (dm2_drop0_cnt),                          // 客户口丢包计数
        .drop1_cnt      (dm2_drop1_cnt)                           // 管理口丢包计数
    );
    assign dp_rx_frame_cnt = dm2_in_cnt;

    gmii_to_internal u_m2i (
        .sys_clk          (sys_clk),                   // 125M 统一时钟
        .sys_rst_n        (sys_rst_n),                 // 低有效复位
        .gmii_rxd         (dm2_data[7:0]),             // 客户帧出口数据
        .gmii_rx_dv       (dm2_en[0]),                 // 客户帧有效
        .gmii_rx_er       (1'b0),                      // GMII 错误已在前级检查
        .gmii_sof         (dm2_sof[0]),                // 客户帧帧首
        .gmii_eof         (dm2_eof[0]),                // 客户帧帧尾
        .decap_mode       (cfg_uart_match_mode[1:0]),  // DEC-27 统一解包方式
        .cfg_uart_src_port(cfg_uart_src_port),         // 方式 1 端口匹配表
        .can_ready        (1'b0),                      // CAN 接收侧暂缓
        .uart_ready       (1'b1),                      // 1 分 8 内部缓存吸收背压
        .can_data_out     (m2i_can_data),              // CAN 侧输出留空
        .can_ctrl_out     (m2i_can_ctrl),              // CAN 侧控制留空
        .uart_data_out    (m2i_uart_data),             // 串口侧内部格式数据
        .uart_ctrl_out    (m2i_uart_ctrl),             // 串口侧帧边界
        .udp_dport        (),                          // UDP 目的端口观测留空
        .hdr_type         (),                          // 数据头标识观测留空
        .dst_ch_idx       (m2i_dst_ch),                // 目标通道号送 1 分 8
        .can_frame_cnt    (),                          // CAN 帧计数留空
        .uart_frame_cnt   (),                          // 串口帧计数留空
        .err_cnt          (m2i_err_cnt)                // 非法帧丢弃计数
    );

    data_demux8 u_demux8 (
        .sys_clk         (sys_clk),            // 125M 统一时钟
        .sys_rst_n       (sys_rst_n),          // 低有效复位
        .data_in         (m2i_uart_data),      // §3.11 串口侧数据
        .ctrl_in         (m2i_uart_ctrl),      // §3.11 串口侧控制
        .dst_ch_idx      (m2i_dst_ch),         // 目标通道号 0..7
        .out_ready       (rx_internal_ready),  // 8 路串口链就绪
        .fifo_full       (d8_full),            // 8 路出口满标志
        .data_out        (rx_internal_data),   // 8 路内部格式输出
        .ctrl_out        (rx_internal_ctrl),   // 8 路帧边界输出
        .in_frame_cnt    (),                   // 入口帧计数观测留空
        .out_frame_cnt   (d8_out_cnt),         // 8 出口帧计数
        .drop_cnt        (d8_drop_cnt)         // 8 出口丢包计数
    );

    /*
     统计源打包：12 项全局计数 + 8 串口通道 x 12 项统计/错误 = 108 项，送 cnt_aggregator。
     全局 FCS/IP/UDP 校验错误计数在 GMII 接收侧暂不逐包校验，本阶段显式填 0；
     长度不符、未知格式与缓存溢出按现有模块计数归类到对应全局寄存器（DEC-20）。
    */
    wire [31:0] d8_drop_sum = d8_drop_cnt[31:0]   + d8_drop_cnt[63:32] +
        d8_drop_cnt[95:64]  + d8_drop_cnt[127:96] + d8_drop_cnt[159:128] +
        d8_drop_cnt[191:160]+ d8_drop_cnt[223:192]+ d8_drop_cnt[255:224];
    genvar s_i;
    generate
        for (s_i = 0; s_i < 108; s_i = s_i + 1) begin : g_cnt_pack
            if (s_i < 12) begin : g_global_src
                assign cnt_src_target[s_i*5 +: 5] = 5'd16;
                assign cnt_src_id[s_i*4 +: 4]     = s_i[3:0];
                if (s_i == 0) assign cnt_src_value[s_i*32 +: 32] = dm2_in_cnt;
                else if (s_i == 1) assign cnt_src_value[s_i*32 +: 32] = dp_tx_frame_cnt;
                else if (s_i == 2) assign cnt_src_value[s_i*32 +: 32] = glob_rx_bytes;
                else if (s_i == 3) assign cnt_src_value[s_i*32 +: 32] = glob_tx_bytes;
                else if (s_i == 4) assign cnt_src_value[s_i*32 +: 32] =
                    dm2_drop0_cnt + dm2_drop1_cnt + m2i_err_cnt + enc_err_cnt + d8_drop_sum;
                else if (s_i == 5) assign cnt_src_value[s_i*32 +: 32] = m2i_err_cnt + enc_err_cnt;
                else if (s_i == 9) assign cnt_src_value[s_i*32 +: 32] = enc_err_cnt;
                else if (s_i == 10) assign cnt_src_value[s_i*32 +: 32] = m2i_err_cnt;
                else if (s_i == 11) assign cnt_src_value[s_i*32 +: 32] = d8_drop_sum;
                else assign cnt_src_value[s_i*32 +: 32] = 32'd0;
            end else begin : g_uart_src
                localparam integer U_CH = (s_i - 12) / 12;
                localparam integer U_ID = (s_i - 12) % 12;
                assign cnt_src_target[s_i*5 +: 5] = 5'd8 + U_CH[4:0];
                assign cnt_src_id[s_i*4 +: 4]     = U_ID[3:0];
                if (U_ID == 0) begin : g_rx_frame
                    assign cnt_src_value[s_i*32 +: 32] = uart_rx_frame_cnt[U_CH*32 +: 32];
                end else if (U_ID == 1) begin : g_rx_bytes
                    assign cnt_src_value[s_i*32 +: 32] = uart_recv_byte_cnt[U_CH*32 +: 32];
                end else if (U_ID == 2) begin : g_tx_frame
                    assign cnt_src_value[s_i*32 +: 32] = uart_tx_frame_cnt[U_CH*32 +: 32];
                end else if (U_ID == 3) begin : g_tx_bytes
                    assign cnt_src_value[s_i*32 +: 32] = uart_send_byte_cnt[U_CH*32 +: 32];
                end else if (U_ID == 4) begin : g_drop
                    assign cnt_src_value[s_i*32 +: 32] =
                        uart_rx_fmt_drop_cnt[U_CH*32 +: 32] +
                        uart_hdr_drop_cnt[U_CH*32 +: 32] +
                        uart_tx_fmt_drop_cnt[U_CH*32 +: 32] +
                        d8_drop_cnt[U_CH*32 +: 32];
                end else if (U_ID == 8) begin : g_parity_err
                    assign cnt_src_value[s_i*32 +: 32] = uart_parity_err_cnt[U_CH*32 +: 32];
                end else if (U_ID == 9) begin : g_frame_err
                    assign cnt_src_value[s_i*32 +: 32] = uart_frame_err_cnt[U_CH*32 +: 32];
                end else if (U_ID == 10) begin : g_overrun_err
                    assign cnt_src_value[s_i*32 +: 32] = uart_overrun_err_cnt[U_CH*32 +: 32];
                end else if (U_ID == 11) begin : g_break_err
                    assign cnt_src_value[s_i*32 +: 32] = uart_break_err_cnt[U_CH*32 +: 32];
                end else begin : g_rsv
                    assign cnt_src_value[s_i*32 +: 32] = 32'd0;
                end
            end
        end
    endgenerate
    assign dp_drop_cnt = dm2_drop0_cnt + dm2_drop1_cnt + m2i_err_cnt + enc_err_cnt + d8_drop_sum;

    cnt_aggregator #(
        .C_SRC_NUM (108)
    ) u_cnt_agg (
        .sys_clk          (sys_clk),           // 125M 统一时钟
        .sys_rst_n        (sys_rst_n),         // 低有效复位
        .src_value        (cnt_src_value),     // 76 路统计源值
        .src_target       (cnt_src_target),    // 76 路目标编号
        .src_id           (cnt_src_id),        // 76 路计数器编号
        .cnt_event_valid  (cnt_event_valid),   // ICB 事件有效
        .cnt_event_target (cnt_event_target),  // ICB 目标编号
        .cnt_event_id     (cnt_event_id),      // ICB 计数器编号
        .cnt_event_value  (cnt_event_value)    // ICB 增量值
    );

endmodule
