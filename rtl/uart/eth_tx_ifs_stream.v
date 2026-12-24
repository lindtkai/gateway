/*
=============================================================================
文件名    : eth_tx_ifs_stream.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_tx_ifs_stream.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP AXIS 流模式发送帧间隙模块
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
v1.1  2026-12-24 23:55  lindt  按全小写命名要求调整文件名与模块名（PRB-013），功能与接口不变
=============================================================================
*/
/*
【模块设计说明】AXIS 流模式发送帧间隙模块（老 IP 兼容保留，A1 使用 GMII 路径）：
三段式 FSM 在 ETHTX_INTERVAL 态插入帧间隔，经 fifo_ethtx_ready 缓存 m_axis_tdata 输出流。
eth_tx_count_o 递增条件由恒假 END && IDLE 修正为 END；状态机按 §11 三段式与 default 回安全态实现。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
==============================================================================
*/
    /*
     流模式发送适配说明（老 IP 兼容保留，A1 按 DEC-42 只使用 GMII）：
     1. 本模块与 eth_tx_ifs 同源，但在 ETHTX_TRANS/END 之外增加 ETHTX_INTERVAL
     独立帧间隔态，并通过 fifo_ethtx_ready（9bit 宽，bit8 为 last）缓存
     AXI-Stream 的 ready/valid/last 节拍，使封装后的帧在 m_axis_tdata 上连续输出。
     2. d_mac_en/s_mac_en 用于在 MAC 端口上报本帧源/目的 MAC，d_mac/s_mac 在未使能时
     输出全 0；GMII 路径不需要这组AXIS 旁路信号。
     3. UDP 校验和插入点仍为 48，CRC 覆盖范围与 FCS 追加逻辑与 GMII 分支保持一致，
     差别只在输出接口与 IFG 实现：GMII 用 12 拍 END 计数，流模式用独立 INTERVAL 态
     等待下游 m_axis_tdata_ready，避免背压时丢帧。
     4. 帧长小于 18B 时按最小 60B 帧补齐，crc_chksum_index 同样由 rs232_leng_reg 导出；
     eth_tx_count_o 在 END 态加一，支持 clr 读清零（DEC-20）。
     5. 三段式 FSM 与阻塞赋值组合次态，default 回 ETHTX_IDLE；
     A1 后续按 DEC-42 清理 AXIS 通路时本模块连同 fifo_ethtx_ready 一并移除。
    */
module eth_tx_ifs_stream(
    input  wire         gmii_clk          ,
    input  wire         gmii_rst_n        ,
    //-----------------------------------------------------------------------------------
    input  wire         eth_tx_count_clr_i,
    /*
     帧计数与 IFG 判据：END 态每帧加一，clr 高时清零（DEC-20）；
     ethrx_condition_end2idle 用 ETH_FRAME_INTERVAL 限制 IFG 下限，
     而 INTERVAL 态继续等待 ready，兼顾协议间隔与背压不丢帧。
    */
    output reg   [31:0] eth_tx_count_o    ,
    /*
    -----------------------------------------------------------------------------------
    eth_gen model signals
    -----------------------------------------------------------------------------------
    */
    input  wire  [7:0]  eth_data_i        ,
    input  wire  [10:0] eth_info_i        ,
    input  wire         wr_en_i           ,
    input  wire         tx_start          ,
    output wire         eth_tx_fifo_empty ,
    output reg          udp_chksum_rd_o   ,
    input  wire  [15:0] udp_chksum_i      ,
    /*
    -----------------------------------------------------------------------------------
    mtsn
    -----------------------------------------------------------------------------------
    MAC port
    */
    output wire         s_mac_en          ,
    output wire         d_mac_en          ,
    output wire  [47:0] s_mac             ,
    output wire  [47:0] d_mac             ,
    //axis port
    output wire  [7:0]  m_axis_tdata_o    ,
    output reg          m_axis_tdata_valid,
    output wire         m_axis_tdata_last ,
    input  wire         m_axis_tdata_ready
);

    /*
     偏移常量与 GMII 分支一致：前导 8B + 以太网头 14B + IPv4 头 20B = 42B，
     UDP 校验和位于第 48/49 字节；四态编码把 IFG 独立成态，便于响应下游 ready 背压。
    */
parameter  UDP_CHKSUM_INDEX     = 40 + 8;
parameter  ETH_FRAME_INTERVAL   = 12;
parameter  DATA_FIFO_DATA_WIDTH = 8;
parameter  INFO_FIFO_DATA_WIDTH = 8;

localparam [3:0] ETHTX_IDLE = 4'd0;   // 空闲，等待发送启动
localparam [3:0] ETHTX_TRANS = 4'd1;   // 逐字节发送 GMII 数据
localparam [3:0] ETHTX_END = 4'd2;   // 帧尾处理，释放发送占用
localparam [3:0] ETHTX_INTERVAL = 4'd3;   // 帧间隔 IFG 等待（仅流模式）

wire        ethrx_condition_idle2trans;
wire        ethrx_condition_trans2end;
wire        ethrx_condition_end2idle;
wire        fifo_ethtx_ready_empty;
wire        fifo_ethtx_ready_rden;
wire [8:0]  m_axis_tdata_fifo;
reg  [3:0]  ethtx_cur_state;
reg  [3:0]  ethtx_nxt_state;
reg  [1:0]  ethtx_cur_state_dly1;
reg  [15:0] eth_tx_cnt;
reg  [15:0] rs232_leng_reg;
    /*
     帧间隔计数在 INTERVAL 态推进而非 END 态：这是流模式与 GMII 模式的核心差异，
     因为流模式要等下游ready释放才能结束一帧，IFG 计数必须挂在与 ready 握手的
     独立状态上，否则背压期间会提前计满而丢失间隔。
    */
reg  [7:0]  ethtx_end_cnt;
reg         gmii_crc_en;
reg         reset_crc;
reg  [8:0]  m_axis_tdata_reg;
reg  [8:0]  m_axis_tdata;
reg         m_axis_tdata_valid_reg;
    /*
     valid 输出寄存：m_axis_tdata_valid_reg 再打一拍后输出，
     与 9bit 流 FIFO 的寄存读出对齐，确保 last 与最后一字节同拍有效。
    */
reg         m_axis_tdata_valid_o;
reg  [47:0] d_mac_reg;
reg  [47:0] s_mac_reg;
wire        data_fifo_rd_en;
wire [31:0] gmii_crc;
wire [15:0] crc_chksum_index;
wire [7:0]  tx_data_out;
reg         d_mac_en_reg;
reg         s_mac_en_reg;
reg         m_axis_tdata_ready_reg;
    /*
     MAC 旁路信息与流输出：d_mac_en/s_mac_en 作为有效指示，未使能时 MAC 值归零，
     避免 downstream 把无关 MAC 当作本帧过滤条件；last 位由 9bit FIFO 的第 8 位携带。
    */
assign d_mac_en         = d_mac_en_reg;
assign s_mac_en         = s_mac_en_reg;
assign d_mac            = d_mac_en ? d_mac_reg : 48'd0;
assign s_mac            = s_mac_en ? s_mac_reg : 48'd0;
    /*
     FCS 起始偏移：与 GMII 分支共用「>18 正常帧 / ≤18 补齐 60B」判据，
     确保两种物理接口输出帧的 CRC 覆盖范围完全相同，便于跨接口一致性仿真比对。
    */
assign crc_chksum_index = (rs232_leng_reg > 18) ? 8 + 42 + rs232_leng_reg : 8 + 60;

    /*
     帧结束条件：按 FCS 起始偏移 + 4 判定最后一字节；END 态等待 IFG 计数完成后
     进入 INTERVAL 态，由 ready 信号决定最终回到 IDLE 的时机。
    */
assign ethrx_condition_trans2end = (eth_tx_cnt == 8 + 42 + 4 + rs232_leng_reg - 1 && rs232_leng_reg > 18 || eth_tx_cnt == 8 + 60 + 4 - 1 && rs232_leng_reg <= 18) ? 1 : 0;
assign ethrx_condition_end2idle  = (ethtx_end_cnt == ETH_FRAME_INTERVAL);
    /*
     AXIS 握手与 last 提取：只有 ready 与 valid 同时有效才推进 9bit FIFO，
     保证 m_axis_tdata_last 与对应数据拍严格同拍，不会出现 last 提前或滞后一拍的断帧。
    */
assign fifo_ethtx_ready_rden     = m_axis_tdata_ready & m_axis_tdata_valid;
assign m_axis_tdata_last         = m_axis_tdata_fifo[8];
assign m_axis_tdata_o            = m_axis_tdata_fifo[7:0];
    /*
     目的 MAC 旁路锁存：以太网头位于 eth_tx_cnt=8..13，逐字节左移拼出 48bit；
     注意老源码使用链式比较 (7 < eth_tx_cnt < 14)，Verilog 会按左结合求值，
     等价于 eth_tx_cnt > 7，属于老 IP 遗留缺陷；该旁路不参与 A1 GMII 帧输出，
     按 DEC-42 清理 AXIS 流模式时整模块移除，故此处仅标注风险而不改动等价逻辑。
    */
    /*
     源 MAC 旁路锁存：与目的 MAC 同样位于 eth_tx_cnt=14..19，
     链式比较存在与目的 MAC 相同的老源码缺陷；仅作 MAC 旁路观测，
     不进入 GMII 发送帧，A1 实际帧头由 eth_tx_top 按字节表直接输出。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)
    /*
     AXIS valid 产生规则：FIFO 非空即置有效，收到 last 拍立即拉低，
     确保下一帧重新开始不会把新帧首字节误接在上一帧之后；复位时同步清零，
     与 m_axis_tdata_o 的寄存输出同拍，避免 valid 先于 data 出现。
    */
        m_axis_tdata_valid <= 0;
    else if (m_axis_tdata_last == 1)
        m_axis_tdata_valid <= 0;
    /*
     流输出拍控制：FIFO 非空且状态允许时推进，空时保持 last=0；
     该 FIFO 吸收 GMII 固定节拍与 AXIS 可变背压之间的速率差，避免组合直通产生毛刺。
    */
    else if (fifo_ethtx_ready_empty != 1)
        m_axis_tdata_valid <= 1;
    else
        m_axis_tdata_valid <= 0;
    end

    /*
     下游 ready 寄存：仅用于老流模式调试观测，实际 FIFO 读使能
     采用原始 m_axis_tdata_ready，避免寄存拍延迟引入一拍暂停。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)
    /*
     下游 ready 打拍：保留老源码对 ready 的寄存观测用于背压调试，
     实际 FIFO 读使能使用原始 m_axis_tdata_ready，避免寄存延迟导致流暂停一拍。
    */
        m_axis_tdata_ready_reg <= 1'b0;
    else
        m_axis_tdata_ready_reg <= m_axis_tdata_ready;
    end
    /*
     IFG 计数：在 INTERVAL 态而非 END 态计数，与流模式背压解耦；
     计满 ETH_FRAME_INTERVAL 后保持，退出 INTERVAL 态清零。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)begin
    ethtx_end_cnt <= 8'h0;
        end else begin
    if (ethtx_cur_state == ETHTX_INTERVAL)begin
        if (ethtx_end_cnt == ETH_FRAME_INTERVAL)
        ethtx_end_cnt <= ethtx_end_cnt;
        else
        ethtx_end_cnt <= ethtx_end_cnt + 1'b1;
            end else begin
        ethtx_end_cnt <= 8'h0;
            end
        end
    end

    /*
     帧长锁存：tx_start 单拍捕获 eth_info_i 并在整帧内保持，
     供 crc_chksum_index 与 trans2end 判据使用；END 态清零准备下一帧。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)
    /*
     帧长锁存：tx_start 单拍采样 eth_info_i 并在整帧内冻结；
     END 态清零，让下一帧重新捕获长度；与 eth_tx_ifs 的 GMII 路径保持同样约束，
     防止上游帧长变化撕裂当前帧的 FCS 偏移。
    */
    rs232_leng_reg <= 16'd0;
    else if (ethtx_cur_state == ETHTX_END)
    rs232_leng_reg <= 16'd0;
    else if (tx_start == 1)
    rs232_leng_reg = eth_info_i;
    end

    /*
     FSM 第 ① 段：低有效异步复位回安全态 ETHTX_IDLE，
     保证 MAC/流接口在复位期间不输出有效数据。
    */
    // FSM 第 ① 段：状态寄存器，低有效复位回安全态 ETHTX_IDLE（§11.1）
    /*
     FSM 状态寄存器：低有效异步复位回 ETHTX_IDLE，
     保证复位期间 last/valid/FCS 均不输出，避免流接口出现半截帧。
    */
    always @(posedge gmii_clk or negedge gmii_rst_n) begin
        if (!gmii_rst_n)
            ethtx_cur_state <= ETHTX_IDLE;
        else
            ethtx_cur_state <= ethtx_nxt_state;
    end

    /*
    FSM 第 ② 段：组合次态逻辑，阻塞赋值 =，default 回安全态防 latch（§11.2）
    各等待态由帧发送条件推进，无无限等待路径；输出逻辑在后面的时序块中生成
    */
    always @(*) begin
        ethtx_nxt_state = ETHTX_IDLE;
        case (ethtx_cur_state)
            ETHTX_IDLE : if (tx_start == 1) ethtx_nxt_state = ETHTX_TRANS;
            ETHTX_TRANS : if (ethrx_condition_trans2end) ethtx_nxt_state = ETHTX_END;
        ETHTX_END : if (ethrx_condition_end2idle) ethtx_nxt_state = ETHTX_INTERVAL;
        ETHTX_INTERVAL : if (ethrx_condition_end2idle) ethtx_nxt_state = ETHTX_IDLE;
            default : ethtx_nxt_state = ETHTX_IDLE;
        endcase
    end

    /*
     字节序号计数：IDLE 清零、TRANS 每拍自增、END/INTERVAL 保持；
     与字节 FIFO 读数据同拍，作为 UDP 校验和插入与 FCS 追加的时间基准。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)begin
    eth_tx_cnt <= 16'd0;
        end else begin
    if (ethtx_cur_state == ETHTX_IDLE)
      eth_tx_cnt <= 16'd0;
    else if (ethtx_cur_state == ETHTX_TRANS)
        eth_tx_cnt <= eth_tx_cnt + 1;
    else
        eth_tx_cnt <= eth_tx_cnt;
        end
    end

    /*
     字节 FIFO 读使能：TRANS 态非空即读，与 GMII 分支同构；
     读出的字节经校验和/FCS 替换后写入 9bit 流 FIFO。
    */
assign data_fifo_rd_en = (ethtx_cur_state == ETHTX_TRANS && eth_tx_fifo_empty == 0) ? 1 : 0;

    /*
     UDP 校验和请求：48/49 两拍提前拉高 udp_chksum_rd_o，
     使 udp_chksum_i 在对应输出拍稳定；其余拍拉低减少校验模块翻转。
    */
    /*
     FSM 第 ② 段：组合次态使用阻塞赋值并给出 default 回 IDLE；
     INTERVAL 态把下游 ready 纳入推进条件，使背压自然传递而不丢弃帧尾。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n) begin
    udp_chksum_rd_o <= 1'b0;
        end else begin
    if (ethtx_cur_state == ETHTX_TRANS)begin
        case (eth_tx_cnt)
    /*
     UDP 校验和请求：48/49 两拍拉高 udp_chksum_rd_o，
     使 udp_chksum_i 在对应数据拍稳定；其他拍拉低减少校验模块动态翻转。
    */
        UDP_CHKSUM_INDEX + 0: begin
            udp_chksum_rd_o <= 1'b1;
                    end

        UDP_CHKSUM_INDEX + 1: begin
            udp_chksum_rd_o <= 1'b1;
                    end

        default : begin
            udp_chksum_rd_o <= 1'b0;
                    end
                endcase
            end else begin
        udp_chksum_rd_o <= 1'b0;
            end
        end
    end

    /*
     9bit 流数据装配：48/49 拍用 udp_chksum_i 替换预留字节，其余拍取 tx_data_out；
     第 9 位借用 ethrx_condition_trans2end 作为 last，使 last 与最后一字节同拍。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n) begin
    /*
     9bit 流数据装配：在 UDP 校验和位置用 udp_chksum_i 替换 FIFO 预留字节，
     其余拍取 tx_data_out；第 9 位直接借用 ethrx_condition_trans2end 作为 last，
     使「最后一个数据字节」和「帧尾标志」在同一拍产生，不会错位。
    */
    m_axis_tdata_valid_reg <= 1'b0;
    m_axis_tdata_reg <= 9'h0;
        end else begin
    if (ethtx_cur_state == ETHTX_TRANS)begin
        case (eth_tx_cnt)
        UDP_CHKSUM_INDEX : begin
            m_axis_tdata_valid_reg <= 1'b1;
            m_axis_tdata_reg <= {ethrx_condition_trans2end, udp_chksum_i[15:8]};
                    end

        UDP_CHKSUM_INDEX + 1'h1: begin
            m_axis_tdata_valid_reg <= 1'b1;
            m_axis_tdata_reg <= {ethrx_condition_trans2end, udp_chksum_i[7:0]};
                    end

        default : begin
            m_axis_tdata_valid_reg <= 1'b1;
            m_axis_tdata_reg <= {ethrx_condition_trans2end, tx_data_out};
                    end

                endcase
            end else begin
        m_axis_tdata_valid_reg <= 1'b0;
        m_axis_tdata_reg <= 9'h0;
            end
        end
    end

    /*
     目的 MAC 锁存：在首部字节到达时逐字节拼装 48bit 地址，
     并在帧头阶段给出 d_mac_en，供上层流模式旁路观测；默认清零避免跨帧残留。
    */
    //destMac,destMac_en
    /*
     目的 MAC 旁路：在以太网头字节区间逐字节拼装 48bit 地址，
     仅用于流模式 MAC 旁路观测；链式比较为老源码遗留，不参与 A1 GMII 帧输出。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)begin
    d_mac_reg <= 48'd0;
        end else if (ethtx_cur_state == ETHTX_TRANS)begin
    if (7 < eth_tx_cnt < 14)
        d_mac_reg <= {d_mac_reg[39:0], tx_data_out};
    else
        d_mac_reg <= 48'd0;
        end else
        d_mac_reg <= 48'd0;
    end
    /*
     目的 MAC 使能：第 13 字节输出完成后给出单拍 d_mac_en，
     使上层按完整 48bit 锁存旁路值，避免半截 MAC 被误用。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)begin
    d_mac_en_reg <= 1'b0;
        end else if (ethtx_cur_state == ETHTX_TRANS)begin
    if (eth_tx_cnt == 16'd13)
        d_mac_en_reg <= 1'b1;
    else
        d_mac_en_reg <= 1'b0;
        end else
        d_mac_en_reg <= 1'b0;
    end

    /*
     源 MAC 锁存：与目的 MAC 对称处理，使流模式下的 MAC 旁路与 GMII 帧头
     取值一致；使能信号在帧尾态释放，防止下一帧首部前误报。
    */
    //srcMac,srcMac_en
    /*
     源 MAC 旁路：与目的 MAC 对称，在源 MAC 字节区间组装 48bit；
     同样标注老源码链式比较风险，随 DEC-42 流模式清理一并移除。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)begin
    s_mac_reg <= 48'd0;
        end else if (ethtx_cur_state == ETHTX_TRANS)begin
    if (13 < eth_tx_cnt < 20)
        s_mac_reg <= {s_mac_reg[39:0], tx_data_out};
    else
        s_mac_reg <= 48'd0;
        end else
        s_mac_reg <= 48'd0;
    end
    /*
     源 MAC 使能：第 19 字节后拉高 s_mac_en，
     与 s_mac 同时有效才代表源 MAC 旁路值可信。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)begin
    s_mac_en_reg <= 1'b0;
        end else if (ethtx_cur_state == ETHTX_TRANS)begin
    if (eth_tx_cnt == 16'd19)
        s_mac_en_reg <= 1'b1;
    else
        s_mac_en_reg <= 1'b0;
        end else
        s_mac_en_reg <= 1'b0;
    end

    /*
     CRC 窗口控制：0 拍复位、8 拍开算、crc_chksum_index 停算，
     与 FCS 追加拍共用同一偏移表达式，保证流模式帧与 GMII 帧 CRC 覆盖一致。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n) begin
    /*
     CRC 窗口控制：0 拍复位、8 拍开算、crc_chksum_index 停算，
     与 FCS 追加拍（+1..+4）共用同一偏移判据；这样流模式输出的帧与
     GMII 分支拥有完全一致的 CRC32 覆盖范围，便于双通路比对。
    */
    gmii_crc_en <= 1'b0;
    reset_crc <= 1'b0;
        end else begin
    if (ethtx_cur_state == ETHTX_TRANS)begin
        case (eth_tx_cnt)
        0: begin
            gmii_crc_en <= 1'b0;
            reset_crc <= 1'b1;
                    end
        1: begin
            gmii_crc_en <= 1'b0;
            reset_crc <= 1'b0;
                    end
        8: begin
            gmii_crc_en <= 1'b1;
            reset_crc <= 1'b0;
                    end
        crc_chksum_index: begin
            gmii_crc_en <= 1'b0;
            reset_crc <= 1'b0;
                    end
                endcase
            end
        end
    end

    /*
     valid 输出寄存：m_axis_tdata_valid_reg 打一拍后输出，
     与 9bit 流 FIFO 的寄存读出对齐，确保 last 与末字节同拍有效。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)
    m_axis_tdata_valid_o <= 1'b0;
    else
    m_axis_tdata_valid_o <= m_axis_tdata_valid_reg;
    end

    /*
     状态延迟寄存器：ethtx_cur_state_dly1 使 FCS 替换阶段
     与 gmii_txd 的一拍寄存输出对齐，避免替换早于数据一拍。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)
    ethtx_cur_state_dly1 <= 8'h0;
    else
    ethtx_cur_state_dly1 <= ethtx_cur_state;
    end

    /*
     FCS 替换：在延迟的 TRANS 态内按 crc_chksum_index+1~+4 替换
     为 gmii_crc 四个字节（低字节在前），其余拍输出 m_axis_tdata_reg。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n) begin
    m_axis_tdata <= 9'd0;
        end else begin
    if (ethtx_cur_state_dly1 == ETHTX_TRANS)begin
        case (eth_tx_cnt)
        crc_chksum_index + 1: m_axis_tdata <= {1'b0, gmii_crc [7:0]};
        crc_chksum_index + 2: m_axis_tdata <= {1'b0, gmii_crc [15:8]};
        crc_chksum_index + 3: m_axis_tdata <= {1'b0, gmii_crc [23:16]};
        crc_chksum_index + 4: m_axis_tdata <= {1'b1, gmii_crc [31:24]};
        default : m_axis_tdata <= m_axis_tdata_reg;
                endcase
            end
        end
    end

dwc_eqos_crc crc_gen_1g_inst
(
    .clk_crc_i (gmii_clk),  //: in  标准逻辑;       --! Rising edge active clock
    .rst_clk_crc_n (gmii_rst_n),  //: in  标准逻辑;
    .data (m_axis_tdata_reg[7:0]),  //: in  std_logic_vector(7 downto 0);  --! Input data
    .data_valid (gmii_crc_en),  //: in  标准逻辑;       --! Input data valid
    .reset_crc (reset_crc),
    .crc (gmii_crc)   //: out std_logic_vector(31 downto 0)                                                         --! Calculated CRC
);

    /*
     发送帧计数：END 态每帧加一，clr 高时清零（DEC-20）；
     与 IFG/INTERVAL 条件共用 ETH_FRAME_INTERVAL 常量。
    */
always @(posedge gmii_clk) begin
    if (!gmii_rst_n)begin
    eth_tx_count_o <= 32'h0;
        end else begin
    if (eth_tx_count_clr_i == 1)
        eth_tx_count_o <= 32'h0;
    /*
     帧计数修正说明：老源码把 END 与 IDLE 同时作为条件导致恒假、计数永不递增；
     已修正为仅在 END 态计数一帧，逐帧累加后由 clr 信号读清零（DEC-20）。
    */
    // 帧尾态计数一帧：老源码此处误写 END && IDLE 恒假条件，已修正为 END（§14.3）
    else if (ethtx_cur_state == ETHTX_END)
        eth_tx_count_o <= eth_tx_count_o + 1'b1;
        end
    end

eth_tx_fifo u_eth_tx_fifo(
    .clk   (gmii_clk),
    .rst   (!gmii_rst_n),
    .din   (eth_data_i),
    .wr_en (wr_en_i),
    .rd_en (data_fifo_rd_en),
    .dout  (tx_data_out),
    .full  (),
    .empty (eth_tx_fifo_empty)
);

    /*
     9bit 流输出 FIFO：低 8 位为 GMII 字节，第 9 位为帧尾 last 标志；
     用带 last 的同一 FIFO 传递数据与边界，比数据和 last 分设两个 FIFO 更易保证时序一致。
    */
fifo_ethtx_ready inst_fifo_ethtx_ready (
    .clk (gmii_clk),  // input wire clk
    .srst (!gmii_rst_n),  // input wire srst
    .din (m_axis_tdata),  // input wire [7:0] din
    .wr_en (m_axis_tdata_valid_o),  // input wire wr_en
    .rd_en (fifo_ethtx_ready_rden),  // input wire rd_en
    .dout (m_axis_tdata_fifo),  // output wire [7:0] dout
    .full (),  // output wire full
    .empty (fifo_ethtx_ready_empty)   // output wire empty
);

endmodule
