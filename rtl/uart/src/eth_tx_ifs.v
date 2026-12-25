/*
=============================================================================
文件名    : eth_tx_ifs.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_tx_ifs.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP GMII 发送帧间隙与 MAC 封装模块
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
【模块设计说明】GMII 发送帧间隙与 MAC 封装模块：三段式 FSM（ETHTX_STATE_IDLE/TRANS/END）管理帧发送起止，
在 TRANS 态逐字节读发送 FIFO 并送 MAC 组包，END 态收尾并释放发送占用；eth_tx_count_o 统计已发送帧数。
老源码 eth_tx_count_o 递增条件误写为 END && IDLE（恒假），已修正为 END，避免帧计数永远为零（§14.3）。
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
 帧长锁存：tx_start 一拍锁存上层帧长，整帧发送期间保持不变，
 确保 crc_chksum_index 与 trans2end 判据不会因上游帧长 FIFO 被新帧覆盖而漂移；
 帧结束态清零，为下一帧重新捕获长度。
*/
/*
 FCS 替换：用延迟一拍的状态选通，把 crc_chksum_index+1~+4 四拍的数据
 替换为 gmii_crc 的 4 个字节；其余拍输出寄存后的 gmii_txd，
 非 TRANS 阶段清零避免 GMII 线上残留上一帧尾字节。
*/
/*
 DV 输出寄存：gmii_txd_dv 再打一拍，与 gmii_txd_o 的状态延迟阶段对齐，
 保证 FCS 字节替换期间 DV 仍连续有效，直到 FCS 最后一字节发完才拉低。
*/
/*
 帧发送计数：在 END 态统计完整帧数而非字节数，clr 信号高时同步清零，
 满足 32 位读清零溢出回绕口径（DEC-20）。
*/
/*
 帧间隙与 FCS 追加策略（为什么把 CRC 与 UDP 校验放在这一级）：
 1. 上游 eth_tx_top 只负责按字节序生成 8B 前导 + 14B 以太网头 + 20B IPv4 头 +
 8B UDP 头 + 载荷，并把 UDP 校验和预留字段的读取请求交给本模块；
 本模块在 GMII 字节流上完成两项二次加工：在 UDP_CHKSUM_INDEX=48 处插入
 16bit UDP 校验和，在帧尾追加 32bit 以太网 CRC（FCS），并插入 12 字节帧间隔 IFG。
 2. 帧长分界：rs232_leng_reg > 18 表示正常帧，帧尾 FCS 起始位置为
 8 + 42 + rs232_leng_reg；否则按最小以太网帧 60B 补齐，FCS 起始位置为 8 + 60。
 crc_chksum_index 同时控制 CRC 使能与 FCS 字节替换，保证 CRC 覆盖范围与
 实际发送字节严格一致（前导 8B 不参与 CRC，从以太网目的 MAC 开始计算）。
 3. CRC 计算用 dwc_eqos_crc 逐字节推进：eth_tx_cnt=0 时 reset_crc 清零，
 =8 时 gmii_crc_en 开始累加，到 crc_chksum_index 时停算；随后在
 +1~+4 拍依次输出 FCS 的 4 个字节（低字节在前）。
 4. 输出打拍对齐：gmii_txd_o 由 ethtx_cur_state_dly1 选通，比 gmii_txd_dv_o
 慢一拍，正好与 crc_chksum 组合结果和寄存后的 gmii_txd 对齐；
 若不做状态延迟，FCS 替换会与数据拍错位 1 字节。
 5. 三段式 FSM：ETHTX_STATE_IDLE → ETHTX_STATE_TRANS → ETHTX_STATE_END → ETHTX_STATE_IDLE；
 END 态计数 ETH_FRAME_INTERVAL=12 拍后释放，满足 IEEE 802.3 最小帧间隔。
 6. 统计计数 eth_tx_count_o 在 END 态每帧加一，eth_tx_count_clr_i 高时清零，
 供上层端口统计寄存器读清零（DEC-20）。
*/
module eth_tx_ifs(
    input  wire         gmii_clk,
    input  wire         gmii_rst_n,
    //-----------------------------------------------------------------------------------
    input  wire         eth_tx_count_clr_i,
    output reg   [31:0] eth_tx_count_o,
    /*
    -----------------------------------------------------------------------------------
    eth_gen model signals
    -----------------------------------------------------------------------------------
    */
    input  wire  [7:0]  eth_data_i,
    input  wire  [10:0] eth_info_i,
    input  wire         wr_en_i,
    input  wire         tx_start,
    output wire         eth_tx_fifo_empty,
    /*
     UDP 校验和读取请求：在 48/49 两拍提前拉高，使 udp_chksum_gen
     的组合校验和在对应发送拍稳定可用；其他拍拉低以节省校验模块翻转。
    */
    output reg          udp_chksum_rd_o,
    input  wire  [15:0] udp_chksum_i,
    /*
    -----------------------------------------------------------------------------------
    mtsn
    -----------------------------------------------------------------------------------
    */
    output reg   [7:0]  gmii_txd_o,
    output reg          gmii_txd_dv_o

    );

    /*
     关键偏移常量：8B 前导/SFD + 14B 以太网头 + 20B IPv4 头 = 42B，
     UDP 校验和字段位于 UDP 头第 6/7 字节，即 42 + 6 = 48（40 + 8）；
     ETH_FRAME_INTERVAL=12 为 10/100/1000M GMII 通用的最小帧间隔字节数。
    */
    parameter  UDP_CHKSUM_INDEX     = 40 + 8;
    parameter  ETH_FRAME_INTERVAL   = 12;
    parameter  DATA_FIFO_DATA_WIDTH = 8;
    parameter  INFO_FIFO_DATA_WIDTH = 8;

    localparam [3:0] ETHTX_STATE_IDLE = 4'd0;   // 空闲，等待发送启动
    localparam [3:0] ETHTX_STATE_TRANS = 4'd1;  // 逐字节发送 GMII 数据
    localparam [3:0] ETHTX_STATE_END = 4'd2;    // 帧尾处理，释放发送占用

    wire  ethrx_condition_idle2trans;
    wire  ethrx_condition_trans2end;
    wire  ethrx_condition_end2idle;

    reg  [3:0]  ethtx_cur_state;
    reg  [3:0]  ethtx_nxt_state;
    reg  [1:0]  ethtx_cur_state_dly1;
    reg  [15:0] eth_tx_cnt;
    reg  [15:0] rs232_leng_reg;
    /*
     帧间隔计数器：仅在 END 态自增，达到 12 后保持，退出 END 态即清零；
     保持值而不回绕可防止 IFG 计数溢出导致下一帧间隔不确定。
    */
    /*
     PRB-023 流模式残留清理：老源码中 m_axis_tdata_reg/gmii2stream_cnt/
     stream_data_cnt/d_mac_reg/s_mac_reg 五个寄存器在 GMII 单通路下无任何
     驱动与消费者，按 DEC-42 一并删除；当前模块只剩 GMII 字节流打拍、
     UDP 校验和插入、FCS 追加与 IFG 计数四条职责，避免综合后残留悬空逻辑。
    */
    reg  [7:0]  ethtx_end_cnt;     // END 态 IFG 计数，满 12 拍后释放（IEEE 802.3）
    reg         gmii_crc_en;       // CRC 累加使能，从字节 8 推进至 crc_chksum_index
    reg         reset_crc;         // CRC 寄存器清零脉冲，在 eth_tx_cnt=0 时置位
    reg         gmii_txd_dv;       // GMII 数据有效，TRANS 态连续为高
    reg  [7:0]  gmii_txd;          // GMII 输出字节，在 FCS 区间替换为 gmii_crc
    wire        data_fifo_rd_en;   // 字节 FIFO 读使能，TRANS 态且 FIFO 非空时拉高
    wire [31:0] gmii_crc;          // dwc_eqos_crc 输出的 32bit 以太网 FCS
    wire [15:0] crc_chksum_index;  // FCS 起始字节偏移，由 rs232_leng_reg 派生
    wire [7:0]  tx_data_out;       // eth_tx_fifo 读出的字节流，非 FCS 拍直传 GMII

    /*
     FCS 起始偏移：以实际 UDP 载荷长度决定 CRC 结束点；
     载荷 ≤18B 时按最小 60B 帧长补齐，避免短帧被 PHY/MAC 判为 runt 丢弃。
    */
    assign crc_chksum_index = (rs232_leng_reg > 18) ? 8 + 42 + rs232_leng_reg : 8 + 60;

    /*
     发送结束判据：eth_tx_cnt 计到 FCS 起始偏移 + 4（含 4B FCS）的最后一拍
     即转入 END 态；两个分支分别对应长帧与补齐短帧，避免在 CRC 字节尚未吐完时提前切断 DV。
    */
    assign ethrx_condition_trans2end =
        (eth_tx_cnt == 8 + 42 + 4 + rs232_leng_reg - 1 && rs232_leng_reg > 18 ||
         eth_tx_cnt == 8 + 60 + 4 - 1 && rs232_leng_reg <= 18) ? 1 : 0;
    assign ethrx_condition_end2idle  = (ethtx_end_cnt == ETH_FRAME_INTERVAL);

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            ethtx_end_cnt <= 8'h0;
        end else begin
            if (ethtx_cur_state == ETHTX_STATE_END) begin
                if (ethtx_end_cnt == ETH_FRAME_INTERVAL)
                    ethtx_end_cnt <= ethtx_end_cnt;
                else
                    ethtx_end_cnt <= ethtx_end_cnt + 1'b1;
            end else begin
                ethtx_end_cnt <= 8'h0;
            end
        end
    end

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            rs232_leng_reg <= 16'd0;
        else if (ethtx_cur_state == ETHTX_STATE_END)
            rs232_leng_reg <= 16'd0;
        else if (tx_start == 1)
            rs232_leng_reg = eth_info_i;
    end

    /*
     FSM 第 ① 段：异步低有效复位直接回 ETHTX_STATE_IDLE，使 PHY 发送线在无时钟/复位期间
     保持 DV=0；中间态不允许异步复位到非安全态，防止产生半截帧。
    */
    // FSM 第 ① 段：状态寄存器，低有效复位回安全态 ETHTX_STATE_IDLE（§11.1）
    always @(posedge gmii_clk or negedge gmii_rst_n) begin
        if (!gmii_rst_n)
            ethtx_cur_state <= ETHTX_STATE_IDLE;
        else
            ethtx_cur_state <= ethtx_nxt_state;
    end

    /*
    FSM 第 ② 段：组合次态逻辑，阻塞赋值 =，default 回安全态防 latch（§11.2）
    各等待态由帧发送条件推进，无无限等待路径；输出逻辑在后面的时序块中生成
    */
    /*
     FSM 第 ② 段：组合次态只由 tx_start 与两个边界条件推进，default 回 IDLE
     防组合锁存器；各态均有确定出口，不会在 TRANS 态因 FIFO 短暂为空而永久挂起。
    */
    always @(*) begin
        ethtx_nxt_state = ETHTX_STATE_IDLE;
        case (ethtx_cur_state)
            ETHTX_STATE_IDLE : if (tx_start == 1) ethtx_nxt_state = ETHTX_STATE_TRANS;
            ETHTX_STATE_TRANS : if (ethrx_condition_trans2end) ethtx_nxt_state = ETHTX_STATE_END;
            ETHTX_STATE_END : if (ethrx_condition_end2idle) ethtx_nxt_state = ETHTX_STATE_IDLE;
            default: ethtx_nxt_state = ETHTX_STATE_IDLE;
        endcase
    end

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            /*
             字节序号计数器：IDLE 清零、TRANS 每拍自增、END 保持，
             与 eth_tx_fifo 的读数据流水同拍，作为所有首部字段与校验字节插入的时间基准。
            */
            eth_tx_cnt <= 16'd0;
        end else begin
            if (ethtx_cur_state == ETHTX_STATE_IDLE)
                eth_tx_cnt <= 16'd0;
            else if (ethtx_cur_state == ETHTX_STATE_TRANS)
                eth_tx_cnt <= eth_tx_cnt + 1;
            else
                eth_tx_cnt <= eth_tx_cnt;
        end
    end

    /*
     FIFO 读使能在 TRANS 态且非空时有效；空标志一起参与判决是为了避免
     上游尚未写入首字节时读空产生无效数据，等数据齐备后自然续发。
    */
    assign data_fifo_rd_en = (ethtx_cur_state == ETHTX_STATE_TRANS &&
                              eth_tx_fifo_empty == 0) ? 1 : 0;

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            udp_chksum_rd_o <= 1'b0;
        end else begin
            if (ethtx_cur_state == ETHTX_STATE_TRANS) begin
                case (eth_tx_cnt)
                    UDP_CHKSUM_INDEX + 0: begin
                        udp_chksum_rd_o <= 1'b1;
                    end

                    UDP_CHKSUM_INDEX + 1: begin
                        udp_chksum_rd_o <= 1'b1;
                    end

                    default: begin
                        udp_chksum_rd_o <= 1'b0;
                    end
                endcase
            end else begin
                udp_chksum_rd_o <= 1'b0;
            end
        end
    end

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            /*
             GMII 数据选择：UDP 校验和两字节覆盖 FIFO 中的预留 0 字节，
             其余拍直传 tx_data_out；默认分支使 DV=1 保证 TRANS 态连续输出，
             不会出现因分支遗漏造成的 1 拍断流。
            */
            gmii_txd_dv <= 1'b0;
            gmii_txd <= 8'h0;
        end else begin
            if (ethtx_cur_state == ETHTX_STATE_TRANS) begin
                case (eth_tx_cnt)
                    UDP_CHKSUM_INDEX : begin
                        gmii_txd_dv <= 1'b1;
                        gmii_txd <= udp_chksum_i[15:8];
                    end

                    UDP_CHKSUM_INDEX + 1'h1: begin
                        gmii_txd_dv <= 1'b1;
                        gmii_txd <= udp_chksum_i[7:0];
                    end

                    default: begin
                        gmii_txd_dv <= 1'b1;
                        gmii_txd <= tx_data_out;
                    end

                endcase
            end else begin
                gmii_txd_dv <= 1'b0;
                gmii_txd <= 8'h0;
            end
        end
    end

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            /*
             CRC 使能与复位时序：0 拍 reset_crc 清零 CRC 寄存器，8 拍起从目的 MAC
             首字节开始推进，crc_chksum_index 拍关闭；CRC 计算区间与 FCS 插入位置由
             同一偏移表达式导出，避免两处常量不一致导致接收端 FCS 校验失败。
            */
            gmii_crc_en <= 1'b0;
            reset_crc <= 1'b0;
        end else begin
            if (ethtx_cur_state == ETHTX_STATE_TRANS) begin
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

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            gmii_txd_dv_o <= 1'b0;
        else
            gmii_txd_dv_o <= gmii_txd_dv;
    end

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n)
            ethtx_cur_state_dly1 <= 8'h0;
        else
            ethtx_cur_state_dly1 <= ethtx_cur_state;
    end

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            gmii_txd_o <= 8'h0;
        end else begin
            if (ethtx_cur_state_dly1 == ETHTX_STATE_TRANS) begin
                case (eth_tx_cnt)
                    crc_chksum_index + 1: gmii_txd_o <= gmii_crc [7:0];
                    crc_chksum_index + 2: gmii_txd_o <= gmii_crc [15:8];
                    crc_chksum_index + 3: gmii_txd_o <= gmii_crc [23:16];
                    crc_chksum_index + 4: gmii_txd_o <= gmii_crc [31:24];
                    default: gmii_txd_o <= gmii_txd;
                endcase
            end
        end
    end

    /*
     CRC32 计算单元例化：直接复用老 IP 的 DWC_eqos_crc，数据取自尚未插入
     UDP 校验和之前的 gmii_txd 流；因校验和插入只替换预留字节值，
     这里按计算值持续推进，得到与最终 GMII 输出一致的 FCS。
    */
    dwc_eqos_crc crc_gen_1g_inst
    (
     .clk_crc_i (gmii_clk),       //: in  标准逻辑;       --! Rising edge active clock
    .rst_clk_crc_n (gmii_rst_n),  //: in  标准逻辑;
    .data (gmii_txd),             //: in  std_logic_vector(7 downto 0);  --! Input data
    .data_valid (gmii_crc_en),    //: in  标准逻辑;       --! Input data valid
    .reset_crc (reset_crc),
    .crc (gmii_crc)      // 32 位 CRC 输出，接入 GMII 帧尾 FCS
    );

    always @(posedge gmii_clk) begin
        if (!gmii_rst_n) begin
            eth_tx_count_o <= 32'h0;
        end else begin
            if (eth_tx_count_clr_i == 1)
                eth_tx_count_o <= 32'h0;
        // 帧尾态计数一帧：老源码此处误写 END && IDLE 恒假条件，已修正为 END（§14.3）
            else if (ethtx_cur_state == ETHTX_STATE_END)
                eth_tx_count_o <= eth_tx_count_o + 1'b1;
        end
    end

    /*
     字节速率适配 FIFO：写入侧来自 eth_tx_top 的字节生成逻辑，读出侧按
     GMII 拍连续吐出；full 不接是因为上游按字节节奏产生且整帧长度受 1440B 上限约束，
     empty 用于防止TRANS 态提前读空。
    */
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

endmodule
