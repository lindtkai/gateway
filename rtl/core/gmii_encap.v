`timescale 1ns / 1ps

/*
=============================================================================
文件名    : gmii_encap.v
文件说明  : A1 §3.8 封装 gmii 格式模块，计算 FCS、添加前导码并转 GMII 总线
功能      : IEEE 802.3 CRC32、7B 前导码 + SFD、2048B 出口缓存、逐字节 GMII 发送
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 §1.1 流程图 G2M 节点（DEC-13/14/42）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.8「封装 gmii 格式」与 §1.1 流程图的 G2M 节点，
2. 输入为 §3.7 输出的完整以太网帧（内部格式 8bit + {sof,eof,valid}），
3. 输出为 GMII 发送总线（8bit 数据 + 使能 + 错误指示），不含物理层编码。
4. 按 A1 §3.8.1 依次完成四项工作：计算 4B FCS、添加 7B 前导码与 1B SFD、
5. 转换为 GMII 总线时序、出口设置 2048B 缓存（DEC-13）。
6. CRC32 采用 IEEE 802.3 反向多项式 0xEDB88320（初值 0xFFFFFFFF、结果取反），
7. 在帧体读出发送时逐字节计算，避免额外存储一份帧数据；
8. FCS 按以太网线序低字节先发（~crc[7:0] 至 ~crc[31:24]）。
9. 入口缓存满时置 fifo_full 供上游整帧丢弃（DEC-14），绝不输出半帧。
10. DEC-42 下仅保留 GMII 单通路，不引入 AXIS 接口与时钟转换。
11. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module gmii_encap (
    input  wire         sys_clk,     // 125M 统一工作时钟
    input  wire         sys_rst_n,   // 低有效异步复位
    input  wire [7:0]   data_in,     // §3.7 输出以太网帧字节
    input  wire [2:0]   ctrl_in,     // {sof,eof,valid} 输入控制
    input  wire         gmii_ready,  // §3.9 GMII 2 合 1 逐字节就绪
    output wire         in_ready,    // 帧边界就绪，供 §3.7 背压
    output wire         fifo_full,   // 2048B 出口缓存满标志
    output wire [7:0]   gmii_txd,    // GMII 8bit 发送数据
    output wire         gmii_tx_en,  // GMII 发送使能
    output wire         gmii_tx_er,  // GMII 发送错误，本实现恒 0
    output wire         gmii_sof,    // 前导码首字节帧首指示，供 §3.9 整帧仲裁
    output wire         gmii_eof,    // FCS 末字节帧尾指示，供 §3.9 整帧仲裁
    output wire [31:0]  frame_cnt    // 成功发送 GMII 帧计数
    );

    /*
     状态编码：IDLE 等待帧，PREAMBLE 输出前导码与 SFD，FRAME 输出帧体并算 CRC，
     FCS 输出 4B 帧校验序列，DROP 跳过入口溢出的整帧。
    */
    localparam [2:0] GMII_ENCAP_STATE_IDLE    = 3'd0;          // 等待新帧进入缓存
    localparam [2:0] GMII_ENCAP_STATE_PREAMBLE = 3'd1;         // 输出 7B 前导码 + 1B SFD
    localparam [2:0] GMII_ENCAP_STATE_FRAME   = 3'd2;          // 输出帧体并逐字节累算 CRC
    localparam [2:0] GMII_ENCAP_STATE_FCS     = 3'd3;          // 输出 4B FCS 低字节先发
    localparam [2:0] GMII_ENCAP_STATE_DROP    = 3'd4;          // 入口满时等待输入 eof
    localparam [7:0] C_PREAMBLE              = 8'h55;          // 以太网前导码字节
    localparam [7:0] C_SFD                   = 8'hD5;          // 以太网帧起始定界符
    localparam [31:0] C_CRC_INIT             = 32'hFFFF_FFFF;  // CRC32 初值

    wire        in_valid;     // 输入数据有效位
    wire        in_sof;       // 输入帧首指示
    wire        in_eof;       // 输入帧尾指示
    wire        fifo_empty;   // 出口缓存空标志
    wire [9:0]  fifo_rdata;   // FWFT 读出字，含 sof/eof
    wire        fifo_rd;      // 帧体读出使能
    wire        fifo_wr;      // 帧写入使能
    wire [9:0]  fifo_wdata;   // 写入字，打包帧边界
    wire        tx_valid;     // 当前拍 GMII 输出有效
    wire [7:0]  tx_byte;      // 当前拍 GMII 输出字节
    reg  [2:0]  cur_state;    // 三段式 FSM 当前状态
    reg  [2:0]  nxt_state;    // 三段式 FSM 组合次态
    reg  [2:0]  pre_idx;      // 前导码输出序号 0..7
    reg  [1:0]  fcs_idx;      // FCS 输出序号 0..3
    reg  [31:0] crc_reg;      // 逐字节累加的 CRC32 寄存器
    reg  [31:0] fcs_reg;      // 帧尾锁存的最终 FCS
    reg  [31:0] frame_cnt_r;  // 成功发送帧计数

    /*
     CRC32 组合Feedback：LSB-first 反向多项式 0xEDB88320，每字节迭代 8 次。
     采用组合循环而非查表 ROM，既节省BRAM又便于 125M 单周期时序收敛；
     crc_next 在帧体读出的同一拍算出，eof 拍直接锁存取反结果到 fcs_reg。
    */
    wire [31:0] crc_byte_in;  // 当前字节异或后的 CRC 初值
    reg  [31:0] crc_next;     // 处理 1 字节后的 CRC 值
    reg [31:0] crc_shift;
    integer bit_i;
    assign crc_byte_in = crc_reg ^ {24'd0, fifo_rdata[7:0]};
    always @(*) begin
        crc_shift = crc_byte_in;
        for (bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
            if (crc_shift[0]) begin
                crc_shift = {1'b0, crc_shift[31:1]} ^ 32'hEDB8_8320;
            end else begin
                crc_shift = {1'b0, crc_shift[31:1]};
            end
        end
        crc_next = crc_shift;
    end

    /*
     输入握手与缓存控制：帧边界写使能受 fifo_full 保护，满时进 DROP 等 eof。
     之所以按帧边界而非逐字节丢弃，是因为仅输出半帧会让 GMII 对端误判帧长，
     并连带破坏后续所有帧的字节对齐（DEC-14 整帧丢包口径）。
     前导码阶段仍允许缓存写入，使 §3.7 与 GMII 线速发送重叠，降低出口阻塞概率。
    */
    assign in_valid  = ctrl_in[0];                                          // 输入有效位
    assign in_sof    = ctrl_in[2];                                          // 输入帧首指示
    assign in_eof    = ctrl_in[1];                                          // 输入帧尾指示
    assign fifo_wr   = in_valid && !fifo_full && (cur_state != GMII_ENCAP_STATE_DROP);
    assign fifo_wdata = {in_sof, in_eof, data_in};                          // 打包帧边界与字节
    assign fifo_rd   = (cur_state == GMII_ENCAP_STATE_FRAME) && gmii_ready && !fifo_empty;
    assign in_ready  = !fifo_full && (cur_state != GMII_ENCAP_STATE_DROP);  // 整帧边界背压给上游

    /*
     GMII 输出多路选择：前导码/SFD、帧体与 FCS 三段共享发送使能与数据总线。
    */
    wire [7:0] fcs_byte;
    assign fcs_byte = (fcs_idx == 2'd0) ? fcs_reg[7:0]  :
        (fcs_idx == 2'd1) ? fcs_reg[15:8] :
        (fcs_idx == 2'd2) ? fcs_reg[23:16] : fcs_reg[31:24];
    assign tx_valid = (cur_state == GMII_ENCAP_STATE_PREAMBLE) ||
        (cur_state == GMII_ENCAP_STATE_FRAME) ||
        (cur_state == GMII_ENCAP_STATE_FCS);
    assign tx_byte = (cur_state == GMII_ENCAP_STATE_PREAMBLE) ?
        (pre_idx == 3'd7 ? C_SFD : C_PREAMBLE) :
        (cur_state == GMII_ENCAP_STATE_FRAME) ? fifo_rdata[7:0] : fcs_byte;
    assign gmii_txd   = gmii_ready && tx_valid ? tx_byte : 8'h00;
    assign gmii_tx_en = gmii_ready && tx_valid;
    assign gmii_tx_er = 1'b0;
    assign gmii_sof   = gmii_tx_en && (cur_state == GMII_ENCAP_STATE_PREAMBLE) && (pre_idx == 3'd0);
    assign gmii_eof   = gmii_tx_en && (cur_state == GMII_ENCAP_STATE_FCS) && (fcs_idx == 2'd3);
    assign frame_cnt  = frame_cnt_r;

    /*
     2048B 出口缓存：§3.8 明确要求出口缓存 2048 长度，此处存 10bit 字含帧边界。
    */
    core_sync_fifo #(
        .C_DATA_WIDTH (10),
        .C_ADDR_WIDTH (11)
    ) u_out_fifo (
        .clk         (sys_clk),     // 125M 统一时钟
        .rst_n       (sys_rst_n),   // 低有效复位
        .wr_en       (fifo_wr),     // 帧写入使能
        .wr_data     (fifo_wdata),  // 写入字
        .rd_en       (fifo_rd),     // 帧体读出使能
        .rd_data     (fifo_rdata),  // FWFT 读出字
        .full        (fifo_full),   // 满标志触发整帧丢弃
        .empty       (fifo_empty),  // 空标志
        .almost_full (),            // 整帧丢包不用近满
        .data_count  ()             // 占用深度留空
    );

    /*
     组合次态：仅在 gmii_ready 有效拍推进前导码、帧体与 FCS，
     保证下游背压时 GMII 字节不丢失；default 回 IDLE 便于异常恢复。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            GMII_ENCAP_STATE_IDLE: begin
                if (!fifo_empty) begin
                    nxt_state = GMII_ENCAP_STATE_PREAMBLE;
                end
            end
            GMII_ENCAP_STATE_PREAMBLE: begin
                if (gmii_ready && (pre_idx == 3'd7)) begin
                    nxt_state = GMII_ENCAP_STATE_FRAME;
                end
            end
            GMII_ENCAP_STATE_FRAME: begin
                if (fifo_rd && fifo_rdata[8]) begin
                    nxt_state = GMII_ENCAP_STATE_FCS;
                end
            end
            GMII_ENCAP_STATE_FCS: begin
                if (gmii_ready && (fcs_idx == 2'd3)) begin
                    nxt_state = GMII_ENCAP_STATE_IDLE;
                end
            end
            GMII_ENCAP_STATE_DROP: begin
                if (in_valid && in_eof) begin
                    nxt_state = GMII_ENCAP_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = GMII_ENCAP_STATE_IDLE;
            end
        endcase
    end

    /*
     时序输出：入口满触发整帧丢弃，帧首初始化 CRC，eof 拍锁存最终 FCS，
     FCS 末字节发完后递增帧计数，供 §3.9 与统计汇总使用。
     CRC 寄存器在 IDLE 预置初值而不是在 PREAMBLE 末尾预置，
     是为了保证前导码期间即使出现背压也不会漏掉初始化，下一帧总能从确定态开始。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= GMII_ENCAP_STATE_IDLE;
            pre_idx     <= 3'd0;
            fcs_idx     <= 2'd0;
            crc_reg     <= C_CRC_INIT;
            fcs_reg     <= 32'h0000_0000;
            frame_cnt_r <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (fifo_full && ((cur_state == GMII_ENCAP_STATE_IDLE) ||
                (cur_state == GMII_ENCAP_STATE_PREAMBLE))) begin
                cur_state <= GMII_ENCAP_STATE_DROP;
            end
            if (cur_state == GMII_ENCAP_STATE_IDLE) begin
                pre_idx <= 3'd0;
                crc_reg <= C_CRC_INIT;
            end else if (cur_state == GMII_ENCAP_STATE_PREAMBLE) begin
                if (gmii_ready) begin
                    pre_idx <= pre_idx + 3'd1;
                end
            end else if (cur_state == GMII_ENCAP_STATE_FRAME) begin
                if (fifo_rd) begin
                    crc_reg <= crc_next;
                    if (fifo_rdata[8]) begin
                        fcs_reg <= ~crc_next;
                        fcs_idx <= 2'd0;
                    end
                end
            end else if (cur_state == GMII_ENCAP_STATE_FCS) begin
                if (gmii_ready) begin
                    if (fcs_idx == 2'd3) begin
                        frame_cnt_r <= frame_cnt_r + 32'd1;
                    end else begin
                        fcs_idx <= fcs_idx + 2'd1;
                    end
                end
            end
        end
    end

endmodule
