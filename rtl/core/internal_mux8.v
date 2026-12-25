`timescale 1ns / 1ps

/*
=============================================================================
文件名    : internal_mux8.v
文件说明  : A1 §3.4 can/串口 8 合 1 模块，8 路入口 2048B 缓存汇聚为单路内部格式
功能      : 轮询整帧仲裁、出口无缓存、出口帧计数与入口满/请求应答
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地流程图 U8/C8 节点，CAN 与串口各例化 1 份
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.4「can/串口 8 合 1 模块」及 §1.1 流程图的 U8/C8 节点。
2. 每路入口各配 10bit x 2048 同步缓存（8bit 数据 + sof/eof 控制位，
3. 等效 2048B 数据容量，DEC-13），入口满时置 fifo_full[i] 供上游整帧丢弃（DEC-14）。
4. 出口不设缓存，采用轮询（round-robin）整帧仲裁：一旦选中某路，
5. 连续输出该路从 sof 到 eof 的完整帧，绝不交错两路字节，保证 Payload 帧边界完整。
6. 内部格式遵循 A1 附.5：data[7:0] + ctrl = {sof, eof, valid}，
7. 逐字节背压 out_ready 由下游 §3.5 通道选择模块提供。
8. req_in[i] 为入口缓存非空请求，ack_out[i] 为从该入口读出 1 字节的单拍应答，
9. 对应 A1 §3.4 信号表的 Req i *8 / Ack o *8 语义；frame_cnt 统计出口总帧数（32 位回绕）。
10. 状态机采用三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module internal_mux8 (
    input  wire         sys_clk,    // 125M 统一工作时钟
    input  wire         sys_rst_n,  // 低有效异步复位
    input  wire [63:0]  data_in,    // 8 路内部格式数据，每路 8bit
    input  wire [23:0]  ctrl_in,    // 8 路 {sof,eof,valid}，每路 3bit
    input  wire [7:0]   req_in,     // 8 路入口请求，对应 A1 Req i *8
    output wire [7:0]   ack_out,    // 8 路读应答脉冲，对应 A1 Ack o *8
    output wire [7:0]   fifo_full,  // 8 路入口缓存满标志，供整帧丢包
    input  wire         out_ready,  // 下游通道选择就绪，逐字节背压
    output wire [7:0]   data_out,   // 汇聚后单路内部格式数据
    output wire [2:0]   ctrl_out,   // 汇聚后 {sof,eof,valid}
    output wire [2:0]   active_ch,  // 当前仲裁输出源通道 0..7，供源端口动态选择
    output wire [31:0]  frame_cnt   // 出口总帧计数，32 位回绕
    );

    /*
     状态编码：IDLE 轮询选择非空入口，FRAME 连续输出当前帧直至 eof。
    */
    localparam [1:0] MUX8_STATE_IDLE  = 2'd0;// 轮询选择入口通道
    localparam [1:0] MUX8_STATE_FRAME = 2'd1;// 逐字节输出当前帧

    wire [7:0]  fifo_empty;   // 8 路入口缓存空标志
    wire [79:0] fifo_rdata;   // 8 路 FWFT 读出，每路 10bit
    wire [7:0]  rd_en;        // 8 路缓存读使能
    wire [7:0]  wr_en;        // 8 路缓存写使能
    wire [79:0] wr_data;      // 8 路写入数据，每路 10bit
    reg  [1:0]  cur_state;    // 三段式 FSM 当前状态
    reg  [1:0]  nxt_state;    // 三段式 FSM 组合次态
    reg  [2:0]  cur_ch;       // 当前正在输出的通道号 0..7
    reg  [2:0]  rr_ptr;       // 轮询起始指针，保证公平性
    reg  [31:0] frame_cnt_r;  // 出口帧计数寄存器

    /*
     组合中间量：按 cur_ch 选中当前通道的 FWFT 读出与空标志；
     读使能仅在 FRAME 态且 out_ready 时拉高，保证整帧连续输出。
    */
    wire [9:0]  cur_word;                                    // 当前选中通道的 10bit 读出字
    wire        cur_rd;                                      // 当前选中通道读使能
    wire        cur_empty;                                   // 当前选中通道空标志
    assign cur_word   = fifo_rdata[cur_ch*10 +: 10];         // 按通道号选取读出字
    assign cur_rd     = rd_en[cur_ch];                       // 按通道号选取读使能
    assign cur_empty  = fifo_empty[cur_ch];                  // 按通道号选取空标志
    assign data_out   = cur_word[7:0];                       // 输出 8bit 数据
    assign ctrl_out   = {cur_word[9], cur_word[8], cur_rd};  // 输出 sof/eof/valid
    assign ack_out    = rd_en;                               // 读出脉冲作为入口应答
    assign active_ch  = cur_ch;                              // 当前源通道供源端口索引
    assign frame_cnt  = frame_cnt_r;                         // 输出出口帧计数

    /*
     8 路 2048B 入口缓存：写入字由 {sof,eof,data} 拼成，
     防止只存数据导致仲裁输出时丢失帧边界；满标志连到 fifo_full 输出。
    */
    genvar ch_i;
    generate
        for (ch_i = 0; ch_i < 8; ch_i = ch_i + 1) begin : g_mux8_fifo
            assign wr_en[ch_i] = ctrl_in[ch_i*3] && !fifo_full[ch_i];
            assign wr_data[ch_i*10 +: 10] = {ctrl_in[ch_i*3 + 2],
                ctrl_in[ch_i*3 + 1],
                data_in[ch_i*8 +: 8]};
            assign rd_en[ch_i] = (cur_state == MUX8_STATE_FRAME) &&
                (cur_ch == ch_i) && out_ready && !fifo_empty[ch_i];
            core_sync_fifo #(
                .C_DATA_WIDTH (10),
                .C_ADDR_WIDTH (11)
            ) u_ch_fifo (
                .clk         (sys_clk),
                .rst_n       (sys_rst_n),
                .wr_en       (wr_en[ch_i]),
                .wr_data     (wr_data[ch_i*10 +: 10]),
                .rd_en       (rd_en[ch_i]),
                .rd_data     (fifo_rdata[ch_i*10 +: 10]),
                .full        (fifo_full[ch_i]),
                .empty       (fifo_empty[ch_i]),
                .almost_full (),
                .data_count  ()
            );
        end
    endgenerate

    /*
     组合次态：IDLE 态按 rr_ptr 起的轮询顺序找第一个非空入口；
     FRAME 态在当前帧 eof 且读出有效拍后回 IDLE 并推进轮询指针。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            MUX8_STATE_IDLE: begin
                if (req_in != 8'h00) begin
                    nxt_state = MUX8_STATE_FRAME;
                end
            end
            MUX8_STATE_FRAME: begin
                if (cur_rd && cur_word[8]) begin
                    nxt_state = MUX8_STATE_IDLE;
                end else if (&fifo_empty) begin
                    nxt_state = MUX8_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = MUX8_STATE_IDLE;
            end
        endcase
    end

    /*
     轮询选路：对 8 个入口按 (rr_ptr + k) % 8 的顺序做优先级编码，
     保证连续多帧不会饿死低编号通道，且一帧内不切换通道。
    */
    integer k;
    reg [2:0] sel_ch;
    always @(*) begin
        sel_ch = rr_ptr;
        for (k = 0; k < 8; k = k + 1) begin
            if ((k > 0) && !fifo_empty[rr_ptr + k[2:0]] &&
                fifo_empty[sel_ch]) begin
                sel_ch = rr_ptr + k[2:0];
            end
        end
    end

    /*
     时序输出：IDLE 锁存选中通道，FRAME 结束拍推进 rr_ptr 并累加帧计数。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= MUX8_STATE_IDLE;
            cur_ch      <= 3'd0;
            rr_ptr      <= 3'd0;
            frame_cnt_r <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == MUX8_STATE_IDLE) begin
                cur_ch <= sel_ch;
            end else if (cur_state == MUX8_STATE_FRAME) begin
                if (cur_rd) begin
                    if (cur_word[8]) begin
                        rr_ptr      <= cur_ch + 3'd1;
                        frame_cnt_r <= frame_cnt_r + 32'd1;
                    end
                end
            end
        end
    end

endmodule