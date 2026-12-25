`timescale 1ns / 1ps

/*
=============================================================================
文件名    : internal_mux2.v
文件说明  : A1 §3.6 can/串口 2 合 1 模块，CAN 与 UART 正常网关出口汇聚
功能      : 2 路入口各 2048B 缓存，轮询整帧输出，出口无缓存并统计出口帧数
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地流程图 M2 节点
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.6「can/串口 2 合 1 模块」及 §1.1 流程图的 M2 节点，
2. 把 CAN 通道选择与串口通道选择的正常网关出口汇聚为单路内部格式，
3. 送 §3.7 以太网报文封装模块。
4. 两路入口各配 10bit x 2048 同步缓存（8bit 数据 + sof/eof，等效 2048B），
5. 入口满时置 fifo_full[i] 供上游整帧丢包（DEC-14）。
6. 出口不设缓存，轮询整帧仲裁，保证 CAN/串口 Payload 帧不交错；
7. req_in[i] 为入口非空请求，ack_out[i] 为逐字节读出应答，
8. frame_cnt 统计出口总帧数（32 位回绕，DEC-20）。
9. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module internal_mux2 (
    input  wire         sys_clk,           // 125M 统一工作时钟
    input  wire         sys_rst_n,         // 低有效异步复位
    input  wire [15:0]  data_in,           // 2 路内部格式数据，每路 8bit
    input  wire [5:0]   ctrl_in,           // 2 路 {sof,eof,valid}，每路 3bit
    input  wire [1:0]   req_in,            // 2 路入口请求，对应 A1 Req i *2
    input  wire [7:0]   src_port_idx_in,   // 2 路源端口序号，每路 4bit
    output wire [1:0]   ack_out,           // 2 路读应答脉冲，对应 A1 Ack o *2
    output wire [1:0]   fifo_full,         // 2 路入口缓存满标志
    input  wire         out_ready,         // 下游以太网封装就绪
    output wire [7:0]   data_out,          // 汇聚后单路内部格式数据
    output wire [2:0]   ctrl_out,          // 汇聚后 {sof,eof,valid}
    output wire [3:0]   src_port_idx_out,  // 当前帧源端口序号，随帧同传
    output wire [31:0]  frame_cnt          // 出口总帧计数，32 位回绕
    );

    /*
     状态编码：IDLE 轮询选择非空入口，FRAME 连续输出当前帧直至 eof。
     两状态足以覆盖整帧仲裁，避免为每路入口单独设状态造成状态空间膨胀。
    */
    localparam [1:0] MUX2_STATE_IDLE  = 2'd0;  // 轮询选择入口通道
    localparam [1:0] MUX2_STATE_FRAME = 2'd1;  // 逐字节输出当前帧

    wire [1:0]  fifo_empty;   // 2 路入口缓存空标志
    wire [27:0] fifo_rdata;   // 2 路 FWFT 读出，每路 14bit
    wire [1:0]  rd_en;        // 2 路缓存读使能
    wire [1:0]  wr_en;        // 2 路缓存写使能
    wire [27:0] wr_data;      // 2 路写入数据，每路 14bit
    wire [13:0] cur_word;     // 当前选中通道读出字，含源端口序号
    wire        cur_rd;       // 当前选中通道读使能
    reg  [1:0]  cur_state;    // 三段式 FSM 当前状态
    reg  [1:0]  nxt_state;    // 三段式 FSM 组合次态
    reg         cur_ch;       // 当前输出通道 0=CAN 1=UART
    reg         rr_ptr;       // 轮询指针
    reg  [31:0] frame_cnt_r;  // 出口帧计数寄存器

    /*
     组合选路：FWFT 缓存读出字按 cur_ch 二选一，valid 由读使能直接生成，
     保证下游看到的 sof/eof/valid 与数据同拍，无需额外一级寄存引入迟滞。
    */
    assign cur_word   = cur_ch ? fifo_rdata[27:14] : fifo_rdata[13:0];  // 按通道选取读出字
    assign cur_rd     = rd_en[cur_ch];                                  // 按通道选取读使能
    assign src_port_idx_out = cur_word[13:10];                          // 随帧携带源端口序号
    assign data_out   = cur_word[7:0];                                  // 输出 8bit 数据
    assign ctrl_out   = {cur_word[9], cur_word[8], cur_rd};             // 输出 sof/eof/valid
    assign ack_out    = rd_en;                                          // 读出脉冲作为入口应答
    assign frame_cnt  = frame_cnt_r;                                    // 输出出口帧计数

    /*
     入口缓存按通道参数化生成：控制位与数据位一起入 FIFO，
     使仲裁输出时帧边界随字节同步流动，避免另设帧长表带来的读写不同步。
    */
    genvar ch_i;
    generate
        for (ch_i = 0; ch_i < 2; ch_i = ch_i + 1) begin : g_mux2_fifo
            assign wr_en[ch_i] = ctrl_in[ch_i*3] && !fifo_full[ch_i];
            assign wr_data[ch_i*14 +: 14] = {src_port_idx_in[ch_i*4 +: 4],
                ctrl_in[ch_i*3 + 2], ctrl_in[ch_i*3 + 1],
                data_in[ch_i*8 +: 8]};
            assign rd_en[ch_i] = (cur_state == MUX2_STATE_FRAME) &&
                (cur_ch == ch_i) && out_ready && !fifo_empty[ch_i];
            core_sync_fifo #(
                .C_DATA_WIDTH (14),
                .C_ADDR_WIDTH (11)
            ) u_ch_fifo (
                .clk         (sys_clk),
                .rst_n       (sys_rst_n),
                .wr_en       (wr_en[ch_i]),
                .wr_data     (wr_data[ch_i*14 +: 14]),
                .rd_en       (rd_en[ch_i]),
                .rd_data     (fifo_rdata[ch_i*14 +: 14]),
                .full        (fifo_full[ch_i]),
                .empty       (fifo_empty[ch_i]),
                .almost_full (),
                .data_count  ()
            );
        end
    endgenerate

    /*
     组合次态：仅当入口请求非零才进入 FRAME，避免空读；
     FRAME 态以读出字的 eof 位结束整帧，未收到 eof 绝不切换通道。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            MUX2_STATE_IDLE: begin
                if (req_in != 2'b00) begin
                    nxt_state = MUX2_STATE_FRAME;
                end
            end
            MUX2_STATE_FRAME: begin
                if (cur_rd && cur_word[8]) begin
                    nxt_state = MUX2_STATE_IDLE;
                end else if (&fifo_empty) begin
                    nxt_state = MUX2_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = MUX2_STATE_IDLE;
            end
        endcase
    end

    /*
     时序控制：IDLE 锁存轮询选中的入口，FRAME 结束拍翻转 rr_ptr 并累加帧计数。
     两路入口严格交替优先，保证 CAN 与串口正常网关出口都不会被持续饿死。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= MUX2_STATE_IDLE;
            cur_ch      <= 1'b0;
            rr_ptr      <= 1'b0;
            frame_cnt_r <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == MUX2_STATE_IDLE) begin
                if (!fifo_empty[rr_ptr]) begin
                    cur_ch <= rr_ptr;
                end else begin
                    cur_ch <= ~rr_ptr;
                end
            end else if (cur_state == MUX2_STATE_FRAME) begin
                if (cur_rd && cur_word[8]) begin
                    rr_ptr      <= ~cur_ch;
                    frame_cnt_r <= frame_cnt_r + 32'd1;
                end
            end
        end
    end

endmodule