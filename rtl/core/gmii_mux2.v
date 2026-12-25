`timescale 1ns / 1ps

/*
=============================================================================
文件名    : gmii_mux2.v
文件说明  : A1 §3.9 gmii-2合1模块，2 路 GMII 入口汇聚为单路 GMII 输出
功能      : 每路入口 2048B 缓存、轮询整帧仲裁、两入口与出口分别计数
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 §1.1 流程图 GM2 节点（DEC-13/14/42）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.9「gmii-2合1模块」与 §1.1 流程图 GM2 节点，
2. 把两路 GMII 帧流（标准网关出口与 P5 外设侧）汇聚为单路 GMII 送 P5 网口。
3. 每路入口配 10bit x 2048 同步缓存（8bit 数据 + sof/eof，等效 2048B，DEC-13），
4. 入口满时置 fifo_full[i] 供上游整帧丢弃（DEC-14），避免输出半帧破坏 GMII 同步。
5. 出口不设缓存，采用轮询整帧仲裁：一旦选中某路则连续输出到 eof，绝不交错两路字节。
6. req_in[i] 为入口请求、ack_out[i] 为逐字节读出应答，对应 A1 §3.9 Req i *2 / Ack o *2。
7. in0_frame_cnt/in1_frame_cnt 统计两入口完整帧数，out_frame_cnt 统计出口总帧数（DEC-20）。
8. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module gmii_mux2 (
    input  wire         sys_clk,        // 125M 统一工作时钟
    input  wire         sys_rst_n,      // 低有效异步复位
    input  wire [15:0]  gmii_data_in,   // 2 路 GMII 数据，每路 8bit
    input  wire [1:0]   gmii_en_in,     // 2 路 GMII 字节有效
    input  wire [1:0]   gmii_sof_in,    // 2 路 GMII 帧首指示
    input  wire [1:0]   gmii_eof_in,    // 2 路 GMII 帧尾指示
    input  wire [1:0]   req_in,         // 2 路入口请求，对应 Req i *2
    input  wire         out_ready,      // 下游 P5 网口就绪
    output wire [1:0]   ack_out,        // 2 路读应答脉冲，对应 Ack o *2
    output wire [1:0]   fifo_full,      // 2 路入口缓存满标志
    output wire [7:0]   gmii_txd,       // 汇聚后 GMII 数据
    output wire         gmii_tx_en,     // 汇聚后 GMII 有效
    output wire         gmii_tx_er,     // 汇聚后 GMII 错误，恒 0
    output wire [31:0]  in0_frame_cnt,  // 入口 0 完整帧计数
    output wire [31:0]  in1_frame_cnt,  // 入口 1 完整帧计数
    output wire [31:0]  out_frame_cnt   // 出口总帧计数
    );

    localparam [1:0] GM2_STATE_IDLE  = 2'd0;  // 轮询选择非空入口
    localparam [1:0] GM2_STATE_FRAME = 2'd1;  // 连续输出当前整帧

    wire [1:0]  fifo_empty;  // 2 路入口缓存空标志
    wire [19:0] fifo_rdata;  // 2 路 FWFT 读出，每路 10bit
    wire [1:0]  rd_en;       // 2 路缓存读使能
    wire [1:0]  wr_en;       // 2 路缓存写使能
    wire [19:0] wr_data;     // 2 路写入字，每路 10bit
    wire [9:0]  cur_word;    // 当前选中通道读出字
    wire        cur_rd;      // 当前选中通道读使能
    reg  [1:0]  cur_state;   // 三段式 FSM 当前状态
    reg  [1:0]  nxt_state;   // 三段式 FSM 组合次态
    reg         cur_ch;      // 当前输出通道 0/1
    reg         rr_ptr;      // 轮询指针
    reg  [31:0] in0_cnt;     // 入口 0 帧计数
    reg  [31:0] in1_cnt;     // 入口 1 帧计数
    reg  [31:0] out_cnt;     // 出口总帧计数
    reg         drop0_r;     // 入口 0 整帧丢弃标志
    reg         drop1_r;     // 入口 1 整帧丢弃标志

    /*
     入口溢出检测：帧首即满或帧中写满时拉高 drop_ch[i]，直到该帧 eof 才释放，
     防止仅丢弃帧的前半段导致输出帧边界错乱（DEC-14）。
    */
    assign wr_en[0]   = gmii_en_in[0] && !fifo_full[0] && !drop0_r;    // 入口 0 写使能
    assign wr_en[1]   = gmii_en_in[1] && !fifo_full[1] && !drop1_r;    // 入口 1 写使能
    assign cur_word   = cur_ch ? fifo_rdata[19:10] : fifo_rdata[9:0];  // 按通道选读出字
    assign cur_rd     = rd_en[cur_ch];                                 // 按通道选读使能
    assign gmii_txd   = cur_rd ? cur_word[7:0] : 8'h00;                // GMII 输出字节
    assign gmii_tx_en = cur_rd;                                        // GMII 输出有效
    assign gmii_tx_er = 1'b0;                                          // GMII 输出错误恒 0
    assign ack_out    = rd_en;                                         // 读脉冲作为入口应答
    assign in0_frame_cnt = in0_cnt;                                    // 入口 0 帧数输出
    assign in1_frame_cnt = in1_cnt;                                    // 入口 1 帧数输出
    assign out_frame_cnt = out_cnt;                                    // 出口帧数输出

    /*
     两路 2048B 入口缓存：控制位与数据位一起入 FIFO，保证仲裁输出帧边界完整。
    */
    genvar ch_i;
    generate
        for (ch_i = 0; ch_i < 2; ch_i = ch_i + 1) begin : g_gmii_fifo
            assign wr_data[ch_i*10 +: 10] = {gmii_sof_in[ch_i],
                gmii_eof_in[ch_i], gmii_data_in[ch_i*8 +: 8]};
            assign rd_en[ch_i] = (cur_state == GM2_STATE_FRAME) &&
                (cur_ch == ch_i) && out_ready && !fifo_empty[ch_i];
            core_sync_fifo #(
                .C_DATA_WIDTH (10),
                .C_ADDR_WIDTH (11)
            ) u_ch_fifo (
            .clk         (sys_clk),                    // 125M 统一时钟
            .rst_n       (sys_rst_n),                  // 低有效复位
            .wr_en       (wr_en[ch_i]),                // 写使能
            .wr_data     (wr_data[ch_i*10 +: 10]),     // 写入字
            .rd_en       (rd_en[ch_i]),                // 读使能
            .rd_data     (fifo_rdata[ch_i*10 +: 10]),  // FWFT 读出字
            .full        (fifo_full[ch_i]),            // 满标志
            .empty       (fifo_empty[ch_i]),           // 空标志
            .almost_full (),                           // 不用近满
            .data_count  ()                            // 不用深度
            );
        end
    endgenerate

    /*
     组合次态：IDLE 态仅有入口请求时进入 FRAME，FRAME 态读到 eof 后回 IDLE。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            GM2_STATE_IDLE: begin
                if (req_in != 2'b00) begin
                    nxt_state = GM2_STATE_FRAME;
                end
            end
            GM2_STATE_FRAME: begin
                if (cur_rd && cur_word[8]) begin
                    nxt_state = GM2_STATE_IDLE;
                end else if (&fifo_empty) begin
                    nxt_state = GM2_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = GM2_STATE_IDLE;
            end
        endcase
    end

    /*
     时序控制：入口满置位丢弃标志、eof 释放；IDLE 锁存轮询入口，FRAME 结束计数。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state <= GM2_STATE_IDLE;
            cur_ch    <= 1'b0;
            rr_ptr    <= 1'b0;
            drop0_r   <= 1'b0;
            drop1_r   <= 1'b0;
            in0_cnt   <= 32'd0;
            in1_cnt   <= 32'd0;
            out_cnt   <= 32'd0;
        end else begin
            cur_state <= nxt_state;
            if (fifo_full[0] && gmii_en_in[0] && gmii_sof_in[0]) drop0_r <= 1'b1;
            if (gmii_en_in[0] && gmii_eof_in[0]) drop0_r <= 1'b0;
            if (fifo_full[1] && gmii_en_in[1] && gmii_sof_in[1]) drop1_r <= 1'b1;
            if (gmii_en_in[1] && gmii_eof_in[1]) drop1_r <= 1'b0;
            if (wr_en[0] && gmii_eof_in[0]) in0_cnt <= in0_cnt + 32'd1;
            if (wr_en[1] && gmii_eof_in[1]) in1_cnt <= in1_cnt + 32'd1;
            if (cur_state == GM2_STATE_IDLE) begin
                if (!fifo_empty[rr_ptr]) begin
                    cur_ch <= rr_ptr;
                end else begin
                    cur_ch <= ~rr_ptr;
                end
            end else if (cur_state == GM2_STATE_FRAME) begin
                if (cur_rd && cur_word[8]) begin
                    rr_ptr  <= ~cur_ch;
                    out_cnt <= out_cnt + 32'd1;
                end
            end
        end
    end

endmodule
