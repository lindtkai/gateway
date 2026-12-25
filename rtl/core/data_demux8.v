`timescale 1ns / 1ps

/*
=============================================================================
文件名    : data_demux8.v
文件说明  : A1 §3.12 数据1分8模块（第三次解包分发），按通道号把内部格式分发到 8 路出口
功能      : 8 路 2048B 出口缓存、入口与 8 出口帧计数、出口满整帧丢包计数
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 §1.2 流程图 D12/U18 节点（DEC-03/13/14/20）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.12「数据1分8模块」与 §1.2 流程图的「1分2模块 / 1分8模块」，
2. 完成 A1 §2.G 第三次解包的通道分发：按帧首锁存的 dst_ch_idx 把内部格式
3. （8bit 数据 + sof/eof/valid）整帧分发到 8 路出口之一。
4. dst_ch_idx 由上游 gmii_to_internal.v 统一计算，已封装方式 1（udp-dport）与
5. 方式 2（2B 自定义报文通道）的差异，本模块仅做选路分发（DEC-03）。
6. 每路出口配 10bit x 2048 同步缓存（等效 2048B 数据容量，DEC-13），
7. 出口满时置 fifo_full[i] 并拉高 drop_frame 直到输入 eof，整帧丢弃并递增 drop_cnt[i]（DEC-14）。
8. 入口计数 in_frame_cnt 与 8 路出口计数 out_frame_cnt、8 路丢包计数 drop_cnt
9. 均按 32 位回绕累计，供 §3.18 寄存器控制与 CNT 事件汇总（DEC-20）。
10. 状态机三段式且状态名含 state（规范 v1.10），default 回 IDLE 安全态。
=============================================================================
*/
module data_demux8 (
    input  wire         sys_clk,        // 125M 统一工作时钟
    input  wire         sys_rst_n,      // 低有效异步复位
    input  wire [7:0]   data_in,        // 内部格式 8bit 数据
    input  wire [2:0]   ctrl_in,        // {sof,eof,valid} 输入控制
    input  wire [2:0]   dst_ch_idx,     // 帧首给出的目标通道号 0..7
    input  wire [7:0]   out_ready,      // 8 路下游帧边界就绪
    output wire [7:0]   fifo_full,      // 8 路出口缓存满标志
    output wire [63:0]  data_out,       // 8 路内部格式数据，每路 8bit
    output wire [23:0]  ctrl_out,       // 8 路 {sof,eof,valid}，每路 3bit
    output wire [31:0]  in_frame_cnt,   // 入口完整帧计数
    output wire [255:0] out_frame_cnt,  // 8 出口帧计数，每路 32bit
    output wire [255:0] drop_cnt        // 8 出口整帧丢包计数，每路 32bit
    );

    localparam [1:0] DEMUX8_STATE_IDLE = 2'd0;  // 等待帧首并锁存目标通道
    localparam [1:0] DEMUX8_STATE_PASS = 2'd1;  // 整帧写入目标出口缓存
    localparam [1:0] DEMUX8_STATE_DROP = 2'd2;  // 目标出口满时整帧丢弃

    wire        in_valid;     // 输入数据有效位
    wire        in_sof;       // 输入帧首指示
    wire        in_eof;       // 输入帧尾指示
    wire [7:0]  fifo_empty;   // 8 路出口缓存空标志
    wire [79:0] fifo_rdata;   // 8 路 FWFT 读出，每路 10bit
    wire [7:0]  wr_en;        // 8 路缓存写使能
    wire [7:0]  rd_en;        // 8 路缓存读使能
    wire [9:0]  wr_data;      // 写入字，10bit = {sof,eof,data}
    reg  [1:0]  cur_state;    // 三段式 FSM 当前状态
    reg  [1:0]  nxt_state;    // 三段式 FSM 组合次态
    reg  [2:0]  sel_ch;       // 帧首锁存的目标通道号
    reg  [31:0] in_cnt;       // 入口帧计数
    reg  [255:0] out_cnt;     // 8 出口帧计数
    reg  [255:0] drop_cnt_r;  // 8 出口丢包计数

    assign in_valid  = ctrl_in[0];                 // 输入有效位
    assign in_sof    = ctrl_in[2];                 // 输入帧首位
    assign in_eof    = ctrl_in[1];                 // 输入帧尾位
    assign wr_data   = {in_sof, in_eof, data_in};  // 帧边界与字节打包
    assign in_frame_cnt = in_cnt;                  // 入口帧数输出
    assign out_frame_cnt = out_cnt;                // 出口帧数输出
    assign drop_cnt      = drop_cnt_r;             // 出口丢包输出

    /*
     8 路 2048B 出口缓存：只有选中的 sel_ch 在 PASS 态接收写入，其余通道保持不动。
     帧边界随字节一起入缓存，使下游 uart_tx_fmt_conv.v 可直接按 sof/eof 剥离 14B 内部头。
    */
    genvar ch_i;
    generate
        for (ch_i = 0; ch_i < 8; ch_i = ch_i + 1) begin : g_demux8_fifo
            assign wr_en[ch_i] = (cur_state == DEMUX8_STATE_PASS) && in_valid &&
                (sel_ch == ch_i[2:0]) && !fifo_full[ch_i];
            assign rd_en[ch_i] = out_ready[ch_i] && !fifo_empty[ch_i];
            assign data_out[ch_i*8 +: 8] = fifo_rdata[ch_i*10 +: 8];
            assign ctrl_out[ch_i*3 +: 3] = {fifo_rdata[ch_i*10 + 9],
                fifo_rdata[ch_i*10 + 8], rd_en[ch_i]};
            core_sync_fifo #(
                .C_DATA_WIDTH (10),
                .C_ADDR_WIDTH (11)
            ) u_ch_fifo (
            .clk         (sys_clk),                    // 125M 统一时钟
            .rst_n       (sys_rst_n),                  // 低有效复位
            .wr_en       (wr_en[ch_i]),                // 写使能
            .wr_data     (wr_data),                    // 写入字
            .rd_en       (rd_en[ch_i]),                // 读使能
            .rd_data     (fifo_rdata[ch_i*10 +: 10]),  // FWFT 读出字
            .full        (fifo_full[ch_i]),            // 满标志供整帧丢弃
            .empty       (fifo_empty[ch_i]),           // 空标志
            .almost_full (),                           // 不用近满
            .data_count  ()                            // 不用深度
            );
        end
    endgenerate

    /*
     组合次态：帧首目标满直接进入 DROP；PASS 态遇目标满亦切到 DROP 并等待 eof。
     整帧丢弃而非逐字节丢弃，是为了避免下游串口发送核心把半帧当成合法串口帧发出。
    */
    always @(*) begin
        nxt_state = cur_state;
        case (cur_state)
            DEMUX8_STATE_IDLE: begin
                if (in_valid && in_sof) begin
                    if (fifo_full[dst_ch_idx]) begin
                        nxt_state = DEMUX8_STATE_DROP;
                    end else begin
                        nxt_state = DEMUX8_STATE_PASS;
                    end
                end
            end
            DEMUX8_STATE_PASS: begin
                if (in_valid && (fifo_full[sel_ch] || in_eof)) begin
                    nxt_state = fifo_full[sel_ch] ? DEMUX8_STATE_DROP : DEMUX8_STATE_IDLE;
                end
            end
            DEMUX8_STATE_DROP: begin
                if (in_valid && in_eof) begin
                    nxt_state = DEMUX8_STATE_IDLE;
                end
            end
            default: begin
                nxt_state = DEMUX8_STATE_IDLE;
            end
        endcase
    end

    /*
     时序控制：帧首锁存 sel_ch 与丢包计数，帧尾更新入口计数，
     出口读出 eof 时累加该出口帧计数，实现入口/出口双向对账（DEC-20）。
     之所以在帧首锁存 sel_ch 而不是逐字节跟随 dst_ch_idx，是因为通道号仅在帧头有效，
     若帧中 dst_ch_idx 变化会导致同一帧被拆写到两个出口，破坏串口帧完整性。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state   <= DEMUX8_STATE_IDLE;
            sel_ch      <= 3'd0;
            in_cnt      <= 32'd0;
            out_cnt     <= 256'd0;
            drop_cnt_r  <= 256'd0;
        end else begin
            cur_state <= nxt_state;
            if (cur_state == DEMUX8_STATE_IDLE) begin
                if (in_valid && in_sof) begin
                    sel_ch <= dst_ch_idx;
                    if (fifo_full[dst_ch_idx]) begin
                        drop_cnt_r[dst_ch_idx*32 +: 32] <=
                            drop_cnt_r[dst_ch_idx*32 +: 32] + 32'd1;
                    end
                end
            end else if (cur_state == DEMUX8_STATE_PASS) begin
                if (in_valid && fifo_full[sel_ch]) begin
                    drop_cnt_r[sel_ch*32 +: 32] <=
                        drop_cnt_r[sel_ch*32 +: 32] + 32'd1;
                end else if (in_valid && in_eof) begin
                    in_cnt <= in_cnt + 32'd1;
                end
            end else if (cur_state == DEMUX8_STATE_DROP) begin
                if (in_valid && in_eof) begin
                    in_cnt <= in_cnt + 32'd1;
                end
            end
        end
    end

    /*
     8 路出口帧计数：逐路独立累加读出 eof 拍，便于定位单口拥塞。
     计数在读出 eof 拍累加，与入口计数分开统计。
    */
    genvar cnt_i;
    generate
        for (cnt_i = 0; cnt_i < 8; cnt_i = cnt_i + 1) begin : g_out_cnt
            always @(posedge sys_clk or negedge sys_rst_n) begin
                if (!sys_rst_n) begin
                    out_cnt[cnt_i*32 +: 32] <= 32'd0;
                end else if (rd_en[cnt_i] && fifo_rdata[cnt_i*10 + 8]) begin
                    out_cnt[cnt_i*32 +: 32] <= out_cnt[cnt_i*32 +: 32] + 32'd1;
                end
            end
        end
    endgenerate

endmodule
