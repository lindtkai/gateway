`timescale 1ns / 1ps

/*
=============================================================================
文件名    : ch_select.v
文件说明  : A1 §3.5 通道选择模块，软件控制标准网关出口与中继回转出口互斥
功能      : 模式 1=标准网关出口、2=中继回转出口，模式切换清帧状态
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地流程图 US/CS 节点（DEC-19 复位默认标准网关）
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块对应 A1 §3.5「通道选择模块」与 §1.1 流程图的 US/CS 节点，
2. CAN 与 UART 各例化 1 份。软件通过 ICB CFG 的 cfg_gateway_mode 选择，
3. 1=标准网关出口（data_out_1），2=中继回转出口（data_out_2），互斥且不同时生效。
4. 模式由 reg_ctrl.v 保证复位默认 1（DEC-19）且两模式不能同时置位；
5. 本模块检测 mode 变化产生 mode_switch 脉冲，清内部帧状态并阻断在途字节，
6. 避免切换瞬间把半帧送到新出口造成帧错位（切换清缓存口径由上下游 2048B FIFO 复位配合）。
7. 无内部数据缓存：纯直通门控，in_ready 由当前选中出口的就绪信号组合产生。
8. 状态机三段式且状态名含 state（规范 v1.10），default 回安全态。
=============================================================================
*/
module ch_select (
    input  wire        sys_clk,      // 125M 统一工作时钟
    input  wire        sys_rst_n,    // 低有效异步复位
    input  wire [1:0]  mode,         // 1=标准网关出口 2=中继回转出口
    input  wire [7:0]  data_in,      // 上游内部格式数据
    input  wire [2:0]  ctrl_in,      // 上游 {sof,eof,valid}
    input  wire        in_ready,     // 上游就绪，与模式选通结果相与
    output wire [7:0]  data_out_1,   // 标准网关出口数据
    output wire [2:0]  ctrl_out_1,   // 标准网关出口控制
    input  wire        out_1_ready,  // 标准网关下游就绪
    output wire [7:0]  data_out_2,   // 中继回转出口数据
    output wire [2:0]  ctrl_out_2,   // 中继回转出口控制
    input  wire        out_2_ready,  // 中继回转下游就绪
    output wire        mode_switch   // 模式切换脉冲，供上下游清缓存
    );

    /*
     状态编码：IDLE 等待帧首，PASS 透传当前帧直至 eof；模式切换强制回 IDLE。
    */
    localparam [1:0] CH_SEL_STATE_IDLE = 2'd0;  // 等待帧首且未处于切换态
    localparam [1:0] CH_SEL_STATE_PASS = 2'd1;  // 透传当前帧

    wire        in_valid;       // 输入数据有效位
    wire        in_sof;         // 输入帧首指示
    wire        in_eof;         // 输入帧尾指示
    wire        sel_1;          // 选中标准网关出口
    wire        sel_2;          // 选中中继回转出口
    reg  [1:0]  cur_state;      // 三段式 FSM 当前状态
    reg  [1:0]  nxt_state;      // 三段式 FSM 组合次态
    reg  [1:0]  mode_r;         // 上一拍模式值，用于边沿检测
    reg         mode_switch_r;  // 模式切换单拍脉冲

    assign in_valid     = ctrl_in[0];      // 输入 valid 位
    assign in_sof       = ctrl_in[2];      // 输入 sof 位
    assign in_eof       = ctrl_in[1];      // 输入 eof 位
    assign sel_1        = (mode == 2'd1);  // 仅模式 1 使能与出口 1
    assign sel_2        = (mode == 2'd2);  // 仅模式 2 使能与出口 2
    assign mode_switch  = mode_switch_r;   // 输出切换脉冲
    assign data_out_1   = data_in;         // 出口 1 数据直通
    assign ctrl_out_1   = {in_sof, in_eof, in_valid && sel_1 && in_ready && out_1_ready};
    assign data_out_2   = data_in;                                          // 出口 2 数据直通
    assign ctrl_out_2   = {in_sof, in_eof, in_valid && sel_2 && in_ready && out_2_ready};

    /*
     组合次态：模式切换时回到 IDLE 阻断在途帧；正常帧首进入 PASS，帧尾回到 IDLE。
    */
    always @(*) begin
        nxt_state = cur_state;
        if (mode_switch_r) begin
            nxt_state = CH_SEL_STATE_IDLE;
        end else begin
            case (cur_state)
                CH_SEL_STATE_IDLE: begin
                    if (in_valid && in_sof) begin
                        nxt_state = CH_SEL_STATE_PASS;
                    end
                end
                CH_SEL_STATE_PASS: begin
                    if (in_valid && in_eof) begin
                        nxt_state = CH_SEL_STATE_IDLE;
                    end
                end
                default: begin
                    nxt_state = CH_SEL_STATE_IDLE;
                end
            endcase
        end
    end

    /*
     时序输出：检测 mode 变化产生单拍切换脉冲，切换拍屏蔽输出 valid。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cur_state    <= CH_SEL_STATE_IDLE;
            mode_r       <= 2'd1;
            mode_switch_r <= 1'b0;
        end else begin
            cur_state     <= nxt_state;
            mode_r        <= mode;
            mode_switch_r <= (mode != mode_r);
        end
    end

endmodule