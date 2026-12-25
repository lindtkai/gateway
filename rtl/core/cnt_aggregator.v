`timescale 1ns / 1ps

/*
=============================================================================
文件名    : cnt_aggregator.v
文件说明  : ICB CNT 统计事件汇总器，把各模块单调计数器增量转换成单拍事件送 reg_ctrl.v
功能      : 轮询扫描、增量计算、32 位回绕安全、读清零不重复计数
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 落地 A1 §3.18 与 DEC-20/DEC-37 统计汇总口径
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. A1 §3.18 与各模块统计计数分散在 125M 域产生，而 reg_ctrl.v 的 CNT 接口
2. 每拍只接受一组 {target, id, value} 事件（DEC-37）。本模块把各路单调递增的
3. 32 位计数器打包为源向量，按轮询顺序逐拍比较当前值与上次采样值，
4. 差值非零时输出一拍事件，把增量累加到 reg_ctrl.v 的对应统计寄存器。
5. 之所以比较增量而非直接给出瞬时计数值，是因为软件按 DEC-20 读寄存器后会清零；
6. 本模块保存上一次采样值，既不重复上报历史增量，也不受软件清零影响。
7. 32 位无符号减法天然支持计数器回绕，无需额外的溢出标志位。
8. 源数量参数化（默认 76 = 12 全局 + 8 串口通道 x 8 统计），便于 CAN 侧接入后扩展。
=============================================================================
*/
module cnt_aggregator #(
    parameter integer C_SRC_NUM = 76  // 统计源总数，12 全局 + 8 串口 x 8
)(
    input  wire                       sys_clk,           // 125M 统一工作时钟
    input  wire                       sys_rst_n,         // 低有效异步复位
    input  wire [C_SRC_NUM*32-1:0]    src_value,         // 各源 32bit 单调计数值
    input  wire [C_SRC_NUM*5-1:0]     src_target,        // 各源目标编号 0..7=CAN 8..15=串口 16=全局
    input  wire [C_SRC_NUM*4-1:0]     src_id,            // 各源统计计数器编号 0..11
    output reg                        cnt_event_valid,   // 统计事件有效脉冲
    output reg  [4:0]                 cnt_event_target,  // 统计目标编号
    output reg  [3:0]                 cnt_event_id,      // 统计计数器编号
    output reg  [31:0]                cnt_event_value    // 本拍增量值
    );

    reg  [31:0] last_value [0:C_SRC_NUM-1];  // 各源上次已上报的采样值
    reg  [6:0]  src_idx;                     // 轮询扫描索引 0..C_SRC_NUM-1
    wire [31:0] cur_val;                     // 当前选中源的瞬时计数值
    wire [31:0] delta;                       // 当前源相对上次采样的增量
    wire [4:0]  cur_target;                  // 当前源目标编号
    wire [3:0]  cur_id;                      // 当前源计数器编号
    assign cur_val    = src_value[src_idx*32 +: 32];
    assign delta      = cur_val - last_value[src_idx];
    assign cur_target = src_target[src_idx*5 +: 5];
    assign cur_id     = src_id[src_idx*4 +: 4];

    /*
     轮询扫描：每拍推进一个源，仅在增量非零时拉高事件有效并刷新该源采样值。
     全扫描一轮耗时 C_SRC_NUM 拍（默认 76 拍，约 0.6us @125M），
     远小于软件读计数周期，不会造成统计积压。
    */
    integer init_i;
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cnt_event_valid  <= 1'b0;
            cnt_event_target <= 5'd16;
            cnt_event_id     <= 4'd0;
            cnt_event_value  <= 32'd0;
            src_idx          <= 7'd0;
            for (init_i = 0; init_i < C_SRC_NUM; init_i = init_i + 1) begin
                last_value[init_i] <= 32'd0;
            end
        end else begin
            if (src_idx == C_SRC_NUM - 1) begin
                src_idx <= 7'd0;
            end else begin
                src_idx <= src_idx + 7'd1;
            end
            cnt_event_valid <= (delta != 32'd0);
            if (delta != 32'd0) begin
                cnt_event_target <= cur_target;
                cnt_event_id     <= cur_id;
                cnt_event_value  <= delta;
                last_value[src_idx] <= cur_val;
            end
        end
    end

endmodule
