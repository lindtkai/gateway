// 自检用：注释 4 行，代码 6 行 → 期望 66.7% FAIL
// 第二行注释
module ratio_bad;
    reg a;
    // 为什么用组合逻辑
    always @(*) begin
        a = 1'b0;   // 默认值防 latch
    end
endmodule
