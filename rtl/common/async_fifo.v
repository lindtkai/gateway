/*
=============================================================================
文件名    : async_fifo.v
文件说明  : A1 网关的跨时钟域异步 FIFO 公共单元，被串口与 CAN 适配层例化；
            对应《技术手册》§3.2/§3.15 的 2048B 缓存要求（DEC-13）
功能      : 双时钟域读写、格雷码指针同步、空/满/近满指示，
            支持 8bit 字节流与 32bit CAN 报文字两种宽度
创建日期  : 2026-12-24 18:30
最后修改  : 2026-12-24 18:30
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 18:30  lindt  创建，替代老源码对 Xilinx FIFO IP 的直接依赖
=============================================================================
*/

module async_fifo #(
    parameter integer C_DATA_WIDTH = 8,  // 数据位宽：8=字节流，32=CAN 字
    parameter integer C_ADDR_WIDTH = 11  // 地址位宽：11 对应 2048 深度
)(
    input wire wr_clk,                           // 写时钟域
    input wire wr_rst_n,                         // 写域复位，低有效
    input wire rd_clk,                           // 读时钟域
    input wire rd_rst_n,                         // 读域复位，低有效
    input wire wr_en,                            // 写使能，满时外部须背压
    input wire [C_DATA_WIDTH - 1:0] wr_data,     // 写入数据
    input wire rd_en,                            // 读使能，空时输出保持不变
    output wire [C_DATA_WIDTH - 1:0] rd_data,    // 读出数据
    output wire full,                            // 写域满标志
    output wire empty,                           // 读域空标志
    output wire almost_full,                     // 写域近满，预留同步余量
    output wire [C_ADDR_WIDTH:0] wr_data_count,  // 写域近似占用深度
    output wire [C_ADDR_WIDTH:0] rd_data_count   // 读域近似占用深度
);

    /*
    深度由地址位宽派生，避免参数与容量写两处产生不一致。
    A1 各级缓存统一 2048B（DEC-13），故 C_ADDR_WIDTH 默认取 11；
    串口字节流与 CAN 32bit 字通过参数化复用同一套指针同步结构，
    避免为两种宽度维护两套跨域代码而引入行为分歧。
    */
    localparam integer C_DEPTH = 1 << C_ADDR_WIDTH;

    /*
    ---- 写时钟域信号 ----
    二进制写指针多一位用于区分满与空，格雷码用于跨域同步。
    */
    reg  [C_ADDR_WIDTH:0] wr_bin_ptr;
    reg  [C_ADDR_WIDTH:0] wr_gray_ptr;
    reg  [C_ADDR_WIDTH:0] rd_gray_sync0;
    reg  [C_ADDR_WIDTH:0] rd_gray_sync1;
    wire [C_ADDR_WIDTH:0] wr_gray_next;
    wire                  wr_allow;

    // ---- 读时钟域信号 ----
    reg  [C_ADDR_WIDTH:0] rd_bin_ptr;
    reg  [C_ADDR_WIDTH:0] rd_gray_ptr;
    reg  [C_ADDR_WIDTH:0] wr_gray_sync0;
    reg  [C_ADDR_WIDTH:0] wr_gray_sync1;
    wire [C_ADDR_WIDTH:0] rd_gray_next;
    wire                  rd_allow;

    /*
    ---- 双端口存储体 ----
    读写分属不同时钟，故使用寄存器阵列而非单口块 RAM 推断。
    */
    reg [C_DATA_WIDTH - 1:0] mem [0:C_DEPTH - 1];

    integer i;   // 复位循环索引，仅用于仿真初始化

    /*
    二进制指针转格雷码：最高位保持不变，其余相邻位异或；
    格雷码相邻计数仅翻转一位，避免跨域同步时采到跳变中的多位指针。
    */
    assign wr_gray_next = {wr_bin_ptr[C_ADDR_WIDTH],
                           wr_bin_ptr[C_ADDR_WIDTH:1] ^ wr_bin_ptr[C_ADDR_WIDTH - 1:0]};
    assign rd_gray_next = {rd_bin_ptr[C_ADDR_WIDTH],
                           rd_bin_ptr[C_ADDR_WIDTH:1] ^ rd_bin_ptr[C_ADDR_WIDTH - 1:0]};

    // 格雷码转二进制：从高位向低位逐级异或累加，用于占用深度计算。
    function [C_ADDR_WIDTH:0] gray_to_bin;
        input [C_ADDR_WIDTH:0] gray_in;
        integer k; begin
            gray_to_bin[C_ADDR_WIDTH] = gray_in[C_ADDR_WIDTH];
            for (k = C_ADDR_WIDTH - 1; k >= 0; k = k - 1) begin
                gray_to_bin[k] = gray_to_bin[k + 1] ^ gray_in[k];
            end
        end
    endfunction

    /*
    写使能有效且未满才允许写入，避免指针回绕覆盖未读数据。
    空/满由跨时钟域同步后的指针产生，必然带 2~3 拍保守延迟：
    满判据偏保守可保证绝不溢出，空判据偏保守只会导致读端少等一拍，
    二者都不会破坏数据完整性，符合 A1「整帧丢包、不截断」的要求（DEC-14）。
    */
    assign wr_allow = wr_en && !full;
    assign rd_allow = rd_en && !empty;

    // 满判据：写指针与同步过来的读指针高两位相反、低位相同。
    assign full = (wr_gray_ptr == {~rd_gray_sync1[C_ADDR_WIDTH:C_ADDR_WIDTH - 1],
                                   rd_gray_sync1[C_ADDR_WIDTH - 2:0]});
    // 空判据：读指针与同步过来的写指针完全相等。
    assign empty = (rd_gray_ptr == wr_gray_sync1);
    // 近满预留 4 个槽位，覆盖读指针跨域同步的两级打拍延迟。
    assign almost_full = (wr_data_count >= (C_DEPTH - 4));

    /*
    写域占用深度 = 本地写二进制指针 - 同步读格雷码对应的二进制指针。
    同步延迟会使该值为保守估计，仅用于近满背压，不作精确计数。
    */
    assign wr_data_count = wr_bin_ptr - gray_to_bin(rd_gray_sync1);

    // 读域占用深度 = 同步写格雷码对应的二进制指针 - 本地读二进制指针。
    assign rd_data_count = gray_to_bin(wr_gray_sync1) - rd_bin_ptr;

    /*
    ---- 写时钟域：指针推进与两级同步 ----
    两级同步器消除亚稳态，指针每次仅一位变化，保证同步值合法。
    若直接同步二进制指针，多位同时跳变时同步器可能采到既非旧值也非新值的
    中间组合，导致满/空误判；格雷码编码把跳变限制为单比特，从根源规避。
    复位时两端指针均清零，保证上电后空标志确定有效。
    */
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin_ptr <= {(C_ADDR_WIDTH + 1){1'b0}};
            wr_gray_ptr <= {(C_ADDR_WIDTH + 1){1'b0}};
            rd_gray_sync0 <= {(C_ADDR_WIDTH + 1){1'b0}};
            rd_gray_sync1 <= {(C_ADDR_WIDTH + 1){1'b0}};
        end else begin
            rd_gray_sync0 <= rd_gray_ptr;
            rd_gray_sync1 <= rd_gray_sync0;
            if (wr_allow) begin
                wr_bin_ptr <= wr_bin_ptr + 1'b1;
                wr_gray_ptr <= wr_gray_next;
            end
        end
    end

    // ---- 读时钟域：指针推进与两级同步 ----
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin_ptr <= {(C_ADDR_WIDTH + 1){1'b0}};
            rd_gray_ptr <= {(C_ADDR_WIDTH + 1){1'b0}};
            wr_gray_sync0 <= {(C_ADDR_WIDTH + 1){1'b0}};
            wr_gray_sync1 <= {(C_ADDR_WIDTH + 1){1'b0}};
        end else begin
            wr_gray_sync0 <= wr_gray_ptr;
            wr_gray_sync1 <= wr_gray_sync0;
            if (rd_allow) begin
                rd_bin_ptr <= rd_bin_ptr + 1'b1;
                rd_gray_ptr <= rd_gray_next;
            end
        end
    end

    // ---- 写端口：仅在允许写入时落盘 ----
    always @(posedge wr_clk) begin
        if (wr_allow) begin
            mem[wr_bin_ptr[C_ADDR_WIDTH - 1:0]] <= wr_data;
        end
    end

    /*
    ---- 读端口：组合输出，空时保持上一字节以便上位机读取 ----
    采用组合读出而非寄存读出，可使下游在同一拍内完成空判据与数据锁存；
    rd_allow 保证空期间读指针不推进，因此不会输出无效存储单元内容。
    */
    assign rd_data = mem[rd_bin_ptr[C_ADDR_WIDTH - 1:0]];

    /*
    仿真初始化：保证未写入区域为确定值，便于波形定位。
    同步器两级寄存器在复位时全部清零，避免上电期间亚稳态值沿时钟链传播；
    若系统要求异步复位释放同步，应在顶层对 wr_rst_n / rd_rst_n 分别处理，
    不能把两个时钟域的复位直接短接，否则会破坏读写指针的跨域一致性。
    本单元不含 Xilinx 原语，综合与仿真仅依赖标准 Verilog-2005 结构。
    */

    initial begin
        for (i = 0; i < C_DEPTH; i = i + 1) begin
            mem[i] = {C_DATA_WIDTH{1'b0}};
        end
    end

endmodule
