`timescale 1ns / 1ps

/*
=============================================================================
文件名    : core_sync_fifo.v
文件说明  : 跨子系统公共同步 FIFO，供 §3.4/§3.6/§3.12 等 2048B 入口缓存复用
功能      : 参数化同时钟 FIFO，FWFT 组合输出，支持 almost_full 与占用深度指示
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 15:30
语言      : Verilog-2005
版本      : v1.1
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-031 从 rtl/uart/ip/sync_fifo.v 抽象为公共核心单元（DEC-13）
v1.1  2026-12-25 15:30  lindt  PRB-033 由 rtl/core/ 迁回 rtl/common/，
                              归位跨子系统公共单元，模块名与接口语义不变
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块是 A1 §3.4/§3.6/§3.12 等汇聚与分发模块的公共 2048B 缓存单元，
2. 与 rtl/uart/ip/sync_fifo.v 同语义（FWFT 组合输出，rd_en 在时钟沿推进读指针），
3. 独立放在 rtl/common/ 供跨 CAN/UART 子系统复用，避免业务核心依赖 UART 专用 IP 目录。
4. 数据宽度参数化：汇聚模块存 10bit（8bit 数据 + sof/eof 控制位），
5. 字节容量仍为 2048B（DEC-13），额外 2bit 为 A1 附.5 的帧边界控制位。
6. 指针扩展一位区分满/空，格雷码不用于同时钟 FIFO，直接二进制比较即可。
7. 复位为低有效异步复位，同时清零读写指针与计数，保证上电后空标志确定。
=============================================================================
*/
module core_sync_fifo #(
    parameter integer C_DATA_WIDTH = 10,  // 数据位宽，含 8bit 数据与 sof/eof
    parameter integer C_ADDR_WIDTH = 11   // 11bit 地址对应 2048 深度
)(
    input  wire                    clk,          // 统一 125M 工作时钟
    input  wire                    rst_n,        // 低有效异步复位
    input  wire                    wr_en,        // 写使能，满时忽略
    input  wire [C_DATA_WIDTH-1:0] wr_data,      // 写入数据
    input  wire                    rd_en,        // 读使能，空时保持不变
    output wire [C_DATA_WIDTH-1:0] rd_data,      // FWFT 组合读出数据
    output wire                    full,         // 满标志，用于整帧丢包判定
    output wire                    empty,        // 空标志
    output wire                    almost_full,  // 近满标志，深度减 4 时置位
    output wire [C_ADDR_WIDTH:0]   data_count    // 占用深度
    );

    wire                    wr_allow;                         // 未满时的实际写使能
    wire                    rd_allow;                         // 非空时的实际读使能
    reg  [C_ADDR_WIDTH:0]   wr_ptr;                           // 写指针，扩展位区分满
    reg  [C_ADDR_WIDTH:0]   rd_ptr;                           // 读指针，扩展位区分满
    reg  [C_DATA_WIDTH-1:0] mem [0:(1 << C_ADDR_WIDTH) - 1];  // 存储体，推断为 BRAM

    wire                    ptr_msb_diff;  // 读写指针最高位不同
    wire                    ptr_low_eq;    // 读写指针低位相等
    assign ptr_msb_diff = (wr_ptr[C_ADDR_WIDTH] != rd_ptr[C_ADDR_WIDTH]);   // 扩展位差异指示
    assign ptr_low_eq   = (wr_ptr[C_ADDR_WIDTH-1:0] == rd_ptr[C_ADDR_WIDTH-1:0]);
    assign full        = ptr_msb_diff && ptr_low_eq;               // 最高位不同且低位相等即满
    assign empty       = (wr_ptr == rd_ptr);                       // 指针完全相等即空
    assign data_count  = wr_ptr - rd_ptr;                          // 当前占用深度
    assign almost_full = data_count >= ((1 << C_ADDR_WIDTH) - 4);  // 剩余不足 4 拍置近满
    assign wr_allow    = wr_en && !full;                           // 满时丢弃写入，避免覆盖
    assign rd_allow    = rd_en && !empty;                          // 空时读指针保持
    assign rd_data     = mem[rd_ptr[C_ADDR_WIDTH-1:0]];            // FWFT：组合输出读指针处数据

    /*
     写指针与存储体：仅在 wr_allow 有效拍写入并递增指针，满时自然丢弃。
    */
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= {(C_ADDR_WIDTH + 1){1'b0}};
        end else if (wr_allow) begin
            mem[wr_ptr[C_ADDR_WIDTH-1:0]] <= wr_data;
            wr_ptr <= wr_ptr + 1'b1;
        end
    end

    /*
     读指针：rd_allow 有效拍推进，FWFT 输出在推进前已稳定可见。
    */
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_ptr <= {(C_ADDR_WIDTH + 1){1'b0}};
        end else if (rd_allow) begin
            rd_ptr <= rd_ptr + 1'b1;
        end
    end

endmodule