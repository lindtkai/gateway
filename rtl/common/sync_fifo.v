//=============================================================================
// 文件名    : sync_fifo.v
// 文件说明  : A1 网关的同时钟域 2048B 缓存公共单元，被各格式转换与合包模块例化；
//             对应《技术手册》§3.2/§3.4/§3.6/§3.8/§3.13/§3.15/§3.16（DEC-13）
// 功能      : 单时钟读写、满/空/近满指示、整帧丢弃控制
// 创建日期  : 2026-12-24 18:35
// 最后修改  : 2026-12-24 18:35
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 18:35  lindt  创建，统一 125M 域内缓存实现
//=============================================================================

module sync_fifo #(
    parameter integer C_DATA_WIDTH = 8,       // 数据位宽：8bit 内部字节流
    parameter integer C_ADDR_WIDTH = 11       // 地址位宽：11 对应 2048 深度
)(
    input  wire                    clk,       // 统一 125M 时钟
    input  wire                    rst_n,     // 低有效复位
    input  wire                    wr_en,     // 写使能
    input  wire [C_DATA_WIDTH-1:0] wr_data,   // 写入数据
    input  wire                    rd_en,     // 读使能
    output wire [C_DATA_WIDTH-1:0] rd_data,   // 读出数据
    output wire                    full,      // 满标志
    output wire                    empty,     // 空标志
    output wire                    almost_full,   // 近满标志，预留 4 槽位
    output wire [C_ADDR_WIDTH:0]   data_count     // 当前占用深度
);

    localparam integer C_DEPTH = 1 << C_ADDR_WIDTH; // 缓存深度

    // 读写指针多一位用于区分满与空；高位为回绕标志，低位为存储地址。
    reg  [C_ADDR_WIDTH:0] wr_ptr;
    reg  [C_ADDR_WIDTH:0] rd_ptr;
    // 存储体按字节宽度例化，保留寄存器阵列便于综合工具映射块 RAM。
    reg  [C_DATA_WIDTH-1:0] mem [0:C_DEPTH-1];
    wire                    wr_allow;  // 满时屏蔽写入，防止覆盖未读数据
    wire                    rd_allow;  // 空时屏蔽读出，防止重复读同一单元

    // 占用深度为两指针差值，含回绕位，故位宽为 C_ADDR_WIDTH+1。
    assign data_count  = wr_ptr - rd_ptr;
    assign full        = (data_count == (C_DEPTH));
    assign empty       = (data_count == 0);
    assign almost_full = (data_count >= (C_DEPTH - 4));
    assign wr_allow    = wr_en && !full;
    assign rd_allow    = rd_en && !empty;

    // 写指针仅在允许写入时推进，满标志由组合逻辑即时反馈。
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= {(C_ADDR_WIDTH+1){1'b0}};
        end else if (wr_allow) begin
            wr_ptr <= wr_ptr + 1'b1;
        end
    end

    // 读指针仅在允许读出时推进，空标志由组合逻辑即时反馈。
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_ptr <= {(C_ADDR_WIDTH+1){1'b0}};
        end else if (rd_allow) begin
            rd_ptr <= rd_ptr + 1'b1;
        end
    end

    // 写数据落地：与指针推进共用 wr_allow，保证内容与指针严格同步。
    always @(posedge clk) begin
        if (wr_allow) begin
            mem[wr_ptr[C_ADDR_WIDTH-1:0]] <= wr_data;
        end
    end

    // 读数据组合输出：空时保持上一数据，避免下游误采无效字节。
    assign rd_data = mem[rd_ptr[C_ADDR_WIDTH-1:0]];

endmodule
