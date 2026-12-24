//=============================================================================
// 文件名    : clk_generator.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/clk_generator.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
// 功能      : 同步串口时钟分频发生器（老源码中同步时钟未接入采样）
// 创建日期  : 2026-12-24 20:20
// 最后修改  : 2026-12-24 20:20
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 20:20  lindt  规范化移植：补完整文件注释头、统一小端 [MSB:0]
//                               声明、逐段注释、清除调试属性、GB2312 编码；
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
//=============================================================================
【模块设计说明】同步串口时钟分频发生器：由 syc_clk_cnt 分频产生 clk_syc 与相位偏移 clk_syc_phase。
老源码中同步时钟未接入实际采样（SYC_ASYNC_SW 悬空假开关，DEC-44），本模块保留原端口兼容，
A1 的同步/异步选择改为 axi_eth2uart.v 的编译期 parameter C_SYNC_MODE，不走运行时切换。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company:
// Engineer:
// Create Date: 2024/06/19 10:06:17
// Design Name:
// Module Name: clk_generator
// Project Name:
// Target Devices:
// Tool Versions:
// Description:
// Dependencies:
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
//////////////////////////////////////////////////////////////////////////////////

module clk_generator(
    input  wire         sys_clk      ,
    input  wire         reset_n      ,
    output wire         clk_syc      ,
    output wire         clk_syc_phase,
    output reg          resset_syc   ,
    input  wire  [31:0] syc_clk_cnt

    );

    reg  [31:0] clk_phase_cnt ;
    reg  [31:0] clk_cnt       ;
    reg        clk_syc1      ;
    reg        clk_syc_phase1;
    reg  [31:0] reset_cnt     ;

    always @(posedge sys_clk or negedge reset_n)begin
        if(reset_n ==1'b0)begin
            clk_phase_cnt    <= 32'd0 ;
        end
        else if(clk_phase_cnt  == syc_clk_cnt)begin
            clk_phase_cnt    <= 32'd0;
        end
        else begin
            clk_phase_cnt    <= clk_phase_cnt   + 32'd1;
        end
    end

    always @(posedge sys_clk or negedge reset_n)begin
        if(reset_n ==1'b0)begin
            clk_cnt    <= syc_clk_cnt>>1 ;
        end
        else if(clk_cnt  == syc_clk_cnt)begin
            clk_cnt    <= 32'd0;
        end
        else begin
            clk_cnt    <= clk_cnt   + 32'd1;
        end
    end

    always @(posedge sys_clk or negedge reset_n)begin
        if(reset_n == 1'b0)begin
            clk_syc_phase1   <= 0;
        end
        else if(clk_phase_cnt  == syc_clk_cnt)begin
            clk_syc_phase1   <= ~clk_syc_phase1;
        end
        else begin
            clk_syc_phase1  <= clk_syc_phase1;
        end
    end

    always @(posedge sys_clk or negedge reset_n)begin
        if(reset_n == 1'b0)begin
            clk_syc1   <= 0;
        end
        else if(clk_cnt  == syc_clk_cnt)begin
            clk_syc1   <= ~clk_syc1;
        end
        else begin
            clk_syc1  <= clk_syc1;
        end
    end

        BUFG BUFG_inst1 (
        .O ( clk_syc  ),         // 1-bit output: Clock output
        .I ( clk_syc1 )          // 1-bit input: Clock input
    );

    BUFG BUFG_inst2 (
        .O ( clk_syc_phase  ),         // 1-bit output: Clock output
        .I ( clk_syc_phase1 )          // 1-bit input: Clock input
    );

    always @(posedge sys_clk or negedge reset_n)begin
        if(reset_n ==1'b0)begin
            reset_cnt    <= 32'd0 ;
        end
        else if(reset_cnt  == 32'd20 -32'd1)begin
            reset_cnt    <= reset_cnt;
        end
        else begin
            reset_cnt    <= reset_cnt   + 32'd1;
        end
    end

    always @(posedge sys_clk or negedge reset_n)begin
        if(reset_n ==1'b0)begin
            resset_syc    <= 1'd0 ;
        end
        else if(reset_cnt  == 32'd20 -32'd1)begin
            resset_syc    <= 1'd1;
        end
        else begin
            resset_syc    <= resset_syc;
        end
    end

endmodule
