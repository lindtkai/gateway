/*
=============================================================================
文件名    : clk_generator.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/clk_generator.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 同步串口时钟分频发生器（老源码中同步时钟未接入采样）
创建日期  : 2026-12-24 20:20
最后修改  : 2026-12-24 20:20
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 20:20  lindt  规范化移植：补完整文件注释头、统一小端 [MSB:0]
                              声明、逐段注释、清除调试属性、GB2312 编码；
                              阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
=============================================================================
*/
/*
【模块设计说明】同步串口时钟分频发生器：由 syc_clk_cnt 分频产生 clk_syc 与相位偏移 clk_syc_phase。
老源码中同步时钟未接入实际采样（SYC_ASYNC_SW 悬空假开关，DEC-44），本模块保留原端口兼容，
A1 的同步/异步选择改为 axi_eth2uart.v 的编译期 parameter C_SYNC_MODE，不走运行时切换。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
`timescale 1ns / 1ps

    /*
     设计约束与实现取舍（为什么保留分频器却不做运行时切换）：
     1. 同步串口需要一路与采样数据具确定相位关系的位时钟，且接收端通常要求 90° 相位偏移的时钟在数据
     眼图中心采样；本模块用同一 syc_clk_cnt 产生 clk_syc 与 clk_syc_phase 两路相位错开的方波，
     避免两个独立计数器因复位或软件改写分频值不同步导致采样沿漂移。
     2. clk_cnt 复位预装 syc_clk_cnt >> 1，使 clk_syc 与 clk_syc_phase 起点相差约半个分频周期；
     syc_clk_cnt 为 0 时两路计数器会持续保持终值，不会无限自增，软件需保证分频值 ≥ 2。
     3. 两路时钟均经 BUFG 上全局时钟网络，降低片内偏斜；直接由寄存器输出会引入较大布线延迟与毛刺。
     4. resset_syc 在复位后延迟 20 个 sys_clk 周期才释放，用于等待 BUFG 与同步串口对端时钟稳定，
     防止对端尚未完成 PLL 锁定时提前采样到无效位；信号名保留老源码拼写以兼容上层例化。
     5. DEC-44 核查结论：老源码 SYC_ASYNC_SW 为悬空假开关，同步时钟并未接入采样数据通路。
     A1 把同步/异步选择上提为 axi_eth2uart.v 的编译期 parameter C_SYNC_MODE，综合期裁剪
     同步路径，本模块仅作为同步模式下的时钟源保留，不再接受运行时切换。
    */
module clk_generator(
    input  wire         sys_clk      ,
    input  wire         reset_n      ,
    output wire         clk_syc      ,
    output wire         clk_syc_phase,
    output reg          resset_syc   ,
    input  wire  [31:0] syc_clk_cnt

    );

    /*
     两路相位时钟各用独立计数器：clk_cnt 预装 syc_clk_cnt>>1 使 clk_syc 与
     clk_syc_phase 起点相差半个分频周期，省去额外相位状态机；
     reset_cnt 计数 20 拍后释放 resset_syc，等待 BUFG 与对端时钟稳定。
    */
    reg  [31:0] clk_phase_cnt;   // 相位时钟分频计数，到 syc_clk_cnt 清零并翻转
    reg  [31:0] clk_cnt;         // 主同步时钟分频计数，初值半周期实现相位错开
    reg         clk_syc1;        // 主同步方波寄存，经 BUFG 输出 clk_syc
    reg         clk_syc_phase1;  // 90° 相位方波寄存，经 BUFG 输出 clk_syc_phase
    reg  [31:0] reset_cnt;       // 复位展宽计数，满 20 拍才释放 resset_syc

    /*
     相位时钟分频计数：syc_clk_cnt 为周期终值，计数到终值清零，产生 50% 占空比翻转节拍；
     与 clk_cnt 分离计数器是为了让两路输出相位可错开而无需额外相位状态机。
    */
    always @(posedge sys_clk or negedge reset_n)begin
        if (reset_n == 1'b0)begin
            clk_phase_cnt <= 32'd0;
        end else if (clk_phase_cnt == syc_clk_cnt)begin
            clk_phase_cnt <= 32'd0;
        end else begin
            clk_phase_cnt <= clk_phase_cnt + 32'd1;
        end
    end

    /*
     主时钟分频计数：复位时预装半周期值，使主时钟与相位时钟的翻沿天然错开半个分频周期；
     这样同步串口 TX/RX 可在数据位中心取样，而不必依赖板级延迟线。
    */
    always @(posedge sys_clk or negedge reset_n)begin
        if (reset_n == 1'b0)begin
            clk_cnt <= syc_clk_cnt >> 1;
        end else if (clk_cnt == syc_clk_cnt)begin
            clk_cnt <= 32'd0;
        end else begin
            clk_cnt <= clk_cnt + 32'd1;
        end
    end

    always @(posedge sys_clk or negedge reset_n)begin
        if (reset_n == 1'b0)begin
            clk_syc_phase1 <= 0;
        end else if (clk_phase_cnt == syc_clk_cnt)begin
            clk_syc_phase1 <= ~clk_syc_phase1;
        end else begin
            clk_syc_phase1 <= clk_syc_phase1;
        end
    end

    always @(posedge sys_clk or negedge reset_n)begin
        if (reset_n == 1'b0)begin
            clk_syc1 <= 0;
        end else if (clk_cnt == syc_clk_cnt)begin
            clk_syc1 <= ~clk_syc1;
        end else begin
            clk_syc1 <= clk_syc1;
        end
    end

    /*
     寄存器翻转产生的方波经全局时钟缓冲后输出，避免组合毛刺与局部时钟树偏斜；
     两路 BUFG 使用相同器件类型，保证 clk_syc 与 clk_syc_phase 的传输延迟匹配。
    */
        BUFG BUFG_inst1 (
        .O (clk_syc),  // 1-bit output: Clock output
        .I (clk_syc1)   // 1-bit input: Clock input
    );

    BUFG BUFG_inst2 (
        .O (clk_syc_phase),  // 1-bit output: Clock output
        .I (clk_syc_phase1)   // 1-bit input: Clock input
    );

    /*
     同步域复位展宽计数：20 拍延时是给对端同步串口与时钟网络留出稳定窗口，
     计数到 19 后保持不再自增，避免长期翻转增加功耗。
    */
    always @(posedge sys_clk or negedge reset_n)begin
        if (reset_n == 1'b0)begin
            reset_cnt <= 32'd0;
        end else if (reset_cnt == 32'd20 - 32'd1)begin
            reset_cnt <= reset_cnt;
        end else begin
            reset_cnt <= reset_cnt + 32'd1;
        end
    end

    always @(posedge sys_clk or negedge reset_n)begin
        if (reset_n == 1'b0)begin
            resset_syc <= 1'd0;
        end else if (reset_cnt == 32'd20 - 32'd1)begin
            resset_syc <= 1'd1;
        end else begin
            resset_syc <= resset_syc;
        end
    end

endmodule
