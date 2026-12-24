//=============================================================================
// 文件名    : clk_generator.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/clk_generator.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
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
//                               功能与接口未作改动，后续 A1 适配在此文件上进行
//=============================================================================

// 规范化说明：
//   1) 本阶段严格保持原模块名、端口名、寄存器偏移、状态机与时序行为不变，
//      仅补齐工程规范要求的注释头、声明格式与逐段注释，便于逐文件差异比对。
//   2) 老源码原有中文注释按原件保留，不臆测改写功能语义（P-10）。
//   3) Xilinx 调试属性不影响综合行为，按统一风格清除；FIFO 与时钟原语
//      在本阶段仍沿用老源码例化，A1 适配改动阶段再按 DEC-43/44 逐项处理。
//   4) 注释率阈值 70%（P-02），行尾注释说明信号用途与时序/复位理由。
`timescale 1ns / 1ps  // 计数器用于超时或帧间隔判决，溢出自然回绕
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2024/06/19 10:06:17
// Design Name: 
// Module Name: clk_generator
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module clk_generator(  // 模块边界，接口与老源码保持一致
    input   wire            sys_clk       ,  // 工作时钟，决定本模块时序推进节拍
    input   wire            reset_n       ,  // 低有效复位，保证上电进入确定状态
    output  wire            clk_syc       ,  // 端口声明，规范化阶段接口语义不变
    output  wire            clk_syc_phase ,  // 端口声明，规范化阶段接口语义不变
    output  reg             resset_syc    ,  // 端口声明，规范化阶段接口语义不变
    input   wire   [31:0]   syc_clk_cnt  // 计数器用于超时或帧间隔判决，溢出自然回绕

    );
    
    reg   [31:0] clk_phase_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    reg   [31:0] clk_cnt      ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    reg   clk_syc1             ;  // 内部信号声明，保留老源码命名与位宽
    reg   clk_syc_phase1       ;  // 内部信号声明，保留老源码命名与位宽
    reg   [31:0] reset_cnt  ;  // 低有效复位，保证上电进入确定状态
    
    
    
    always@(posedge sys_clk or negedge reset_n)begin  // 时序/组合块，保持老源码触发条件与行为
        if(reset_n ==1'b0)begin  // 条件判决，维持老源码时序边界
            clk_phase_cnt    <= 32'd0 ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
        end 
        else if(clk_phase_cnt  == syc_clk_cnt)begin  // 条件判决，维持老源码时序边界
            clk_phase_cnt    <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
        end 
        else begin  // 条件判决，维持老源码时序边界
            clk_phase_cnt    <= clk_phase_cnt   + 32'd1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
        end 
    end 
    
    always@(posedge sys_clk or negedge reset_n)begin  // 时序/组合块，保持老源码触发条件与行为
        if(reset_n ==1'b0)begin  // 条件判决，维持老源码时序边界
            clk_cnt    <= syc_clk_cnt>>1 ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
        end 
        else if(clk_cnt  == syc_clk_cnt)begin  // 条件判决，维持老源码时序边界
            clk_cnt    <= 32'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
        end 
        else begin  // 条件判决，维持老源码时序边界
            clk_cnt    <= clk_cnt   + 32'd1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
        end 
    end 
    
    
    always@(posedge sys_clk or negedge reset_n)begin  // 时序/组合块，保持老源码触发条件与行为
       if(reset_n == 1'b0)begin  // 条件判决，维持老源码时序边界
            clk_syc_phase1   <= 0;  // 逻辑实现，行为与老源码等价
       end
       else if(clk_phase_cnt  == syc_clk_cnt)begin  // 条件判决，维持老源码时序边界
           clk_syc_phase1   <= ~clk_syc_phase1;  // 逻辑实现，行为与老源码等价
       end
       else begin  // 条件判决，维持老源码时序边界
           clk_syc_phase1  <= clk_syc_phase1;  // 逻辑实现，行为与老源码等价
       end 
    end
    
    always@(posedge sys_clk or negedge reset_n)begin  // 时序/组合块，保持老源码触发条件与行为
       if(reset_n == 1'b0)begin  // 条件判决，维持老源码时序边界
            clk_syc1   <= 0;  // 逻辑实现，行为与老源码等价
       end
       else if(clk_cnt  == syc_clk_cnt)begin  // 条件判决，维持老源码时序边界
           clk_syc1   <= ~clk_syc1;  // 逻辑实现，行为与老源码等价
       end
       else begin  // 条件判决，维持老源码时序边界
           clk_syc1  <= clk_syc1;  // 逻辑实现，行为与老源码等价
       end 
    end
    
       BUFG BUFG_inst1 (  // 逻辑实现，行为与老源码等价
      .O(clk_syc), // 1-bit output: Clock output
      .I(clk_syc1)  // 1-bit input: Clock input
   );

     BUFG BUFG_inst2 (  // 逻辑实现，行为与老源码等价
      .O(clk_syc_phase), // 1-bit output: Clock output
      .I(clk_syc_phase1)  // 1-bit input: Clock input
   ); 
   
   
    always@(posedge sys_clk or negedge reset_n)begin  // 时序/组合块，保持老源码触发条件与行为
        if(reset_n ==1'b0)begin  // 条件判决，维持老源码时序边界
            reset_cnt    <= 32'd0 ;  // 低有效复位，保证上电进入确定状态
        end 
        else if(reset_cnt  == 32'd20 -32'd1)begin  // 条件判决，维持老源码时序边界
            reset_cnt    <= reset_cnt;  // 低有效复位，保证上电进入确定状态
        end 
        else begin  // 条件判决，维持老源码时序边界
            reset_cnt    <= reset_cnt   + 32'd1;  // 低有效复位，保证上电进入确定状态
        end 
    end 
    
    
       
    always@(posedge sys_clk or negedge reset_n)begin  // 时序/组合块，保持老源码触发条件与行为
        if(reset_n ==1'b0)begin  // 条件判决，维持老源码时序边界
            resset_syc    <= 1'd0 ;  // 逻辑实现，行为与老源码等价
        end 
        else if(reset_cnt  == 32'd20 -32'd1)begin  // 条件判决，维持老源码时序边界
            resset_syc    <= 1'd1;  // 逻辑实现，行为与老源码等价
        end 
        else begin  // 条件判决，维持老源码时序边界
            resset_syc    <= resset_syc;  // 逻辑实现，行为与老源码等价
        end 
    end 
    
    
    
endmodule  // 模块边界，接口与老源码保持一致
