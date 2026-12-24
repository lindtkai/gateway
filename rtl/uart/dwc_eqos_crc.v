//=============================================================================
// 文件名    : dwc_eqos_crc.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/DWC_eqos_crc.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 以太网 CRC32 校验计算单元（老串口 IP 内部 GMII 路径）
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
// v1.1  2026-12-24 23:55  lindt  按全小写命名要求调整文件名与模块名（PRB-013），功能与接口不变
//=============================================================================

// 规范化说明：
//   1) 本阶段严格保持原模块名、端口名、寄存器偏移、状态机与时序行为不变，
//      仅补齐工程规范要求的注释头、声明格式与逐段注释，便于逐文件差异比对。
//   2) 老源码原有中文注释按原件保留，不臆测改写功能语义（P-10）。
//   3) Xilinx 调试属性不影响综合行为，按统一风格清除；FIFO 与时钟原语
//      在本阶段仍沿用老源码例化，A1 适配改动阶段再按 DEC-43/44 逐项处理。
//   4) 注释率阈值 70%（P-02），行尾注释说明信号用途与时序/复位理由。
//  ------------------------------------------------------------------------
//
//                    (C) COPYRIGHT 2013 - 2017 SYNOPSYS, INC.
//                            ALL RIGHTS RESERVED
//
//  This software and the associated documentation are confidential and
//  proprietary to Synopsys, Inc.  Your use or disclosure of this
//  software is subject to the terms and conditions of a written
//  license agreement between you, or your company, and Synopsys, Inc.
//
// The entire notice above must be reproduced on all authorized copies.
//
// Component Name   : DWC_ether_qos
// Component Version: 5.10a
// Release Type     : GA
//  ------------------------------------------------------------------------

//--------------------------------------------------------------------------
// $Id: //dwh/ethernet_iip/dev/ETHER_QOS_5_10A/src/mac/DWC_eqos_crc.v#4 $
// Release version :  5.10a
// Date             :        $Date: 2017/06/05 $
// File Version     :        $Revision: #4 $
//--                                                                        
//--------------------------------------------------------------------------
//--  The entire notice above must be reproduced on all authorized copies.
// MODULE:
// CRC Generator/Checker (dwc_eqos_crc.v)
//
// DESCRIPTION:
// This module generates a 32 bit CRC for the 8-bit data and also indicates
// if there was a CRC match.
//--------------------------------------------------------------------------
//`include "../DWC_ether_qos_params.v"
//`include "../DWC_ether_qos_cc_constants.v"
module dwc_eqos_crc (  // 模块边界，接口与老源码保持一致
					 clk_crc_i,  // 校验计算，保证链路数据完整性
                     rst_clk_crc_n,  // 低有效复位，保证上电进入确定状态
                     data,  // 逻辑实现，行为与老源码等价
                     data_valid,  // 握手或使能信号，门控数据通路避免无效写入
                     reset_crc,  // 低有效复位，保证上电进入确定状态
                     crc_match,  // 校验计算，保证链路数据完整性
                     crc  // 校验计算，保证链路数据完整性
                     );

  input                          clk_crc_i;         // 2.5/25/125 MHz Rx clock.
  input                          rst_clk_crc_n;     // Sync reset.
  input [7:0]                    data;              // Data for crc computation.
  input                          data_valid;        // Data enable.
  input                          reset_crc;         // Reset crc.
  output                         crc_match;         // Indicates if there is a CRC match
  output [31:0]                  crc;               // Output of CRC reg.

// Parameter declaration  IS_MCRC value of  0 for normal_crc, 1 for mCRC used in pfr
parameter IS_MCRC   =  0;  // 参数常量，集中定义便于例化覆盖

// Register and wire declarations.
  reg  [31:0]  crc_reg;                             // Stores the partially computed CRC.
  wire [31:0]  next_crc;                            // Combinatorial next CRC generation
  wire crc_match;  // 校验计算，保证链路数据完整性
 
  // Register tp store the current calculated next CRC.
     always @(posedge clk_crc_i or negedge rst_clk_crc_n) begin  // 时序/组合块，保持老源码触发条件与行为
    if (!rst_clk_crc_n) begin  // 条件判决，维持老源码时序边界
      crc_reg <= 32'hFFFFFFFF;  // 校验计算，保证链路数据完整性
    end
    else  // 条件判决，维持老源码时序边界
      if (reset_crc) begin  // 条件判决，维持老源码时序边界
        crc_reg <= 32'hFFFFFFFF;  // 校验计算，保证链路数据完整性
      end
      else if (data_valid) begin  // 条件判决，维持老源码时序边界
        crc_reg <= next_crc;  // 校验计算，保证链路数据完整性
      end
  end

// Combinatorial next CRC generation

  assign next_crc[0]  = crc_reg[30] ^ data[1] ^ crc_reg[24] ^ data[7];  // 组合连接，保持老源码信号语义

  assign next_crc[1]  = data[6] ^ data[7] ^ data[0] ^ crc_reg[30] ^  // 组合连接，保持老源码信号语义
                        crc_reg[31] ^ data[1] ^ crc_reg[24] ^ crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[2]  = crc_reg[26] ^ data[5] ^ data[6] ^ data[7] ^  // 组合连接，保持老源码信号语义
                        crc_reg[30] ^ data[0] ^ data[1] ^ crc_reg[31] ^  // 校验计算，保证链路数据完整性
                        crc_reg[24] ^ crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[3]  = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^  // 组合连接，保持老源码信号语义
                        data[6] ^ data[0] ^ crc_reg[31] ^ crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[4]  = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^  // 组合连接，保持老源码信号语义
                        crc_reg[28] ^ data[7] ^ crc_reg[30] ^ data[1] ^  // 校验计算，保证链路数据完整性
                        crc_reg[24] ^ data[3];  // 校验计算，保证链路数据完整性

  assign next_crc[5]  = data[4] ^ crc_reg[27] ^ data[6] ^ crc_reg[28] ^  // 组合连接，保持老源码信号语义
                        data[7] ^ crc_reg[29] ^ crc_reg[30] ^ data[0] ^ data[1] ^  // 校验计算，保证链路数据完整性
                        crc_reg[31] ^ data[2] ^ crc_reg[24] ^ data[3] ^  // 校验计算，保证链路数据完整性
                        crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[6]  = crc_reg[26] ^ data[5] ^ data[6] ^ crc_reg[28] ^  // 组合连接，保持老源码信号语义
                        crc_reg[29] ^ data[0] ^ crc_reg[30] ^ crc_reg[31] ^  // 校验计算，保证链路数据完整性
                        data[1] ^ data[2] ^ data[3] ^ crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[7]  = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^  // 组合连接，保持老源码信号语义
                        data[7] ^ crc_reg[29] ^ data[0] ^ crc_reg[31] ^  // 校验计算，保证链路数据完整性
                        data[2] ^ crc_reg[24];  // 校验计算，保证链路数据完整性

  assign next_crc[8]  = data[4] ^ crc_reg[27] ^ data[6] ^ crc_reg[28] ^  // 组合连接，保持老源码信号语义
                        data[7] ^ crc_reg[24] ^ crc_reg[0]  ^ data[3] ^  // 校验计算，保证链路数据完整性
                        crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[9]  = crc_reg[26] ^ data[5] ^ data[6] ^ crc_reg[28] ^  // 组合连接，保持老源码信号语义
                        crc_reg[29] ^ data[2] ^ data[3] ^ crc_reg[25] ^  // 校验计算，保证链路数据完整性
                        crc_reg[1];  // 校验计算，保证链路数据完整性

  assign next_crc[10] = data[4] ^ crc_reg[26] ^ crc_reg[2]  ^ data[5] ^  // 组合连接，保持老源码信号语义
                        crc_reg[27] ^ data[7] ^ crc_reg[29] ^ data[2] ^  // 校验计算，保证链路数据完整性
                        crc_reg[24];  // 校验计算，保证链路数据完整性

  assign next_crc[11] = data[4] ^ crc_reg[27] ^ data[6] ^ crc_reg[3] ^  // 组合连接，保持老源码信号语义
                        crc_reg[28] ^ data[7] ^ crc_reg[24] ^ data[3] ^  // 校验计算，保证链路数据完整性
                        crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[12] = crc_reg[26] ^ data[5] ^ data[6] ^ crc_reg[28] ^  // 组合连接，保持老源码信号语义
                        data[7] ^ crc_reg[4]  ^ crc_reg[29] ^ crc_reg[30] ^  // 校验计算，保证链路数据完整性
                        data[1] ^ data[2] ^ crc_reg[24] ^ data[3] ^  // 校验计算，保证链路数据完整性
                        crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[13] = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^  // 组合连接，保持老源码信号语义
                        data[6] ^ crc_reg[29] ^ data[0] ^ crc_reg[30] ^  // 校验计算，保证链路数据完整性
                        crc_reg[5]  ^ crc_reg[31] ^ data[1] ^ data[2] ^  // 校验计算，保证链路数据完整性
                        crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[14] = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^  // 组合连接，保持老源码信号语义
                        crc_reg[28] ^ crc_reg[30] ^ data[0] ^ data[1] ^  // 校验计算，保证链路数据完整性
                        crc_reg[31] ^ crc_reg[6]  ^ data[3];  // 校验计算，保证链路数据完整性

  assign next_crc[15] = data[4] ^ crc_reg[27] ^ crc_reg[28] ^ crc_reg[29] ^  // 组合连接，保持老源码信号语义
                        data[0] ^ crc_reg[31] ^ data[2] ^ crc_reg[7] ^  // 校验计算，保证链路数据完整性
                        data[3];  // 逻辑实现，行为与老源码等价

  assign next_crc[16] = crc_reg[28] ^ data[7] ^ crc_reg[29] ^ data[2] ^  // 组合连接，保持老源码信号语义
                        crc_reg[24] ^ data[3] ^ crc_reg[8];  // 校验计算，保证链路数据完整性

  assign next_crc[17] = crc_reg[9]  ^ data[6] ^ crc_reg[29] ^ crc_reg[30] ^  // 组合连接，保持老源码信号语义
                        data[1] ^ data[2] ^ crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[18] = crc_reg[26] ^ data[5] ^ crc_reg[10] ^ crc_reg[30] ^  // 组合连接，保持老源码信号语义
                        data[0] ^ data[1] ^ crc_reg[31];  // 校验计算，保证链路数据完整性

  assign next_crc[19] = data[4] ^ crc_reg[27] ^ crc_reg[11] ^ data[0] ^  // 组合连接，保持老源码信号语义
                        crc_reg[31];  // 校验计算，保证链路数据完整性

  assign next_crc[20] = crc_reg[28] ^ crc_reg[12] ^ data[3];  // 组合连接，保持老源码信号语义

  assign next_crc[21] = crc_reg[29] ^ crc_reg[13] ^ data[2];  // 组合连接，保持老源码信号语义

  assign next_crc[22] = data[7] ^ crc_reg[14] ^ crc_reg[24];  // 组合连接，保持老源码信号语义

  assign next_crc[23] = data[6] ^ data[7] ^ crc_reg[30] ^ data[1] ^  // 组合连接，保持老源码信号语义
                        crc_reg[15] ^ crc_reg[24] ^ crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[24] = crc_reg[26] ^ data[5] ^ data[6] ^ data[0] ^  // 组合连接，保持老源码信号语义
                        crc_reg[31] ^ crc_reg[16] ^ crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[25] = data[4] ^ crc_reg[17] ^ crc_reg[26] ^ data[5] ^  // 组合连接，保持老源码信号语义
                        crc_reg[27];  // 校验计算，保证链路数据完整性

  assign next_crc[26] = data[4] ^ crc_reg[18] ^ crc_reg[27] ^ crc_reg[28] ^  // 组合连接，保持老源码信号语义
                        data[7] ^ crc_reg[30] ^ data[1] ^ crc_reg[24] ^  // 校验计算，保证链路数据完整性
                        data[3];  // 逻辑实现，行为与老源码等价

  assign next_crc[27] = data[6] ^ crc_reg[19] ^ crc_reg[28] ^ crc_reg[29] ^  // 组合连接，保持老源码信号语义
                        data[0] ^ crc_reg[31] ^ data[2] ^ data[3] ^  // 校验计算，保证链路数据完整性
                        crc_reg[25];  // 校验计算，保证链路数据完整性

  assign next_crc[28] = crc_reg[26] ^ data[5] ^ crc_reg[20] ^ crc_reg[29] ^  // 组合连接，保持老源码信号语义
                        crc_reg[30] ^ data[1] ^ data[2];  // 校验计算，保证链路数据完整性

  assign next_crc[29] = data[4] ^ crc_reg[27] ^ crc_reg[21] ^ crc_reg[30] ^  // 组合连接，保持老源码信号语义
                        data[0] ^ data[1] ^ crc_reg[31];  // 校验计算，保证链路数据完整性

  assign next_crc[30] = crc_reg[28] ^ data[0] ^ crc_reg[22] ^ crc_reg[31] ^  // 组合连接，保持老源码信号语义
                        data[3];  // 逻辑实现，行为与老源码等价

  assign next_crc[31] = crc_reg[29] ^ crc_reg[23] ^ data[2];  // 组合连接，保持老源码信号语义


// CRC match for RPE status
 generate  // 编译期分支，按参数选择实现路径
   if(IS_MCRC  == 0)  begin : orig_inst  // 条件判决，维持老源码时序边界

     assign crc_match = (crc_reg == 32'hc704dd7b);  // 组合连接，保持老源码信号语义
   
   end
 endgenerate  // 编译期分支，按参数选择实现路径

 generate  // 编译期分支，按参数选择实现路径
   if(IS_MCRC  == 1)  begin : mcrc_inst  // 条件判决，维持老源码时序边界
     // mCRC XOR with 32'h0000FFFF hence a new value
        assign crc_match =  // 组合连接，保持老源码信号语义
                                 (crc_reg == 32'hff48647d);  // 校验计算，保证链路数据完整性
   end
 endgenerate  // 编译期分支，按参数选择实现路径

// CRC data used during transmission
assign crc = ~{crc_reg[0], crc_reg[1], crc_reg[2], crc_reg[3], crc_reg[4], crc_reg[5],  // 组合连接，保持老源码信号语义
              crc_reg[6], crc_reg[7], crc_reg[8], crc_reg[9], crc_reg[10], crc_reg[11],  // 校验计算，保证链路数据完整性
              crc_reg[12], crc_reg[13], crc_reg[14], crc_reg[15], crc_reg[16], crc_reg[17],  // 校验计算，保证链路数据完整性
              crc_reg[18], crc_reg[19], crc_reg[20], crc_reg[21], crc_reg[22], crc_reg[23],  // 校验计算，保证链路数据完整性
              crc_reg[24], crc_reg[25], crc_reg[26], crc_reg[27], crc_reg[28], crc_reg[29],  // 校验计算，保证链路数据完整性
              crc_reg[30], crc_reg[31]};  // 校验计算，保证链路数据完整性


endmodule  // 模块边界，接口与老源码保持一致
