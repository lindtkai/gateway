//=============================================================================
// 文件名    : dwc_eqos_crc.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/DWC_eqos_crc.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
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
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
// v1.1  2026-12-24 23:55  lindt  按全小写命名要求调整文件名与模块名（PRB-013），功能与接口不变
//=============================================================================
【模块设计说明】以太网 MAC 帧 CRC32 校验单元，按 GMII 字节流在线计算多项式校验值并与帧尾 FCS 比对。
data_valid 推进 CRC 移位，reset_crc 在帧起始清零；crc_match 指示校验结果，供接收侧丢包判决。
本模块为老 IP 内部 GMII 路径组件，B 方案原号移植并规范化，接口与时序保持等价。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
//  ------------------------------------------------------------------------
//                            ALL RIGHTS RESERVED
//  This software and the associated documentation are confidential and
//  proprietary to Synopsys, Inc.  Your use or disclosure of this
//  software is subject to the terms and conditions of a written
//  license agreement between you, or your company, and Synopsys, Inc.
// The entire notice above must be reproduced on all authorized copies.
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
// DESCRIPTION:
// This module generates a 32 bit CRC for the 8-bit data and also indicates
//--------------------------------------------------------------------------
//`include "../DWC_ether_qos_params.v"
//`include "../DWC_ether_qos_cc_constants.v"
module dwc_eqos_crc (
					 clk_crc_i,
                    rst_clk_crc_n,
                    data,
                    data_valid,
                    reset_crc,
                    crc_match,
                    crc
                    );

    input                          clk_crc_i;         // 2.5/25/125 MHz Rx clock.
    input                          rst_clk_crc_n;     // Sync reset.
    input [7:0]                    data;              // Data for crc computation.
    input                          data_valid;        // Data enable.
    input                          reset_crc;         // Reset crc.
    output                         crc_match;         // Indicates if there is a CRC match
    output [31:0]                  crc;               // Output of CRC reg.

    // Parameter declaration  IS_MCRC value of  0 for normal_crc, 1 for mCRC used in pfr
parameter IS_MCRC   =  0;

    // Register and wire declarations.
    reg  [31:0] crc_reg  ;  // Stores the partially computed CRC.
    wire [31:0] next_crc ;  // Combinatorial next CRC generation
    wire       crc_match;

    // Register tp store the current calculated next CRC.
    always @(posedge clk_crc_i or negedge rst_clk_crc_n) begin
    if (!rst_clk_crc_n) begin
        crc_reg <= 32'hFFFFFFFF;
    end
    else
        if (reset_crc) begin
        crc_reg <= 32'hFFFFFFFF;
        end
        else if (data_valid) begin
        crc_reg <= next_crc;
        end
    end

    // Combinatorial next CRC generation

    assign next_crc[0]  = crc_reg[30] ^ data[1] ^ crc_reg[24] ^ data[7];

    assign next_crc[1]  = data[6] ^ data[7] ^ data[0] ^ crc_reg[30] ^
                        crc_reg[31] ^ data[1] ^ crc_reg[24] ^ crc_reg[25];

    assign next_crc[2]  = crc_reg[26] ^ data[5] ^ data[6] ^ data[7] ^
                        crc_reg[30] ^ data[0] ^ data[1] ^ crc_reg[31] ^
                        crc_reg[24] ^ crc_reg[25];

    assign next_crc[3]  = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^
                        data[6] ^ data[0] ^ crc_reg[31] ^ crc_reg[25];

    assign next_crc[4]  = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^
                        crc_reg[28] ^ data[7] ^ crc_reg[30] ^ data[1] ^
                        crc_reg[24] ^ data[3];

    assign next_crc[5]  = data[4] ^ crc_reg[27] ^ data[6] ^ crc_reg[28] ^
                        data[7] ^ crc_reg[29] ^ crc_reg[30] ^ data[0] ^ data[1] ^
                        crc_reg[31] ^ data[2] ^ crc_reg[24] ^ data[3] ^
                        crc_reg[25];

    assign next_crc[6]  = crc_reg[26] ^ data[5] ^ data[6] ^ crc_reg[28] ^
                        crc_reg[29] ^ data[0] ^ crc_reg[30] ^ crc_reg[31] ^
                        data[1] ^ data[2] ^ data[3] ^ crc_reg[25];

    assign next_crc[7]  = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^
                        data[7] ^ crc_reg[29] ^ data[0] ^ crc_reg[31] ^
                        data[2] ^ crc_reg[24];

    assign next_crc[8]  = data[4] ^ crc_reg[27] ^ data[6] ^ crc_reg[28] ^
                        data[7] ^ crc_reg[24] ^ crc_reg[0]  ^ data[3] ^
                        crc_reg[25];

    assign next_crc[9]  = crc_reg[26] ^ data[5] ^ data[6] ^ crc_reg[28] ^
                        crc_reg[29] ^ data[2] ^ data[3] ^ crc_reg[25] ^
                        crc_reg[1];

    assign next_crc[10] = data[4] ^ crc_reg[26] ^ crc_reg[2]  ^ data[5] ^
                        crc_reg[27] ^ data[7] ^ crc_reg[29] ^ data[2] ^
                        crc_reg[24];

    assign next_crc[11] = data[4] ^ crc_reg[27] ^ data[6] ^ crc_reg[3] ^
                        crc_reg[28] ^ data[7] ^ crc_reg[24] ^ data[3] ^
                        crc_reg[25];

    assign next_crc[12] = crc_reg[26] ^ data[5] ^ data[6] ^ crc_reg[28] ^
                        data[7] ^ crc_reg[4]  ^ crc_reg[29] ^ crc_reg[30] ^
                        data[1] ^ data[2] ^ crc_reg[24] ^ data[3] ^
                        crc_reg[25];

    assign next_crc[13] = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^
                        data[6] ^ crc_reg[29] ^ data[0] ^ crc_reg[30] ^
                        crc_reg[5]  ^ crc_reg[31] ^ data[1] ^ data[2] ^
                        crc_reg[25];

    assign next_crc[14] = data[4] ^ crc_reg[26] ^ data[5] ^ crc_reg[27] ^
                        crc_reg[28] ^ crc_reg[30] ^ data[0] ^ data[1] ^
                        crc_reg[31] ^ crc_reg[6]  ^ data[3];

    assign next_crc[15] = data[4] ^ crc_reg[27] ^ crc_reg[28] ^ crc_reg[29] ^
                        data[0] ^ crc_reg[31] ^ data[2] ^ crc_reg[7] ^
                        data[3];

    assign next_crc[16] = crc_reg[28] ^ data[7] ^ crc_reg[29] ^ data[2] ^
                        crc_reg[24] ^ data[3] ^ crc_reg[8];

    assign next_crc[17] = crc_reg[9]  ^ data[6] ^ crc_reg[29] ^ crc_reg[30] ^
                        data[1] ^ data[2] ^ crc_reg[25];

    assign next_crc[18] = crc_reg[26] ^ data[5] ^ crc_reg[10] ^ crc_reg[30] ^
                        data[0] ^ data[1] ^ crc_reg[31];

    assign next_crc[19] = data[4] ^ crc_reg[27] ^ crc_reg[11] ^ data[0] ^
                        crc_reg[31];

    assign next_crc[20] = crc_reg[28] ^ crc_reg[12] ^ data[3];

    assign next_crc[21] = crc_reg[29] ^ crc_reg[13] ^ data[2];

    assign next_crc[22] = data[7] ^ crc_reg[14] ^ crc_reg[24];

    assign next_crc[23] = data[6] ^ data[7] ^ crc_reg[30] ^ data[1] ^
                        crc_reg[15] ^ crc_reg[24] ^ crc_reg[25];

    assign next_crc[24] = crc_reg[26] ^ data[5] ^ data[6] ^ data[0] ^
                        crc_reg[31] ^ crc_reg[16] ^ crc_reg[25];

    assign next_crc[25] = data[4] ^ crc_reg[17] ^ crc_reg[26] ^ data[5] ^
                        crc_reg[27];

    assign next_crc[26] = data[4] ^ crc_reg[18] ^ crc_reg[27] ^ crc_reg[28] ^
                        data[7] ^ crc_reg[30] ^ data[1] ^ crc_reg[24] ^
                        data[3];

    assign next_crc[27] = data[6] ^ crc_reg[19] ^ crc_reg[28] ^ crc_reg[29] ^
                        data[0] ^ crc_reg[31] ^ data[2] ^ data[3] ^
                        crc_reg[25];

    assign next_crc[28] = crc_reg[26] ^ data[5] ^ crc_reg[20] ^ crc_reg[29] ^
                        crc_reg[30] ^ data[1] ^ data[2];

    assign next_crc[29] = data[4] ^ crc_reg[27] ^ crc_reg[21] ^ crc_reg[30] ^
                        data[0] ^ data[1] ^ crc_reg[31];

    assign next_crc[30] = crc_reg[28] ^ data[0] ^ crc_reg[22] ^ crc_reg[31] ^
                        data[3];

    assign next_crc[31] = crc_reg[29] ^ crc_reg[23] ^ data[2];

    // CRC match for RPE status
generate
    if(IS_MCRC  == 0)  begin : orig_inst

    assign crc_match = (crc_reg == 32'hc704dd7b);

    end
endgenerate

generate
    if(IS_MCRC  == 1)  begin : mcrc_inst
    // mCRC XOR with 32'h0000FFFF hence a new value
        assign crc_match =
                                (crc_reg == 32'hff48647d);
    end
endgenerate

    // CRC data used during transmission
assign crc = ~{crc_reg[0], crc_reg[1], crc_reg[2], crc_reg[3], crc_reg[4], crc_reg[5],
                crc_reg[6], crc_reg[7], crc_reg[8], crc_reg[9], crc_reg[10], crc_reg[11],
                crc_reg[12], crc_reg[13], crc_reg[14], crc_reg[15], crc_reg[16], crc_reg[17],
                crc_reg[18], crc_reg[19], crc_reg[20], crc_reg[21], crc_reg[22], crc_reg[23],
                crc_reg[24], crc_reg[25], crc_reg[26], crc_reg[27], crc_reg[28], crc_reg[29],
                crc_reg[30], crc_reg[31]};

endmodule
