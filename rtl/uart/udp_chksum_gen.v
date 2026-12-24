//=============================================================================
// 文件名    : udp_chksum_gen.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/udp_chksum_gen.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
// 功能      : UDP 校验和生成模块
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
【模块设计说明】UDP/IP 校验和生成单元：按 gmii_clk 对伪首部与 UDP 载荷做 16 位反码求和，
udp_chksum_en_i 启动逐字累加并输出 udp_chksum_o；供 eth_tx_top / stream_eth_tx_top 组包使用。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
//==============================================================================
//Prj NAME :
//FILE NAME:eth_gen
//DESC.    :
//AUTHOR   :liuzhenzhen
//DATE     :2022.04.19
//VERSION  :1.0
//==============================================================================
//modified info:
//==============================================================================
module udp_chksum_gen(
    //-----------------------------------------------------------------------------------
    //clock & reset signals
    //-----------------------------------------------------------------------------------
    input  wire         gmii_clk       ,
    input  wire         gmii_rst_n     ,
    //-----------------------------------------------------------------------------------
	input  wire         udp_chksum_en_i,
	input  wire  [15:0] udp_data_i     ,
	input  wire         udp_data_en_i  ,
	input  wire         udp_init_i     ,
	input  wire         udp_chksum_rd_i,
	output wire  [15:0] udp_chksum_o
);

reg  [31:0] udp_chksum_reg1;
wire [16:0] udp_chksum_reg2;  //第一次折叠(保留进位)
wire [15:0] udp_chksum_reg3;  //第二次折叠: 进位回加, 标准反码求和

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)
    udp_chksum_reg1  <= 32'h0;
    else if(udp_init_i == 1'b1 || udp_chksum_rd_i)
	udp_chksum_reg1 <= 32'h0;
    else if(udp_data_en_i == 1'b1 && udp_chksum_en_i == 1'b1)
    udp_chksum_reg1  <= udp_chksum_reg1 + udp_data_i;
end

    //16bit 反码求和: 高16位与低16位相加后, 必须把产生的进位回加到低16位
assign udp_chksum_reg2 = udp_chksum_reg1[31:16] + udp_chksum_reg1[15:0];
assign udp_chksum_reg3 = udp_chksum_reg2[16] + udp_chksum_reg2[15:0];
assign udp_chksum_o    = udp_chksum_en_i ? ~udp_chksum_reg3 : 16'h0;

endmodule
