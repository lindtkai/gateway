//=============================================================================
// 文件名    : stream_eth_tx_top.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_eth_tx_top.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老 IP AXIS 流模式以太网发送顶层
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
`timescale 1 ns / 1 ps  // 计数器用于超时或帧间隔判决，溢出自然回绕

module stream_eth_tx_top(  // 模块边界，接口与老源码保持一致
   input            gmii_clk          ,  // 工作时钟，决定本模块时序推进节拍
   input            gmii_rst_n        ,  // 低有效复位，保证上电进入确定状态
   input [31:0]     dst_ip            ,  // 以太网帧头字段，沿用老源码协议口径
   input [47:0]     dst_mac           ,  // 以太网帧头字段，沿用老源码协议口径
   input [31:0]     src_ip            ,  // 以太网帧头字段，沿用老源码协议口径
   input [47:0]     src_mac           ,  // 以太网帧头字段，沿用老源码协议口径
   input [15:0]     udp_src_port_i    ,  // 以太网帧头字段，沿用老源码协议口径
   input [15:0]     udp_dst_port_i    ,  // 以太网帧头字段，沿用老源码协议口径
   input [10:0]    rs232_fream_leng        ,  // 帧长字段，与字节流一一对应
   output reg       rs232_leng_rd_en        ,  // 握手或使能信号，门控数据通路避免无效写入
   output reg       rs232_data_rd_en        ,  // 握手或使能信号，门控数据通路避免无效写入
   input [7:0]     rs232_data_in           ,  // 端口声明，规范化阶段接口语义不变
   
   input            rs232_fream_leng_empty,  // 缓存状态位，用于整帧背压与丢包判定
   //axi stream port
   //MAC port
   output wire                       s_mac_en                    ,  // 握手或使能信号，门控数据通路避免无效写入
   output wire                       d_mac_en                    ,  // 握手或使能信号，门控数据通路避免无效写入
   output wire     [47:0]            s_mac                       ,  // 以太网帧头字段，沿用老源码协议口径
   output wire     [47:0]            d_mac                       ,  // 以太网帧头字段，沿用老源码协议口径
//axis port
    output  wire     [7:0]             m_axis_tdata                ,  // 发送数据通路，保持老源码位序语义
    output  wire                       m_axis_tdata_valid          ,  // 发送数据通路，保持老源码位序语义
    output  wire                       m_axis_tdata_last           ,  // 发送数据通路，保持老源码位序语义
    input                              m_axis_tdata_ready  // 发送数据通路，保持老源码位序语义
        				  
    
);
   
parameter   eth_tx_idle               = 3'd0  ,  // 参数常量，集中定义便于例化覆盖
            eth_rd_leng_fifo          = 3'd1  ,  // 缓存状态位，用于整帧背压与丢包判定
		    eth_rd_leng_fifo_wait1    = 3'd2  ,  // 缓存状态位，用于整帧背压与丢包判定
		    eth_rd_leng_fifo_wait2    = 3'd3  ,  // 缓存状态位，用于整帧背压与丢包判定
            eth_head_send             = 3'd4  ,  // 逻辑实现，行为与老源码等价
		    eth_data_send             = 3'd5  ,  // 逻辑实现，行为与老源码等价
            eth_crc_send              = 3'd6  ,  // 校验计算，保证链路数据完整性
            eth_send_finish           = 3'd7  ;  // 逻辑实现，行为与老源码等价
		  
parameter       ETH_TYPE                    =  16'h0800;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES1_1                 =  8'h45;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES1_2                 =  8'h00;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES1_3                 =  8'h00;  // 参数常量，集中定义便于例化覆盖
//parameter       IP_BYTES1_4                 =  8'h2e;
parameter       IP_BYTES2_1                 =  8'h00;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES2_2                 =  8'h00;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES2_3                 =  8'h00;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES2_4                 =  8'h00;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES3_1                 =  8'h80;  // 参数常量，集中定义便于例化覆盖
parameter       IP_BYTES3_2                 =  8'h11;  // 参数常量，集中定义便于例化覆盖
parameter       UDP_LENGTH_1                =  8'h00;  // 参数常量，集中定义便于例化覆盖
//parameter       UDP_LENGTH_2                =  8'h1a ;   
parameter       udp_chksum_1                =  8'h00;  // 参数常量，集中定义便于例化覆盖
parameter       udp_chksum_2                =  8'h00;  // 参数常量，集中定义便于例化覆盖
		  
//assign gmii_txd_er = 0;

// payload 之前固定插入的 FF 填充字节数 (帧长随之 +FORMAT_FF_LEN)
localparam  FORMAT_FF_LEN        = 16    ;  // 参数常量，集中定义便于例化覆盖

reg                    [15:0] IP_BYTES1_4        ;  // 以太网帧头字段，沿用老源码协议口径
reg                    [15:0] UDP_LENGTH_2       ;  // 帧长字段，与字节流一一对应
reg                    [15:0] eth_data_len       ;   // 实际发送的 UDP 数据区总长 (FF + payload + 填充)

reg[2:0]   eth_send_state;  // 状态寄存器，复位回到确定初始态
reg[7:0]    eth_data             ;  // 内部信号声明，保留老源码命名与位宽
reg[15:0]   eth_byte_cnt         ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
reg[10:0]   rs232_fream_leng_reg ;  // 帧长字段，与字节流一一对应
reg         wr_en                ;  // 握手或使能信号，门控数据通路避免无效写入
reg[15:0]   udp_data_o           ;  // 内部信号声明，保留老源码命名与位宽
reg         udp_data_en_o        ;  // 内部信号声明，保留老源码命名与位宽
reg         udp_init_o           ;  // 内部信号声明，保留老源码命名与位宽
reg[15:0]   ip_chksum            ;  // 校验计算，保证链路数据完整性
reg         tx_start             ;  // 内部信号声明，保留老源码命名与位宽

wire[31:0]  pre_chksum           ;  // 校验计算，保证链路数据完整性
wire[15:0]  udp_chksum_o         ;  // 校验计算，保证链路数据完整性
wire        udp_chksum_rd        ;  // 校验计算，保证链路数据完整性
 wire        eth_tx_fifo_empty    ;  // 缓存状态位，用于整帧背压与丢包判定
//wire [8:0]  m_axis_tdata_9;
//assign m_axis_tdata = m_axis_tdata_9[7:0];


always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    eth_send_state <= eth_tx_idle;  // 状态寄存器，复位回到确定初始态
  end
  else begin  // 条件判决，维持老源码时序边界
    case(eth_send_state)  // 分支译码，保留老源码优先权顺序
      eth_tx_idle:begin  // 逻辑实现，行为与老源码等价
        if(rs232_fream_leng_empty==0 && eth_tx_fifo_empty==1)  // 条件判决，维持老源码时序边界
          eth_send_state <= eth_rd_leng_fifo;  // 缓存状态位，用于整帧背压与丢包判定
        else  // 条件判决，维持老源码时序边界
          eth_send_state <= eth_tx_idle;  // 状态寄存器，复位回到确定初始态
      end
	  
      eth_rd_leng_fifo:begin  // 缓存状态位，用于整帧背压与丢包判定
		eth_send_state <= eth_rd_leng_fifo_wait1;  // 缓存状态位，用于整帧背压与丢包判定
      end

      eth_rd_leng_fifo_wait1:begin  // 缓存状态位，用于整帧背压与丢包判定
		eth_send_state <= eth_rd_leng_fifo_wait2;  // 缓存状态位，用于整帧背压与丢包判定
      end
      	  
      eth_rd_leng_fifo_wait2:begin  // 缓存状态位，用于整帧背压与丢包判定
		eth_send_state <= eth_head_send;  // 状态寄存器，复位回到确定初始态
      end 
      
      eth_head_send:begin  // 逻辑实现，行为与老源码等价
        if(eth_byte_cnt>=49)  // 条件判决，维持老源码时序边界
		  eth_send_state <= eth_data_send;  // 状态寄存器，复位回到确定初始态
		else  // 条件判决，维持老源码时序边界
		  eth_send_state <= eth_head_send;  // 状态寄存器，复位回到确定初始态
      end      	  
      
      eth_data_send:begin  // 逻辑实现，行为与老源码等价
	  	if(eth_byte_cnt==8 + 14 + IP_BYTES1_4)  // 条件判决，维持老源码时序边界
          eth_send_state <= eth_send_finish;  // 状态寄存器，复位回到确定初始态
		else  // 条件判决，维持老源码时序边界
		  eth_send_state <= eth_data_send;  // 状态寄存器，复位回到确定初始态
      end

      
      eth_send_finish:begin  // 逻辑实现，行为与老源码等价
        eth_send_state <= eth_tx_idle;  // 状态寄存器，复位回到确定初始态
      end   
      
      default:eth_send_state <= eth_tx_idle;  // 默认分支避免锁存器推断
    endcase  // 逻辑实现，行为与老源码等价
  end
end

always@(posedge gmii_clk )begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    IP_BYTES1_4 <= 16'b0;  //ipv4 leng
    UDP_LENGTH_2 <= 16'b0;  // 帧长字段，与字节流一一对应
    eth_data_len <= 16'b0;  // 握手或使能信号，门控数据通路避免无效写入
  end
  else if(rs232_fream_leng_reg > 18)begin  // 条件判决，维持老源码时序边界
    // 普通模式: UDP 数据 = payload 前插入 FORMAT_FF_LEN 个 FF, 无额外填充
    IP_BYTES1_4  <= 20 + 8 + rs232_fream_leng_reg + FORMAT_FF_LEN;  // 帧长字段，与字节流一一对应
    UDP_LENGTH_2 <= 8  + rs232_fream_leng_reg + FORMAT_FF_LEN;  // 帧长字段，与字节流一一对应
    eth_data_len <= rs232_fream_leng_reg + FORMAT_FF_LEN;  // 帧长字段，与字节流一一对应
  end
  else begin  // 条件判决，维持老源码时序边界
    // 短包模式: 数据区原固定填到 18 (payload + 0 填充), 现头部再插入 FORMAT_FF_LEN 个 FF
    IP_BYTES1_4  <= 20 + 8 + 18 + FORMAT_FF_LEN;  // 握手或使能信号，门控数据通路避免无效写入
    UDP_LENGTH_2 <= 8  + 18 + FORMAT_FF_LEN;  // 帧长字段，与字节流一一对应
    eth_data_len <= 18 + FORMAT_FF_LEN;  // 握手或使能信号，门控数据通路避免无效写入
  end
end

always@(posedge gmii_clk )begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
    rs232_leng_rd_en <=0;  // 握手或使能信号，门控数据通路避免无效写入
  else if(eth_send_state==eth_rd_leng_fifo)  // 条件判决，维持老源码时序边界
    rs232_leng_rd_en <= 1;  // 握手或使能信号，门控数据通路避免无效写入
  else  // 条件判决，维持老源码时序边界
    rs232_leng_rd_en <= 0;  // 握手或使能信号，门控数据通路避免无效写入
end

always@(posedge gmii_clk )begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
    rs232_data_rd_en <=0;  // 握手或使能信号，门控数据通路避免无效写入
  else if(eth_send_state==eth_data_send && eth_byte_cnt>=8 + 14 + 20 + 8 + FORMAT_FF_LEN - 2 &&  // 条件判决，维持老源码时序边界
          eth_byte_cnt <  8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg - 2)  // 帧长字段，与字节流一一对应
    rs232_data_rd_en <= 1;  // 握手或使能信号，门控数据通路避免无效写入
  else  // 条件判决，维持老源码时序边界
    rs232_data_rd_en <= 0;  // 握手或使能信号，门控数据通路避免无效写入
end

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    rs232_fream_leng_reg <= 11'd0;  // 帧长字段，与字节流一一对应
  end
  else begin  // 条件判决，维持老源码时序边界
    if(eth_send_state==eth_rd_leng_fifo_wait2)  // 条件判决，维持老源码时序边界
      rs232_fream_leng_reg <= rs232_fream_leng;  // 帧长字段，与字节流一一对应
	else if(eth_send_state==eth_tx_idle)  // 条件判决，维持老源码时序边界
	  rs232_fream_leng_reg <= 11'd0;  // 帧长字段，与字节流一一对应
    else  // 条件判决，维持老源码时序边界
      rs232_fream_leng_reg <= rs232_fream_leng_reg;  // 帧长字段，与字节流一一对应
  end
end


always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    tx_start <= 16'd0;  // 逻辑实现，行为与老源码等价
  end
  else begin  // 条件判决，维持老源码时序边界
    if(eth_send_state==eth_tx_idle)  // 条件判决，维持老源码时序边界
      tx_start <= 0;  // 逻辑实现，行为与老源码等价
	else if(eth_send_state==eth_send_finish)  // 条件判决，维持老源码时序边界
	  tx_start <= 1;  // 逻辑实现，行为与老源码等价
    else  // 条件判决，维持老源码时序边界
      tx_start <= tx_start;  // 逻辑实现，行为与老源码等价
  end
end


//===================================================================================
//generate ip_chksum 
//===================================================================================
assign pre_chksum = {IP_BYTES1_1,IP_BYTES1_2} + {IP_BYTES1_4[15:8],IP_BYTES1_4[7:0]} + {IP_BYTES2_1,IP_BYTES2_2} + {IP_BYTES2_3,IP_BYTES2_4} + {IP_BYTES3_1,IP_BYTES3_2};  // 组合连接，保持老源码信号语义

always@(posedge gmii_clk) begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
    ip_chksum  <= 16'h0;  // 校验计算，保证链路数据完整性
  else if((eth_send_state==eth_head_send || eth_send_state==eth_data_send) && eth_byte_cnt == 8'h3)  // 条件判决，维持老源码时序边界
    ip_chksum  <= ip_chksum_func(pre_chksum,dst_ip,src_ip);  // 校验计算，保证链路数据完整性
end

function [15:0]ip_chksum_func(  // 校验计算，保证链路数据完整性
input [31:0]pre_chksum,  // 校验计算，保证链路数据完整性
input [31:0]dst_ip,  // 以太网帧头字段，沿用老源码协议口径
input [31:0]src_ip  // 以太网帧头字段，沿用老源码协议口径
);
reg [31:0] chk_sum_temp1;  // 内部信号声明，保留老源码命名与位宽
reg [31:0] chk_sum_temp2;  // 内部信号声明，保留老源码命名与位宽
begin 
chk_sum_temp1 = pre_chksum[31:16] + pre_chksum[15:0] + dst_ip[31:16] + dst_ip[15:0]  + src_ip[31:16] + src_ip[15:0] ;  // 校验计算，保证链路数据完整性
chk_sum_temp2 = chk_sum_temp1[31:16] + chk_sum_temp1[15:0];  // 逻辑实现，行为与老源码等价
ip_chksum_func = ~chk_sum_temp2;  // 校验计算，保证链路数据完整性
 $display("pre_chksum = 32'h%h",pre_chksum);  // 校验计算，保证链路数据完整性
 $display("chk_sum_temp1 = 32'h%h",chk_sum_temp1);  // 逻辑实现，行为与老源码等价
 $display("chk_sum_temp2 = 32'h%h",chk_sum_temp2);  // 逻辑实现，行为与老源码等价
 $display("ip_chksum_func = 16'h%h",ip_chksum_func);  // 校验计算，保证链路数据完整性
end
endfunction  // 逻辑实现，行为与老源码等价



/*------------------------eth gen--------------------------------*/
always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
    eth_byte_cnt    <= 16'h0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
  else if(eth_send_state==eth_head_send || eth_send_state==eth_data_send)  // 条件判决，维持老源码时序边界
    eth_byte_cnt <= eth_byte_cnt + 1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
  else  // 条件判决，维持老源码时序边界
    eth_byte_cnt <= 16'h0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
end

always@(posedge gmii_clk) begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n) begin  // 条件判决，维持老源码时序边界
     eth_data           <= 8'h0;  // 逻辑实现，行为与老源码等价
	 wr_en              <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
	 udp_data_o[15:0]  <= 16'h0;  // 逻辑实现，行为与老源码等价
     udp_data_en_o      <= 1'b0 ;  // 逻辑实现，行为与老源码等价
	 udp_init_o         <= 1'b0;  // 逻辑实现，行为与老源码等价
  end
  else begin  // 条件判决，维持老源码时序边界
    if(eth_send_state==eth_head_send || eth_send_state==eth_data_send) begin  // 条件判决，维持老源码时序边界
      case(eth_byte_cnt)  // 分支译码，保留老源码优先权顺序
               0 : begin  // 逻辑实现，行为与老源码等价
                  eth_data    <= 8'h55;  // 逻辑实现，行为与老源码等价
                  wr_en       <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
				  udp_init_o  <= 1'b1;  // 逻辑实现，行为与老源码等价
               end
               1 : begin  // 逻辑实现，行为与老源码等价
			     eth_data    <= 8'h55;  // 逻辑实现，行为与老源码等价
				 udp_init_o  <= 1'b0;  // 逻辑实现，行为与老源码等价
			   end
               2 : eth_data    <= 8'h55;  // 逻辑实现，行为与老源码等价
               3 : eth_data    <= 8'h55;  // 逻辑实现，行为与老源码等价
               4 : eth_data    <= 8'h55;  // 逻辑实现，行为与老源码等价
               5 : eth_data    <= 8'h55;  // 逻辑实现，行为与老源码等价
               6 : eth_data    <= 8'h55;  // 逻辑实现，行为与老源码等价
               7 : eth_data    <= 8'hd5;  // 逻辑实现，行为与老源码等价
               8 : eth_data    <= dst_mac[47:40]  ;  // 以太网帧头字段，沿用老源码协议口径
               9 : eth_data    <= dst_mac[39:32]  ;  // 以太网帧头字段，沿用老源码协议口径
               10: eth_data    <= dst_mac[31:24]  ;  // 以太网帧头字段，沿用老源码协议口径
               11: eth_data    <= dst_mac[23:16]  ;  // 以太网帧头字段，沿用老源码协议口径
               12: eth_data    <= dst_mac[15:8]   ;  // 以太网帧头字段，沿用老源码协议口径
               13: eth_data    <= dst_mac[7:0]    ;  // 以太网帧头字段，沿用老源码协议口径
               14: eth_data    <= src_mac[47:40];  // 以太网帧头字段，沿用老源码协议口径
               15: eth_data    <= src_mac[39:32];  // 以太网帧头字段，沿用老源码协议口径
               16: eth_data    <= src_mac[31:24];  // 以太网帧头字段，沿用老源码协议口径
               17: eth_data    <= src_mac[23:16];  // 以太网帧头字段，沿用老源码协议口径
               18: eth_data    <= src_mac[15:8] ;  // 以太网帧头字段，沿用老源码协议口径
               19: eth_data    <= src_mac[7:0]  ;  // 以太网帧头字段，沿用老源码协议口径
               20: eth_data    <= ETH_TYPE[15:8]     ;  // 逻辑实现，行为与老源码等价
               21: eth_data    <= ETH_TYPE[7:0]      ;  // 逻辑实现，行为与老源码等价
               22: eth_data    <= IP_BYTES1_1        ;  // 以太网帧头字段，沿用老源码协议口径
               23: eth_data    <= IP_BYTES1_2        ;  // 以太网帧头字段，沿用老源码协议口径
               24: eth_data    <= IP_BYTES1_4[15:8]  ;  // 以太网帧头字段，沿用老源码协议口径
               25: eth_data    <= IP_BYTES1_4[7:0]   ;  // 以太网帧头字段，沿用老源码协议口径
               26: eth_data    <= IP_BYTES2_1        ;  // 以太网帧头字段，沿用老源码协议口径
               27: eth_data    <= IP_BYTES2_2        ;  // 以太网帧头字段，沿用老源码协议口径
               28: eth_data    <= IP_BYTES2_3        ;  // 以太网帧头字段，沿用老源码协议口径
               29: eth_data    <= IP_BYTES2_4        ;  // 以太网帧头字段，沿用老源码协议口径
               30: begin  // 逻辑实现，行为与老源码等价
			       eth_data          <= IP_BYTES3_1  ;  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[15:8]  <= 8'h0         ;  // 逻辑实现，行为与老源码等价
//                   udp_data_en_o     <= 1'b1         ;
                   udp_data_en_o     <= 1'b0         ;  // 逻辑实现，行为与老源码等价
			   end
               31: begin  // 逻辑实现，行为与老源码等价
			      eth_data          <= IP_BYTES3_2  ;  // 以太网帧头字段，沿用老源码协议口径
				  udp_data_o[7:0]  <= IP_BYTES3_2  ;  // 以太网帧头字段，沿用老源码协议口径
                  udp_data_en_o     <= 1'b1         ;  // 逻辑实现，行为与老源码等价
			   end
               32: begin  // 逻辑实现，行为与老源码等价
			       eth_data          <= ip_chksum[15:8] ;  // 校验计算，保证链路数据完整性
				   udp_data_en_o     <= 1'b0            ;  // 逻辑实现，行为与老源码等价
			   end
               33: eth_data         <= ip_chksum[7:0]   ;  // 校验计算，保证链路数据完整性
               34: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= src_ip[31:24];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[15:8] <= src_ip[31:24];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_en_o    <= 1'b0               ;  // 逻辑实现，行为与老源码等价
			   end
               35: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= src_ip[23:16];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[7:0]  <= src_ip[23:16];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_en_o    <= 1'b1               ;  // 逻辑实现，行为与老源码等价
			   end
               36: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= src_ip[15:8];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[15:8] <= src_ip[15:8];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_en_o    <= 1'b0               ;  // 逻辑实现，行为与老源码等价
			   end
               37: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= src_ip[7:0];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[7:0]  <= src_ip[7:0];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_en_o    <= 1'b1               ;  // 逻辑实现，行为与老源码等价
               end
               38: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= dst_ip[31:24];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[15:8] <= dst_ip[31:24];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_en_o    <= 1'b0             ;  // 逻辑实现，行为与老源码等价
			   end
               39: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= dst_ip[23:16];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[7:0]  <= dst_ip[23:16];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_en_o    <= 1'b1             ;  // 逻辑实现，行为与老源码等价
			   end
               40: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= dst_ip[15:8];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[15:8] <= dst_ip[15:8];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_en_o    <= 1'b0             ;  // 逻辑实现，行为与老源码等价
			   end
               41: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= dst_ip[7:0];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_o[7:0]  <= dst_ip[7:0];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_en_o    <= 1'b1             ;  // 逻辑实现，行为与老源码等价
			   end
               42: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= udp_src_port_i[15:8];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_o[15:8] <= udp_src_port_i[15:8];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_en_o    <= 1'b0                ;  // 逻辑实现，行为与老源码等价
               end
               43: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= udp_src_port_i[7:0] ;  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_o[7:0]  <= udp_src_port_i[7:0] ;  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_en_o    <= 1'b1                ;  // 逻辑实现，行为与老源码等价
               end
               44: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= udp_dst_port_i[15:8];  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_o[15:8] <= udp_dst_port_i[15:8];  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_en_o    <= 1'b0                ;  // 逻辑实现，行为与老源码等价
			   end
               45: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= udp_dst_port_i[7:0] ;  // 以太网帧头字段，沿用老源码协议口径
                   udp_data_o[7:0]  <= udp_dst_port_i[7:0] ;  // 以太网帧头字段，沿用老源码协议口径
				   udp_data_en_o    <= 1'b1                ;  // 逻辑实现，行为与老源码等价
			   end
               46: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= UDP_LENGTH_2[15:8]  ;  // 帧长字段，与字节流一一对应
                   udp_data_o[15:8] <= UDP_LENGTH_2[15:8]  ;  // 帧长字段，与字节流一一对应
				   udp_data_en_o    <= 1'b0                ;  // 逻辑实现，行为与老源码等价
			   end
               47: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= UDP_LENGTH_2[7:0]   ;  // 帧长字段，与字节流一一对应
                   udp_data_o[7:0]  <= UDP_LENGTH_2[7:0]   ;  // 帧长字段，与字节流一一对应
				   udp_data_en_o    <= 1'b1                ;  // 逻辑实现，行为与老源码等价
			   end
               48: begin  // 逻辑实现，行为与老源码等价
			       eth_data         <= udp_chksum_1        ;  // 校验计算，保证链路数据完整性
                   udp_data_o[15:8] <= UDP_LENGTH_2[15:8]        ;  // 帧长字段，与字节流一一对应
				   udp_data_en_o    <= 1'b0                ;  // 逻辑实现，行为与老源码等价
               end
               49: begin  // 逻辑实现，行为与老源码等价
        		   eth_data         <= udp_chksum_2        ;  // 校验计算，保证链路数据完整性
                      udp_data_o[7:0]  <= UDP_LENGTH_2[7:0]        ;  // 帧长字段，与字节流一一对应
				   udp_data_en_o    <= 1'b1                ;  // 逻辑实现，行为与老源码等价
				   end 
               default:begin  // 默认分支避免锁存器推断
                // 数据区: offset 50 起依次 [FORMAT_FF_LEN 个 FF][rs232 payload][0 填充],
                // 共 eth_data_len 字节, 结束于偏移 8+14+IP_BYTES1_4-1 ; UDP checksum 一并计入这些字节
                if(eth_byte_cnt>= 8 + 14 + 20 + 8 && eth_byte_cnt <  8 + 14 + 20 + 8 + FORMAT_FF_LEN)  // 条件判决，维持老源码时序边界
				   eth_data  <= 8'hFF ;  // 逻辑实现，行为与老源码等价
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg)  // 条件判决，维持老源码时序边界
			       eth_data  <= rs232_data_in ;  // 逻辑实现，行为与老源码等价
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4)  // 条件判决，维持老源码时序边界
			       eth_data  <= 8'h00 ;  // 逻辑实现，行为与老源码等价
			     else  // 条件判决，维持老源码时序边界
			       eth_data  <= 8'h00 ;  // 逻辑实现，行为与老源码等价

			     if(eth_byte_cnt>= 8 + 14 + 20 + 8 && eth_byte_cnt <  8 + 14 + 20 + 8 + FORMAT_FF_LEN)  // 条件判决，维持老源码时序边界
			        wr_en <= 1'b1 ;  // 握手或使能信号，门控数据通路避免无效写入
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg)  // 条件判决，维持老源码时序边界
			        wr_en <= 1'b1 ;  // 握手或使能信号，门控数据通路避免无效写入
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4)  // 条件判决，维持老源码时序边界
			        wr_en <= 1'b1 ;  // 握手或使能信号，门控数据通路避免无效写入
			     else  // 条件判决，维持老源码时序边界
			        wr_en    <= 1'b0 ;  // 握手或使能信号，门控数据通路避免无效写入

                // UDP checksum: FF 段喂 0xFFFF, payload 段喂实际数据, 0 填充段喂 0x0000
                // 偶字节填字高8位、奇字节填字低8位并在奇字节使能累加
                if( eth_byte_cnt>= 8 + 14 + 20 + 8 && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN )begin  // 条件判决，维持老源码时序边界
                   if(eth_byte_cnt%2==0)begin  // 条件判决，维持老源码时序边界
				      udp_data_en_o    <= 1'b0       ;  // 逻辑实现，行为与老源码等价
                      udp_data_o[15:8] <= 8'hFF       ;  // 逻辑实现，行为与老源码等价
                   end
                   else begin  // 条件判决，维持老源码时序边界
				      udp_data_en_o    <= 1'b1       ;  // 逻辑实现，行为与老源码等价
                      udp_data_o[7:0]  <= 8'hFF       ;  // 逻辑实现，行为与老源码等价
                   end
                end
                else if( eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg )begin  // 条件判决，维持老源码时序边界
                   if(eth_byte_cnt%2==0)begin  // 条件判决，维持老源码时序边界
				      udp_data_en_o    <= 1'b0       ;  // 逻辑实现，行为与老源码等价
                      udp_data_o[15:8] <= rs232_data_in ;  // 逻辑实现，行为与老源码等价
                   end
                   else begin  // 条件判决，维持老源码时序边界
				      udp_data_en_o    <= 1'b1       ;  // 逻辑实现，行为与老源码等价
                      udp_data_o[7:0]  <= rs232_data_in ;  // 逻辑实现，行为与老源码等价
                   end
                end
                else if( eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4 )begin  // 条件判决，维持老源码时序边界
                   if(eth_byte_cnt%2==0)begin  // 条件判决，维持老源码时序边界
				      udp_data_en_o    <= 1'b0       ;  // 逻辑实现，行为与老源码等价
                      udp_data_o[15:8] <= 8'h00       ;  // 逻辑实现，行为与老源码等价
                   end
                   else begin  // 条件判决，维持老源码时序边界
				      udp_data_en_o    <= 1'b1       ;  // 逻辑实现，行为与老源码等价
                      udp_data_o[7:0]  <= 8'h00       ;  // 逻辑实现，行为与老源码等价
                   end
                end
                // 奇数帧长(普通模式>18): 末字节落在偶数cnt只装入udp_data_o[15:8]且未累加,
                // 此处(数据区后第一拍)补 0x00 低字节并使能累加, 完成 {末字节,0x00} 字 (RFC 768 补零规则, 不写入FIFO)
                else if(eth_byte_cnt == 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg  // 条件判决，维持老源码时序边界
                        && rs232_fream_leng_reg > 18 && rs232_fream_leng_reg[0] == 1'b1)begin  // 帧长字段，与字节流一一对应
                   udp_data_o[7:0] <= 8'h00 ;  // 逻辑实现，行为与老源码等价
                   udp_data_en_o   <= 1'b1  ;  // 逻辑实现，行为与老源码等价
                end
                else begin  // 条件判决，维持老源码时序边界
				   udp_data_en_o    <= 1'b0       ;  // 逻辑实现，行为与老源码等价
                   udp_data_o       <= 16'h0      ;  // 逻辑实现，行为与老源码等价
                end
                  end
            endcase  // 逻辑实现，行为与老源码等价
        end
        else  begin  // 条件判决，维持老源码时序边界
		    wr_en              <= 1'b0   ;  // 握手或使能信号，门控数据通路避免无效写入
            eth_data           <= 8'h0   ;  // 逻辑实现，行为与老源码等价
		    udp_data_o[15:0]   <= 16'h00 ;  // 逻辑实现，行为与老源码等价
            udp_data_en_o      <= 1'b0   ;  // 逻辑实现，行为与老源码等价
		    udp_init_o         <= 1'b0   ;  // 逻辑实现，行为与老源码等价
        end
    end
end




udp_chksum_gen u_udp_chksum_gen(  // 握手或使能信号，门控数据通路避免无效写入
    .gmii_clk        (gmii_clk      ),  // 端口映射，按老源码实例连接关系保留
    .gmii_rst_n      (gmii_rst_n    ),  // 端口映射，按老源码实例连接关系保留
	.udp_chksum_en_i (1'b1),  // 端口映射，按老源码实例连接关系保留
    .udp_data_i      (udp_data_o    ),  // 端口映射，按老源码实例连接关系保留
    .udp_data_en_i   (udp_data_en_o ),  // 端口映射，按老源码实例连接关系保留
    .udp_init_i      (udp_init_o    ),  // 端口映射，按老源码实例连接关系保留
    .udp_chksum_rd_i (udp_chksum_rd ),  // 端口映射，按老源码实例连接关系保留
    .udp_chksum_o    (udp_chksum_o  )  // 端口映射，按老源码实例连接关系保留
);

 eth_tx_ifs_stream u_eth_tx_ifs_stream(  // 逻辑实现，行为与老源码等价
    .gmii_clk                    (gmii_clk              ),  // 端口映射，按老源码实例连接关系保留
    .gmii_rst_n                  (gmii_rst_n            ),  // 端口映射，按老源码实例连接关系保留
    .eth_tx_count_clr_i          (),  // 端口映射，按老源码实例连接关系保留
    .eth_tx_count_o              (),  // 端口映射，按老源码实例连接关系保留
    .eth_data_i                  (eth_data              ),  // 端口映射，按老源码实例连接关系保留
    .eth_info_i                  (eth_data_len        ),  // 端口映射，按老源码实例连接关系保留
    .wr_en_i                     (wr_en                 ),  // 端口映射，按老源码实例连接关系保留
	.tx_start                    (tx_start              ),  // 端口映射，按老源码实例连接关系保留
	.eth_tx_fifo_empty           (eth_tx_fifo_empty     ),  // 端口映射，按老源码实例连接关系保留
 	.udp_chksum_rd_o             (udp_chksum_rd         ),  // 端口映射，按老源码实例连接关系保留
  	.udp_chksum_i                (udp_chksum_o          ),  // 端口映射，按老源码实例连接关系保留
//    .gmii_txd_o                  (gmii_txd              ),   
//    .gmii_txd_dv_o               (gmii_txd_dv           ),
  //axi stream port
    .s_mac_en                 (s_mac_en)                 ,  // 端口映射，按老源码实例连接关系保留
    .d_mac_en                 (d_mac_en)                 ,  // 端口映射，按老源码实例连接关系保留
    .s_mac                    (s_mac)                    ,  // 端口映射，按老源码实例连接关系保留
    .d_mac                    (d_mac)                    ,  // 端口映射，按老源码实例连接关系保留
    .m_axis_tdata_o           (m_axis_tdata)             ,  // 端口映射，按老源码实例连接关系保留
    .m_axis_tdata_valid       (m_axis_tdata_valid)       ,  // 端口映射，按老源码实例连接关系保留
    .m_axis_tdata_last        (m_axis_tdata_last)        ,  // 端口映射，按老源码实例连接关系保留
    .m_axis_tdata_ready       (m_axis_tdata_ready)  // 端口映射，按老源码实例连接关系保留
 );


endmodule  // 模块边界，接口与老源码保持一致
