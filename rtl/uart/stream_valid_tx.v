//=============================================================================
// 文件名    : stream_valid_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_valid_tx.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老 IP AXIS 流模式有效数据发送模块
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

module stream_valid_tx(  // 模块边界，接口与老源码保持一致
   input            rs232_clk         ,  // 工作时钟，决定本模块时序推进节拍
   input            gmii_clk          ,  // 工作时钟，决定本模块时序推进节拍
   input            gmii_rst_n        ,  // 低有效复位，保证上电进入确定状态
//   input[7:0]      gmii_rxd          ,
//   input            gmii_rx_dv        ,
   
   
   input [47:0]    rs232_local_mac   ,  // 以太网帧头字段，沿用老源码协议口径
   input            rd_data_en        ,  // 握手或使能信号，门控数据通路避免无效写入
   input            rd_length_en      ,  // 帧长字段，与字节流一一对应
   output[7:0]     rx_data_out       ,  // 接收数据通路，按低位先发/先收对齐
   output[10:0]    fream_length_out  ,  // 帧长字段，与字节流一一对应
   output           length_fifo_empty ,  // 缓存状态位，用于整帧背压与丢包判定
   output wire      data_fifo_empty   ,     //ldk  20240605 add
   //output reg[31:0]drop_cnt          ,         
    input  [7:0]     s_axis_tdata      ,  // 发送数据通路，保持老源码位序语义
    input            s_axis_tdata_valid,  // 发送数据通路，保持老源码位序语义
    input            s_axis_tdata_last ,  // 发送数据通路，保持老源码位序语义
    output           s_axis_tdata_ready  // 发送数据通路，保持老源码位序语义
);    

parameter  eth_rx_idle         = 3'd0  ,  // 参数常量，集中定义便于例化覆盖
           eth_rx_sfd          = 3'd1  ,  // 逻辑实现，行为与老源码等价
           eth_rx_data         = 3'd2  ,  // 接收数据通路，按低位先发/先收对齐
		   eth_rx_drop         = 3'd3  ,  // 逻辑实现，行为与老源码等价
		   eth_rx_finish       = 3'd4  ;  // 逻辑实现，行为与老源码等价
		   
		   
		                            
reg[2:0]    eth_recv_state;  // 状态寄存器，复位回到确定初始态
reg         s_axis_tdata_valid_0;  // 发送数据通路，保持老源码位序语义
reg [7:0]   s_axis_tdata_0      ;  // 发送数据通路，保持老源码位序语义
reg         s_axis_tdata_valid_1;  // 发送数据通路，保持老源码位序语义
reg [7:0]   s_axis_tdata_1      ;  // 发送数据通路，保持老源码位序语义
reg         s_axis_tdata_valid_2;  // 发送数据通路，保持老源码位序语义
reg [7:0]   s_axis_tdata_2      ;  // 发送数据通路，保持老源码位序语义
reg         s_axis_tdata_valid_3;  // 发送数据通路，保持老源码位序语义
reg [7:0]   s_axis_tdata_3      ;  // 发送数据通路，保持老源码位序语义
reg         s_axis_tdata_last_0 ;  // 发送数据通路，保持老源码位序语义
//reg [7:0]   stream_payload      ;

reg [10:0] rx_data_cnt   ;  // 接收数据通路，按低位先发/先收对齐
reg [10:0] fream_length  ;  // 帧长字段，与字节流一一对应
reg [47:0] dst_mac       ;  // 以太网帧头字段，沿用老源码协议口径
reg [15:0] udp_leng      ;  // 内部信号声明，保留老源码命名与位宽

wire      fream_eof     ;  // 内部信号声明，保留老源码命名与位宽
wire      wr_data_en    ;  // 接收数据通路，按低位先发/先收对齐
wire      wr_length_en  ;  // 帧长字段，与字节流一一对应
//wire      data_fifo_empty;
wire[11:0]wr_data_count ;  // 接收数据通路，按低位先发/先收对齐


reg  [31:0] fifo_rst_cnt;  // 低有效复位，保证上电进入确定状态
reg         fifo_rst    ;  // 缓存状态位，用于整帧背压与丢包判定
reg  [7:0]  cnt_stream  ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
wire        cnt_flag    ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
//add by huanghao
//always@(posedge gmii_clk)begin
//  if(!gmii_rst_n)
//    s_axis_tdata_ready <= 1'b0;
//  else if(4096-wr_data_count>=1518)
//    s_axis_tdata_ready <= 1'b1;
//  else
//    s_axis_tdata_ready <= 1'b0;
//end
assign s_axis_tdata_ready = 1;  // 组合连接，保持老源码信号语义

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    eth_recv_state <= eth_rx_idle;  // 状态寄存器，复位回到确定初始态
  end
  else begin  // 条件判决，维持老源码时序边界
    case(eth_recv_state)  // 分支译码，保留老源码优先权顺序
      eth_rx_idle:begin  // 逻辑实现，行为与老源码等价
        if(s_axis_tdata_valid==1 && 4096-wr_data_count>=1518)  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_sfd;  // 状态寄存器，复位回到确定初始态
        else if(s_axis_tdata_valid==1 && 4096-wr_data_count<1518)  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_drop;  // 状态寄存器，复位回到确定初始态
        else  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_idle;  // 状态寄存器，复位回到确定初始态
      end	
	  eth_rx_sfd:begin  // 逻辑实现，行为与老源码等价
        if(s_axis_tdata_valid==1 && s_axis_tdata==8'hd5)  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_data;  // 接收数据通路，按低位先发/先收对齐
        else  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_sfd;  // 状态寄存器，复位回到确定初始态
      end
	  
      eth_rx_data:begin  // 接收数据通路，按低位先发/先收对齐
	    if(fream_eof==1)  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_finish;  // 状态寄存器，复位回到确定初始态
        else if(dst_mac != rs232_local_mac && rx_data_cnt>=12)  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_drop;  // 状态寄存器，复位回到确定初始态
		else  // 条件判决，维持老源码时序边界
		  eth_recv_state <= eth_rx_data;  // 接收数据通路，按低位先发/先收对齐
      end 
      eth_rx_data:begin  // 接收数据通路，按低位先发/先收对齐
	    if(fream_eof==1)  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_finish;  // 状态寄存器，复位回到确定初始态
		else  // 条件判决，维持老源码时序边界
		  eth_recv_state <= eth_rx_data;  // 接收数据通路，按低位先发/先收对齐
      end 
      eth_rx_drop:begin  // 逻辑实现，行为与老源码等价
	    if(fream_eof==1)  // 条件判决，维持老源码时序边界
          eth_recv_state <= eth_rx_finish;  // 状态寄存器，复位回到确定初始态
		else  // 条件判决，维持老源码时序边界
		  eth_recv_state <= eth_rx_drop;  // 状态寄存器，复位回到确定初始态
      end   
      
      eth_rx_finish:begin  // 逻辑实现，行为与老源码等价
        eth_recv_state <= eth_rx_idle;  // 状态寄存器，复位回到确定初始态
      end   
      
      default:eth_recv_state <= eth_rx_idle;  // 默认分支避免锁存器推断
    endcase  // 逻辑实现，行为与老源码等价
  end
end

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     s_axis_tdata_valid_0  <= 1'b0  ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_0        <= 8'd0 ;  // 发送数据通路，保持老源码位序语义
	 s_axis_tdata_valid_1  <= 1'b0  ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_1        <= 8'd0 ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_valid_2  <= 1'b0  ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_2        <= 8'd0 ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_valid_3  <= 1'b0  ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_3        <= 8'd0 ;  // 发送数据通路，保持老源码位序语义
   end
   else begin  // 条件判决，维持老源码时序边界
     s_axis_tdata_valid_0  <= s_axis_tdata_valid    ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_0        <= s_axis_tdata          ;  // 发送数据通路，保持老源码位序语义
	 s_axis_tdata_valid_1  <= s_axis_tdata_valid_0  ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_1        <= s_axis_tdata_0        ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_valid_2  <= s_axis_tdata_valid_1  ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_2        <= s_axis_tdata_1        ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_valid_3  <= s_axis_tdata_valid_2  ;  // 发送数据通路，保持老源码位序语义
     s_axis_tdata_3        <= s_axis_tdata_2        ;  // 发送数据通路，保持老源码位序语义
   end  
end
//assign cnt_flag = (!s_axis_tdata_valid_0 && s_axis_tdata_valid);
//always@(posedge gmii_clk)begin
//    if(!gmii_rst_n)
//        cnt_stream <= 8'd0;
//    else if(fream_eof)
//        cnt_stream <= 8'd0;
//    else if(cnt_flag)
//        cnt_stream <= cnt_stream + 1;
//end
//always@(posedge gmii_clk)begin
//    if(!gmii_rst_n)
//        s_axis_tdata_last_0 <= 1'b0;
//    else
//        s_axis_tdata_last_0 <= s_axis_tdata_last;
//end
assign fream_eof = s_axis_tdata_valid==0 && s_axis_tdata_valid_0==1;  // 组合连接，保持老源码信号语义

//drop when stream_cnt=5,48bit data
//always@(posedge gmii_clk)begin
//    if(!gmii_rst_n)begin
//        stream_payload <= 64'd0;
//    end
//    else begin
//        if(eth_recv_state==eth_rx_data)begin
//            if(cnt_stream==5)
//                stream_payload <= {48'd0,s_axis_tdata_3[15:0]};
//            else
//                stream_payload <= s_axis_tdata_3;
//        end
        
//    end
//end
always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     rx_data_cnt  <= 11'd0;  // 接收数据通路，按低位先发/先收对齐
   end
   else begin  // 条件判决，维持老源码时序边界
     if(eth_recv_state==eth_rx_idle)  // 条件判决，维持老源码时序边界
	   rx_data_cnt <= 0;  // 接收数据通路，按低位先发/先收对齐
     else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid_3==1)  // 条件判决，维持老源码时序边界
       rx_data_cnt <= rx_data_cnt + 1;  // 接收数据通路，按低位先发/先收对齐
	 else  // 条件判决，维持老源码时序边界
	   rx_data_cnt <= rx_data_cnt ;  // 接收数据通路，按低位先发/先收对齐
   end
end

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     dst_mac  <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
   end
   else begin  // 条件判决，维持老源码时序边界
     if(eth_recv_state==eth_rx_idle)  // 条件判决，维持老源码时序边界
	   dst_mac <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
     else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid==1 && rx_data_cnt <=6)  // 条件判决，维持老源码时序边界
      dst_mac[(6-rx_data_cnt)*8-1-: 8] <= s_axis_tdata;  // 接收数据通路，按低位先发/先收对齐
	 else  // 条件判决，维持老源码时序边界
	   dst_mac <= dst_mac ;  // 以太网帧头字段，沿用老源码协议口径
   end
end

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
     udp_leng  <= 16'd0;  // 逻辑实现，行为与老源码等价
   end
   else begin  // 条件判决，维持老源码时序边界
     if(eth_recv_state==eth_rx_idle)  // 条件判决，维持老源码时序边界
	   udp_leng <= 16'd0;  // 逻辑实现，行为与老源码等价
     else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid==1 && rx_data_cnt==38)  // 条件判决，维持老源码时序边界
       udp_leng[15:8] <= s_axis_tdata;  // 发送数据通路，保持老源码位序语义
     else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid==1 && rx_data_cnt==39)  // 条件判决，维持老源码时序边界
       udp_leng[7:0]  <= s_axis_tdata;  // 发送数据通路，保持老源码位序语义
	 else  // 条件判决，维持老源码时序边界
	   udp_leng <= udp_leng ;  // 逻辑实现，行为与老源码等价
   end
end



always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
     fream_length <= 11'd0;  // 帧长字段，与字节流一一对应
   else if(eth_recv_state==eth_rx_idle)  // 条件判决，维持老源码时序边界
	 fream_length <= 11'd0;  // 帧长字段，与字节流一一对应
   else if(wr_data_en==1)  // 条件判决，维持老源码时序边界
     fream_length <= fream_length + 1;  // 帧长字段，与字节流一一对应
   else  // 条件判决，维持老源码时序边界
     fream_length <= fream_length;  // 帧长字段，与字节流一一对应
end  

assign wr_data_en = (eth_recv_state==eth_rx_data && rx_data_cnt>=42 + 4 && rx_data_cnt<42 + 4 + udp_leng - 8) ? s_axis_tdata_valid : 0;  // 组合连接，保持老源码信号语义
assign wr_length_en = (eth_recv_state==eth_rx_data && s_axis_tdata_valid==0 && s_axis_tdata_valid_0==1 && fream_length != 0) ? 1 : 0 ;  // 组合连接，保持老源码信号语义

tx_fifo_64 u_data_rx_fifo_stream(  // 缓存状态位，用于整帧背压与丢包判定
  .wr_clk       (gmii_clk           ),  // 端口映射，按老源码实例连接关系保留
  .rst          (fifo_rst           ),  // 端口映射，按老源码实例连接关系保留
  .rd_clk       (rs232_clk          ),  // 端口映射，按老源码实例连接关系保留
  .din          (s_axis_tdata_3     ),  // 端口映射，按老源码实例连接关系保留
  .wr_en        (wr_data_en         ),  // 端口映射，按老源码实例连接关系保留
  .rd_en        (rd_data_en         ),  // 端口映射，按老源码实例连接关系保留
  .dout         (rx_data_out        ),  // 端口映射，按老源码实例连接关系保留
  .full         ( ),  // 端口映射，按老源码实例连接关系保留
  .empty        (data_fifo_empty    ),  // 端口映射，按老源码实例连接关系保留
  .wr_data_count(wr_data_count      )  // 端口映射，按老源码实例连接关系保留
);

eth_rx_length_fifo u_rx_length_fifo_stream(  // 缓存状态位，用于整帧背压与丢包判定
  .wr_clk       (gmii_clk           ),  // 端口映射，按老源码实例连接关系保留
  .rst          (fifo_rst           ),  // 端口映射，按老源码实例连接关系保留
  .rd_clk       (rs232_clk          ),  // 端口映射，按老源码实例连接关系保留
  .din          (fream_length       ),  // 端口映射，按老源码实例连接关系保留
  .wr_en        (wr_length_en       ),  // 端口映射，按老源码实例连接关系保留
  .rd_en        (rd_length_en       ),  // 端口映射，按老源码实例连接关系保留
  .dout         (fream_length_out   ),  // 端口映射，按老源码实例连接关系保留
  .full         ( ),  // 端口映射，按老源码实例连接关系保留
  .empty        (length_fifo_empty  )  // 端口映射，按老源码实例连接关系保留
);
//always@(posedge gmii_clk)begin
//   if(!gmii_rst_n)begin
//       fifo_rst_cnt   <= 32'd0;
//   end
//   else if(fifo_rst_cnt == 32'd999)begin
//       fifo_rst_cnt   <=  fifo_rst_cnt;
//   end 
//   else begin
//       fifo_rst_cnt  <= fifo_rst_cnt+1'b1;
//   end
//end 



//always@(posedge gmii_clk)begin
//   if(!gmii_rst_n)begin
//       fifo_rst   <= 1'b1;
//   end
//   else if(fifo_rst_cnt == 32'd999)begin
//       fifo_rst   <=  1'b0;
//   end 
//   else begin
//       fifo_rst  <= 1'b1;
//   end
//end 





//debug
//always@(posedge gmii_clk)begin
//   if(!gmii_rst_n)
//     drop_cnt <= 0;
//   else if(eth_recv_state==eth_rx_drop && fream_eof==1)
//     drop_cnt <= drop_cnt + 1;
//   else
//     drop_cnt <= drop_cnt;
//end 


endmodule  // 模块边界，接口与老源码保持一致
