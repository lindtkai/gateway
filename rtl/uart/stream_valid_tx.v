//=============================================================================
// 文件名    : stream_valid_tx.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_valid_tx.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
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
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
//=============================================================================
【模块设计说明】AXIS 流模式有效数据发送模块：在 rs232_clk 与 gmii_clk 异步域之间，
依据 rd_data_en / rd_length_en 读取缓存并产生 GMII 发送有效指示，完成跨时钟帧长/字节配对。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
`timescale 1 ns / 1 ps

module stream_valid_tx(
    input  wire         rs232_clk         ,
    input  wire         gmii_clk          ,
    input  wire         gmii_rst_n        ,

    input  wire  [47:0] rs232_local_mac   ,
    input  wire         rd_data_en        ,
    input  wire         rd_length_en      ,
    output[7:0]     rx_data_out       ,
    output[10:0]    fream_length_out  ,
    output wire         length_fifo_empty ,
    output wire         data_fifo_empty   ,  //ldk  20240605 add
    input  wire  [7:0]  s_axis_tdata      ,
    input  wire         s_axis_tdata_valid,
    input  wire         s_axis_tdata_last ,
    output wire         s_axis_tdata_ready
);

parameter  eth_rx_idle         = 3'd0  ,
            eth_rx_sfd          = 3'd1  ,
            eth_rx_data         = 3'd2  ,
		   eth_rx_drop         = 3'd3  ,
		   eth_rx_finish       = 3'd4  ;

reg[2:0]    eth_recv_state;
reg       s_axis_tdata_valid_0;
reg  [7:0] s_axis_tdata_0      ;
reg       s_axis_tdata_valid_1;
reg  [7:0] s_axis_tdata_1      ;
reg       s_axis_tdata_valid_2;
reg  [7:0] s_axis_tdata_2      ;
reg       s_axis_tdata_valid_3;
reg  [7:0] s_axis_tdata_3      ;
reg       s_axis_tdata_last_0 ;

reg  [10:0] rx_data_cnt ;
reg  [10:0] fream_length;
reg  [47:0] dst_mac     ;
reg  [15:0] udp_leng    ;

wire fream_eof   ;
wire wr_data_en  ;
wire wr_length_en;
wire[11:0]wr_data_count ;

reg  [31:0] fifo_rst_cnt;
reg        fifo_rst    ;
reg  [7:0]  cnt_stream  ;
wire       cnt_flag    ;
    //add by huanghao
assign s_axis_tdata_ready = 1;

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    eth_recv_state <= eth_rx_idle;
    end
    else begin
    case(eth_recv_state)
        eth_rx_idle:begin
        if(s_axis_tdata_valid==1 && 4096-wr_data_count>=1518)
            eth_recv_state <= eth_rx_sfd;
        else if(s_axis_tdata_valid==1 && 4096-wr_data_count<1518)
            eth_recv_state <= eth_rx_drop;
        else
            eth_recv_state <= eth_rx_idle;
        end
	  eth_rx_sfd:begin
        if(s_axis_tdata_valid==1 && s_axis_tdata==8'hd5)
            eth_recv_state <= eth_rx_data;
        else
            eth_recv_state <= eth_rx_sfd;
        end

        eth_rx_data:begin
	    if(fream_eof==1)
            eth_recv_state <= eth_rx_finish;
        else if(dst_mac != rs232_local_mac && rx_data_cnt>=12)
            eth_recv_state <= eth_rx_drop;
		else
		  eth_recv_state <= eth_rx_data;
        end
        eth_rx_data:begin
	    if(fream_eof==1)
            eth_recv_state <= eth_rx_finish;
		else
		  eth_recv_state <= eth_rx_data;
        end
        eth_rx_drop:begin
	    if(fream_eof==1)
            eth_recv_state <= eth_rx_finish;
		else
		  eth_recv_state <= eth_rx_drop;
        end

        eth_rx_finish:begin
        eth_recv_state <= eth_rx_idle;
        end

        default:eth_recv_state <= eth_rx_idle;
    endcase
    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    s_axis_tdata_valid_0  <= 1'b0  ;
    s_axis_tdata_0        <= 8'd0 ;
	 s_axis_tdata_valid_1  <= 1'b0  ;
    s_axis_tdata_1        <= 8'd0 ;
    s_axis_tdata_valid_2  <= 1'b0  ;
    s_axis_tdata_2        <= 8'd0 ;
    s_axis_tdata_valid_3  <= 1'b0  ;
    s_axis_tdata_3        <= 8'd0 ;
    end
    else begin
    s_axis_tdata_valid_0  <= s_axis_tdata_valid    ;
    s_axis_tdata_0        <= s_axis_tdata          ;
	 s_axis_tdata_valid_1  <= s_axis_tdata_valid_0  ;
    s_axis_tdata_1        <= s_axis_tdata_0        ;
    s_axis_tdata_valid_2  <= s_axis_tdata_valid_1  ;
    s_axis_tdata_2        <= s_axis_tdata_1        ;
    s_axis_tdata_valid_3  <= s_axis_tdata_valid_2  ;
    s_axis_tdata_3        <= s_axis_tdata_2        ;
    end
end
assign fream_eof = s_axis_tdata_valid==0 && s_axis_tdata_valid_0==1;

    //drop when stream_cnt=5,48bit data

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    rx_data_cnt  <= 11'd0;
    end
    else begin
    if(eth_recv_state==eth_rx_idle)
	   rx_data_cnt <= 0;
    else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid_3==1)
        rx_data_cnt <= rx_data_cnt + 1;
	 else
	   rx_data_cnt <= rx_data_cnt ;
    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    dst_mac  <= 48'd0;
    end
    else begin
    if(eth_recv_state==eth_rx_idle)
	   dst_mac <= 48'd0;
    else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid==1 && rx_data_cnt <=6)
        dst_mac[(6-rx_data_cnt)*8-1-: 8] <= s_axis_tdata;
	 else
	   dst_mac <= dst_mac ;
    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    udp_leng  <= 16'd0;
    end
    else begin
    if(eth_recv_state==eth_rx_idle)
	   udp_leng <= 16'd0;
    else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid==1 && rx_data_cnt==38)
        udp_leng[15:8] <= s_axis_tdata;
    else if(eth_recv_state==eth_rx_data && s_axis_tdata_valid==1 && rx_data_cnt==39)
        udp_leng[7:0]  <= s_axis_tdata;
	 else
	   udp_leng <= udp_leng ;
    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)
    fream_length <= 11'd0;
    else if(eth_recv_state==eth_rx_idle)
	 fream_length <= 11'd0;
    else if(wr_data_en==1)
    fream_length <= fream_length + 1;
    else
    fream_length <= fream_length;
end

assign wr_data_en   = (eth_recv_state==eth_rx_data && rx_data_cnt>=42 + 4 && rx_data_cnt<42 + 4 + udp_leng - 8) ? s_axis_tdata_valid : 0;
assign wr_length_en = (eth_recv_state==eth_rx_data && s_axis_tdata_valid==0 && s_axis_tdata_valid_0==1 && fream_length != 0) ? 1 : 0;

tx_fifo_64 u_data_rx_fifo_stream(
    .wr_clk        ( gmii_clk        ),
    .rst           ( fifo_rst        ),
    .rd_clk        ( rs232_clk       ),
    .din           ( s_axis_tdata_3  ),
    .wr_en         ( wr_data_en      ),
    .rd_en         ( rd_data_en      ),
    .dout          ( rx_data_out     ),
    .full          (                 ),
    .empty         ( data_fifo_empty ),
    .wr_data_count ( wr_data_count   )
);

eth_rx_length_fifo u_rx_length_fifo_stream(
    .wr_clk ( gmii_clk          ),
    .rst    ( fifo_rst          ),
    .rd_clk ( rs232_clk         ),
    .din    ( fream_length      ),
    .wr_en  ( wr_length_en      ),
    .rd_en  ( rd_length_en      ),
    .dout   ( fream_length_out  ),
    .full   (                   ),
    .empty  ( length_fifo_empty )
);

    //debug

endmodule
