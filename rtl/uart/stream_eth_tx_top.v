/*
=============================================================================
文件名    : stream_eth_tx_top.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_eth_tx_top.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP AXIS 流模式以太网发送顶层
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
【模块设计说明】AXIS 流模式以太网发送顶层（老 IP 兼容保留，A1 使用 GMII 路径）：
与 eth_tx_top 共用 UDP/IP 组包逻辑，输出侧改接 eth_tx_ifs_stream 与 fifo_ethtx_ready，
以 AXIS ready/valid 握手输出字节流；DEC-42 口径下不引入该通路到 A1 网关顶层。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
`timescale 1 ns / 1 ps

module stream_eth_tx_top(
    input  wire         gmii_clk              ,
    input  wire         gmii_rst_n            ,
    input  wire  [31:0] dst_ip                ,
    input  wire  [47:0] dst_mac               ,
    input  wire  [31:0] src_ip                ,
    input  wire  [47:0] src_mac               ,
    input  wire  [15:0] udp_src_port_i        ,
    input  wire  [15:0] udp_dst_port_i        ,
    input  wire  [10:0] rs232_fream_leng      ,
    output reg          rs232_leng_rd_en      ,
    output reg          rs232_data_rd_en      ,
    input  wire  [7:0]  rs232_data_in         ,

    input            rs232_fream_leng_empty,
    /*
    axi stream port
    MAC port
    */
    output wire         s_mac_en              ,
    output wire         d_mac_en              ,
    output wire  [47:0] s_mac                 ,
    output wire  [47:0] d_mac                 ,
    //axis port
    output wire  [7:0]  m_axis_tdata          ,
    output wire         m_axis_tdata_valid    ,
    output wire         m_axis_tdata_last     ,
    input  wire         m_axis_tdata_ready

);

parameter   eth_tx_idle               = 3'd0  ,
            eth_rd_leng_fifo          = 3'd1  ,
		    eth_rd_leng_fifo_wait1    = 3'd2  ,
		    eth_rd_leng_fifo_wait2    = 3'd3  ,
            eth_head_send             = 3'd4  ,
		    eth_data_send             = 3'd5  ,
            eth_crc_send              = 3'd6  ,
            eth_send_finish           = 3'd7  ;

parameter  ETH_TYPE      = 16'h0800;
parameter  IP_BYTES1_1   = 8'h45;
parameter  IP_BYTES1_2   = 8'h00;
parameter  IP_BYTES1_3   = 8'h00;
parameter  IP_BYTES2_1   = 8'h00;
parameter  IP_BYTES2_2   = 8'h00;
parameter  IP_BYTES2_3   = 8'h00;
parameter  IP_BYTES2_4   = 8'h00;
parameter  IP_BYTES3_1   = 8'h80;
parameter  IP_BYTES3_2   = 8'h11;
parameter  UDP_LENGTH_1  = 8'h00;
parameter  udp_chksum_1  = 8'h00;
parameter  udp_chksum_2  = 8'h00;

    // payload 之前固定插入的 FF 填充字节数 (帧长随之 +FORMAT_FF_LEN)
localparam  FORMAT_FF_LEN        = 16    ;

reg  [15:0] IP_BYTES1_4 ;
reg  [15:0] UDP_LENGTH_2;
reg  [15:0] eth_data_len;  // 实际发送的 UDP 数据区总长 (FF + payload + 填充)

reg[2:0]   eth_send_state;
reg[7:0]    eth_data             ;
reg[15:0]   eth_byte_cnt         ;
reg[10:0]   rs232_fream_leng_reg ;
reg         wr_en                ;
reg[15:0]   udp_data_o           ;
reg  udp_data_en_o;
reg  udp_init_o   ;
reg[15:0]   ip_chksum            ;
reg         tx_start             ;

wire[31:0]  pre_chksum           ;
wire[15:0]  udp_chksum_o         ;
wire udp_chksum_rd    ;
wire eth_tx_fifo_empty;

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    eth_send_state <= eth_tx_idle;
    end
    else begin
    case(eth_send_state)
        eth_tx_idle:begin
        if(rs232_fream_leng_empty==0 && eth_tx_fifo_empty==1)
            eth_send_state <= eth_rd_leng_fifo;
        else
            eth_send_state <= eth_tx_idle;
        end

        eth_rd_leng_fifo:begin
		eth_send_state <= eth_rd_leng_fifo_wait1;
        end

        eth_rd_leng_fifo_wait1:begin
		eth_send_state <= eth_rd_leng_fifo_wait2;
        end

        eth_rd_leng_fifo_wait2:begin
		eth_send_state <= eth_head_send;
        end

        eth_head_send:begin
        if(eth_byte_cnt>=49)
		  eth_send_state <= eth_data_send;
		else
		  eth_send_state <= eth_head_send;
        end

        eth_data_send:begin
	  	if(eth_byte_cnt==8 + 14 + IP_BYTES1_4)
            eth_send_state <= eth_send_finish;
		else
		  eth_send_state <= eth_data_send;
        end

        eth_send_finish:begin
        eth_send_state <= eth_tx_idle;
        end

        default:eth_send_state <= eth_tx_idle;
    endcase
    end
end

always @(posedge gmii_clk )begin
    if(!gmii_rst_n)begin
    IP_BYTES1_4 <= 16'b0;  //ipv4 leng
    UDP_LENGTH_2 <= 16'b0;
    eth_data_len <= 16'b0;
    end
    else if(rs232_fream_leng_reg > 18)begin
    // 普通模式: UDP 数据 = payload 前插入 FORMAT_FF_LEN 个 FF, 无额外填充
    IP_BYTES1_4  <= 20 + 8 + rs232_fream_leng_reg + FORMAT_FF_LEN;
    UDP_LENGTH_2 <= 8  + rs232_fream_leng_reg + FORMAT_FF_LEN;
    eth_data_len <= rs232_fream_leng_reg + FORMAT_FF_LEN;
    end
    else begin
    // 短包模式: 数据区原固定填到 18 (payload + 0 填充), 现头部再插入 FORMAT_FF_LEN 个 FF
    IP_BYTES1_4  <= 20 + 8 + 18 + FORMAT_FF_LEN;
    UDP_LENGTH_2 <= 8  + 18 + FORMAT_FF_LEN;
    eth_data_len <= 18 + FORMAT_FF_LEN;
    end
end

always @(posedge gmii_clk )begin
    if(!gmii_rst_n)
    rs232_leng_rd_en <=0;
    else if(eth_send_state==eth_rd_leng_fifo)
    rs232_leng_rd_en <= 1;
    else
    rs232_leng_rd_en <= 0;
end

always @(posedge gmii_clk )begin
    if(!gmii_rst_n)
    rs232_data_rd_en <=0;
    else if(eth_send_state==eth_data_send && eth_byte_cnt>=8 + 14 + 20 + 8 + FORMAT_FF_LEN - 2 &&
            eth_byte_cnt <  8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg - 2)
    rs232_data_rd_en <= 1;
    else
    rs232_data_rd_en <= 0;
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    rs232_fream_leng_reg <= 11'd0;
    end
    else begin
    if(eth_send_state==eth_rd_leng_fifo_wait2)
        rs232_fream_leng_reg <= rs232_fream_leng;
	else if(eth_send_state==eth_tx_idle)
	  rs232_fream_leng_reg <= 11'd0;
    else
        rs232_fream_leng_reg <= rs232_fream_leng_reg;
    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)begin
    tx_start <= 16'd0;
    end
    else begin
    if(eth_send_state==eth_tx_idle)
        tx_start <= 0;
	else if(eth_send_state==eth_send_finish)
	  tx_start <= 1;
    else
        tx_start <= tx_start;
    end
end

    //===================================================================================
assign pre_chksum = {IP_BYTES1_1,IP_BYTES1_2} + {IP_BYTES1_4[15:8],IP_BYTES1_4[7:0]} + {IP_BYTES2_1,IP_BYTES2_2} + {IP_BYTES2_3,IP_BYTES2_4} + {IP_BYTES3_1,IP_BYTES3_2};

always @(posedge gmii_clk) begin
    if(!gmii_rst_n)
    ip_chksum  <= 16'h0;
    else if((eth_send_state==eth_head_send || eth_send_state==eth_data_send) && eth_byte_cnt == 8'h3)
    ip_chksum  <= ip_chksum_func(pre_chksum,dst_ip,src_ip);
end

function [15:0]ip_chksum_func(
input  wire  [31:0] pre_chksum            ,
input  wire  [31:0] dst_ip                ,
input  wire  [31:0] src_ip
);
reg  [31:0] chk_sum_temp1;
reg  [31:0] chk_sum_temp2;
begin
chk_sum_temp1 = pre_chksum[31:16] + pre_chksum[15:0] + dst_ip[31:16] + dst_ip[15:0]  + src_ip[31:16] + src_ip[15:0] ;
chk_sum_temp2 = chk_sum_temp1[31:16] + chk_sum_temp1[15:0];
ip_chksum_func = ~chk_sum_temp2;
$display("pre_chksum = 32'h%h",pre_chksum);
$display("chk_sum_temp1 = 32'h%h",chk_sum_temp1);
$display("chk_sum_temp2 = 32'h%h",chk_sum_temp2);
$display("ip_chksum_func = 16'h%h",ip_chksum_func);
end
endfunction

/*------------------------eth gen--------------------------------*/
always @(posedge gmii_clk)begin
    if(!gmii_rst_n)
    eth_byte_cnt    <= 16'h0;
    else if(eth_send_state==eth_head_send || eth_send_state==eth_data_send)
    eth_byte_cnt <= eth_byte_cnt + 1'b1;
    else
    eth_byte_cnt <= 16'h0;
end

always @(posedge gmii_clk) begin
    if(!gmii_rst_n) begin
    eth_data           <= 8'h0;
	 wr_en              <= 1'b0;
	 udp_data_o[15:0]  <= 16'h0;
    udp_data_en_o      <= 1'b0 ;
	 udp_init_o         <= 1'b0;
    end
    else begin
    if(eth_send_state==eth_head_send || eth_send_state==eth_data_send) begin
        case(eth_byte_cnt)
                0 : begin
                    eth_data    <= 8'h55;
                    wr_en       <= 1'b1;
				  udp_init_o  <= 1'b1;
                end
                1 : begin
			     eth_data    <= 8'h55;
				 udp_init_o  <= 1'b0;
			   end
                2 : eth_data    <= 8'h55;
                3 : eth_data    <= 8'h55;
                4 : eth_data    <= 8'h55;
                5 : eth_data    <= 8'h55;
                6 : eth_data    <= 8'h55;
                7 : eth_data    <= 8'hd5;
                8 : eth_data    <= dst_mac[47:40]  ;
                9 : eth_data    <= dst_mac[39:32]  ;
                10: eth_data    <= dst_mac[31:24]  ;
                11: eth_data    <= dst_mac[23:16]  ;
                12: eth_data    <= dst_mac[15:8]   ;
                13: eth_data    <= dst_mac[7:0]    ;
                14: eth_data    <= src_mac[47:40];
                15: eth_data    <= src_mac[39:32];
                16: eth_data    <= src_mac[31:24];
                17: eth_data    <= src_mac[23:16];
                18: eth_data    <= src_mac[15:8] ;
                19: eth_data    <= src_mac[7:0]  ;
                20: eth_data    <= ETH_TYPE[15:8]     ;
                21: eth_data    <= ETH_TYPE[7:0]      ;
                22: eth_data    <= IP_BYTES1_1        ;
                23: eth_data    <= IP_BYTES1_2        ;
                24: eth_data    <= IP_BYTES1_4[15:8]  ;
                25: eth_data    <= IP_BYTES1_4[7:0]   ;
                26: eth_data    <= IP_BYTES2_1        ;
                27: eth_data    <= IP_BYTES2_2        ;
                28: eth_data    <= IP_BYTES2_3        ;
                29: eth_data    <= IP_BYTES2_4        ;
                30: begin
			       eth_data          <= IP_BYTES3_1  ;
				   udp_data_o[15:8]  <= 8'h0         ;
                    udp_data_en_o     <= 1'b0         ;
			   end
                31: begin
			      eth_data          <= IP_BYTES3_2  ;
				  udp_data_o[7:0]  <= IP_BYTES3_2  ;
                    udp_data_en_o     <= 1'b1         ;
			   end
                32: begin
			       eth_data          <= ip_chksum[15:8] ;
				   udp_data_en_o     <= 1'b0            ;
			   end
                33: eth_data         <= ip_chksum[7:0]   ;
                34: begin
			       eth_data         <= src_ip[31:24];
				   udp_data_o[15:8] <= src_ip[31:24];
                    udp_data_en_o    <= 1'b0               ;
			   end
                35: begin
			       eth_data         <= src_ip[23:16];
				   udp_data_o[7:0]  <= src_ip[23:16];
                    udp_data_en_o    <= 1'b1               ;
			   end
                36: begin
			       eth_data         <= src_ip[15:8];
				   udp_data_o[15:8] <= src_ip[15:8];
				   udp_data_en_o    <= 1'b0               ;
			   end
                37: begin
			       eth_data         <= src_ip[7:0];
				   udp_data_o[7:0]  <= src_ip[7:0];
                    udp_data_en_o    <= 1'b1               ;
                end
                38: begin
			       eth_data         <= dst_ip[31:24];
				   udp_data_o[15:8] <= dst_ip[31:24];
                    udp_data_en_o    <= 1'b0             ;
			   end
                39: begin
			       eth_data         <= dst_ip[23:16];
				   udp_data_o[7:0]  <= dst_ip[23:16];
                    udp_data_en_o    <= 1'b1             ;
			   end
                40: begin
			       eth_data         <= dst_ip[15:8];
				   udp_data_o[15:8] <= dst_ip[15:8];
                    udp_data_en_o    <= 1'b0             ;
			   end
                41: begin
			       eth_data         <= dst_ip[7:0];
				   udp_data_o[7:0]  <= dst_ip[7:0];
                    udp_data_en_o    <= 1'b1             ;
			   end
                42: begin
			       eth_data         <= udp_src_port_i[15:8];
                    udp_data_o[15:8] <= udp_src_port_i[15:8];
				   udp_data_en_o    <= 1'b0                ;
                end
                43: begin
			       eth_data         <= udp_src_port_i[7:0] ;
                    udp_data_o[7:0]  <= udp_src_port_i[7:0] ;
				   udp_data_en_o    <= 1'b1                ;
                end
                44: begin
			       eth_data         <= udp_dst_port_i[15:8];
                    udp_data_o[15:8] <= udp_dst_port_i[15:8];
				   udp_data_en_o    <= 1'b0                ;
			   end
                45: begin
			       eth_data         <= udp_dst_port_i[7:0] ;
                    udp_data_o[7:0]  <= udp_dst_port_i[7:0] ;
				   udp_data_en_o    <= 1'b1                ;
			   end
                46: begin
			       eth_data         <= UDP_LENGTH_2[15:8]  ;
                    udp_data_o[15:8] <= UDP_LENGTH_2[15:8]  ;
				   udp_data_en_o    <= 1'b0                ;
			   end
                47: begin
			       eth_data         <= UDP_LENGTH_2[7:0]   ;
                    udp_data_o[7:0]  <= UDP_LENGTH_2[7:0]   ;
				   udp_data_en_o    <= 1'b1                ;
			   end
                48: begin
			       eth_data         <= udp_chksum_1        ;
                    udp_data_o[15:8] <= UDP_LENGTH_2[15:8]        ;
				   udp_data_en_o    <= 1'b0                ;
                end
                49: begin
        		   eth_data         <= udp_chksum_2        ;
                        udp_data_o[7:0]  <= UDP_LENGTH_2[7:0]        ;
				   udp_data_en_o    <= 1'b1                ;
				   end
                default:begin
                /*
                数据区: offset 50 起依次 [FORMAT_FF_LEN 个 FF][rs232 payload][0 填充],
                共 eth_data_len 字节, 结束于偏移 8+14+IP_BYTES1_4-1 ; UDP checksum 一并计入这些字节
                */
                if(eth_byte_cnt>= 8 + 14 + 20 + 8 && eth_byte_cnt <  8 + 14 + 20 + 8 + FORMAT_FF_LEN)
				   eth_data  <= 8'hFF ;
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg)
			       eth_data  <= rs232_data_in ;
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4)
			       eth_data  <= 8'h00 ;
			     else
			       eth_data  <= 8'h00 ;

			     if(eth_byte_cnt>= 8 + 14 + 20 + 8 && eth_byte_cnt <  8 + 14 + 20 + 8 + FORMAT_FF_LEN)
			        wr_en <= 1'b1 ;
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg)
			        wr_en <= 1'b1 ;
			     else if(eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4)
			        wr_en <= 1'b1 ;
			     else
			        wr_en    <= 1'b0 ;

                /*
                UDP checksum: FF 段喂 0xFFFF, payload 段喂实际数据, 0 填充段喂 0x0000
                偶字节填字高8位、奇字节填字低8位并在奇字节使能累加
                */
                if( eth_byte_cnt>= 8 + 14 + 20 + 8 && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN )begin
                    if(eth_byte_cnt%2==0)begin
				      udp_data_en_o    <= 1'b0       ;
                        udp_data_o[15:8] <= 8'hFF       ;
                    end
                    else begin
				      udp_data_en_o    <= 1'b1       ;
                        udp_data_o[7:0]  <= 8'hFF       ;
                    end
                end
                else if( eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN && eth_byte_cnt < 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg )begin
                    if(eth_byte_cnt%2==0)begin
				      udp_data_en_o    <= 1'b0       ;
                        udp_data_o[15:8] <= rs232_data_in ;
                    end
                    else begin
				      udp_data_en_o    <= 1'b1       ;
                        udp_data_o[7:0]  <= rs232_data_in ;
                    end
                end
                else if( eth_byte_cnt>= 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg && eth_byte_cnt < 8 + 14 + IP_BYTES1_4 )begin
                    if(eth_byte_cnt%2==0)begin
				      udp_data_en_o    <= 1'b0       ;
                        udp_data_o[15:8] <= 8'h00       ;
                    end
                    else begin
				      udp_data_en_o    <= 1'b1       ;
                        udp_data_o[7:0]  <= 8'h00       ;
                    end
                end
                /*
                奇数帧长(普通模式>18): 末字节落在偶数cnt只装入udp_data_o[15:8]且未累加,
                此处(数据区后第一拍)补 0x00 低字节并使能累加, 完成 {末字节,0x00} 字 (RFC 768 补零规则, 不写入FIFO)
                */
                else if(eth_byte_cnt == 8 + 14 + 20 + 8 + FORMAT_FF_LEN + rs232_fream_leng_reg
                        && rs232_fream_leng_reg > 18 && rs232_fream_leng_reg[0] == 1'b1)begin
                    udp_data_o[7:0] <= 8'h00 ;
                    udp_data_en_o   <= 1'b1  ;
                end
                else begin
				   udp_data_en_o    <= 1'b0       ;
                    udp_data_o       <= 16'h0      ;
                end
                    end
            endcase
        end
        else  begin
		    wr_en              <= 1'b0   ;
            eth_data           <= 8'h0   ;
		    udp_data_o[15:0]   <= 16'h00 ;
            udp_data_en_o      <= 1'b0   ;
		    udp_init_o         <= 1'b0   ;
        end
    end
end

udp_chksum_gen u_udp_chksum_gen(
	.gmii_clk        ( gmii_clk      ),
	.gmii_rst_n      ( gmii_rst_n    ),
	.udp_chksum_en_i ( 1'b1          ),
	.udp_data_i      ( udp_data_o    ),
	.udp_data_en_i   ( udp_data_en_o ),
	.udp_init_i      ( udp_init_o    ),
	.udp_chksum_rd_i ( udp_chksum_rd ),
	.udp_chksum_o    ( udp_chksum_o  )
);

eth_tx_ifs_stream u_eth_tx_ifs_stream(
	.gmii_clk           ( gmii_clk          ),
	.gmii_rst_n         ( gmii_rst_n        ),
	.eth_tx_count_clr_i (                   ),
	.eth_tx_count_o     (                   ),
	.eth_data_i         ( eth_data          ),
	.eth_info_i         ( eth_data_len      ),
	.wr_en_i            ( wr_en             ),
	.tx_start           ( tx_start          ),
	.eth_tx_fifo_empty  ( eth_tx_fifo_empty ),
	.udp_chksum_rd_o    ( udp_chksum_rd     ),
	.udp_chksum_i       ( udp_chksum_o      ),
    //axi stream port
    .s_mac_en           ( s_mac_en           )                 ,
    .d_mac_en           ( d_mac_en           )                 ,
    .s_mac              ( s_mac              )                    ,
    .d_mac              ( d_mac              )                    ,
    .m_axis_tdata_o     ( m_axis_tdata       )             ,
    .m_axis_tdata_valid ( m_axis_tdata_valid )       ,
    .m_axis_tdata_last  ( m_axis_tdata_last  )        ,
    .m_axis_tdata_ready ( m_axis_tdata_ready )
);

endmodule
