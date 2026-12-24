//=============================================================================
// 文件名    : eth_tx_ifs_stream.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_tx_ifs_stream.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
// 功能      : 老 IP AXIS 流模式发送帧间隙模块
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
【模块设计说明】AXIS 流模式发送帧间隙模块（老 IP 兼容保留，A1 使用 GMII 路径）：
三段式 FSM 在 ETHTX_INTERVAL 态插入帧间隔，经 fifo_ethtx_ready 缓存 m_axis_tdata 输出流。
eth_tx_count_o 递增条件由恒假 END && IDLE 修正为 END；状态机按 §11 三段式与 default 回安全态实现。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
//==============================================================================
module eth_tx_ifs_stream(
    input  wire         gmii_clk          ,
    input  wire         gmii_rst_n        ,
    //-----------------------------------------------------------------------------------
    input  wire         eth_tx_count_clr_i,
    output reg   [31:0] eth_tx_count_o    ,
    //-----------------------------------------------------------------------------------
    //eth_gen model signals
    //-----------------------------------------------------------------------------------
	input  wire  [7:0]  eth_data_i        ,
	input  wire  [10:0] eth_info_i        ,
	input  wire         wr_en_i           ,
	input  wire         tx_start          ,
	output wire         eth_tx_fifo_empty ,
	output reg          udp_chksum_rd_o   ,
	input  wire  [15:0] udp_chksum_i      ,
    //-----------------------------------------------------------------------------------
    //mtsn
    //-----------------------------------------------------------------------------------
    //MAC port
    output wire         s_mac_en          ,
    output wire         d_mac_en          ,
    output wire  [47:0] s_mac             ,
    output wire  [47:0] d_mac             ,
    //axis port
    output wire  [7:0]  m_axis_tdata_o    ,
    output reg          m_axis_tdata_valid,
    output wire         m_axis_tdata_last ,
    input  wire         m_axis_tdata_ready
);

parameter       UDP_CHKSUM_INDEX     = 40 + 8;
parameter       ETH_FRAME_INTERVAL   = 12;
parameter       DATA_FIFO_DATA_WIDTH = 8;
parameter       INFO_FIFO_DATA_WIDTH = 8;

localparam [3:0] ETHTX_IDLE           = 4'd0;  // 空闲，等待发送启动
localparam [3:0] ETHTX_TRANS          = 4'd1;  // 逐字节发送 GMII 数据
localparam [3:0] ETHTX_END            = 4'd2;  // 帧尾处理，释放发送占用
localparam [3:0] ETHTX_INTERVAL       = 4'd3;  // 帧间隔 IFG 等待（仅流模式）

wire       ethrx_condition_idle2trans;
wire       ethrx_condition_trans2end ;
wire       ethrx_condition_end2idle  ;
wire       fifo_ethtx_ready_empty    ;
wire       fifo_ethtx_ready_rden     ;
wire [8:0]  m_axis_tdata_fifo         ;
reg  [3:0]  ethtx_cur_state           ;
reg  [3:0]  ethtx_nxt_state           ;
reg  [1:0]  ethtx_cur_state_dly1      ;
reg  [15:0] eth_tx_cnt                ;
reg  [15:0] rs232_leng_reg            ;
reg  [7:0]  ethtx_end_cnt             ;
reg        gmii_crc_en               ;
reg        reset_crc                 ;
reg  [8:0]  m_axis_tdata_reg          ;
reg  [8:0]  m_axis_tdata              ;
reg        m_axis_tdata_valid_reg    ;
reg        m_axis_tdata_valid_o      ;
reg  [47:0] d_mac_reg                 ;
reg  [47:0] s_mac_reg                 ;
wire       data_fifo_rd_en           ;
wire [31:0] gmii_crc                  ;
wire [15:0] CRC_CHKSUM_INDEX          ;
wire [7:0]  tx_data_out               ;
reg        d_mac_en_reg              ;
reg        s_mac_en_reg              ;
reg        m_axis_tdata_ready_reg    ;
assign d_mac_en         = d_mac_en_reg;
assign s_mac_en         = s_mac_en_reg;
assign d_mac            = d_mac_en ? d_mac_reg : 48'd0;
assign s_mac            = s_mac_en ? s_mac_reg : 48'd0;
assign CRC_CHKSUM_INDEX = (rs232_leng_reg>18) ? 8 + 42 + rs232_leng_reg : 8 + 60;

assign ethrx_condition_trans2end = (eth_tx_cnt==8 + 42 + 4 + rs232_leng_reg - 1 && rs232_leng_reg > 18 || eth_tx_cnt==8 + 60 + 4 - 1 && rs232_leng_reg<=18) ? 1 : 0;
assign ethrx_condition_end2idle  = (ethtx_end_cnt == ETH_FRAME_INTERVAL);
assign fifo_ethtx_ready_rden     = m_axis_tdata_ready & m_axis_tdata_valid;
assign m_axis_tdata_last         = m_axis_tdata_fifo[8];
assign m_axis_tdata_o            = m_axis_tdata_fifo[7:0];
always @(posedge gmii_clk)begin
    if(!gmii_rst_n)
        m_axis_tdata_valid <= 0;
    else if(m_axis_tdata_last==1)
        m_axis_tdata_valid <= 0;
    else if(fifo_ethtx_ready_empty!=1)
        m_axis_tdata_valid <= 1;
    else
        m_axis_tdata_valid <= 0;
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)
        m_axis_tdata_ready_reg <= 1'b0;
    else
        m_axis_tdata_ready_reg <= m_axis_tdata_ready;
end
always @(posedge gmii_clk) begin
    if(!gmii_rst_n)begin
    ethtx_end_cnt  <= 8'h0;
    end
    else begin
    if(ethtx_cur_state == ETHTX_INTERVAL)begin
        if(ethtx_end_cnt == ETH_FRAME_INTERVAL)
        ethtx_end_cnt  <= ethtx_end_cnt;
        else
        ethtx_end_cnt  <= ethtx_end_cnt + 1'b1;
    end
    else begin
        ethtx_end_cnt  <= 8'h0;
    end
    end
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n)
    rs232_leng_reg <= 16'd0;
    else if(ethtx_cur_state==ETHTX_END)
    rs232_leng_reg <= 16'd0;
    else if(tx_start==1)
    rs232_leng_reg =  eth_info_i;
end

    // FSM 第 ① 段：状态寄存器，低有效复位回安全态 ETHTX_IDLE（§11.1）
    always @(posedge gmii_clk or negedge gmii_rst_n) begin
        if (!gmii_rst_n)
            ethtx_cur_state <= ETHTX_IDLE;
        else
            ethtx_cur_state <= ethtx_nxt_state;
    end

    // FSM 第 ② 段：组合次态逻辑，阻塞赋值 =，default 回安全态防 latch（§11.2）
    // 各等待态由帧发送条件推进，无无限等待路径；输出逻辑在后面的时序块中生成
    always @(*) begin
        ethtx_nxt_state = ETHTX_IDLE;
        case (ethtx_cur_state)
            ETHTX_IDLE     : if (tx_start == 1)                ethtx_nxt_state = ETHTX_TRANS;
            ETHTX_TRANS    : if (ethrx_condition_trans2end)    ethtx_nxt_state = ETHTX_END;
        ETHTX_END      : if (ethrx_condition_end2idle) ethtx_nxt_state = ETHTX_INTERVAL;
        ETHTX_INTERVAL : if (ethrx_condition_end2idle) ethtx_nxt_state = ETHTX_IDLE;
            default        : ethtx_nxt_state = ETHTX_IDLE;
        endcase
    end

always @(posedge gmii_clk)
begin
    if(!gmii_rst_n)begin
    eth_tx_cnt  <= 16'd0;
    end
    else begin
    if(ethtx_cur_state==ETHTX_IDLE)
	  eth_tx_cnt  <= 16'd0;
    else if(ethtx_cur_state==ETHTX_TRANS)
        eth_tx_cnt  <= eth_tx_cnt + 1;
    else
        eth_tx_cnt  <= eth_tx_cnt;
    end
end

assign data_fifo_rd_en = (ethtx_cur_state == ETHTX_TRANS && eth_tx_fifo_empty==0) ?  1 : 0;

always @(posedge gmii_clk) begin
    if(!gmii_rst_n) begin
    udp_chksum_rd_o <= 1'b0;
    end
    else begin
    if(ethtx_cur_state == ETHTX_TRANS)begin
        case (eth_tx_cnt)
        UDP_CHKSUM_INDEX+0: begin
            udp_chksum_rd_o <= 1'b1;
        end

        UDP_CHKSUM_INDEX+1: begin
            udp_chksum_rd_o <= 1'b1;
        end

        default : begin
            udp_chksum_rd_o <= 1'b0;
        end
        endcase
    end
    else begin
        udp_chksum_rd_o <= 1'b0;
    end
    end
end

always @(posedge gmii_clk)
begin
    if(!gmii_rst_n) begin
    m_axis_tdata_valid_reg      <= 1'b0;
    m_axis_tdata_reg            <= 9'h0;
    end
    else begin
    if (ethtx_cur_state == ETHTX_TRANS)begin
        case (eth_tx_cnt)
        UDP_CHKSUM_INDEX : begin
            m_axis_tdata_valid_reg      <= 1'b1;
            m_axis_tdata_reg            <= {ethrx_condition_trans2end,udp_chksum_i[15:8]};
        end

        UDP_CHKSUM_INDEX+1'h1: begin
            m_axis_tdata_valid_reg      <= 1'b1;
            m_axis_tdata_reg            <= {ethrx_condition_trans2end,udp_chksum_i[7:0]};
        end

        default : begin
            m_axis_tdata_valid_reg      <= 1'b1;
            m_axis_tdata_reg            <= {ethrx_condition_trans2end,tx_data_out};
        end

        endcase
    end
    else begin
        m_axis_tdata_valid_reg      <= 1'b0;
        m_axis_tdata_reg            <= 9'h0;
    end
    end
end

    //destMac,destMac_en
always @(posedge gmii_clk)
begin
    if(!gmii_rst_n)begin
    d_mac_reg    <= 48'd0;
    end
    else if(ethtx_cur_state==ETHTX_TRANS)begin
    if(7<eth_tx_cnt<14)
        d_mac_reg <= {d_mac_reg[39:0],tx_data_out};
    else
        d_mac_reg <= 48'd0;
    end
    else
        d_mac_reg <= 48'd0;
end
always @(posedge gmii_clk)
begin
    if(!gmii_rst_n)begin
    d_mac_en_reg    <= 1'b0;
    end
    else if(ethtx_cur_state==ETHTX_TRANS)begin
    if(eth_tx_cnt==16'd13)
        d_mac_en_reg <= 1'b1;
    else
        d_mac_en_reg <= 1'b0;
    end
    else
        d_mac_en_reg <= 1'b0;
end

    //srcMac,srcMac_en
always @(posedge gmii_clk)
begin
    if(!gmii_rst_n)begin
    s_mac_reg    <= 48'd0;
    end
    else if(ethtx_cur_state==ETHTX_TRANS)begin
    if(13<eth_tx_cnt<20)
        s_mac_reg <= {s_mac_reg[39:0],tx_data_out};
    else
        s_mac_reg <= 48'd0;
    end
    else
        s_mac_reg <= 48'd0;
end
always @(posedge gmii_clk)
begin
    if(!gmii_rst_n)begin
    s_mac_en_reg    <= 1'b0;
    end
    else if(ethtx_cur_state==ETHTX_TRANS)begin
    if(eth_tx_cnt==16'd19)
        s_mac_en_reg <= 1'b1;
    else
        s_mac_en_reg <= 1'b0;
    end
    else
        s_mac_en_reg <= 1'b0;
end

always @(posedge gmii_clk)
begin
    if(!gmii_rst_n) begin
    gmii_crc_en      <= 1'b0;
    reset_crc        <= 1'b0;
    end
    else begin
    if(ethtx_cur_state == ETHTX_TRANS)begin
        case (eth_tx_cnt)
        0:  begin
            gmii_crc_en      <= 1'b0;
            reset_crc        <= 1'b1;
        end
        1:  begin
            gmii_crc_en      <= 1'b0;
            reset_crc        <= 1'b0;
        end
        8:  begin
            gmii_crc_en      <= 1'b1;
            reset_crc        <= 1'b0;
        end
        CRC_CHKSUM_INDEX:  begin
            gmii_crc_en      <= 1'b0;
            reset_crc        <= 1'b0;
        end
        endcase
    end
    end
end

always @(posedge gmii_clk) begin
    if(!gmii_rst_n)
    m_axis_tdata_valid_o <= 1'b0;
    else
    m_axis_tdata_valid_o <= m_axis_tdata_valid_reg;
end

always @(posedge gmii_clk) begin
    if(!gmii_rst_n)
    ethtx_cur_state_dly1 <= 8'h0;
    else
    ethtx_cur_state_dly1  <= ethtx_cur_state;
end

always @(posedge gmii_clk)begin
    if(!gmii_rst_n) begin
    m_axis_tdata        <= 9'd0;
    end
    else begin
    if(ethtx_cur_state_dly1 == ETHTX_TRANS)begin
        case (eth_tx_cnt)
        CRC_CHKSUM_INDEX+1:  m_axis_tdata     <= {1'b0,gmii_crc [7:0]};
        CRC_CHKSUM_INDEX+2:  m_axis_tdata     <= {1'b0,gmii_crc [15:8]} ;
        CRC_CHKSUM_INDEX+3:  m_axis_tdata     <= {1'b0,gmii_crc [23:16]};
        CRC_CHKSUM_INDEX+4:  m_axis_tdata     <= {1'b1,gmii_crc [31:24]};
        default           :  m_axis_tdata     <= m_axis_tdata_reg;
        endcase
    end
    end
end

dwc_eqos_crc crc_gen_1g_inst
(
    .clk_crc_i     ( gmii_clk              ),        //: in  标准逻辑;       --! Rising edge active clock
    .rst_clk_crc_n ( gmii_rst_n            ),        //: in  标准逻辑;
    .data          ( m_axis_tdata_reg[7:0] ),        //: in  std_logic_vector(7 downto 0);  --! Input data
    .data_valid    ( gmii_crc_en           ),        //: in  标准逻辑;       --! Input data valid
    .reset_crc     ( reset_crc             ),
    .crc           ( gmii_crc              )         //: out std_logic_vector(31 downto 0)                                                         --! Calculated CRC
);

always @(posedge gmii_clk) begin
    if(!gmii_rst_n)begin
    eth_tx_count_o  <= 32'h0;
    end
    else begin
    if(eth_tx_count_clr_i==1)
        eth_tx_count_o  <= 32'h0;
    // 帧尾态计数一帧：老源码此处误写 END && IDLE 恒假条件，已修正为 END（§14.3）
    else if(ethtx_cur_state == ETHTX_END)
        eth_tx_count_o  <= eth_tx_count_o + 1'b1;
    end
end

eth_tx_fifo  u_eth_tx_fifo(
    .clk   ( gmii_clk          ),
    .rst   ( !gmii_rst_n       ),
    .din   ( eth_data_i        ),
    .wr_en ( wr_en_i           ),
    .rd_en ( data_fifo_rd_en   ),
    .dout  ( tx_data_out       ),
    .full  (                   ),
    .empty ( eth_tx_fifo_empty )
);

fifo_ethtx_ready inst_fifo_ethtx_ready (
    .clk   ( gmii_clk               ),         // input wire clk
    .srst  ( !gmii_rst_n            ),         // input wire srst
    .din   ( m_axis_tdata           ),         // input wire [7:0] din
    .wr_en ( m_axis_tdata_valid_o   ),         // input wire wr_en
    .rd_en ( fifo_ethtx_ready_rden  ),         // input wire rd_en
    .dout  ( m_axis_tdata_fifo      ),         // output wire [7:0] dout
    .full  (                        ),         // output wire full
    .empty ( fifo_ethtx_ready_empty )          // output wire empty
);

endmodule
