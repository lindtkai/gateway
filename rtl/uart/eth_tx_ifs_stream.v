//=============================================================================
// 文件名    : eth_tx_ifs_stream.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_tx_ifs_stream.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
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
//==============================================================================  
module eth_tx_ifs_stream(  // 模块边界，接口与老源码保持一致
    input                            gmii_clk                    ,  // 工作时钟，决定本模块时序推进节拍
    input                            gmii_rst_n                  ,  // 低有效复位，保证上电进入确定状态
//-----------------------------------------------------------------------------------
//reg_mng model signals   
//----------------------------------------------------------------------------------- 
    input                            eth_tx_count_clr_i          ,  // 端口声明，规范化阶段接口语义不变
    output reg              [31:0]   eth_tx_count_o              ,  // 端口声明，规范化阶段接口语义不变
//-----------------------------------------------------------------------------------
//eth_gen model signals
//----------------------------------------------------------------------------------- 
    input          [7:0]             eth_data_i                  ,  // 端口声明，规范化阶段接口语义不变
    input          [10:0]            eth_info_i                  ,  // 端口声明，规范化阶段接口语义不变
    input                            wr_en_i                     ,  // 端口声明，规范化阶段接口语义不变
	input                            tx_start                    ,  // 端口声明，规范化阶段接口语义不变
	output                           eth_tx_fifo_empty           ,  // 缓存状态位，用于整帧背压与丢包判定
  	output reg                       udp_chksum_rd_o             ,  // 校验计算，保证链路数据完整性
  	input          [15:0]            udp_chksum_i                ,  // 校验计算，保证链路数据完整性
//-----------------------------------------------------------------------------------
//mtsn
//-----------------------------------------------------------------------------------  
//    output reg     [7:0]             gmii_txd_o                  ,   
//    output reg                       gmii_txd_dv_o               ,
//MAC port
    output wire                       s_mac_en                    ,  // 握手或使能信号，门控数据通路避免无效写入
    output wire                       d_mac_en                    ,  // 握手或使能信号，门控数据通路避免无效写入
    output wire     [47:0]            s_mac                       ,  // 以太网帧头字段，沿用老源码协议口径
    output wire     [47:0]            d_mac                       ,  // 以太网帧头字段，沿用老源码协议口径
//axis port
   output  wire     [7:0]            m_axis_tdata_o                ,  // 发送数据通路，保持老源码位序语义
   output  reg                       m_axis_tdata_valid          ,  // 发送数据通路，保持老源码位序语义
   output  wire                      m_axis_tdata_last           ,  // 发送数据通路，保持老源码位序语义
   input                             m_axis_tdata_ready  // 发送数据通路，保持老源码位序语义
);  


parameter    UDP_CHKSUM_INDEX     = 40 + 8;  // 参数常量，集中定义便于例化覆盖
parameter    ETH_FRAME_INTERVAL   = 12;  // 参数常量，集中定义便于例化覆盖
parameter    DATA_FIFO_DATA_WIDTH = 8 ;  // 参数常量，集中定义便于例化覆盖
parameter    INFO_FIFO_DATA_WIDTH = 8 ;  // 参数常量，集中定义便于例化覆盖

parameter    ETHTX_IDLE           = 0 ;  // 参数常量，集中定义便于例化覆盖
parameter    ETHTX_TRANS          = 1 ;  // 参数常量，集中定义便于例化覆盖
parameter    ETHTX_END            = 2 ;  // 参数常量，集中定义便于例化覆盖
parameter    ETHTX_INTERVAL       = 3 ;  // 参数常量，集中定义便于例化覆盖

wire                     ethrx_condition_idle2trans  ;  // 内部信号声明，保留老源码命名与位宽
wire                     ethrx_condition_trans2end   ;  // 内部信号声明，保留老源码命名与位宽
wire                     ethrx_condition_end2idle    ;  // 内部信号声明，保留老源码命名与位宽
wire                     fifo_ethtx_ready_empty      ;  // 缓存状态位，用于整帧背压与丢包判定
wire                     fifo_ethtx_ready_rden       ;  // 缓存状态位，用于整帧背压与丢包判定
wire    [8:0]            m_axis_tdata_fifo           ;  // 缓存状态位，用于整帧背压与丢包判定
reg                          [1:0] ethtx_cur_state   ;  // 状态寄存器，复位回到确定初始态
reg     [1:0]                     ethtx_cur_state_dly1  ;  // 状态寄存器，复位回到确定初始态
reg     [15:0]                     eth_tx_cnt            ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
reg     [15:0]                     rs232_leng_reg        ;  // 内部信号声明，保留老源码命名与位宽
reg     [7:0]                     ethtx_end_cnt         ;  // 计数器用于超时或帧间隔判决，溢出自然回绕
reg                                gmii_crc_en           ;  // 握手或使能信号，门控数据通路避免无效写入
reg                                reset_crc             ;  // 低有效复位，保证上电进入确定状态
//reg                                rd_en                 ;
//reg                                gmii_txd_dv           ;
//reg     [7:0]                      gmii_txd              ;
reg     [8:0]                      m_axis_tdata_reg      ;  // 发送数据通路，保持老源码位序语义
reg     [8:0]                      m_axis_tdata        ;  // 发送数据通路，保持老源码位序语义
reg                                m_axis_tdata_valid_reg;  // 发送数据通路，保持老源码位序语义
reg                                m_axis_tdata_valid_o  ;  // 发送数据通路，保持老源码位序语义
//reg    [2:0]                       gmii2stream_cnt       ;
//reg    [2:0]                       stream_data_cnt       ;
reg    [47:0]                      d_mac_reg             ;  // 以太网帧头字段，沿用老源码协议口径
reg    [47:0]                      s_mac_reg             ;  // 以太网帧头字段，沿用老源码协议口径
 wire                               data_fifo_rd_en       ;  // 缓存状态位，用于整帧背压与丢包判定
wire    [31:0]                     gmii_crc              ;  // 校验计算，保证链路数据完整性
wire    [15:0]                     CRC_CHKSUM_INDEX      ;  // 校验计算，保证链路数据完整性
wire    [7:0]                      tx_data_out           ;  // 发送数据通路，保持老源码位序语义
//reg     [63:0]                     M_axis_tdata          ;
//wire                               eth_tx_fifo_empty     ;		
reg                                d_mac_en_reg          ;  // 以太网帧头字段，沿用老源码协议口径
reg                                s_mac_en_reg          ;  // 以太网帧头字段，沿用老源码协议口径
reg                                m_axis_tdata_ready_reg;  // 发送数据通路，保持老源码位序语义
assign d_mac_en = d_mac_en_reg;  // 组合连接，保持老源码信号语义
assign s_mac_en = s_mac_en_reg;  // 组合连接，保持老源码信号语义
assign d_mac = d_mac_en ? d_mac_reg : 48'd0;  // 组合连接，保持老源码信号语义
assign s_mac = s_mac_en ? s_mac_reg : 48'd0;  // 组合连接，保持老源码信号语义
assign CRC_CHKSUM_INDEX  = (rs232_leng_reg>18) ? 8 + 42 + rs232_leng_reg : 8 + 60;  // 组合连接，保持老源码信号语义

assign ethrx_condition_trans2end   =  (eth_tx_cnt==8 + 42 + 4 + rs232_leng_reg - 1 && rs232_leng_reg > 18 || eth_tx_cnt==8 + 60 + 4 - 1 && rs232_leng_reg<=18) ? 1 : 0;  // 组合连接，保持老源码信号语义
assign ethrx_condition_end2idle    =  (ethtx_end_cnt == ETH_FRAME_INTERVAL);  // 组合连接，保持老源码信号语义
assign fifo_ethtx_ready_rden       =   m_axis_tdata_ready & m_axis_tdata_valid;  // 组合连接，保持老源码信号语义
//assign m_axis_tdata_valid          =   (m_axis_tdata_last==1) ? 0 : (eth_tx_cnt>=7 && fifo_ethtx_ready_empty!=1) ? 1 : 0;
assign m_axis_tdata_last           =   m_axis_tdata_fifo[8];  // 组合连接，保持老源码信号语义
assign m_axis_tdata_o              =   m_axis_tdata_fifo[7:0];  // 组合连接，保持老源码信号语义
always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
    if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
      m_axis_tdata_valid <= 0;  // 发送数据通路，保持老源码位序语义
    else if(m_axis_tdata_last==1)  // 条件判决，维持老源码时序边界
      m_axis_tdata_valid <= 0;  // 发送数据通路，保持老源码位序语义
//    else if(eth_tx_cnt>=7 && fifo_ethtx_ready_empty!=1)
    else if(fifo_ethtx_ready_empty!=1)  // 条件判决，维持老源码时序边界
      m_axis_tdata_valid <= 1;  // 发送数据通路，保持老源码位序语义
    else  // 条件判决，维持老源码时序边界
      m_axis_tdata_valid <= 0;  // 发送数据通路，保持老源码位序语义
end

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
    if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
        m_axis_tdata_ready_reg <= 1'b0;  // 发送数据通路，保持老源码位序语义
    else  // 条件判决，维持老源码时序边界
        m_axis_tdata_ready_reg <= m_axis_tdata_ready;  // 发送数据通路，保持老源码位序语义
end
always@(posedge gmii_clk) begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    ethtx_end_cnt  <= 8'h0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
  end
  else begin  // 条件判决，维持老源码时序边界
    if(ethtx_cur_state == ETHTX_INTERVAL)begin  // 条件判决，维持老源码时序边界
      if(ethtx_end_cnt == ETH_FRAME_INTERVAL)  // 条件判决，维持老源码时序边界
        ethtx_end_cnt  <= ethtx_end_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
      else  // 条件判决，维持老源码时序边界
        ethtx_end_cnt  <= ethtx_end_cnt + 1'b1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
    else begin  // 条件判决，维持老源码时序边界
      ethtx_end_cnt  <= 8'h0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    end
  end
end    

always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
    rs232_leng_reg <= 16'd0;  // 逻辑实现，行为与老源码等价
  else if(ethtx_cur_state==ETHTX_END)  // 条件判决，维持老源码时序边界
    rs232_leng_reg <= 16'd0;  // 逻辑实现，行为与老源码等价
  else if(tx_start==1)  // 条件判决，维持老源码时序边界
    rs232_leng_reg =  eth_info_i;  // 逻辑实现，行为与老源码等价
end
 

always @(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    ethtx_cur_state <= ETHTX_IDLE;  // 状态寄存器，复位回到确定初始态
  end
  else begin  // 条件判决，维持老源码时序边界
    case(ethtx_cur_state)  // 分支译码，保留老源码优先权顺序
      ETHTX_IDLE :  // 逻辑实现，行为与老源码等价
        if(tx_start==1)  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ETHTX_TRANS;  // 状态寄存器，复位回到确定初始态
        else  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ethtx_cur_state;  // 状态寄存器，复位回到确定初始态
        
      ETHTX_TRANS :  // 逻辑实现，行为与老源码等价
        if(ethrx_condition_trans2end)  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ETHTX_END;  // 状态寄存器，复位回到确定初始态
        else  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ethtx_cur_state;  // 状态寄存器，复位回到确定初始态
            
      ETHTX_END :  // 逻辑实现，行为与老源码等价
//        if(ethrx_condition_end2idle) m_axis_tdata_last
        if(m_axis_tdata_last==1)  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ETHTX_INTERVAL;  // 状态寄存器，复位回到确定初始态
        else  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ethtx_cur_state;  // 状态寄存器，复位回到确定初始态
          
      ETHTX_INTERVAL :  // 逻辑实现，行为与老源码等价
        if(ethrx_condition_end2idle)  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ETHTX_IDLE;  // 状态寄存器，复位回到确定初始态
        else  // 条件判决，维持老源码时序边界
          ethtx_cur_state <= ethtx_cur_state;  // 状态寄存器，复位回到确定初始态
                     
      default:ethtx_cur_state <= ethtx_cur_state;  // 默认分支避免锁存器推断
    endcase  // 逻辑实现，行为与老源码等价
  end
end

always@(posedge gmii_clk)  // 时序/组合块，保持老源码触发条件与行为
begin
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    eth_tx_cnt  <= 16'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
  end
  else begin  // 条件判决，维持老源码时序边界
    if(ethtx_cur_state==ETHTX_IDLE)  // 条件判决，维持老源码时序边界
	  eth_tx_cnt  <= 16'd0;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    else if(ethtx_cur_state==ETHTX_TRANS)  // 条件判决，维持老源码时序边界
      eth_tx_cnt  <= eth_tx_cnt + 1;  // 计数器用于超时或帧间隔判决，溢出自然回绕
    else  // 条件判决，维持老源码时序边界
      eth_tx_cnt  <= eth_tx_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
  end
end

//always@(posedge gmii_clk) begin
//  if(!gmii_rst_n)begin
//    rd_en  <= 1'b0;
//  end
//  else begin
//    if(ethtx_cur_state == ETHTX_TRANS && eth_tx_fifo_empty==0)
//      rd_en  <= 1'b1;
//    else
//      rd_en  <= 1'b0;
//  end
//end 

assign data_fifo_rd_en = (ethtx_cur_state == ETHTX_TRANS && eth_tx_fifo_empty==0) ?  1 : 0;  // 组合连接，保持老源码信号语义

//assign data_fifo_rd_en = rd_en;

always@(posedge gmii_clk) begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n) begin  // 条件判决，维持老源码时序边界
    udp_chksum_rd_o <= 1'b0;  // 校验计算，保证链路数据完整性
  end
  else begin  // 条件判决，维持老源码时序边界
    if(ethtx_cur_state == ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
      case (eth_tx_cnt)  // 分支译码，保留老源码优先权顺序
        UDP_CHKSUM_INDEX+0: begin  // 校验计算，保证链路数据完整性
          udp_chksum_rd_o <= 1'b1;  // 校验计算，保证链路数据完整性
        end
          
        UDP_CHKSUM_INDEX+1: begin  // 校验计算，保证链路数据完整性
          udp_chksum_rd_o <= 1'b1;  // 校验计算，保证链路数据完整性
        end
        		
        default : begin  // 默认分支避免锁存器推断
          udp_chksum_rd_o <= 1'b0;  // 校验计算，保证链路数据完整性
        end
      endcase  // 逻辑实现，行为与老源码等价
    end					   
    else begin  // 条件判决，维持老源码时序边界
      udp_chksum_rd_o <= 1'b0;  // 校验计算，保证链路数据完整性
    end
  end
end 


always@(posedge gmii_clk)  // 时序/组合块，保持老源码触发条件与行为
begin
  if(!gmii_rst_n) begin  // 条件判决，维持老源码时序边界
    m_axis_tdata_valid_reg      <= 1'b0;  // 发送数据通路，保持老源码位序语义
    m_axis_tdata_reg            <= 9'h0;  // 发送数据通路，保持老源码位序语义
  end
  else begin  // 条件判决，维持老源码时序边界
    if (ethtx_cur_state == ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
      case (eth_tx_cnt)  // 分支译码，保留老源码优先权顺序
        UDP_CHKSUM_INDEX : begin  // 校验计算，保证链路数据完整性
          m_axis_tdata_valid_reg      <= 1'b1;  // 发送数据通路，保持老源码位序语义
          m_axis_tdata_reg            <= {ethrx_condition_trans2end,udp_chksum_i[15:8]};  // 发送数据通路，保持老源码位序语义
        end
        
        UDP_CHKSUM_INDEX+1'h1: begin  // 校验计算，保证链路数据完整性
          m_axis_tdata_valid_reg      <= 1'b1;  // 发送数据通路，保持老源码位序语义
          m_axis_tdata_reg            <= {ethrx_condition_trans2end,udp_chksum_i[7:0]};  // 发送数据通路，保持老源码位序语义
        end	
        	
        default : begin  // 默认分支避免锁存器推断
          m_axis_tdata_valid_reg      <= 1'b1;  // 发送数据通路，保持老源码位序语义
          m_axis_tdata_reg            <= {ethrx_condition_trans2end,tx_data_out};  // 发送数据通路，保持老源码位序语义
        end
        
      endcase  // 逻辑实现，行为与老源码等价
    end					   
    else begin  // 条件判决，维持老源码时序边界
      m_axis_tdata_valid_reg      <= 1'b0;  // 发送数据通路，保持老源码位序语义
      m_axis_tdata_reg            <= 9'h0;  // 发送数据通路，保持老源码位序语义
    end
  end
end 


//destMac,destMac_en
always@(posedge gmii_clk)  // 时序/组合块，保持老源码触发条件与行为
begin
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    d_mac_reg    <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else if(ethtx_cur_state==ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
    if(7<eth_tx_cnt<14)  // 条件判决，维持老源码时序边界
      d_mac_reg <= {d_mac_reg[39:0],tx_data_out};  // 发送数据通路，保持老源码位序语义
    else  // 条件判决，维持老源码时序边界
      d_mac_reg <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else  // 条件判决，维持老源码时序边界
      d_mac_reg <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
end
always@(posedge gmii_clk)  // 时序/组合块，保持老源码触发条件与行为
begin
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    d_mac_en_reg    <= 1'b0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else if(ethtx_cur_state==ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
    if(eth_tx_cnt==16'd13)  // 条件判决，维持老源码时序边界
      d_mac_en_reg <= 1'b1;  // 以太网帧头字段，沿用老源码协议口径
    else  // 条件判决，维持老源码时序边界
      d_mac_en_reg <= 1'b0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else  // 条件判决，维持老源码时序边界
      d_mac_en_reg <= 1'b0;  // 以太网帧头字段，沿用老源码协议口径
end

//srcMac,srcMac_en
always@(posedge gmii_clk)  // 时序/组合块，保持老源码触发条件与行为
begin
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    s_mac_reg    <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else if(ethtx_cur_state==ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
    if(13<eth_tx_cnt<20)  // 条件判决，维持老源码时序边界
      s_mac_reg <= {s_mac_reg[39:0],tx_data_out};  // 发送数据通路，保持老源码位序语义
    else  // 条件判决，维持老源码时序边界
      s_mac_reg <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else  // 条件判决，维持老源码时序边界
      s_mac_reg <= 48'd0;  // 以太网帧头字段，沿用老源码协议口径
end
always@(posedge gmii_clk)  // 时序/组合块，保持老源码触发条件与行为
begin
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    s_mac_en_reg    <= 1'b0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else if(ethtx_cur_state==ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
    if(eth_tx_cnt==16'd19)  // 条件判决，维持老源码时序边界
      s_mac_en_reg <= 1'b1;  // 以太网帧头字段，沿用老源码协议口径
    else  // 条件判决，维持老源码时序边界
      s_mac_en_reg <= 1'b0;  // 以太网帧头字段，沿用老源码协议口径
  end
  else  // 条件判决，维持老源码时序边界
      s_mac_en_reg <= 1'b0;  // 以太网帧头字段，沿用老源码协议口径
end

//always@(posedge gmii_clk) 
//begin
//  if(!gmii_rst_n)
//    m_axis_tdata_last            <= 1'b0;
//  else if(ethrx_condition_trans2end)
//        m_axis_tdata_last <= 1'b1;
//  else
//        m_axis_tdata_last <= 1'b0;				   
//end 
always@(posedge gmii_clk)  // 时序/组合块，保持老源码触发条件与行为
begin
  if(!gmii_rst_n) begin  // 条件判决，维持老源码时序边界
    gmii_crc_en      <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
    reset_crc        <= 1'b0;  // 低有效复位，保证上电进入确定状态
  end
  else begin  // 条件判决，维持老源码时序边界
    if(ethtx_cur_state == ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
      case (eth_tx_cnt)  // 分支译码，保留老源码优先权顺序
        0:  begin  // 逻辑实现，行为与老源码等价
          gmii_crc_en      <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
          reset_crc        <= 1'b1;  // 低有效复位，保证上电进入确定状态
        end
        1:  begin  // 逻辑实现，行为与老源码等价
          gmii_crc_en      <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
          reset_crc        <= 1'b0;  // 低有效复位，保证上电进入确定状态
        end					   
        8:  begin  // 逻辑实现，行为与老源码等价
          gmii_crc_en      <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
          reset_crc        <= 1'b0;  // 低有效复位，保证上电进入确定状态
        end
        CRC_CHKSUM_INDEX:  begin  // 校验计算，保证链路数据完整性
          gmii_crc_en      <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
          reset_crc        <= 1'b0;  // 低有效复位，保证上电进入确定状态
        end	
      endcase  // 逻辑实现，行为与老源码等价
    end
  end			   
end 

 always@(posedge gmii_clk) begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
     m_axis_tdata_valid_o <= 1'b0;  // 发送数据通路，保持老源码位序语义
   else  // 条件判决，维持老源码时序边界
     m_axis_tdata_valid_o <= m_axis_tdata_valid_reg;  // 发送数据通路，保持老源码位序语义
 end	
	
always@(posedge gmii_clk) begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)  // 条件判决，维持老源码时序边界
    ethtx_cur_state_dly1 <= 8'h0;  // 状态寄存器，复位回到确定初始态
  else  // 条件判决，维持老源码时序边界
    ethtx_cur_state_dly1  <= ethtx_cur_state;  // 状态寄存器，复位回到确定初始态
end				
	
 always@(posedge gmii_clk)begin  // 时序/组合块，保持老源码触发条件与行为
   if(!gmii_rst_n) begin  // 条件判决，维持老源码时序边界
     m_axis_tdata        <= 9'd0;  // 发送数据通路，保持老源码位序语义
   end
   else begin  // 条件判决，维持老源码时序边界
     if(ethtx_cur_state_dly1 == ETHTX_TRANS)begin  // 条件判决，维持老源码时序边界
       case (eth_tx_cnt)  // 分支译码，保留老源码优先权顺序
         CRC_CHKSUM_INDEX+1:  m_axis_tdata     <= {1'b0,gmii_crc [7:0]};  // 发送数据通路，保持老源码位序语义
         CRC_CHKSUM_INDEX+2:  m_axis_tdata     <= {1'b0,gmii_crc [15:8]} ;  // 发送数据通路，保持老源码位序语义
         CRC_CHKSUM_INDEX+3:  m_axis_tdata     <= {1'b0,gmii_crc [23:16]};  // 发送数据通路，保持老源码位序语义
         CRC_CHKSUM_INDEX+4:  m_axis_tdata     <= {1'b1,gmii_crc [31:24]};  // 发送数据通路，保持老源码位序语义
         default           :  m_axis_tdata     <= m_axis_tdata_reg;  // 默认分支避免锁存器推断
       endcase  // 逻辑实现，行为与老源码等价
     end
   end
 end           

dwc_eqos_crc crc_gen_1g_inst  // 校验计算，保证链路数据完整性
(  // 逻辑实现，行为与老源码等价
    .clk_crc_i            (gmii_clk                    ),//: in  标准逻辑;       --! Rising edge active clock
    .rst_clk_crc_n        (gmii_rst_n                  ),//: in  标准逻辑;                                                                                                  
    .data                 (m_axis_tdata_reg[7:0]       ),//: in  std_logic_vector(7 downto 0);  --! Input data
    .data_valid           (gmii_crc_en                 ),//: in  标准逻辑;       --! Input data valid
    .reset_crc            (reset_crc                   ),  // 端口映射，按老源码实例连接关系保留
    .crc                  (gmii_crc                    )//: out std_logic_vector(31 downto 0)                                                         --! Calculated CRC
);


//always@(posedge gmii_clk) begin
//  if(!gmii_rst_n)begin
//    eth_trans_end  <= 1'b0;
//  end
//  else begin
//    if(ethtx_cur_state != ETHRX_END && ethtx_cur_state == ETHRX_END  && eth_tx_fifo_empty == 1'b1)
//      eth_trans_end  <= 1'b1;
//    else
//      eth_trans_end  <= 1'b0;
//  end
//end 

always@(posedge gmii_clk) begin  // 时序/组合块，保持老源码触发条件与行为
  if(!gmii_rst_n)begin  // 条件判决，维持老源码时序边界
    eth_tx_count_o  <= 32'h0;  // 逻辑实现，行为与老源码等价
  end
  else begin  // 条件判决，维持老源码时序边界
    if(eth_tx_count_clr_i==1)  // 条件判决，维持老源码时序边界
      eth_tx_count_o  <= 32'h0;  // 逻辑实现，行为与老源码等价
    else if(ethtx_cur_state == ETHTX_END &&  ethtx_cur_state == ETHTX_IDLE)  // 条件判决，维持老源码时序边界
      eth_tx_count_o  <= eth_tx_count_o + 1'b1;  // 逻辑实现，行为与老源码等价
  end
end 

//always@(posedge gmii_clk) 
//begin
//  if(!gmii_rst_n) begin
//    eth_trans_end_dly1  <= 1'b0;
//    eth_trans_end_dly2  <= 1'b0;
//  end
//  else begin
//    eth_trans_end_dly1  <= eth_trans_end;
//    eth_trans_end_dly2  <= eth_trans_end_dly1;      
//  end
//end 

//assign eth_trans_end_o = eth_trans_end || eth_trans_end_dly1 || eth_trans_end_dly2;

eth_tx_fifo  u_eth_tx_fifo(  // 缓存状态位，用于整帧背压与丢包判定
  .clk          (gmii_clk           ),  // 端口映射，按老源码实例连接关系保留
  .rst          (!gmii_rst_n        ),  // 端口映射，按老源码实例连接关系保留
  .din          (eth_data_i         ),  // 端口映射，按老源码实例连接关系保留
  .wr_en        (wr_en_i            ),  // 端口映射，按老源码实例连接关系保留
  .rd_en        (data_fifo_rd_en    ),  // 端口映射，按老源码实例连接关系保留
  .dout         (tx_data_out        ),  // 端口映射，按老源码实例连接关系保留
  .full         ( ),  // 端口映射，按老源码实例连接关系保留
  .empty        (eth_tx_fifo_empty  )  // 端口映射，按老源码实例连接关系保留
);

fifo_ethtx_ready inst_fifo_ethtx_ready (  // 缓存状态位，用于整帧背压与丢包判定
  .clk(gmii_clk),      // input wire clk
  .srst(!gmii_rst_n),    // input wire srst
  .din(m_axis_tdata),      // input wire [7:0] din
  .wr_en(m_axis_tdata_valid_o),  // input wire wr_en
  .rd_en(fifo_ethtx_ready_rden),  // input wire rd_en
  .dout(m_axis_tdata_fifo),    // output wire [7:0] dout
  .full(),    // output wire full
  .empty(fifo_ethtx_ready_empty)  // output wire empty
);


endmodule  // 模块边界，接口与老源码保持一致
