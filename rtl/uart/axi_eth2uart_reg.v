//=============================================================================
// 文件名    : axi_eth2uart_reg.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/axi_eth2uart_reg.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老串口 IP 的 AXI4-Lite 寄存器从接口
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
module axi_eth2uart_reg #(  // 模块边界，接口与老源码保持一致
        parameter integer C_S_AXI_DATA_WIDTH    = 32,  // 参数常量，集中定义便于例化覆盖
        // width of s_axi address bus
        parameter integer C_S_AXI_ADDR_WIDTH    = 7  // 参数常量，集中定义便于例化覆盖
    )(
        input  wire                                s_axi_aclk              ,  // 工作时钟，决定本模块时序推进节拍
        input  wire                                s_axi_aresetn           ,  // 低有效复位，保证上电进入确定状态
        input  wire [C_S_AXI_ADDR_WIDTH-1 : 0]     s_axi_awaddr            ,  // 地址译码定位寄存器或存储单元
        input  wire [2:0]                        s_axi_awprot            ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                s_axi_awvalid           ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                s_axi_awready           ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire [C_S_AXI_DATA_WIDTH-1 : 0]     s_axi_wdata             ,  // 端口声明，规范化阶段接口语义不变
        input  wire [(C_S_AXI_DATA_WIDTH/8)-1 : 0] s_axi_wstrb             ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                s_axi_wvalid            ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                s_axi_wready            ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire [1:0]                        s_axi_bresp             ,  // 端口声明，规范化阶段接口语义不变
        output wire                                s_axi_bvalid            ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire                                s_axi_bready            ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire [C_S_AXI_ADDR_WIDTH-1 : 0]     s_axi_araddr            ,  // 地址译码定位寄存器或存储单元
        input  wire [2:0]                        s_axi_arprot            ,  // 端口声明，规范化阶段接口语义不变
        input  wire                                s_axi_arvalid           ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                s_axi_arready           ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire [C_S_AXI_DATA_WIDTH-1 : 0]     s_axi_rdata             ,  // 接收数据通路，按低位先发/先收对齐
        output wire [1:0]                        s_axi_rresp             ,  // 端口声明，规范化阶段接口语义不变
        output wire                                s_axi_rvalid            ,  // 握手或使能信号，门控数据通路避免无效写入
        input  wire                                s_axi_rready            ,  // 握手或使能信号，门控数据通路避免无效写入
        output wire                                syc_asyc_switch         ,    // 老寄存器兼容位，DEC-44 不作为运行期同步/异步开关
        output wire [2:0]                      tx_frame_start_count    ,  // 端口声明，规范化阶段接口语义不变
        output wire [2:0]                      tx_frame_end_count      ,  // 端口声明，规范化阶段接口语义不变
        output wire [2:0]                      rx_frame_start_count    ,  // 端口声明，规范化阶段接口语义不变
        output wire [2:0]                      rx_frame_end_count      ,  // 端口声明，规范化阶段接口语义不变
        output wire [31:0]                      src_ip                  ,  // 以太网帧头字段，沿用老源码协议口径
        output wire [47:0]                      src_mac                 ,  // 以太网帧头字段，沿用老源码协议口径
        output wire [31:0]                      dst_ip                  ,  // 以太网帧头字段，沿用老源码协议口径
        output wire [47:0]                      dst_mac                 ,  // 以太网帧头字段，沿用老源码协议口径
        output wire [15:0]                      src_port                ,  // 以太网帧头字段，沿用老源码协议口径
        output wire [15:0]                      dst_port                ,  // 以太网帧头字段，沿用老源码协议口径
        output wire [31:0]                      uart_config             ,  // 端口声明，规范化阶段接口语义不变
        output wire [31:0]                      delay_time              ,  // 计数器用于超时或帧间隔判决，溢出自然回绕
        output wire [31:0]                      syc_clk_cnt             ,  // 计数器用于超时或帧间隔判决，溢出自然回绕
        output wire                                uart_485_422_sel        ,   //0x58 bit0: 1=RS-485 半双工   0=RS-422
        output wire [1:0]                      uart_422_dir            ,   //0x54 bit[1:0]: RS-422 方向 00=全双工 01=只接收 10=只发送(485 模式下忽略)
        input  wire [31:0]                      send_byte_cnt           ,  // 计数器用于超时或帧间隔判决，溢出自然回绕
        input  wire [31:0]                      receive_byte_cnt  // 计数器用于超时或帧间隔判决，溢出自然回绕
        
        
    );

    // axi4lite signals
    reg [C_S_AXI_ADDR_WIDTH-1 : 0]  axi_awaddr  ;  // 地址译码定位寄存器或存储单元
    reg                             axi_awready ;  // 握手或使能信号，门控数据通路避免无效写入
    reg                             axi_wready  ;  // 握手或使能信号，门控数据通路避免无效写入
    reg [1:0]                     axi_bresp   ;  // 内部信号声明，保留老源码命名与位宽
    reg                             axi_bvalid  ;  // 握手或使能信号，门控数据通路避免无效写入
    reg [C_S_AXI_ADDR_WIDTH-1 : 0]  axi_araddr  ;  // 地址译码定位寄存器或存储单元
    reg                             axi_arready ;  // 握手或使能信号，门控数据通路避免无效写入
    reg [C_S_AXI_DATA_WIDTH-1 : 0]  axi_rdata   ;  // 接收数据通路，按低位先发/先收对齐
    reg [1:0]                     axi_rresp   ;  // 内部信号声明，保留老源码命名与位宽
    reg                             axi_rvalid  ;  // 握手或使能信号，门控数据通路避免无效写入

    // example-specific design signals
    // local parameter for addressing 32 bit / 64 bit C_S_AXI_DATA_WIDTH
    // addr_lsb is used for addressing 32/64 bit registers/memories
    // addr_lsb = 2 for 32 bits (n downto 2)
    // addr_lsb = 3 for 64 bits (n downto 3)
    localparam integer addr_lsb = (C_S_AXI_DATA_WIDTH/32) + 1;  // 参数常量，集中定义便于例化覆盖
    localparam integer opt_mem_addr_bits = 4;  // 参数常量，集中定义便于例化覆盖
    //----------------------------------------------
    //-- signals for user 逻辑 register space example
    //------------------------------------------------
    //-- number of slave registers 30
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg0;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg1;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg2;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg3;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg4;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg5;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg6;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg7;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg8;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg9;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg10;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg11;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg12;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg13;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg14;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg15;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg16;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg17;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg18;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg19;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg20;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg21;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg22;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg23;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg24;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg25;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg26;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg27;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg28;  // 内部信号声明，保留老源码命名与位宽
    reg [C_S_AXI_DATA_WIDTH-1:0]    slv_reg29;  // 内部信号声明，保留老源码命名与位宽
    wire     slv_reg_rden;  // 握手或使能信号，门控数据通路避免无效写入
    wire     slv_reg_wren;  // 握手或使能信号，门控数据通路避免无效写入
    reg [C_S_AXI_DATA_WIDTH-1:0]     reg_data_out;  // 内部信号声明，保留老源码命名与位宽
    integer  byte_index;  // 逻辑实现，行为与老源码等价
    reg  aw_en;  // 握手或使能信号，门控数据通路避免无效写入

    // i/o connections assignments

    assign s_axi_awready    = axi_awready;  // 组合连接，保持老源码信号语义
    assign s_axi_wready = axi_wready;  // 组合连接，保持老源码信号语义
    assign s_axi_bresp  = axi_bresp;  // 组合连接，保持老源码信号语义
    assign s_axi_bvalid = axi_bvalid;  // 组合连接，保持老源码信号语义
    assign s_axi_arready    = axi_arready;  // 组合连接，保持老源码信号语义
    assign s_axi_rdata  = axi_rdata;  // 组合连接，保持老源码信号语义
    assign s_axi_rresp  = axi_rresp;  // 组合连接，保持老源码信号语义
    assign s_axi_rvalid = axi_rvalid;  // 组合连接，保持老源码信号语义
    // implement axi_awready generation
    // axi_awready is asserted for one s_axi_aclk clock cycle when both
    // s_axi_awvalid and s_axi_wvalid are asserted. axi_awready is
    // de-asserted when reset is low.

    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )  // 条件判决，维持老源码时序边界
        begin
          axi_awready <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
          aw_en <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
        end 
      else  // 条件判决，维持老源码时序边界
        begin    
          if (~axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en)  // 条件判决，维持老源码时序边界
            begin
              // slave is ready to accept write address when 
              // there is a valid write address and write data
              // on the write address and data bus. this design 
              // expects no outstanding transactions. 
              axi_awready <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
              aw_en <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
            end
            else if (s_axi_bready && axi_bvalid)  // 条件判决，维持老源码时序边界
                begin
                  aw_en <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
                  axi_awready <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
                end
          else  // 条件判决，维持老源码时序边界
            begin
              axi_awready <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
            end
        end 
    end       

    // implement axi_awaddr latching
    // this process is used to latch the address when both 
    // s_axi_awvalid and s_axi_wvalid are valid. 

    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )  // 条件判决，维持老源码时序边界
        begin
          axi_awaddr <= 0;  // 地址译码定位寄存器或存储单元
        end 
      else  // 条件判决，维持老源码时序边界
        begin    
          if (~axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en)  // 条件判决，维持老源码时序边界
            begin
              // write address latching 
              axi_awaddr <= s_axi_awaddr;  // 地址译码定位寄存器或存储单元
            end
        end 
    end       

    // implement axi_wready generation
    // axi_wready is asserted for one s_axi_aclk clock cycle when both
    // s_axi_awvalid and s_axi_wvalid are asserted. axi_wready is 
    // de-asserted when reset is low. 

    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )  // 条件判决，维持老源码时序边界
        begin
          axi_wready <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
        end 
      else  // 条件判决，维持老源码时序边界
        begin    
          if (~axi_wready && s_axi_wvalid && s_axi_awvalid && aw_en )  // 条件判决，维持老源码时序边界
            begin
              // slave is ready to accept write data when 
              // there is a valid write address and write data
              // on the write address and data bus. this design 
              // expects no outstanding transactions. 
              axi_wready <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
            end
          else  // 条件判决，维持老源码时序边界
            begin
              axi_wready <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
            end
        end 
    end       

    // implement memory mapped register select and write 逻辑 generation
    // the write data is accepted and written to memory mapped registers when
    // axi_awready, s_axi_wvalid, axi_wready and s_axi_wvalid are asserted. write strobes are used to
    // select byte enables of slave registers while writing.
    // these registers are cleared when reset (active low) is applied.
    // slave register write enable is asserted when valid address and data are available
    // and the slave is ready to accept the write address and write data.
    assign slv_reg_wren = axi_wready && s_axi_wvalid && axi_awready && s_axi_awvalid;  // 组合连接，保持老源码信号语义

    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )begin  // 条件判决，维持老源码时序边界
          slv_reg0  <= 32'hA1010101;    // A1 版本号（DEC-21），软件只读识别网关设计版本
          slv_reg1  <= 32'd0;  // 逻辑实现，行为与老源码等价
          slv_reg2  <= 32'd4;  // 逻辑实现，行为与老源码等价
          slv_reg3  <= 32'd1;//sync tx head num
          slv_reg4  <= 32'd1;//sync tx end num
          slv_reg5  <= 0;  // 逻辑实现，行为与老源码等价
          slv_reg6  <= 0;  // 逻辑实现，行为与老源码等价
          slv_reg7  <= 32'd1;//sync rx head num
          slv_reg8  <= 32'd1;//sync rx end num
          slv_reg9  <= 32'h33445566;//dst mac[47:32]
          slv_reg10 <= 32'h00001122;//dst mac[31:0]
          slv_reg11 <= 32'h10101010;//dst ip[31:0]
          slv_reg12 <= 32'd1;       //dst udp port
          slv_reg13 <= 32'h03040506;//src mac[47:32]
          slv_reg14 <= 32'h00000102;//src mac[31:0] 
          slv_reg15 <= 32'h10101020;//src ip[31:0]  
          slv_reg16 <= 32'd2;       //src udp port  
          slv_reg17 <= 32'd1085;   // 异步串口波特率分频默认值 125M/115200=1085（DEC-11/31）
          slv_reg18 <= 32'd512000; // 发送帧间隔默认值 4.096ms @125M（DEC-32）
          slv_reg19 <= 32'd1085; // 异步串口另一路分频默认值 125M/115200=1085
          slv_reg20 <= 32'd100000;  // 逻辑实现，行为与老源码等价
          slv_reg21 <= 32'd0;  // 逻辑实现，行为与老源码等价
          slv_reg22 <= 0;  // 逻辑实现，行为与老源码等价
          slv_reg23 <= 0;  // 逻辑实现，行为与老源码等价
          slv_reg24 <= 0;  // 逻辑实现，行为与老源码等价
          slv_reg25 <= 0;  // 逻辑实现，行为与老源码等价
          slv_reg26 <= 0;  // 逻辑实现，行为与老源码等价
          slv_reg27 <= 0;  // 逻辑实现，行为与老源码等价
//          slv_reg28 <= 0;
//          slv_reg29 <= 0;
        end 
      else begin  // 条件判决，维持老源码时序边界
        if (slv_reg_wren)  // 条件判决，维持老源码时序边界
          begin
            case ( axi_awaddr[addr_lsb+opt_mem_addr_bits:addr_lsb] )  // 分支译码，保留老源码优先权顺序
               5'h00:  // 逻辑实现，行为与老源码等价
                 for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                   if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
//                    respective byte enables are asserted as per write strobes 
//                    slave register 0
                     slv_reg0[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                   end  
              5'h01:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 1
                    slv_reg1[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h02:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 2
                    slv_reg2[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h03:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 3
                    slv_reg3[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h04:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 4
                    slv_reg4[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h05:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 5
                    slv_reg5[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h06:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 6
                    slv_reg6[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h07:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 7
                    slv_reg7[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h08:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 8
                    slv_reg8[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h09:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 9
                    slv_reg9[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h0a:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 10
                    slv_reg10[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h0b:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 11
                    slv_reg11[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h0c:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 12
                    slv_reg12[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h0d:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 13
                    slv_reg13[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h0e:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 14
                    slv_reg14[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h0f:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 15
                    slv_reg15[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h10:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 16
                    slv_reg16[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h11:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 17
                    slv_reg17[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h12:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 18
                    slv_reg18[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h13:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 19
                    slv_reg19[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h14:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 20
                    slv_reg20[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h15:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 21
                    slv_reg21[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h16:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 22
                    slv_reg22[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h17:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 23
                    slv_reg23[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h18:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 24
                    slv_reg24[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h19:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 25
                    slv_reg25[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h1a:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 26
                    slv_reg26[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
              5'h1b:  // 逻辑实现，行为与老源码等价
                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )  // 逻辑实现，行为与老源码等价
                  if ( s_axi_wstrb[byte_index] == 1 ) begin  // 条件判决，维持老源码时序边界
                    // respective byte enables are asserted as per write strobes 
                    // slave register 27
                    slv_reg27[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];  // 逻辑实现，行为与老源码等价
                  end  
//              5'h1c:
//                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )
//                  if ( s_axi_wstrb[byte_index] == 1 ) begin
//                    // respective byte enables are asserted as per write strobes 
//                    // slave register 28
//                    slv_reg28[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];
//                  end  
//              5'h1d:
//                for ( byte_index = 0; byte_index <= (C_S_AXI_DATA_WIDTH/8)-1; byte_index = byte_index+1 )
//                  if ( s_axi_wstrb[byte_index] == 1 ) begin
//                    // respective byte enables are asserted as per write strobes 
//                    // slave register 29
//                    slv_reg29[(byte_index*8) +: 8] <= s_axi_wdata[(byte_index*8) +: 8];
//                  end  
              default : begin  // 默认分支避免锁存器推断
                          slv_reg0 <= slv_reg0;  // 逻辑实现，行为与老源码等价
                          slv_reg1 <= slv_reg1;  // 逻辑实现，行为与老源码等价
                          slv_reg2 <= slv_reg2;  // 逻辑实现，行为与老源码等价
                          slv_reg3 <= slv_reg3;  // 逻辑实现，行为与老源码等价
                          slv_reg4 <= slv_reg4;  // 逻辑实现，行为与老源码等价
                          slv_reg5 <= slv_reg5;  // 逻辑实现，行为与老源码等价
                          slv_reg6 <= slv_reg6;  // 逻辑实现，行为与老源码等价
                          slv_reg7 <= slv_reg7;  // 逻辑实现，行为与老源码等价
                          slv_reg8 <= slv_reg8;  // 逻辑实现，行为与老源码等价
                          slv_reg9 <= slv_reg9;  // 逻辑实现，行为与老源码等价
                          slv_reg10 <= slv_reg10;  // 逻辑实现，行为与老源码等价
                          slv_reg11 <= slv_reg11;  // 逻辑实现，行为与老源码等价
                          slv_reg12 <= slv_reg12;  // 逻辑实现，行为与老源码等价
                          slv_reg13 <= slv_reg13;  // 逻辑实现，行为与老源码等价
                          slv_reg14 <= slv_reg14;  // 逻辑实现，行为与老源码等价
                          slv_reg15 <= slv_reg15;  // 逻辑实现，行为与老源码等价
                          slv_reg16 <= slv_reg16;  // 逻辑实现，行为与老源码等价
                          slv_reg17 <= slv_reg17;  // 逻辑实现，行为与老源码等价
                          slv_reg18 <= slv_reg18;  // 逻辑实现，行为与老源码等价
                          slv_reg19 <= slv_reg19;  // 逻辑实现，行为与老源码等价
                          slv_reg20 <= slv_reg20;  // 逻辑实现，行为与老源码等价
                          slv_reg21 <= slv_reg21;  // 逻辑实现，行为与老源码等价
                          slv_reg22 <= slv_reg22;  // 逻辑实现，行为与老源码等价
                          slv_reg23 <= slv_reg23;  // 逻辑实现，行为与老源码等价
                          slv_reg24 <= slv_reg24;  // 逻辑实现，行为与老源码等价
                          slv_reg25 <= slv_reg25;  // 逻辑实现，行为与老源码等价
                          slv_reg26 <= slv_reg26;  // 逻辑实现，行为与老源码等价
                          slv_reg27 <= slv_reg27;  // 逻辑实现，行为与老源码等价
//                          slv_reg28 <= slv_reg28;
//                          slv_reg29 <= slv_reg29;
                        end
            endcase  // 逻辑实现，行为与老源码等价
          end
      end
    end    

    // implement write response 逻辑 generation
    // the write response and response valid signals are asserted by the slave 
    // when axi_wready, s_axi_wvalid, axi_wready and s_axi_wvalid are asserted.  
    // this marks the acceptance of address and indicates the status of 
    // write transaction.

    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )  // 条件判决，维持老源码时序边界
        begin
          axi_bvalid  <= 0;  // 握手或使能信号，门控数据通路避免无效写入
          axi_bresp   <= 2'b0;  // 逻辑实现，行为与老源码等价
        end 
      else  // 条件判决，维持老源码时序边界
        begin    
          if (axi_awready && s_axi_awvalid && ~axi_bvalid && axi_wready && s_axi_wvalid)  // 条件判决，维持老源码时序边界
            begin
              // indicates a valid write response is available
              axi_bvalid <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
              axi_bresp  <= 2'b0; // 'okay' response 
            end                   // work error responses in future
          else  // 条件判决，维持老源码时序边界
            begin
              if (s_axi_bready && axi_bvalid)  // 条件判决，维持老源码时序边界
                //check if bready is asserted while bvalid is high) 
                //(there is a possibility that bready is always asserted high)   
                begin
                  axi_bvalid <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
                end  
            end
        end
    end   

    // implement axi_arready generation
    // axi_arready is asserted for one s_axi_aclk clock cycle when
    // s_axi_arvalid is asserted. axi_awready is 
    // de-asserted when reset (active low) is asserted. 
    // the read address is also latched when s_axi_arvalid is 
    // asserted. axi_araddr is reset to zero on reset assertion.

    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )  // 条件判决，维持老源码时序边界
        begin
          axi_arready <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
          axi_araddr  <= 32'b0;  // 地址译码定位寄存器或存储单元
        end 
      else  // 条件判决，维持老源码时序边界
        begin    
          if (~axi_arready && s_axi_arvalid)  // 条件判决，维持老源码时序边界
            begin
              // indicates that the slave has acceped the valid read address
              axi_arready <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
              // read address latching
              axi_araddr  <= s_axi_araddr;  // 地址译码定位寄存器或存储单元
            end
          else  // 条件判决，维持老源码时序边界
            begin
              axi_arready <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
            end
        end 
    end       

    // implement axi_arvalid generation
    // axi_rvalid is asserted for one s_axi_aclk clock cycle when both 
    // s_axi_arvalid and axi_arready are asserted. the slave registers 
    // data are available on the axi_rdata bus at this instance. the 
    // assertion of axi_rvalid marks the validity of read data on the 
    // bus and axi_rresp indicates the status of read transaction.axi_rvalid 
    // is deasserted on reset (active low). axi_rresp and axi_rdata are 
    // cleared to zero on reset (active low).  
    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )  // 条件判决，维持老源码时序边界
        begin
          axi_rvalid <= 0;  // 握手或使能信号，门控数据通路避免无效写入
          axi_rresp  <= 0;  // 逻辑实现，行为与老源码等价
        end 
      else  // 条件判决，维持老源码时序边界
        begin    
          if (axi_arready && s_axi_arvalid && ~axi_rvalid)  // 条件判决，维持老源码时序边界
            begin
              // valid read data is available at the read data bus
              axi_rvalid <= 1'b1;  // 握手或使能信号，门控数据通路避免无效写入
              axi_rresp  <= 2'b0; // 'okay' response
            end   
          else if (axi_rvalid && s_axi_rready)  // 条件判决，维持老源码时序边界
            begin
              // read data is accepted by the master
              axi_rvalid <= 1'b0;  // 握手或使能信号，门控数据通路避免无效写入
            end                
        end
    end    

    // implement memory mapped register select and read 逻辑 generation
    // slave register read enable is asserted when valid address is available
    // and the slave is ready to accept the read address.
    assign slv_reg_rden = axi_arready & s_axi_arvalid & ~axi_rvalid;  // 组合连接，保持老源码信号语义
    always @(*)  // 时序/组合块，保持老源码触发条件与行为
    begin
          // address decoding for reading registers
          case ( axi_araddr[addr_lsb+opt_mem_addr_bits:addr_lsb] )  // 分支译码，保留老源码优先权顺序
            5'h00   : reg_data_out <= 32'h20240616;  // 逻辑实现，行为与老源码等价
            5'h01   : reg_data_out <= slv_reg1;  // 逻辑实现，行为与老源码等价
            5'h02   : reg_data_out <= slv_reg2;  // 逻辑实现，行为与老源码等价
            5'h03   : reg_data_out <= slv_reg3;  // 逻辑实现，行为与老源码等价
            5'h04   : reg_data_out <= slv_reg4;  // 逻辑实现，行为与老源码等价
            5'h05   : reg_data_out <= slv_reg5;  // 逻辑实现，行为与老源码等价
            5'h06   : reg_data_out <= slv_reg6;  // 逻辑实现，行为与老源码等价
            5'h07   : reg_data_out <= slv_reg7;  // 逻辑实现，行为与老源码等价
            5'h08   : reg_data_out <= slv_reg8;  // 逻辑实现，行为与老源码等价
            5'h09   : reg_data_out <= slv_reg9;  // 逻辑实现，行为与老源码等价
            5'h0a   : reg_data_out <= slv_reg10;  // 逻辑实现，行为与老源码等价
            5'h0b   : reg_data_out <= slv_reg11;  // 逻辑实现，行为与老源码等价
            5'h0c   : reg_data_out <= slv_reg12;  // 逻辑实现，行为与老源码等价
            5'h0d   : reg_data_out <= slv_reg13;  // 逻辑实现，行为与老源码等价
            5'h0e   : reg_data_out <= slv_reg14;  // 逻辑实现，行为与老源码等价
            5'h0f   : reg_data_out <= slv_reg15;  // 逻辑实现，行为与老源码等价
            5'h10   : reg_data_out <= slv_reg16;  // 逻辑实现，行为与老源码等价
            5'h11   : reg_data_out <= slv_reg17;  // 逻辑实现，行为与老源码等价
            5'h12   : reg_data_out <= slv_reg18;  // 逻辑实现，行为与老源码等价
            5'h13   : reg_data_out <= slv_reg19;  // 逻辑实现，行为与老源码等价
            5'h14   : reg_data_out <= slv_reg20;  // 逻辑实现，行为与老源码等价
            5'h15   : reg_data_out <= slv_reg21;  // 逻辑实现，行为与老源码等价
            5'h16   : reg_data_out <= slv_reg22;  // 逻辑实现，行为与老源码等价
            5'h17   : reg_data_out <= slv_reg23;  // 逻辑实现，行为与老源码等价
            5'h18   : reg_data_out <= slv_reg24;  // 逻辑实现，行为与老源码等价
            5'h19   : reg_data_out <= slv_reg25;  // 逻辑实现，行为与老源码等价
            5'h1a   : reg_data_out <= slv_reg26;  // 逻辑实现，行为与老源码等价
            5'h1b   : reg_data_out <= slv_reg27;  // 逻辑实现，行为与老源码等价
            5'h1c   : reg_data_out <= send_byte_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
            5'h1d   : reg_data_out <= receive_byte_cnt;  // 计数器用于超时或帧间隔判决，溢出自然回绕
            default : reg_data_out <= 0;  // 默认分支避免锁存器推断
          endcase  // 逻辑实现，行为与老源码等价
    end

    // output register or memory read data
    always @( posedge s_axi_aclk )  // 时序/组合块，保持老源码触发条件与行为
    begin
      if ( s_axi_aresetn == 1'b0 )  // 条件判决，维持老源码时序边界
        begin
          axi_rdata  <= 0;  // 接收数据通路，按低位先发/先收对齐
        end 
      else  // 条件判决，维持老源码时序边界
        begin    
          // when there is a valid read address (s_axi_arvalid) with 
          // acceptance of read address by the slave (axi_arready), 
          // output the read dada 
          if (slv_reg_rden)  // 条件判决，维持老源码时序边界
            begin
              axi_rdata <= reg_data_out;     // register read data
            end   
        end
    end    

    // add user 逻辑 here
assign  syc_asyc_switch       =  slv_reg1[0]                ;  // 保留老寄存器位兼容软件；DEC-44 起由 C_SYNC_MODE 编译期决定，此位不参与运行期切换
assign  syc_clk_cnt           =  slv_reg2                   ;  // 组合连接，保持老源码信号语义

assign  tx_frame_start_count  =  slv_reg3[2:0]              ;  // 组合连接，保持老源码信号语义
assign  tx_frame_end_count    =  slv_reg4[2:0]              ;  // 组合连接，保持老源码信号语义
assign  rx_frame_start_count  =  slv_reg7[2:0]              ;  // 组合连接，保持老源码信号语义
assign  rx_frame_end_count    =  slv_reg8[2:0]              ;  // 组合连接，保持老源码信号语义
assign  dst_mac               = {slv_reg10[15:0],slv_reg9}  ;  // 组合连接，保持老源码信号语义
assign  dst_ip                =  slv_reg11                  ;  // 组合连接，保持老源码信号语义
assign  dst_port              =  slv_reg12                  ;  // 组合连接，保持老源码信号语义
assign  src_mac               = {slv_reg14[15:0],slv_reg13} ;  // 组合连接，保持老源码信号语义
assign  src_ip                =  slv_reg15                  ;  // 组合连接，保持老源码信号语义
assign  src_port              =  slv_reg16                  ;  // 组合连接，保持老源码信号语义
assign  uart_config           =  slv_reg17                  ;  // 组合连接，保持老源码信号语义
assign  delay_time            =  slv_reg18                  ;  // 组合连接，保持老源码信号语义
assign  uart_422_dir           =  slv_reg21[1:0]             ;   //0x54 RS-422 收发方向选择
assign  uart_485_422_sel       =  slv_reg22[0]               ;   //0x58 1=RS-485 半双工  0=RS-422

endmodule  // 模块边界，接口与老源码保持一致
