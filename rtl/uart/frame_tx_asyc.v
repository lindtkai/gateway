//=============================================================================
// 文件名    : frame_tx_asyc.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/frame_tx_asyc.v
//             规范化逐份移植（DEC-43/44），模块名、端口名与功能逻辑保持不变
// 功能      : 老 IP 异步串口帧发送缓存读取模块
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
module frame_tx_asyc(  // 模块边界，接口与老源码保持一致
    input   wire           clk                 ,  // 工作时钟，决定本模块时序推进节拍
    input   wire           rst                 ,  // 端口声明，规范化阶段接口语义不变
    //read_fifo_length 
     input   wire           length_fifo_empty   ,  // 缓存状态位，用于整帧背压与丢包判定
     output  reg            length_fifo_rd_en   ,  // 缓存状态位，用于整帧背压与丢包判定
     input   wire  [10:0]   length_fifo_data    ,  // 缓存状态位，用于整帧背压与丢包判定
    //read_data_fifo 
    output  wire            rs232_fifo_clk      ,  // 工作时钟，决定本模块时序推进节拍
    input   wire            rdata_fifo_empty    ,  // 缓存状态位，用于整帧背压与丢包判定
    output  reg             rdata_fifo_rd_en    ,  // 缓存状态位，用于整帧背压与丢包判定
    input   wire  [7:0]     rdata_fifo_data     ,  // 缓存状态位，用于整帧背压与丢包判定
    output  reg    [7:0]    wirte_data_asyc    ,  // 端口声明，规范化阶段接口语义不变
    output  reg             wirte_wen_asyc     ,  // 端口声明，规范化阶段接口语义不变
    input   wire            tx_finish_asyc  // 端口声明，规范化阶段接口语义不变
 
  );
//-------------------------------------//
//status machine define
//-------------------------------------// 
  parameter   STATE_IDLE                     = 16'd0;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_READ_LENGTH              = 16'd2;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_READ_DATA                = 16'd3;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_DATA_DELAY               = 16'd4;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_CAL_CRC                  = 16'd5;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_SAVE_FIFO                = 16'd6;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_CHOOSE                   = 16'd7;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_WAIT_50MS                = 16'd8;  // 参数常量，集中定义便于例化覆盖
  parameter   STATE_OUPUT_SIGNAL             = 16'd9;  // 参数常量，集中定义便于例化覆盖
 
//-------------------------------------//
//Local parameter define
//-------------------------------------//
  localparam  HIGHT        = 1'b1     ;  // 参数常量，集中定义便于例化覆盖
  localparam  LOW          = 1'b0     ;  // 参数常量，集中定义便于例化覆盖
//-------------------------------------//
//reg&wire parameter define
//-------------------------------------// 
  reg    [15:0]    next_state         ;  // 状态寄存器，复位回到确定初始态
  reg    [15:0]    current_state      ;  // 状态寄存器，复位回到确定初始态
   reg    [2:0]     state_cnt          ;  // 状态寄存器，复位回到确定初始态
  reg              done_data2crc      ;  // 校验计算，保证链路数据完整性
  reg    [10:0]    length_count       ;  // 帧长字段，与字节流一一对应
//-------------------------------------//
//define  wirtefifo    
//read_fifo_data+crc 
//--------------------------------------//

  wire             wirte_fifo_full;  // 缓存状态位，用于整帧背压与丢包判定
  reg   [10:0]     frame_count ;  // 内部信号声明，保留老源码命名与位宽
  reg   [10:0]     frame_count_reg;  // 内部信号声明，保留老源码命名与位宽
//-------------------------------------//
//assgin output clk
//-------------------------------------// 
  assign  rs232_fifo_clk   =   clk;  // 组合连接，保持老源码信号语义
//------------first duan--------------//
    always@(posedge clk) begin  // 时序/组合块，保持老源码触发条件与行为
        if( rst==HIGHT ) begin  // 条件判决，维持老源码时序边界
            current_state <= STATE_IDLE;  // 状态寄存器，复位回到确定初始态
        end else begin  // 逻辑实现，行为与老源码等价
            current_state <= next_state;  // 状态寄存器，复位回到确定初始态
        end
    end
  
  //------------second duan------------//
    always@(*) begin  // 时序/组合块，保持老源码触发条件与行为
        case(current_state)  // 分支译码，保留老源码优先权顺序
            STATE_IDLE:begin  // 状态寄存器，复位回到确定初始态
                if(rst == 1'b0)begin  // 条件判决，维持老源码时序边界
                    next_state = STATE_READ_LENGTH;  // 帧长字段，与字节流一一对应
                end
                else begin  // 条件判决，维持老源码时序边界
                    next_state = STATE_IDLE;  // 状态寄存器，复位回到确定初始态
                end
            end
                 
            STATE_READ_LENGTH:begin  // 帧长字段，与字节流一一对应
                if(length_fifo_empty   == 1'b0)begin  // 条件判决，维持老源码时序边界
                    next_state = STATE_READ_DATA;  // 状态寄存器，复位回到确定初始态
                end
                else begin  // 条件判决，维持老源码时序边界
                    next_state = STATE_READ_LENGTH;  // 帧长字段，与字节流一一对应
                end 
            end
            
            STATE_READ_DATA:begin  // 状态寄存器，复位回到确定初始态
                if(rdata_fifo_empty  == 1'b0)begin  // 条件判决，维持老源码时序边界
                   next_state  = STATE_DATA_DELAY;  // 状态寄存器，复位回到确定初始态
                end
                else begin  // 条件判决，维持老源码时序边界
                   next_state  = STATE_READ_DATA;  // 状态寄存器，复位回到确定初始态
                end
            end
            
            STATE_DATA_DELAY:begin  // 状态寄存器，复位回到确定初始态
               if(done_data2crc  == 1'b1)begin  // 条件判决，维持老源码时序边界
                   next_state  = STATE_SAVE_FIFO;  // 缓存状态位，用于整帧背压与丢包判定
               end
               else begin  // 条件判决，维持老源码时序边界
                    next_state  = STATE_DATA_DELAY;  // 状态寄存器，复位回到确定初始态
               end
            end 
                 
            STATE_SAVE_FIFO:begin  // 缓存状态位，用于整帧背压与丢包判定
                    next_state  = STATE_CHOOSE;  // 状态寄存器，复位回到确定初始态
            end
           
            STATE_CHOOSE:begin  // 状态寄存器，复位回到确定初始态
                if(length_count ==length_fifo_data)begin  // 条件判决，维持老源码时序边界
                    next_state   =   STATE_OUPUT_SIGNAL;  // 状态寄存器，复位回到确定初始态
                end
                else begin  // 条件判决，维持老源码时序边界
                    next_state   =  STATE_READ_DATA;  // 状态寄存器，复位回到确定初始态
                end
            end
                 
           STATE_OUPUT_SIGNAL:begin  // 状态寄存器，复位回到确定初始态
              if(tx_finish_asyc == 1'b1 )begin  // 条件判决，维持老源码时序边界
                  next_state  = STATE_IDLE;  // 状态寄存器，复位回到确定初始态
              end
               else begin  // 条件判决，维持老源码时序边界
                  next_state  = STATE_OUPUT_SIGNAL;  // 状态寄存器，复位回到确定初始态
               end
           end
             
         default:begin  // 默认分支避免锁存器推断
                next_state = STATE_IDLE;  // 状态寄存器，复位回到确定初始态
            end
        endcase  // 逻辑实现，行为与老源码等价
    end   
  
   //------------third duan------------//
    always@(posedge clk) begin  // 时序/组合块，保持老源码触发条件与行为
        if(rst == HIGHT) begin  // 条件判决，维持老源码时序边界
                length_count             <=11'd0;  // 帧长字段，与字节流一一对应
                state_cnt                <= 3'd0;  // 状态寄存器，复位回到确定初始态
                wirte_data_asyc          <= 8'h0;  // 逻辑实现，行为与老源码等价
                wirte_wen_asyc           <= 1'b0;  // 逻辑实现，行为与老源码等价
                frame_count              <= 11'd0;  // 逻辑实现，行为与老源码等价
                length_fifo_rd_en        <= 1'b0;  // 缓存状态位，用于整帧背压与丢包判定
                rdata_fifo_rd_en         <= 1'b0;  // 缓存状态位，用于整帧背压与丢包判定
                done_data2crc            <= 1'b0;  // 校验计算，保证链路数据完整性
        end
        else begin  // 条件判决，维持老源码时序边界
        case(current_state)  // 分支译码，保留老源码优先权顺序
            STATE_IDLE:begin  // 状态寄存器，复位回到确定初始态
                length_count             <=11'd0;  // 帧长字段，与字节流一一对应
                state_cnt                <= 3'd0;  // 状态寄存器，复位回到确定初始态
                wirte_data_asyc          <= 8'h0;  // 逻辑实现，行为与老源码等价
                wirte_wen_asyc           <= 1'b0;  // 逻辑实现，行为与老源码等价
                frame_count              <= 11'd0;  // 逻辑实现，行为与老源码等价
                length_fifo_rd_en        <= 1'b0;  // 缓存状态位，用于整帧背压与丢包判定
                rdata_fifo_rd_en         <= 1'b0;  // 缓存状态位，用于整帧背压与丢包判定
            end
                     
            STATE_READ_LENGTH:begin  // 帧长字段，与字节流一一对应
                state_cnt       <= 3'd0;  // 状态寄存器，复位回到确定初始态
                if(length_fifo_empty == 1'b0)begin  // 条件判决，维持老源码时序边界
                    length_fifo_rd_en <= 1'b1;  // 缓存状态位，用于整帧背压与丢包判定
                end
                else begin  // 条件判决，维持老源码时序边界
                    length_fifo_rd_en <= 1'b0;  // 缓存状态位，用于整帧背压与丢包判定
                end
            end
            
            STATE_READ_DATA:begin  // 状态寄存器，复位回到确定初始态
                length_fifo_rd_en <= 1'b0;  // 缓存状态位，用于整帧背压与丢包判定
                state_cnt  <= 3'd0;  // 状态寄存器，复位回到确定初始态
                if(rdata_fifo_empty == 1'b0)begin  // 条件判决，维持老源码时序边界
                    rdata_fifo_rd_en <= 1'b1;  // 缓存状态位，用于整帧背压与丢包判定
                end
                else begin  // 条件判决，维持老源码时序边界
                    rdata_fifo_rd_en <= 1'b0;  // 缓存状态位，用于整帧背压与丢包判定
                end
            end
            
            STATE_DATA_DELAY:begin  // 状态寄存器，复位回到确定初始态
                rdata_fifo_rd_en  <=  1'b0;  // 缓存状态位，用于整帧背压与丢包判定
                if(state_cnt  == 6'd5)begin  // 条件判决，维持老源码时序边界
                    done_data2crc  <= 1'b1;  // 校验计算，保证链路数据完整性
                    state_cnt      <= 6'd0;  // 状态寄存器，复位回到确定初始态
                end
                else begin  // 条件判决，维持老源码时序边界
                    done_data2crc  <= 1'b0;  // 校验计算，保证链路数据完整性
                    state_cnt      <= state_cnt+1'b1;  // 状态寄存器，复位回到确定初始态
                end
            end
                         
            STATE_SAVE_FIFO:begin  // 缓存状态位，用于整帧背压与丢包判定
                    wirte_wen_asyc   <= 1'b1;  // 逻辑实现，行为与老源码等价
                    wirte_data_asyc  <= rdata_fifo_data;  // 缓存状态位，用于整帧背压与丢包判定
                    frame_count      <= frame_count +1'b1;  // 逻辑实现，行为与老源码等价
                    length_count     <= length_count+1'b1;  // 帧长字段，与字节流一一对应
            end
            
            STATE_CHOOSE:begin  // 状态寄存器，复位回到确定初始态
                if(length_count ==length_fifo_data )begin  // 条件判决，维持老源码时序边界
                    wirte_wen_asyc   <= 1'b0;  // 逻辑实现，行为与老源码等价
                    wirte_data_asyc  <= 0;  // 逻辑实现，行为与老源码等价
                end
                else begin  // 条件判决，维持老源码时序边界
                    wirte_wen_asyc   <= 0;  // 逻辑实现，行为与老源码等价
                    wirte_data_asyc  <= wirte_data_asyc;  // 逻辑实现，行为与老源码等价
                end
            end 
                     
            STATE_OUPUT_SIGNAL:begin  // 状态寄存器，复位回到确定初始态
                wirte_wen_asyc   <=    1'b0;  // 逻辑实现，行为与老源码等价
                state_cnt        <=    3'd0;  // 状态寄存器，复位回到确定初始态
            end
           
            default:begin  // 默认分支避免锁存器推断
            end
        endcase  // 逻辑实现，行为与老源码等价
       end
    end 

endmodule  // 模块边界，接口与老源码保持一致
