//=============================================================================
// 文件名    : frame_tx_asyc.v
// 文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/frame_tx_asyc.v
//             规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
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
//                               阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
//=============================================================================
【模块设计说明】异步串口帧发送缓存读取模块：三段式 FSM 先读帧长 FIFO（length_fifo_data），
再按帧长逐字节读数据 FIFO 并输出发送使能，帧发完后回到 STATE_IDLE 等待下一帧，
避免帧长与字节流错位；状态机 default 回 STATE_IDLE 防 latch（§11）。

// 规范化说明：
//   1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
//   2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
//   3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
//   4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
module frame_tx_asyc(
    input  wire         clk              ,
    input  wire         rst              ,
    //read_fifo_length
    input  wire         length_fifo_empty,
    output reg          length_fifo_rd_en,
    input  wire  [10:0] length_fifo_data ,
    //read_data_fifo
    output wire         rs232_fifo_clk   ,
    input  wire         rdata_fifo_empty ,
    output reg          rdata_fifo_rd_en ,
    input  wire  [7:0]  rdata_fifo_data  ,
    output reg   [7:0]  wirte_data_asyc  ,
    output reg          wirte_wen_asyc   ,
    input  wire         tx_finish_asyc

    );
    //-------------------------------------//
    //status machine define
    //-------------------------------------//
    parameter  STATE_IDLE         = 16'd0;
    parameter  STATE_READ_LENGTH  = 16'd2;
    parameter  STATE_READ_DATA    = 16'd3;
    parameter  STATE_DATA_DELAY   = 16'd4;
    parameter  STATE_CAL_CRC      = 16'd5;
    parameter  STATE_SAVE_FIFO    = 16'd6;
    parameter  STATE_CHOOSE       = 16'd7;
    parameter  STATE_WAIT_50MS    = 16'd8;
    parameter  STATE_OUPUT_SIGNAL = 16'd9;

    //-------------------------------------//
    //Local parameter define
    //-------------------------------------//
    localparam HIGHT              = 1'b1;
    localparam LOW                = 1'b0;
    //-------------------------------------//
    reg  [15:0] nxt_state    ;
    reg  [15:0] current_state;
    reg  [2:0]  state_cnt    ;
    reg        done_data2crc;
    reg  [10:0] length_count ;
    //-------------------------------------//
    //define  wirtefifo
    //read_fifo_data+crc
    //--------------------------------------//

    wire       wirte_fifo_full;
    reg  [10:0] frame_count    ;
    reg  [10:0] frame_count_reg;
    //-------------------------------------//
    //assgin output clk
    //-------------------------------------//
    assign  rs232_fifo_clk   =   clk;
    //------------first duan--------------//
    always @(posedge clk) begin
        if( rst==HIGHT ) begin
            current_state <= STATE_IDLE;
        end else begin
            current_state <= nxt_state;
        end
    end

    //------------second duan------------//
    always @(*) begin
        case(current_state)
            STATE_IDLE:begin
                if(rst == 1'b0)begin
                    nxt_state = STATE_READ_LENGTH;
                end
                else begin
                    nxt_state = STATE_IDLE;
                end
            end

            STATE_READ_LENGTH:begin
                if(length_fifo_empty   == 1'b0)begin
                    nxt_state = STATE_READ_DATA;
                end
                else begin
                    nxt_state = STATE_READ_LENGTH;
                end
            end

            STATE_READ_DATA:begin
                if(rdata_fifo_empty  == 1'b0)begin
                    nxt_state  = STATE_DATA_DELAY;
                end
                else begin
                    nxt_state  = STATE_READ_DATA;
                end
            end

            STATE_DATA_DELAY:begin
                if(done_data2crc  == 1'b1)begin
                    nxt_state  = STATE_SAVE_FIFO;
                end
                else begin
                    nxt_state  = STATE_DATA_DELAY;
                end
            end

            STATE_SAVE_FIFO:begin
                    nxt_state  = STATE_CHOOSE;
            end

            STATE_CHOOSE:begin
                if(length_count ==length_fifo_data)begin
                    nxt_state   =   STATE_OUPUT_SIGNAL;
                end
                else begin
                    nxt_state   =  STATE_READ_DATA;
                end
            end

            STATE_OUPUT_SIGNAL:begin
                if(tx_finish_asyc == 1'b1 )begin
                    nxt_state  = STATE_IDLE;
                end
                else begin
                    nxt_state  = STATE_OUPUT_SIGNAL;
                end
            end

        default:begin
                nxt_state = STATE_IDLE;
            end
        endcase
    end

    //------------third duan------------//
    always @(posedge clk) begin
        if(rst == HIGHT) begin
                length_count             <=11'd0;
                state_cnt                <= 3'd0;
                wirte_data_asyc          <= 8'h0;
                wirte_wen_asyc           <= 1'b0;
                frame_count              <= 11'd0;
                length_fifo_rd_en        <= 1'b0;
                rdata_fifo_rd_en         <= 1'b0;
                done_data2crc            <= 1'b0;
        end
        else begin
        case(current_state)
            STATE_IDLE:begin
                length_count             <=11'd0;
                state_cnt                <= 3'd0;
                wirte_data_asyc          <= 8'h0;
                wirte_wen_asyc           <= 1'b0;
                frame_count              <= 11'd0;
                length_fifo_rd_en        <= 1'b0;
                rdata_fifo_rd_en         <= 1'b0;
            end

            STATE_READ_LENGTH:begin
                state_cnt       <= 3'd0;
                if(length_fifo_empty == 1'b0)begin
                    length_fifo_rd_en <= 1'b1;
                end
                else begin
                    length_fifo_rd_en <= 1'b0;
                end
            end

            STATE_READ_DATA:begin
                length_fifo_rd_en <= 1'b0;
                state_cnt  <= 3'd0;
                if(rdata_fifo_empty == 1'b0)begin
                    rdata_fifo_rd_en <= 1'b1;
                end
                else begin
                    rdata_fifo_rd_en <= 1'b0;
                end
            end

            STATE_DATA_DELAY:begin
                rdata_fifo_rd_en  <=  1'b0;
                if(state_cnt  == 6'd5)begin
                    done_data2crc  <= 1'b1;
                    state_cnt      <= 6'd0;
                end
                else begin
                    done_data2crc  <= 1'b0;
                    state_cnt      <= state_cnt+1'b1;
                end
            end

            STATE_SAVE_FIFO:begin
                    wirte_wen_asyc   <= 1'b1;
                    wirte_data_asyc  <= rdata_fifo_data;
                    frame_count      <= frame_count +1'b1;
                    length_count     <= length_count+1'b1;
            end

            STATE_CHOOSE:begin
                if(length_count ==length_fifo_data )begin
                    wirte_wen_asyc   <= 1'b0;
                    wirte_data_asyc  <= 0;
                end
                else begin
                    wirte_wen_asyc   <= 0;
                    wirte_data_asyc  <= wirte_data_asyc;
                end
            end

            STATE_OUPUT_SIGNAL:begin
                wirte_wen_asyc   <=    1'b0;
                state_cnt        <=    3'd0;
            end

            default:begin
            end
        endcase
        end
    end

endmodule
