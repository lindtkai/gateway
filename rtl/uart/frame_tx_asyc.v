/*
=============================================================================
文件名    : frame_tx_asyc.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/frame_tx_asyc.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP 异步串口帧发送缓存读取模块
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
【模块设计说明】异步串口帧发送缓存读取模块：三段式 FSM 先读帧长 FIFO（length_fifo_data），
再按帧长逐字节读数据 FIFO 并输出发送使能，帧发完后回到 FRAME_STATE_IDLE 等待下一帧，
避免帧长与字节流错位；状态机 default 回 FRAME_STATE_IDLE 防 latch（§11）。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
/*
 帧长驱动取数说明（为什么必须两路 FIFO 成对读）：
 1. 本模块是 eth_rx_top 与异步串口发送核心 asy_uart_tx 之间的桥接（PRB-023 后仅 GMII）：
 先等待帧长 FIFO 非空的读使能，再按帧长从字节 FIFO 逐字节取出，
 经 wirte_wen_asyc/wirte_data_asyc 送给 asy_uart_tx。
 2. 若只看字节 FIFO 的 empty 来发串口，将丢失以太网帧边界，多帧会被串成一条
 无间隔的串口字节流；帧长 FIFO 非空意味着一帧已完整落盘（DEC-14 整帧丢包），
 因此本模块以 length_fifo_data 作为循环上界，保证帧与帧之间严格按帧边界切分。
 3. 时钟与复位：clk 即 rs232_fifo_clk 与串口发送核心的 125M 工作时钟，
 rst 高有效；两路 FIFO 的读侧与输出寄存器都在 clk 域，写侧由 gmii_clk 驱动，
 通过双口 FIFO 完成 CDC。
 4. 三段式 FSM：时序状态寄存器、组合次态（阻塞赋值、default 回 FRAME_STATE_IDLE）、
 时序输出；FRAME_STATE_DATA_DELAY 插入 6 拍延迟是为了等双口 FIFO 读数据寄存输出
 与长度计数对齐，避免第一字节被过早送入串口发送器。
 5. 帧发完后进入 FRAME_STATE_OUTPUT_SIGNAL 等待 tx_finish_asyc（帧间隔完成脉冲）
 才回 FRAME_STATE_IDLE，使 A1 软件可配帧间隔（DEC-32）在串口侧生效。
 6. FRAME_STATE_CAL_CRC / FRAME_STATE_WAIT_50MS 为老源码保留的状态枚举，当前 FSM 未使用；
 CRC 已由上游 UDP 校验和与下游 GMII FCS 承担，帧间隔由 asy_uart_tx 计数。
*/
module frame_tx_asyc(
    input  wire         clk,
    input  wire         rst,
    //read_fifo_length
    input  wire         length_fifo_empty,
    output reg          length_fifo_rd_en,
    input  wire  [10:0] length_fifo_data,
    //read_data_fifo
    output wire         rs232_fifo_clk,
    input  wire         rdata_fifo_empty,
    output reg          rdata_fifo_rd_en,
    input  wire  [7:0]  rdata_fifo_data,
    output reg   [7:0]  wirte_data_asyc,
    output reg          wirte_wen_asyc,
    input  wire         tx_finish_asyc

    );
    /*
    -------------------------------------//
    status machine define
    -------------------------------------//
    */
    /*
     状态编码：采用 16bit 独热风格常量但实际按二进制编码使用，保留老源码位宽以兼容
     状态调试观测；FRAME_STATE_READ_LENGTH 与 FRAME_STATE_READ_DATA 分别产出两路 FIFO 的读脉冲，
     FRAME_STATE_SAVE_FIFO 为数据寄存器落盘拍，FRAME_STATE_CHOOSE 做帧长比较与循环判决。
    */
    parameter  FRAME_STATE_IDLE         = 16'd0;
    parameter  FRAME_STATE_READ_LENGTH  = 16'd2;
    parameter  FRAME_STATE_READ_DATA    = 16'd3;
    parameter  FRAME_STATE_DATA_DELAY   = 16'd4;
    parameter  FRAME_STATE_CAL_CRC      = 16'd5;
    parameter  FRAME_STATE_SAVE_FIFO    = 16'd6;
    parameter  FRAME_STATE_CHOOSE       = 16'd7;
    parameter  FRAME_STATE_WAIT_50MS    = 16'd8;
    parameter  FRAME_STATE_OUTPUT_SIGNAL = 16'd9;

    /*
    -------------------------------------//
    Local parameter define
    -------------------------------------//
    */
    localparam HIGHT              = 1'b1;
    localparam LOW                = 1'b0;
    //-------------------------------------//
    /*
     内部寄存器分工：
     - length_count 累计本帧已从字节 FIFO 取出的字节数，与 length_fifo_data 比较结束；
     - frame_count/frame_count_reg 为老源码帧计数遗留，保留不作判定；
     - state_cnt 控制 DATA_DELAY 态的固定等待拍数；
     - done_data2crc 为延迟完成标志，命名沿用老源码但语义为「可读数据已稳定」。
    */
    reg  [15:0] nxt_state;
    reg  [15:0] current_state;
    reg  [2:0]  state_cnt;
    reg         done_data2crc;
    reg  [10:0] length_count;
    /*
    -------------------------------------//
    define  wirtefifo
    read_fifo_data+crc
    --------------------------------------//
    */

    wire        wirte_fifo_full;
    reg  [10:0] frame_count;
    reg  [10:0] frame_count_reg;
    /*
    -------------------------------------//
    assgin output clk
    -------------------------------------//
    */
    /*
     输出读时钟直接等于 clk，向 eth_rx_top 表明读侧与本状态机同域，
     避免上层再引入第三个时钟域。
    */
    assign rs232_fifo_clk = clk;
    /*
     FSM 第 ① 段：高有效 rst 直接回 FRAME_STATE_IDLE，保证复位期间两路 FIFO 读使能与
     串口写使能全部为 0，不会向发送核心吐出半帧。
    */
    //------------first duan--------------//
    always @(posedge clk) begin
        if (rst == HIGHT) begin
            current_state <= FRAME_STATE_IDLE;
        end else begin
            current_state <= nxt_state;
        end
    end

    /*
     FSM 第 ② 段：组合次态使用阻塞赋值 =，default 回 FRAME_STATE_IDLE 防锁存；
     READ_LENGTH/READ_DATA 两态在 FIFO 空时自循环等待，属于有界等待
     （一帧完整写入后必然变非空），不会造成死锁。
    */
    //------------second duan------------//
    always @(*) begin
        case (current_state)
            FRAME_STATE_IDLE: begin
                /*
                 IDLE 以 rst==0 为启动条件，与上电高有效复位语义一致；
                 一进入 READ_LENGTH 即开始采样帧长 FIFO 空标志。
                */
                if (rst == 1'b0) begin
                    nxt_state = FRAME_STATE_READ_LENGTH;
                end else begin
                    nxt_state = FRAME_STATE_IDLE;
                end
            end

            /*
             READ_LENGTH 只在 length_fifo_empty==0 时推进，并在时序块中给出单拍
             length_fifo_rd_en；此时字节 FIFO 已有整帧数据可用。
            */
            FRAME_STATE_READ_LENGTH: begin
                if (length_fifo_empty == 1'b0) begin
                    nxt_state = FRAME_STATE_READ_DATA;
                end else begin
                    nxt_state = FRAME_STATE_READ_LENGTH;
                end
            end

            /*
             READ_DATA 等待 rdata_fifo_empty==0 后发出 rdata_fifo_rd_en；
             读到的数据经过下一拍 DATA_DELAY 稳定后再锁存到 wirte_data_asyc。
            */
            FRAME_STATE_READ_DATA: begin
                if (rdata_fifo_empty == 1'b0) begin
                    nxt_state = FRAME_STATE_DATA_DELAY;
                end else begin
                    nxt_state = FRAME_STATE_READ_DATA;
                end
            end

            /*
             DATA_DELAY 固定等待 state_cnt 到 5（3bit 可覆盖），使双口 FIFO 的
             读数据输出与状态机时序对齐；done_data2crc 仅作为延迟完成脉冲使用。
            */
            FRAME_STATE_DATA_DELAY: begin
                if (done_data2crc == 1'b1) begin
                    nxt_state = FRAME_STATE_SAVE_FIFO;
                end else begin
                    nxt_state = FRAME_STATE_DATA_DELAY;
                end
            end

            /*
             SAVE_FIFO 锁存当前 FIFO 字节并同时递增 length_count/frame_count；
             单拍写使能保证串口发送核心每帧只接收一个字节，不会重复采样同一数据。
            */
            FRAME_STATE_SAVE_FIFO: begin
                nxt_state = FRAME_STATE_CHOOSE;
            end

            FRAME_STATE_CHOOSE: begin
                /*
                 CHOOSE 用 length_count == length_fifo_data 判断本帧是否取完：
                 未取完回 READ_DATA 继续下一字节，取完则关闭写使能并进入帧间隔等待态，
                 不会多读下一帧的第一个字节。
                */
                if (length_count == length_fifo_data) begin
                    nxt_state = FRAME_STATE_OUTPUT_SIGNAL;
                end else begin
                    nxt_state = FRAME_STATE_READ_DATA;
                end
            end

            /*
             OUTPUT_SIGNAL 等 tx_finish_asyc=1，即串口发送核心完成帧间隔计数后才回到 IDLE，
             保证帧间隔由统一的 tx_delay_time 寄存器控制（DEC-32）。
            */
            FRAME_STATE_OUTPUT_SIGNAL: begin
                if (tx_finish_asyc == 1'b1) begin
                    nxt_state = FRAME_STATE_IDLE;
                end else begin
                    nxt_state = FRAME_STATE_OUTPUT_SIGNAL;
                end
            end

            default: begin
                nxt_state = FRAME_STATE_IDLE;
            end
        endcase
    end

    /*
     FSM 第 ③ 段：所有输出寄存器在 clk 上升沿更新，复位值与 IDLE 态一致；
     wirte_wen_asyc 仅在 FRAME_STATE_SAVE_FIFO 为 1，形成每字节单拍写脉冲。
    */
    //------------third duan------------//
    always @(posedge clk) begin
        if (rst == HIGHT) begin
            length_count <= 11'd0;
            state_cnt <= 3'd0;
            wirte_data_asyc <= 8'h0;
            wirte_wen_asyc <= 1'b0;
            frame_count <= 11'd0;
            length_fifo_rd_en <= 1'b0;
            rdata_fifo_rd_en <= 1'b0;
            done_data2crc <= 1'b0;
        end else begin
            case (current_state)
                FRAME_STATE_IDLE: begin
                    length_count <= 11'd0;
                    state_cnt <= 3'd0;
                    wirte_data_asyc <= 8'h0;
                    wirte_wen_asyc <= 1'b0;
                    frame_count <= 11'd0;
                    length_fifo_rd_en <= 1'b0;
                    rdata_fifo_rd_en <= 1'b0;
                end

                FRAME_STATE_READ_LENGTH: begin
                    state_cnt <= 3'd0;
                    if (length_fifo_empty == 1'b0) begin
                        length_fifo_rd_en <= 1'b1;
                    end else begin
                        length_fifo_rd_en <= 1'b0;
                    end
                end

                FRAME_STATE_READ_DATA: begin
                    length_fifo_rd_en <= 1'b0;
                    state_cnt <= 3'd0;
                    if (rdata_fifo_empty == 1'b0) begin
                        rdata_fifo_rd_en <= 1'b1;
                    end else begin
                        rdata_fifo_rd_en <= 1'b0;
                    end
                end

                FRAME_STATE_DATA_DELAY: begin
                    rdata_fifo_rd_en <= 1'b0;
                    if (state_cnt == 6'd5) begin
                        done_data2crc <= 1'b1;
                        state_cnt <= 6'd0;
                    end else begin
                        done_data2crc <= 1'b0;
                        state_cnt <= state_cnt + 1'b1;
                    end
                end

                FRAME_STATE_SAVE_FIFO: begin
                    wirte_wen_asyc <= 1'b1;
                    wirte_data_asyc <= rdata_fifo_data;
                    frame_count <= frame_count + 1'b1;
                    length_count <= length_count + 1'b1;
                end

                FRAME_STATE_CHOOSE: begin
                    if (length_count == length_fifo_data) begin
                        wirte_wen_asyc <= 1'b0;
                        wirte_data_asyc <= 0;
                    end else begin
                        wirte_wen_asyc <= 0;
                        wirte_data_asyc <= wirte_data_asyc;
                    end
                end

                FRAME_STATE_OUTPUT_SIGNAL: begin
                    wirte_wen_asyc <= 1'b0;
                    state_cnt <= 3'd0;
                end

                default: begin
                end
            endcase
        end
    end

endmodule
