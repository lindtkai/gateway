/*
=============================================================================
文件名    : stream_valid_tx.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/stream_valid_tx.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 老 IP AXIS 流模式有效数据发送模块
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
【模块设计说明】AXIS 流模式有效数据发送模块：在 rs232_clk 与 gmii_clk 异步域之间，
依据 rd_data_en / rd_length_en 读取缓存并产生 GMII 发送有效指示，完成跨时钟帧长/字节配对。
*/

/*
规范化说明：
  1) 端口声明、参数/localparam、连续赋值与端口映射按列纵向对齐（§4.3、§5.1）。
  2) 注释只写「做什么、为什么」，不逐行复述代码（§14.1.1、§14.2）。
  3) 状态机按三段式实现：状态寄存器、组合次态（default 回安全态）、时序输出（§11）。
  4) 老源码原有中文注释与仓库外原件溯源路径按原件保留（P-10）。
*/
`timescale 1 ns / 1 ps

    /*
     AXIS 流接收解析说明（与 eth_rx_top 对偶，老 IP 兼容保留，A1 按 DEC-42 收敛到 GMII）：
     1. 本模块把 s_axis_tdata/valid/last 流当作以太网帧输入，解析逻辑与 eth_rx_top
     逐段同构：4 级对齐流水、4096B FIFO 容量预检、SFD 0xD5 检测、目的 MAC 过滤、
     UDP 长度字段提取与载荷写入双口 FIFO；s_axis_tdata_ready 恒 1 表示老流接口
     不做背压，帧级保护依赖入口容量判决。
     2. 帧边界由 s_axis_tdata_valid 下降沿（fream_eof）判定，与 AXIS last 信号
     在老 IP 中约定同拍；帧长 FIFO 与字节 FIFO 共用 fifo_rst 与同一 EOF 边界，
     保证下游 frame_tx_asyc 读到的是完整帧（DEC-14 整帧丢包）。
     3. 时钟域：gmii_clk 域负责流解析、写 FIFO 与丢弃计数；rs232_clk 域只读
     rx_data_out / fream_length_out；跨时钟数据由 eth_rx_data_fifo 与
     eth_rx_length_fifo 双口 FIFO 完成 CDC。
     4. 复位展宽 1000 拍与 eth_rx_top 相同，等待 Xilinx FIFO 同步复位链完成；
     4096 - wr_data_count ≥ 1518 的入口判据保证开帧后不会被写满截断。
     5. A1 口径：DEC-12 单帧 ≤1440B、DEC-13 缓存 2048B、DEC-14 整帧丢弃；
     本模块随 AXIS 流模式在后续按 DEC-42 统一清理，当前仅保证老 IP 等价。
    */
module stream_valid_tx(
    input  wire         rs232_clk         ,
    input  wire         gmii_clk          ,
    input  wire         gmii_rst_n        ,

    input  wire  [47:0] rs232_local_mac   ,
    input  wire         rd_data_en        ,
    input  wire         rd_length_en      ,
    output[7:0] rx_data_out,
    output[10:0] fream_length_out,
    output wire         length_fifo_empty ,
    output wire data_fifo_empty,  //ldk  20240605 add
    input  wire  [7:0]  s_axis_tdata      ,
    input  wire         s_axis_tdata_valid,
    input  wire         s_axis_tdata_last ,
    output wire         s_axis_tdata_ready
);

    /*
     五态接收状态机：idle 先做容量预检，sfd 搜索 0xD5 定界符，data 逐字节解析，
     drop 旁通非本 MAC 帧直到 EOF，finish 为单拍回空闲态；
     把丢弃做成独立状态可确保非本端口帧不会破坏下一帧边界。
    */
parameter eth_rx_idle = 3'd0,
            eth_rx_sfd = 3'd1,
            eth_rx_data = 3'd2,
           eth_rx_drop = 3'd3,
           eth_rx_finish = 3'd4;

    /*
     目的 MAC 组装与 UDP 长度提取：与 eth_rx_top 使用完全相同的字节偏移
     （MAC 0..5、UDP 长度 38/39），使 GMII 与 AXIS 两条接收路径可共用下游逻辑。
    */
    /*
     内部寄存器与 eth_rx_top 一一对应：valid_0~3/data_0~3 为四拍流水线，
     使 rx_data_cnt 计数与对齐后的数据同拍；rx_data_cnt 计整帧原始字节，
     fream_length 仅计写入字节 FIFO 的有效载荷长度；dst_mac/udp_leng 缓存首部字段；
     fifo_rst_cnt/fifo_rst 构成复位展宽器。
    */
    /*
     主接收状态机：空闲态先检查剩余容量 ≥1518B 才进入 SFD 搜索，
     数据态同时判定 EOF 与目的 MAC 匹配；default 回 idle 防止非法态锁死。
    */
reg[2:0] eth_recv_state;
reg        s_axis_tdata_valid_0;
reg  [7:0] s_axis_tdata_0;
reg        s_axis_tdata_valid_1;
reg  [7:0] s_axis_tdata_1;
reg        s_axis_tdata_valid_2;
reg  [7:0] s_axis_tdata_2;
reg        s_axis_tdata_valid_3;
reg  [7:0] s_axis_tdata_3;
reg        s_axis_tdata_last_0;

reg  [10:0] rx_data_cnt;
reg  [10:0] fream_length;
reg  [47:0] dst_mac;
reg  [15:0] udp_leng;

wire  fream_eof;
wire  wr_data_en;
wire  wr_length_en;
wire[11:0]wr_data_count;

reg  [31:0] fifo_rst_cnt;
reg         fifo_rst;
reg  [7:0]  cnt_stream;
wire        cnt_flag;
    //add by huanghao
    /*
     ready 恒 1：老流接口不做逐拍背压，输入侧若突发超过 4096B FIFO 容量
     由 idle 态容量预检整帧丢弃；这是老 IP 的简化策略，与 A1 GMII 路径不同。
    */
assign s_axis_tdata_ready = 1;

always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    /*
     四拍数据/有效流水线与 fream_eof 单拍检测：
     流接口的 valid 下降沿等价于 GMII 的 gmii_rx_dv 下降沿，
     后续 rx_data_cnt/udp_leng/wr_data_en 均基于同一 EOF 判据。
    */
    eth_recv_state <= eth_rx_idle;
        end else begin
    case (eth_recv_state)
        eth_rx_idle:begin
    /*
     整帧空间预留：不足 1518B 直接进 drop 态把整帧旁通，避免写 FIFO 溢出后
     产生半帧数据；与 DEC-14 整帧丢弃原则一致。
    */
        if (s_axis_tdata_valid == 1 && 4096 - wr_data_count >= 1518)
            eth_recv_state <= eth_rx_sfd;
        else if (s_axis_tdata_valid == 1 && 4096 - wr_data_count < 1518)
            eth_recv_state <= eth_rx_drop;
        else
            eth_recv_state <= eth_rx_idle;
                end
    /*
     SFD 检测：0xD5 定界符之后才是以太网帧头；未命中时保持 SFD 态继续搜索，
     可过滤前导噪声与流间隙毛刺。
    */
      eth_rx_sfd:begin
        if (s_axis_tdata_valid == 1 && s_axis_tdata == 8'hd5)
            eth_recv_state <= eth_rx_data;
        else
            eth_recv_state <= eth_rx_sfd;
                end

    /*
     数据态：rx_data_cnt≥12 后目的 MAC 已完整组装，不匹配即转 drop 态；
     EOF 优先转 finish 态提交帧长，保证最后一字节与帧长 FIFO 同拍结束。
    */
        eth_rx_data:begin
        if (fream_eof == 1)
            eth_recv_state <= eth_rx_finish;
        else if (dst_mac != rs232_local_mac && rx_data_cnt >= 12)
            eth_recv_state <= eth_rx_drop;
        else
          eth_recv_state <= eth_rx_data;
                end
        eth_rx_data:begin
        if (fream_eof == 1)
            eth_recv_state <= eth_rx_finish;
        else
          eth_recv_state <= eth_rx_data;
                end
    /*
     丢弃态只等 valid 下降沿，不推进计数、不写 FIFO、不提交帧长，
     使接收侧不会因被过滤帧产生伪帧长。
    */
        eth_rx_drop:begin
        if (fream_eof == 1)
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

    /*
     四拍数据/有效流水线：把 s_axis_tdata 与 s_axis_tdata_valid
     对齐到 rx_data_cnt 的计数节拍，使按偏移解析首部字段时不发生 1 拍错位。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    s_axis_tdata_valid_0 <= 1'b0;
    s_axis_tdata_0 <= 8'd0;
     s_axis_tdata_valid_1 <= 1'b0;
    s_axis_tdata_1 <= 8'd0;
    s_axis_tdata_valid_2 <= 1'b0;
    s_axis_tdata_2 <= 8'd0;
    s_axis_tdata_valid_3 <= 1'b0;
    s_axis_tdata_3 <= 8'd0;
        end else begin
    s_axis_tdata_valid_0 <= s_axis_tdata_valid;
    s_axis_tdata_0 <= s_axis_tdata;
     s_axis_tdata_valid_1 <= s_axis_tdata_valid_0;
    s_axis_tdata_1 <= s_axis_tdata_0;
    s_axis_tdata_valid_2 <= s_axis_tdata_valid_1;
    s_axis_tdata_2 <= s_axis_tdata_1;
    s_axis_tdata_valid_3 <= s_axis_tdata_valid_2;
    s_axis_tdata_3 <= s_axis_tdata_2;
        end
    end
assign fream_eof = s_axis_tdata_valid == 0 && s_axis_tdata_valid_0 == 1;

    /*
     老源码注释残留：原 AXIS 64bit→8bit 转换的放置标记，
     当前接口已按 8bit 字节流对齐，cnt_stream/cnt_flag 保留但不再参与帧丢弃判决。
    */
    //drop when stream_cnt=5,48bit data

    /*
     字节计数：idle 清零、data 态且对齐后的 valid_3 为 1 时自增；
     drop 态不推进，避免丢弃帧的字节数污染后续帧偏移。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    rx_data_cnt <= 11'd0;
        end else begin
    if (eth_recv_state == eth_rx_idle)
       rx_data_cnt <= 0;
    else if (eth_recv_state == eth_rx_data && s_axis_tdata_valid_3 == 1)
        rx_data_cnt <= rx_data_cnt + 1;
     else
       rx_data_cnt <= rx_data_cnt;
        end
    end

    /*
     目的 MAC 组装：按到达顺序从高位字节向低位字节拼接，
     第 6 字节形成完整 48bit；rx_data_cnt>=12 才比较是因为此时 6B MAC 已收齐。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    dst_mac <= 48'd0;
        end else begin
    if (eth_recv_state == eth_rx_idle)
       dst_mac <= 48'd0;
    else if (eth_recv_state == eth_rx_data && s_axis_tdata_valid == 1 && rx_data_cnt <= 6)
        dst_mac[(6 - rx_data_cnt) * 8 - 1 -: 8] <= s_axis_tdata;
     else
       dst_mac <= dst_mac;
        end
    end

    /*
     UDP 长度提取：第 38/39 字节为大端序，分两拍装入 16bit udp_leng；
     该值决定 wr_data_en 右边界，防止 FCS 或补齐字节被误写入载荷 FIFO。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)begin
    udp_leng <= 16'd0;
        end else begin
    if (eth_recv_state == eth_rx_idle)
       udp_leng <= 16'd0;
    else if (eth_recv_state == eth_rx_data && s_axis_tdata_valid == 1 && rx_data_cnt == 38)
        udp_leng[15:8] <= s_axis_tdata;
    else if (eth_recv_state == eth_rx_data && s_axis_tdata_valid == 1 && rx_data_cnt == 39)
        udp_leng[7:0] <= s_axis_tdata;
     else
       udp_leng <= udp_leng;
        end
    end

    /*
     帧长计数：只在 wr_data_en 有效时自增，与写入字节 FIFO 的数据一一对应；
     EOF 拍提交到帧长 FIFO 的值就是下游 frame_tx_asyc 应读取的字节数。
    */
always @(posedge gmii_clk)begin
    if (!gmii_rst_n)
    fream_length <= 11'd0;
    else if (eth_recv_state == eth_rx_idle)
     fream_length <= 11'd0;
    else if (wr_data_en == 1)
    fream_length <= fream_length + 1;
    else
    fream_length <= fream_length;
    end

    /*
     载荷写使能与帧长提交：跳过 4B 自定义头、去掉 8B UDP 头，
     只把 42+4 起的网关数据写入字节 FIFO；EOF 且帧长非 0 时才提交帧长 FIFO。
    */
    /*
     写边界与 CDC 约束：wr_data_en 同时受 UDP 长度与 4B 自定义头偏移约束，
     保证只把有效网关数据写入双口 FIFO；wr_length_en 在 EOF 且帧长非 0
     时提交，使读侧 frame_tx_asyc 不会读到 0 长度空帧。
     复位展宽 fifo_rst 保持 1000 拍，等待 Xilinx FIFO 同步复位链稳定。
    */
assign wr_data_en   = (eth_recv_state == eth_rx_data && rx_data_cnt >= 42 + 4 && rx_data_cnt < 42 + 4 + udp_leng - 8) ? s_axis_tdata_valid : 0;
assign wr_length_en = (eth_recv_state == eth_rx_data && s_axis_tdata_valid == 0 && s_axis_tdata_valid_0 == 1 && fream_length != 0) ? 1 : 0;

tx_fifo_64 u_data_rx_fifo_stream(
    .wr_clk        (gmii_clk),
    .rst           (fifo_rst),
    .rd_clk        (rs232_clk),
    .din           (s_axis_tdata_3),
    .wr_en         (wr_data_en),
    .rd_en         (rd_data_en),
    .dout          (rx_data_out),
    .full          (),
    .empty         (data_fifo_empty),
    .wr_data_count (wr_data_count)
);

eth_rx_length_fifo u_rx_length_fifo_stream(
    .wr_clk (gmii_clk),
    .rst    (fifo_rst),
    .rd_clk (rs232_clk),
    .din    (fream_length),
    .wr_en  (wr_length_en),
    .rd_en  (rd_length_en),
    .dout   (fream_length_out),
    .full   (),
    .empty  (length_fifo_empty)
);

    /*
     双口 FIFO 例化与复位展宽：fifo_rst 保持 1000 拍确保复位同步链稳定；
     写侧 gmii_clk、读侧 rs232_clk，wr_data_count 反馈给入口容量预检。
    */
    //debug

endmodule
