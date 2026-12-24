/*
=============================================================================
文件名    : uart_rx_eth_tx.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/uart_rx_eth_tx.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : UART 接收 → GMII 以太网发送通路（DEC-42 仅保留 GMII）
创建日期  : 2026-12-24 20:20
最后修改  : 2026-12-24 23:50
语言      : Verilog-2005
版本      : v1.2
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 20:20  lindt  规范化移植：补完整文件注释头、统一小端 [MSB:0]
                              声明、逐段注释、清除调试属性、GB2312 编码；
                              阶段一代码等价移植；阶段二在本文件落实 A1 时钟/缓存/断帧与 DEC-45 改动
v1.2  2026-12-24 23:50  lindt  DEC-42 GMII 单通路收口（PRB-023）：删除 C_PIF_TYPE_GMII_AXIS
                              与 AXIS 分支及 stream_eth_tx_top 例化；
                              asy_uart_rx 的 rx_fifo_clk 接 gmii_clk 与 eth_tx_top 同域
=============================================================================
*/
`timescale 1ns / 1ps
/*
【模块设计说明】UART 接收 → GMII 以太网发送通路：asy_uart_rx 在 rx_clk_asyc 域
完成异步串行解码与 3.5 字符自适应断帧，将字节流与 11bit 帧长写入双口 FIFO；
eth_tx_top 在 gmii_clk 读侧按帧长取字节，封装为 UDP/IP 帧并经 eth_tx_ifs
按 GMII 时序发出，帧尾补 FCS 并插入 12 字节 IFG。

1. 为什么固定单通路：DEC-42 裁定以太网侧只保留 GMII，不引入 AXIS；
   老 IP 的 stream_eth_tx_top / eth_tx_ifs_stream 分支已整体裁剪，避免两套
   封装逻辑与两套 FIFO 读口竞争，也消除 AXIS 分支独有的 s_mac/d_mac 未驱动问题。
2. 时钟域：rx_clk_asyc（A1 统一 125M）驱动 UART 采样与 FIFO 写侧；
   gmii_clk 驱动 FIFO 读侧与 UDP/IP/GMII 封装，rx_fifo_clk 接 gmii_clk
   使 asy_uart_rx 的读口与 eth_tx_top 同域。双口 FIFO 由 rtl/common/async_fifo
   完成 CDC，禁止把单拍多比特信号直接打拍过域。
3. 字节 FIFO 与帧长 FIFO 必须成对读取：帧长 FIFO 非空代表一帧已按 3.5 字符
   超时收齐，下游先取帧长再按长度连续取字节，避免把半帧错误封装成 UDP 包。
4. DEC-12/13/14：单帧上限 1440B、通道缓存 2048B，越界整帧丢弃而不按字节丢弃；
   该保护在 asy_uart_rx 内完成，本层只消费合法的帧长与字节。
5. DEC-20/45：receive_byte_cnt 为 32 位回绕字节计数，由 asy_uart_rx 累加供
   软件读清零；uart_485_422_sel 仅透传，RS-422 固定全双工，方向控制仅在 asy_uart_tx。
6. DEC-44 兼容端口：rframe_head_count/rframe_end_count/asy_asyc_switch 因老 IP
   端口兼容保留；A1 顶层固定 C_SYNC_MODE=0（异步），这些端口在异步通路中不消费。
*/
module uart_rx_eth_tx#(
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter integer C_S_AXI_ADDR_WIDTH = 7
)
(
    /*
      GMII 发送侧接口：gmii_clk 同时作为 FIFO 读侧时钟；gmii_rst 高有效复位
      包装层并取反送 eth_tx_top 的低有效复位；gmii_txd/dv/er 为标准 GMII 输出。
    */
    input  wire         uart_485_422_sel ,
    input  wire         gmii_clk         ,
    input  wire         gmii_rst         ,
    /*
      封装配置：dst_ip/dst_mac/src_ip/src_mac/udp_src_port_i/udp_dst_port_i
      由软件经 AXI 写入寄存器后提供，帧头字节生成时读取，帧间改写不会撕裂同一帧首部。
    */
    input  wire  [31:0] dst_ip           ,
    input  wire  [47:0] dst_mac          ,
    input  wire  [31:0] src_ip           ,
    input  wire  [47:0] src_mac          ,
    input  wire  [15:0] udp_src_port_i   ,
    input  wire  [15:0] udp_dst_port_i   ,
    /*
      UART 接收侧接口：rx_clk_asyc 为采样时钟，rx_clk_syc 为老同步通道兼容保留，
      rx_in 为异步串行输入，rs232_rst_n 低有效复位采样状态机与双口 FIFO。
    */
    input  wire         rx_clk_syc       ,
    input  wire         rx_clk_asyc      ,
    input  wire         rs232_rst_n      ,
    input  wire         rx_in            ,
    output wire  [7:0]  gmii_txd         ,
    output wire         gmii_txd_dv      ,
    output wire         gmii_txd_er      ,
    /*
      DEC-44 兼容配置：帧头/帧尾计数与同步异步选择端口在 A1 异步通路中不消费，
      delay_time 为 3.5 字符断帧超时基准，uart_config 由软件按 125M/baud 直写。
    */
    input  wire  [2:0]  rframe_head_count,
    input  wire  [2:0]  rframe_end_count ,
    input  wire         asy_asyc_switch  ,
    input  wire  [31:0] delay_time       ,
    input  wire  [31:0] uart_config      ,
    /*
      端口统计：receive_byte_cnt 为 32 位回绕计数，供《寄存器手册》读清零（DEC-20）。
    */
    output wire  [31:0] receive_byte_cnt
);

    /*
      双口 FIFO 读侧连线：length_fifo_rden 与 data_fifo_rden 由 eth_tx_top
      按帧长成对产生，避免两条分支同时拉高同一读口；帧长总线 11bit 覆盖
      2048B 通道缓存的最大计数值（DEC-13）。
    */
    wire        length_fifo_rden;
    wire        data_fifo_rden;
    wire        length_fifo_empty;
    wire        data_fifo_empty;
    wire [7:0]  data_fifo_data;
    wire [10:0] length_fifo_data;

    /*
      接收核心例化：rx_fifo_clk 接 gmii_clk，使字节/帧长 FIFO 读侧与
      eth_tx_top 封装状态机同域；uart_mode 固定 0，因为 DEC-44 已将
      同步/异步选择改为上层编译期参数，本核心只解异步字节流。
    */
    asy_uart_rx asy_uart_rx_inst(
        .uart_485_422_sel (uart_485_422_sel),
        .sys_clk          (rx_clk_asyc),
        .rx_fifo_clk      (gmii_clk),
        .sys_rst_n        (rs232_rst_n),
        .uart_config      (uart_config),
        .uart_mode        (32'd0),
        .uart_rx          (rx_in),
        .rx_data_rden     (data_fifo_rden),
        .rx_data_rdata    (data_fifo_data),
        .rx_data_empty    (data_fifo_empty),
        .rx_length_rden   (length_fifo_rden),
        .rx_length_data   (length_fifo_data),
        .rx_length_empty  (length_fifo_empty),
        .rx_delay_time    (delay_time),
        .receive_byte_cnt (receive_byte_cnt)
    );

    /*
      GMII 封装通路：eth_tx_top 直接驱动 gmii_txd/dv/er，并按帧长回送
      字节/帧长 FIFO 读使能；用 generate 之外的直接例化保证未选通逻辑不存在。
    */
    eth_tx_top eth_tx_top_inst(
        .gmii_clk               (gmii_clk),
        .gmii_rst_n             (!gmii_rst),
        .dst_ip                 (dst_ip),
        .dst_mac                (dst_mac),
        .src_ip                 (src_ip),
        .src_mac                (src_mac),
        .udp_src_port_i         (udp_src_port_i),
        .udp_dst_port_i         (udp_dst_port_i),
        .rs232_fream_leng_empty (length_fifo_empty),
        .rs232_fream_leng       (length_fifo_data),
        .rs232_leng_rd_en       (length_fifo_rden),
        .rs232_data_rd_en       (data_fifo_rden),
        .rs232_data_in          (data_fifo_data),
        .gmii_txd               (gmii_txd),
        .gmii_txd_dv            (gmii_txd_dv),
        .gmii_txd_er            (gmii_txd_er)
    );

endmodule
