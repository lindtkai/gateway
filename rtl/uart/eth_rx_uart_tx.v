/*
=============================================================================
文件名    : eth_rx_uart_tx.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/eth_rx_uart_tx.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : GMII 以太网接收 → UART 发送通路（DEC-42 仅保留 GMII）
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
                              与 AXIS 分支及 stream_valid_tx / stream_uart_tx 例化；
                              send_byte_cnt 改由 asy_uart_tx 在 GMII 通路累加
=============================================================================
*/
/*
【模块设计说明】GMII 以太网接收 → UART 发送通路：eth_rx_top 在 gmii_clk 域完成
GMII 帧解析并按目的 MAC 过滤，把 UDP 载荷字节与 11bit 帧长分别写入双口 FIFO；
frame_tx_asyc 在 rs232_clk_asyc 域依据帧长 FIFO 逐字节取数并按 delay_time 插入
帧间隔；asy_uart_tx 按 uart_config 的波特率分频逐位发出。

1. 为什么固定三级流水 + 双 FIFO：以太网侧 125M 字节流与串口波特率节拍解耦，
   帧长 FIFO 与字节 FIFO 成对读取，帧边界由帧长精确传递，串口侧不需要再次
   检测字符间隔，避免帧间粘连或半帧被提前发出。
2. 时钟域：gmii_clk 域完成 GMII 解码与 FIFO 写侧；rs232_clk_asyc（A1 统一 125M）
   完成帧长解析、发送缓存写入与波特率节拍。双口 FIFO 完成 CDC，不使用异步复位
   释放的单拍多比特信号跨时钟域。
3. 统计口径：send_byte_cnt 为 32 位回绕字节计数，由 asy_uart_tx 按写入发送缓存
   的有效字节累加，供《寄存器手册》端口统计寄存器读清零（DEC-20）。老 AXIS 分支
   中 stream_uart_tx 的计数路径已随 DEC-42 一并裁剪，避免两套计数口径并存。
4. DEC-45 物理方向：uart_485_422_sel=1 时 RS-485 半双工，发送期间拉低接收使能
   避免自发自收；=0 时 RS-422 固定全双工，uart_tx_enable 与 uart_rx_enable 恒为 1。
   老 slv_reg21 的方向位已废止，本层不再接收 uart_422_dir。
5. DEC-44 兼容端口：rs232_clk_syc/rs232_clk_syc_phase/rs232_rst_n_syc/
   sync_async_sw、uart_tx_clk_syc 与 tx_frame_*_count 因老 IP 端口兼容保留；
   A1 顶层固定 C_SYNC_MODE=0（异步），这些端口不参与异步通路，综合期被优化，
   uart_tx_clk_syc 固定输出 0，避免未驱动输出产生 X 态。
*/
module eth_rx_uart_tx#(
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter integer C_S_AXI_ADDR_WIDTH = 7
)
(
    /*
      物理模式与复位组：uart_485_422_sel 仅送发送侧做 485 半双工方向控制；
      rs232_rst_n_asyc 低有效复位串口侧状态机与双口 FIFO，gmii_rst_n 复位 GMII 侧。
    */
    input  wire         uart_485_422_sel     ,
    input  wire         rs232_clk_syc        ,
    input  wire         rs232_clk_syc_phase  ,
    input  wire         rs232_clk_asyc       ,
    input  wire         rs232_rst_n_asyc     ,
    input  wire         rs232_rst_n_syc      ,
    /*
      GMII 接收侧接口：gmii_rxd[7:0] 与 gmii_rx_dv 在 gmii_clk 上升沿采样，
      rs232_local_mac 用于 eth_rx_top 的目标 MAC 过滤，命中后载荷才写入 FIFO。
    */
    input  wire         gmii_clk             ,
    input  wire         gmii_rst_n           ,
    input  wire  [7:0]  gmii_rxd             ,
    input  wire         gmii_rx_dv           ,
    input  wire  [47:0] rs232_local_mac      ,
    /*
      老 IP 帧头/帧尾计数配置字：A1 由 eth_rx_top 解析 UDP 长度而非计数 55/D5，
      故这两个端口在异步 GMII 通路中不消费，仅作端口兼容保留。
    */
    input  wire  [2:0]  tx_frame_start_count ,
    input  wire  [2:0]  tx_frame_end_count   ,
    input  wire         sync_async_sw        ,
    /*
      串口输出组：uart_tx 为异步串行电平；uart_tx_enable/uart_rx_enable 为
      DEC-45 后的方向使能；uart_tx_clk_syc 在异步模式下恒 0。
    */
    output wire         uart_tx              ,
    output wire         uart_tx_clk_syc      ,
    output wire         uart_tx_enable       ,
    output wire         uart_rx_enable       ,
    /*
      配置与统计：delay_time 为帧间隔（默认 512000 拍 ≈ 4.096ms@125M，DEC-32）；
      uart_config 由软件按 125M/baud 换算直写（DEC-31）；send_byte_cnt 为端口发送字节数。
    */
    input  wire  [31:0] delay_time           ,
    input  wire  [31:0] uart_config          ,
    output wire  [31:0] send_byte_cnt
);

    /*
      GMII 通路连线：rs232_leng_* 与 rs232_data_* 为 eth_rx_top 双口 FIFO 的
      rs232_clk_asyc 读侧；wirte_data_gmii/wirte_wen_gmii 为 frame_tx_asyc
      交给 asy_uart_tx 的逐字节流；rs232_fifo_clk_asyc 由 frame_tx_asyc 回送，
      等于 rs232_clk_asyc，保证 FIFO 读侧与发送状态机同频同相。
    */
    wire        rs232_leng_rd_en_gmii;
    wire [10:0] rs232_fream_leng_gmii;
    wire        rs232_leng_empty_gmii;
    wire        rs232_data_empty_gmii;
    wire [7:0]  rs232_data_in_gmii;
    wire        rs232_data_rd_en_gmii;
    wire        rs232_fifo_clk_asyc;
    wire [7:0]  wirte_data_gmii;
    wire        wirte_wen_gmii;
    wire        tx_finish_gmii;
    wire        tx_bit_out_gmii;
    wire        uart_tx_enable_gmii;
    wire        uart_rx_enable_gmii;

    /*
      GMII 帧解析：eth_rx_top 的 drop_cnt 留空（单帧统计由 A1 上层寄存器汇总），
      rd_data_en/rd_length_en 由下游 frame_tx_asyc 按帧长成对驱动。
    */
    eth_rx_top eth_rx_top_inst(
        .rs232_clk         (rs232_clk_asyc),
        .gmii_clk          (gmii_clk),
        .gmii_rst_n        (gmii_rst_n),
        .gmii_rxd          (gmii_rxd),
        .gmii_rx_dv        (gmii_rx_dv),
        .rs232_local_mac   (rs232_local_mac),
        .rd_data_en        (rs232_data_rd_en_gmii),
        .rd_length_en      (rs232_leng_rd_en_gmii),
        .rx_data_out       (rs232_data_in_gmii),
        .fream_length_out  (rs232_fream_leng_gmii),
        .length_fifo_empty (rs232_leng_empty_gmii),
        .data_fifo_empty   (rs232_data_empty_gmii),
        .drop_cnt          ()
    );
    /*
      帧长驱动取数：frame_tx_asyc 先依据帧长 FIFO 非空确认一帧已完整落盘，
      再按帧长逐字节取数，并按 delay_time 在帧间插入等待；
      rs232_fifo_clk 回送本层仅为老接口兼容，实际读时钟即 clk。
    */
    frame_tx_asyc frame_tx_asyc_inst (
        .clk               (rs232_clk_asyc),
        .rst               (!rs232_rst_n_asyc),
        .rs232_fifo_clk    (rs232_fifo_clk_asyc),
        .length_fifo_empty (rs232_leng_empty_gmii),
        .length_fifo_rd_en (rs232_leng_rd_en_gmii),
        .length_fifo_data  (rs232_fream_leng_gmii),
        .rdata_fifo_empty  (rs232_data_empty_gmii),
        .rdata_fifo_rd_en  (rs232_data_rd_en_gmii),
        .rdata_fifo_data   (rs232_data_in_gmii),
        .wirte_data_asyc   (wirte_data_gmii),
        .wirte_wen_asyc    (wirte_wen_gmii),
        .tx_finish_asyc    (tx_finish_gmii)
    );
    /*
      异步串口发送核心：sys_clk 接 rs232_clk_asyc（A1 统一 125M），
      uart_config 由软件按 125M/baud 换算直写（DEC-31）；
      send_byte_cnt 由本核心按写入发送缓存的有效字节累加（DEC-20/PRB-023）。
    */
    asy_uart_tx asy_uart_tx_inst(
        .uart_485_422_sel (uart_485_422_sel),
        .sys_clk          (rs232_clk_asyc),
        .sys_rst_n        (rs232_rst_n_asyc),
        .uart_config      (uart_config),
        .uart_mode        (32'd0),
        .tx_delay_time    (delay_time),
        .tx_wren          (wirte_wen_gmii),
        .tx_wrda          (wirte_data_gmii),
        .uart_tx          (tx_bit_out_gmii),
        .uart_tx_enable   (uart_tx_enable_gmii),
        .uart_rx_enable   (uart_rx_enable_gmii),
        .tx_finish_asyc   (tx_finish_gmii),
        .send_byte_cnt    (send_byte_cnt)
    );

    assign uart_tx        = tx_bit_out_gmii;
    assign uart_tx_enable = uart_tx_enable_gmii;
    assign uart_rx_enable = uart_rx_enable_gmii;
    assign uart_tx_clk_syc = 1'b0;   /* DEC-44：A1 固定异步模式，无同步发送时钟 */

endmodule
