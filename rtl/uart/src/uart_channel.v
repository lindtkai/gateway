/*
=============================================================================
文件名    : uart_channel.v
文件说明  : A1 技术方案流程图单串口通道封装，串联 §3.14~§3.17 与数据填包头节点
功能      : 8 路串口数据通路复用单元：发送方向三级链 + 接收方向二级链 + 统计计数
创建日期  : 2026-12-25 10:00
最后修改  : 2026-12-25 10:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-25 10:00  lindt  按 A1 技术方案流程图新建，落实 DEC-11/12/13/14
                               DEC-20/32/37/43/45 与《报文手册》v1.0 口径
                               按 PRB-030 落地流程图，供 gateway_top 例化 8 份
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 本模块按 A1 §1.1 与 §1.2 流程图封装单路串口完整数据通路，便于顶层 8 次例化：
2. 发送方向（串口到以太网）：uart_rx（§3.14 串口数据接收）->
3. uart_rx_fmt_conv（§3.15 串口数据接收格式转换，打 PTP 时间戳）->
4. uart_payload_hdr（数据填包头，F2 + n + 长度）-> tx_internal_*（接 8 合 1）。
5. 接收方向（以太网到串口）：rx_internal_*（接 1 分 8）->
6. uart_tx_fmt_conv（§3.16 串口数据发送格式转换，去内部头与时间戳）->
7. uart_tx（§3.17 串口数据发送）-> uart_txd。
8. 所有内部格式总线均遵循 DEC-37 的 8bit 数据 + Sof/Eof/Valid + Req/Ack 背压；
9. 全链路工作时钟 125M（DEC-11），单条净荷 1~1440B、各级缓存 2048B、
10. 缓存满整帧丢弃（DEC-12/13/14）。
11. DEC-45 下 RS-422 固定全双工，RS-485 半双工自动方向，由 uart_485_422_sel 选择。
12. 统计输出包含接收/发送字节计数、发送方向格式转换与填包头丢包计数、
13. 接收方向格式转换丢包计数，供 reg_ctrl.v 的 CNT 事件接口汇总（DEC-20）。
=============================================================================
*/
module uart_channel #(
    parameter [31:0] C_INITIAL_CONFIG = 32'd1085,  // 默认 115200bps 波特率分频
    parameter integer C_SYNC_MODE     = 0          // 0=异步 1=同步模式预留（DEC-44）
)(
    input  wire        sys_clk,            // 125M 统一工作时钟
    input  wire        sys_rst_n,          // 低有效异步复位
    input  wire        uart_rxd,           // 物理串口接收引脚
    input  wire        uart_485_422_sel,   // 0=RS-422 全双工 1=RS-485 半双工
    input  wire [31:0] uart_config,        // 波特率与帧格式配置字
    input  wire [31:0] tx_delay_time,      // 发送帧间间隔配置
    input  wire [15:0] pack_len,           // 集合帧长阈值，默认 1400（DEC-33/46）
    input  wire [1:0]  uart_type,          // 物理类型：0=232 1=422 2=485（DEC-45）
    input  wire [15:0] channel_id,         // 本通道号，填入 2B 报文通道
    input  wire [63:0] ptp_ts,             // PTP 时间戳输入
    input  wire        ptp_ts_valid,       // PTP 时间戳有效
    input  wire        tx_internal_ready,  // A1 §3.4 8 合 1 模块就绪
    input  wire [7:0]  rx_internal_data,   // A1 §3.12 1 分 8 内部格式数据
    input  wire [2:0]  rx_internal_ctrl,   // 1 分 8 内部格式 {sof,eof,valid}
    output wire [7:0]  tx_internal_data,   // 发往 8 合 1 的内部格式数据
    output wire [2:0]  tx_internal_ctrl,   // 发往 8 合 1 的内部格式控制
    output wire        rx_internal_ready,  // 给 1 分 8 的帧边界背压
    output wire        uart_txd,           // 物理串口发送引脚
    output wire        uart_tx_enable,     // RS-485 发送方向使能
    output wire        uart_rx_enable,     // RS-485 接收方向使能
    output wire [31:0] receive_byte_cnt,   // 接收字节计数
    output wire [31:0] send_byte_cnt,      // 发送字节计数
    output wire [31:0] rx_fmt_drop_cnt,    // §3.15 整帧丢弃计数
    output wire [31:0] hdr_drop_cnt,       // 数据填包头整帧丢弃计数
    output wire [31:0] tx_fmt_drop_cnt,    // §3.16 整帧丢弃计数
    output wire [31:0] parity_err_cnt,     // 奇偶校验错误累计
    output wire [31:0] frame_err_cnt,      // 帧错误累计
    output wire [31:0] overrun_err_cnt,    // 溢出错误累计
    output wire [31:0] break_err_cnt       // Break 检测累计
    );

    /*
     发送方向链间握手连线：§3.14 -> §3.15 -> 数据填包头 -> 8 合 1；
     fmt_ready 由 §3.15 输出给 §3.14，hdr_ready 由填包头输出给 §3.15。
    */
    wire [7:0]  rx_to_pack_data;    // §3.14 输出到合包模块的字节流
    wire [2:0]  rx_to_pack_ctrl;    // §3.14 输出到合包模块的控制位
    wire        pack_ready;         // 合包模块就绪，背压 §3.14
    wire [7:0]  rx_to_fmt_data;     // 合包模块输出到 §3.15 的字节流
    wire [2:0]  rx_to_fmt_ctrl;     // 合包模块输出到 §3.15 的控制位
    wire        fmt_ready;          // §3.15 就绪，背压合包模块
    wire        uart_485_422_eff;   // 综合 0x54 兼容位与 cfg_uart_type 的 485 选择
    wire [7:0]  fmt_to_hdr_data;    // §3.15 输出到填包头的内部格式
    wire [2:0]  fmt_to_hdr_ctrl;    // §3.15 输出到填包头的控制位
    wire        hdr_ready;          // 数据填包头就绪，背压 §3.15
    wire        tx_byte_ready;      // §3.17 逐字节写缓存就绪
    wire        tx_in_ready;        // §3.17 帧边界就绪
    wire        tx_fmt_in_ready;    // §3.16 帧边界就绪
    wire [15:0] hdr_payload_len;    // 填包头输出的数据内容长度
    wire [31:0] hdr_pkt_cnt;        // 填包头成功帧计数，仅供内部留用
    wire [31:0] fmt_rx_frame_cnt;   // §3.15 成功帧计数，仅供内部留用
    wire [7:0]  tx_fmt_to_tx_data;  // §3.16 输出到 §3.17 的字节流
    wire [2:0]  tx_fmt_to_tx_ctrl;  // §3.16 输出到 §3.17 的控制位
    wire [15:0] tx_dst_channel;     // §3.16 解析的目的通道，供扩展校验
    wire [31:0] tx_fmt_byte_cnt;    // §3.16 净荷字节计数，供扩展统计
    wire [31:0] tx_fmt_frame_cnt;   // §3.16 成功帧计数，供扩展统计

    /*
     1 分 8 帧边界背压由 §3.16 与 §3.17 两级就绪信号逻辑与产生；
     §3.16 输出净荷时只受 §3.17 逐字节写缓存就绪信号门控。
    */
    assign rx_internal_ready = tx_in_ready && tx_fmt_in_ready;
    assign uart_485_422_eff = uart_485_422_sel || (uart_type == 2'd2);

    /*
     A1 §1.1 发送方向第一级：§3.14 串口数据接收（125M，接收字节统计）。
    */
    uart_rx #(
    .C_INITIAL_CONFIG (C_INITIAL_CONFIG),  // 默认波特率分频传递
    .C_SYNC_MODE      (C_SYNC_MODE)        // DEC-44 编译期同步/异步选择
    ) u_uart_rx (
    .sys_clk          (sys_clk),           // 125M 统一时钟
    .sys_rst_n        (sys_rst_n),         // 低有效复位
    .uart_rx          (uart_rxd),          // 物理接收引脚
    .uart_485_422_sel (uart_485_422_eff),  // 物理类型选择结果
    .uart_config      (uart_config),       // 波特率与帧格式配置
    .uart_mode        (32'd0),             // 老接口兼容位，本链路未使用
    .rx_delay_time    (32'd0),             // 断帧已改 3.5 字符自适应
    .out_ready        (pack_ready),        // 合包模块就绪背压
    .uart_data        (rx_to_pack_data),   // 输出原 IP 格式字节
    .uart_ctrl        (rx_to_pack_ctrl),   // 输出 sof/eof/valid
    .receive_byte_cnt (receive_byte_cnt),  // 接收字节统计输出
    .parity_err_cnt   (parity_err_cnt),    // 奇偶校验错误计数
    .frame_err_cnt    (frame_err_cnt),     // 帧错误计数
    .overrun_err_cnt  (overrun_err_cnt),   // 溢出错误计数
    .break_err_cnt    (break_err_cnt)      // Break 检测计数
    );

    /*
     A1 §1.1 合包节点：按 cfg_uart_pack_len 聚合连续串口字节流（DEC-46）。
    */
    uart_pack #(
    .C_SYNC_MODE   (C_SYNC_MODE)    // DEC-44 编译期选择
    ) u_uart_pack (
    .sys_clk       (sys_clk),          // 125M 统一时钟
    .sys_rst_n     (sys_rst_n),        // 低有效复位
    .uart_data_in  (rx_to_pack_data),  // §3.14 串口字节
    .uart_ctrl_in  (rx_to_pack_ctrl),  // §3.14 子帧边界
    .pack_len      (pack_len),         // 软件配置集合帧长
    .out_ready     (fmt_ready),        // §3.15 就绪背压
    .in_ready      (pack_ready),       // 帧边界就绪给 §3.14
    .uart_data_out (rx_to_fmt_data),   // 聚合后字节流
    .uart_ctrl_out (rx_to_fmt_ctrl),   // 聚合帧边界
    .pack_frame_cnt(),                 // 聚合帧计数观测留空
    .drop_cnt      ()                  // 溢出丢弃计数观测留空
    );

    /*
     A1 §1.1 发送方向第二级：§3.15 串口数据接收格式转换，打 PTP 时间戳。
    */
    uart_rx_fmt_conv u_uart_rx_fmt_conv (
    .sys_clk       (sys_clk),          // 125M 统一时钟
    .sys_rst_n     (sys_rst_n),        // 低有效复位
    .uart_data_in  (rx_to_fmt_data),   // §3.14 字节输入
    .uart_ctrl_in  (rx_to_fmt_ctrl),   // §3.14 控制输入
    .ptp_ts        (ptp_ts),           // PTP 时间戳输入
    .ptp_ts_valid  (ptp_ts_valid),     // PTP 时间戳有效
    .channel_id    (channel_id),       // 本通道号填入 2B 报文通道
    .out_ready     (hdr_ready),        // 填包头就绪背压
    .in_ready      (fmt_ready),        // 帧边界就绪给 §3.14
    .uart_data_out (fmt_to_hdr_data),  // 内部格式数据输出
    .uart_ctrl_out (fmt_to_hdr_ctrl),  // 内部格式控制输出
    .rx_byte_cnt   (),                 // 字节计数由 §3.14 统一统计
    .rx_drop_cnt   (rx_fmt_drop_cnt),  // 整帧丢弃计数输出
    .rx_frame_cnt  (fmt_rx_frame_cnt)  // 成功帧计数内部留用
    );

    /*
     A1 §1.1 发送方向第三级：数据填包头，输出 F2 头部供 8 合 1 汇聚。
    */
    uart_payload_hdr u_uart_payload_hdr (
    .sys_clk       (sys_clk),            // 125M 统一时钟
    .sys_rst_n     (sys_rst_n),          // 低有效复位
    .uart_data_in  (fmt_to_hdr_data),    // §3.15 内部格式输入
    .uart_ctrl_in  (fmt_to_hdr_ctrl),    // §3.15 控制输入
    .out_ready     (tx_internal_ready),  // 8 合 1 模块就绪
    .in_ready      (hdr_ready),          // 帧边界就绪给 §3.15
    .uart_data_out (tx_internal_data),   // 填包头后内部格式输出
    .uart_ctrl_out (tx_internal_ctrl),   // 填包头后控制输出
    .payload_len   (hdr_payload_len),    // 本帧数据内容长度
    .pkt_cnt       (hdr_pkt_cnt),        // 成功填包头帧计数
    .drop_cnt      (hdr_drop_cnt)        // 填包头丢包计数输出
    );

    /*
     A1 §1.2 接收方向第一级：§3.16 串口数据发送格式转换，剥离 14B 内部头。
    */
    uart_tx_fmt_conv u_uart_tx_fmt_conv (
    .sys_clk       (sys_clk),            // 125M 统一时钟
    .sys_rst_n     (sys_rst_n),          // 低有效复位
    .uart_data_in  (rx_internal_data),   // 1 分 8 内部格式输入
    .uart_ctrl_in  (rx_internal_ctrl),   // 1 分 8 控制输入
    .out_ready     (tx_byte_ready),      // §3.17 逐字节缓存就绪
    .in_ready      (tx_fmt_in_ready),    // 帧边界就绪给 1 分 8
    .uart_data_out (tx_fmt_to_tx_data),  // 净荷字节输出
    .uart_ctrl_out (tx_fmt_to_tx_ctrl),  // 净荷控制输出
    .dst_channel   (tx_dst_channel),     // 目的通道解析结果
    .rx_byte_cnt   (tx_fmt_byte_cnt),    // 净荷字节计数
    .rx_drop_cnt   (tx_fmt_drop_cnt),    // 整帧丢弃计数输出
    .rx_frame_cnt  (tx_fmt_frame_cnt)    // 成功帧计数
    );

    /*
     A1 §1.2 接收方向第二级：§3.17 串口数据发送（125M，发送字节统计）。
    */
    uart_tx #(
    .C_INITIAL_CONFIG (C_INITIAL_CONFIG),  // 默认波特率分频传递
    .C_SYNC_MODE      (C_SYNC_MODE)        // DEC-44 编译期同步/异步选择
    ) u_uart_tx (
    .sys_clk          (sys_clk),            // 125M 统一时钟
    .sys_rst_n        (sys_rst_n),          // 低有效复位
    .uart_data_in     (tx_fmt_to_tx_data),  // §3.16 净荷字节输入
    .uart_ctrl_in     (tx_fmt_to_tx_ctrl),  // §3.16 控制输入
    .uart_485_422_sel (uart_485_422_eff),   // 物理类型选择
    .uart_config      (uart_config),        // 波特率与帧格式配置
    .uart_mode        (32'd0),              // 老接口兼容位，本链路未使用
    .tx_delay_time    (tx_delay_time),      // 软件可配帧间隔
    .in_ready         (tx_in_ready),        // 帧边界就绪给 1 分 8 汇合
    .byte_ready       (tx_byte_ready),      // 逐字节就绪给 §3.16
    .uart_tx          (uart_txd),           // 物理发送引脚
    .uart_tx_enable   (uart_tx_enable),     // RS-485 发送方向使能
    .uart_rx_enable   (uart_rx_enable),     // RS-485 接收方向使能
    .send_byte_cnt    (send_byte_cnt)       // 发送字节统计输出
    );

endmodule