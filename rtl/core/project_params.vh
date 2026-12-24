//=============================================================================
// 文件名    : project_params.vh
// 文件说明  : A1 网关全局参数集中定义，由 rtl/ 下各模块 include；
//             对应《需求手册》v3.4、《技术手册》v2.4 与《报文手册》v1.0
// 功能      : 统一通道数、缓存深度、内部位宽、时钟频率与寄存器基地址
// 创建日期  : 2026-12-24 18:40
// 最后修改  : 2026-12-24 18:40
// 语言      : Verilog-2005
// 版本      : v1.0
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 18:40  lindt  创建，按 DEC-01~DEC-43 固化参数口径
//=============================================================================

`ifndef GATEWAY_PROJECT_PARAMS_VH
`define GATEWAY_PROJECT_PARAMS_VH

// 通道数量：8 路 CAN/CANFD + 8 路异步串口，全局共 16 个逻辑端口。
localparam integer C_CAN_PORT   = 8;
localparam integer C_UART_PORT  = 8;
localparam integer C_PORT_TOTAL = C_CAN_PORT + C_UART_PORT;

// 内部数据格式：8bit 数据 + Sof/Eof/Valid，Req/Ack 握手（A1 附.5，DEC-42）。
localparam integer C_INTERNAL_DATA_WIDTH = 8;

// 缓存容量：各级统一 2048B，CAN 32bit 侧按 512×32bit 等价（DEC-13）。
localparam integer C_FIFO_DEPTH      = 2048;
localparam integer C_FIFO_ADDR_WIDTH = 11;
localparam integer C_CAN_FIFO_DEPTH  = 512;
localparam integer C_CAN_FIFO_AW     = 9;

// 串口单条数据上限 1440B，原稿 1460B 超出 MTU 已修订（DEC-12）。
localparam integer C_UART_MAX_FRAME  = 1440;

// 换算基准：串口与内部统一 125M（DEC-11）；配置总线 100M（DEC-36）。
// 115200bps 在 125M 下的分频值为 125000000/115200 = 1085。
localparam integer C_UART_CLK_MHZ    = 125;
localparam integer C_DEFAULT_BAUD_DIV = 1085;

// 软件配置总线基地址与窗口：绝对地址 = 0x4000_0000 + 偏移（DEC-41）。
localparam [31:0] C_AXI_BASE_ADDR     = 32'h4000_0000;
localparam [31:0] C_CAN_IP_WIN_BASE   = 32'h4000_4000; // 8 设备窗口起始绝对地址
localparam [31:0] C_CAN_IP_WIN_STRIDE = 32'h0000_4000; // 每设备 16KB
localparam [31:0] C_UART_IP_WIN_BASE  = 32'h4002_4000; // 8 串口窗口起始绝对地址
localparam [31:0] C_UART_IP_WIN_STRIDE = 32'h0000_1000; // 每设备 4KB

// 版本号固定 0xA1010101（DEC-21），软件读本机信息偏移 0x00 获得。
localparam [31:0] C_GATEWAY_VERSION = 32'hA101_0101;

// 网关全局模式：标准网关=1，中继回转=2，复位默认标准网关（DEC-19）。
localparam [1:0] C_MODE_STANDARD = 2'd1;
localparam [1:0] C_MODE_RELAY    = 2'd2;

`endif
