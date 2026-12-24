//=============================================================================
// 文件名    : uart_ch.v
// 文件说明  : A1 网关单路串口通道适配层，由 rtl/top/gateway_top.v 例化 8 次；
//             对应《技术手册》§3.15/§3.16/§3.17 与《需求手册》REQ-A1-02
// 功能      : 232/422/485 接口模式映射、2048B 整帧缓存与整帧丢包、
//             1440B 单帧上限、8bit 内部格式 Sof/Eof/Valid + Req/Ack 对接、
//             32 位读清零统计与错误分类
// 创建日期  : 2026-12-24 19:05
// 最后修改  : 2026-12-24 19:40
// 语言      : Verilog-2005
// 版本      : v1.2
// 作者      : lindt
//-----------------------------------------------------------------------------
// 修订记录
// v1.0  2026-12-24 19:05  lindt  创建，按 DEC-12/14/20/31/32/35/43 实现
// v1.1  2026-12-24 19:10  lindt  接收仲裁收敛为单一状态机，消除组合环与多驱动
// v1.2  2026-12-24 19:40  lindt  同步/异步选择改为编译期 parameter C_SYNC_MODE（DEC-44）
//=============================================================================

`include "../core/project_params.vh"

module uart_ch #(
    parameter integer C_CH_ID     = 0,  // 通道编号 0..7，仅用于顶层调试定位
    parameter integer C_SYNC_MODE = 0   // 串口模式：0=异步（A1 唯一要求），1=同步（协议未定）
)(
    input  wire            clk,             // 统一内部时钟 125M（DEC-11）
    input  wire            rst_n,           // 低有效复位
    // ---- 软件配置（ICB CFG 总线，由 reg_ctrl.v 在 125M 域保持）----
    input  wire [31:0]     cfg_uart_config, // 波特率分频与帧格式，同老源码位定义
    input  wire [31:0]     cfg_uart_mode,   // bit0=1 关闭通道
    input  wire [31:0]     cfg_tx_delay,    // 发送帧间最小空闲时间（DEC-32）
    input  wire [31:0]     cfg_rx_delay,    // 保留兼容端口，断帧已自适应
    input  wire [1:0]      cfg_iface_type,  // 0=RS232 1=RS485 2=RS422（用户表 +0x14）
    input  wire [1:0]      cfg_422_dir,     // 单通道 422 方向，DEC-43 不跨通道合并
    // ---- 物理串口引脚 ----
    input  wire            uart_rx,         // 外部 RX
    output wire            uart_tx,         // 外部 TX
    output wire            uart_tx_enable,  // 485/422 发送器使能
    output wire            uart_rx_enable,  // 485/422 接收器使能
    // ---- 上行 8bit 内部格式 -> §3.15 格式转换 ----
    output reg             rx_req,          // 请求下游接收本帧首字节
    input  wire            rx_ack,          // 下游确认接收
    output reg             rx_valid,        // 字节有效
    output reg             rx_sof,          // 帧首字节
    output reg             rx_eof,          // 帧尾字节
    output reg  [7:0]      rx_data,         // 输出字节
    // ---- 下行 8bit 内部格式 <- §3.16 发送格式转换 ----
    input  wire            tx_valid,        // 上游字节有效
    input  wire            tx_sof,          // 帧首字节
    input  wire            tx_eof,          // 帧尾字节
    input  wire [7:0]      tx_data,         // 输入字节
    output wire            tx_ack,          // 本通道可接收指示
    // ---- 统计计数（32 位读清零，DEC-20/35）----
    input  wire            stat_clr,        // 软件读清零脉冲
    output reg  [31:0]     stat_rx_frames,  // 成功上行帧数
    output reg  [31:0]     stat_rx_bytes,   // 成功上行字节数
    output reg  [31:0]     stat_tx_frames,  // 成功下行帧数
    output reg  [31:0]     stat_tx_bytes,   // 成功下行字节数
    output reg  [31:0]     stat_rx_drop,    // 整帧丢包数（DEC-14）
    output reg  [31:0]     stat_tx_drop,    // 发送缓存溢出丢帧数
    output reg  [31:0]     stat_parity_err, // 校验错误数
    output reg  [31:0]     stat_frame_err,  // 帧错误数
    output reg  [31:0]     stat_overflow    // 缓存溢出数
);

    // ---- 接口模式映射 ----
    // A1 §2 B 只要求「接收串口模式由寄存器配置」，且 DEC-43 明确删除旧架构
    // 「两个 485 合并成一个 422」的跨通道物理形态；因此本层只做单通道
    // 232/422/485 到老串口核心方向控制位的映射，不提供跨通道 TX/RX 交叉连接。
    // RS232 为全双工点对点，不需要 485 的 DE 提前建立与尾比特保持，
    // 故与 422 全双工共用 uart_485_422_sel=0、uart_422_dir=2'b00 的组合。
    // RS485 为半双工，方向由发送核心的状态机自动切换，RX 侧只读总线。
    // 这样 8 路通道共用同一份适配层代码，仅靠寄存器区分物理接口类型。

    // 用户寄存器表 +0x14 的三种类型映射到老源码的方向控制位，
    // RS232 全双工等效于 422 方向寄存器 00，无需 485 半双工翻转。
    wire uart_485_422_sel = (cfg_iface_type == 2'd1);  // RS485 半双工使能来自用户表类型寄存器
    wire [1:0] uart_422_dir = (cfg_iface_type == 2'd2) ? cfg_422_dir : 2'b00;  // 仅 RS422 使用方向寄存器，DEC-43 不跨通道合并

    // ---- 接收核心输出 ----
    wire [7:0]  core_rx_data;
    wire        core_rx_empty;
    wire        core_rx_rden;  // 接收核心字节 FIFO 读脉冲
    wire [10:0] core_rx_len;
    wire        core_rx_len_empty;
    wire        core_rx_len_rden;
    wire [31:0] core_rx_byte_cnt;
    wire        core_parity_err;
    wire        core_frame_err;
    wire        core_overflow;

    // ---- 发送核心输入 ----
    wire        core_tx_wren;  // 发送核心字节 FIFO 写脉冲
    wire [7:0]  core_tx_wrda;
    wire        core_tx_overflow;

    // ---- 上行 2048B 缓存 ----
    // A1 规定各级缓存统一 2048B（DEC-13），且串口单条数据上限 1440B（DEC-12），
    // 因此一帧最多占用 1440 个槽位，剩余 608B 可作为下一帧的预收余量。
    // 缓存指针宽度取 12 位（含最高回绕位），空/满由差值直接判断，
    // 不使用 almost_full 近似，从而保证「剩余空间 >= 帧长」的判据精确。
    // 读写指针均只在 125M 单时钟域推进，不存在跨时钟域亚稳态问题。
    // 把 core_rx_rden 排除在组合环之外：空/满先由指针决定，再反过来驱动读使能。

    // 空/满由读写指针差值直接给出，避免把 core_rx_rden 反向引入组合环。
    reg  [11:0] rx_buf_wr_ptr;    // 写指针，12 位含回绕位
    reg  [11:0] rx_buf_rd_ptr;    // 读指针
    reg  [10:0] rx_frame_remain;  // 当前输出帧剩余字节数
    reg         rx_frame_first;   // 当前输出帧尚未送出首字节
    reg  [10:0] rx_pending_len;   // 已取出的待处理帧长
    reg         rx_pending_valid; // 待处理帧长有效
    reg         rx_drop_frame;    // 当前帧超长或缓存不足，整帧丢弃
    reg  [10:0] rx_drop_remain;   // 还需从字节 FIFO 丢弃的字节数
    reg         rx_drop_start;    // 开始整帧丢弃单拍脉冲，用于计数
    wire [11:0] rx_buf_used       = rx_buf_wr_ptr - rx_buf_rd_ptr;  // 指针差值含回绕位，自然处理环形缓冲
    wire [11:0] rx_buf_free       = C_FIFO_DEPTH - rx_buf_used;  // 用于整帧容纳判据，DEC-14
    wire        rx_buf_full       = (rx_buf_used == C_FIFO_DEPTH);
    wire        rx_buf_empty      = (rx_buf_used == 0);
    wire        rx_buf_wr_allow   = core_rx_rden && !rx_drop_frame;  // 好帧且缓存未满才允许落盘
    wire        rx_buf_rd_allow   = (rx_out_state == ST_OUT) && rx_ack && !rx_buf_empty;  // 下游 Ack 且输出态才推进读指针

    // ---- 下行 2048B 缓存 ----
    // 上下行缓存完全独立，避免同时收发时某一方向把另一方向的槽位占满，
    // 这是 A1「8 路 CAN/CANFD 与 8 路串口并发收发」在单通道内的对应措施。
    // 下行按 8bit 字节流写入，发送核心按同样顺序逐字节取出并移位，
    // 中间不重新分帧，帧边界由上游 §3.16 的 Sof/Eof 最终落到 tx_eof 停止位与帧间隔。
    // 发送核心内部的 128 深度 FIFO 仅作速率匹配，本 2048B 缓存承担整帧保护。

    // 上行与下行各独立 2048B，避免双向并发时相互挤占导致整帧丢包。
    reg  [11:0] tx_buf_wr_ptr;  // 下行写指针，独立 2048B
    reg  [11:0] tx_buf_rd_ptr;  // 下行读指针，独立 2048B
    reg         tx_drop_frame;   // 当前下行帧因缓存不足被丢弃
    reg         tx_frame_active; // 当前下行帧已接收但尚未结束
    wire [11:0] tx_buf_used      = tx_buf_wr_ptr - tx_buf_rd_ptr;  // 下行占用深度
    wire [11:0] tx_buf_free      = C_FIFO_DEPTH - tx_buf_used;  // 帧起始时须 >= 1440B 才接纳
    wire        tx_buf_full      = (tx_buf_used == C_FIFO_DEPTH);
    wire        tx_buf_empty     = (tx_buf_used == 0);
    wire        tx_buf_rd_allow  = !tx_buf_empty;  // 缓存非空即向发送核心供数
    // 帧起始时预留单帧最大长度 1440B，保证整帧可完整落入缓存而不截断。
    wire        tx_frame_start   = tx_valid && tx_sof && !tx_frame_active;  // 仅在帧首且非帧中时触发空间判决
    wire        tx_no_room       = tx_frame_start && (tx_buf_free < C_UART_MAX_FRAME);  // 空间不足则整帧丢弃，DEC-14

    // ---- 上行输出状态机 ----
    // DEC-08 已校正 §3.7 的 Req/Ack 方向为「上游发 Req、下游回 Ack」，
    // 本通道沿用同一握手语义：先发 Req 申请输出整帧，收到 Ack 后逐字节送数。
    // 状态机把「帧长就绪」与「逐字节输出」解耦，避免帧长 FIFO 与字节 FIFO
    // 在下游背压期间出现一帧对多帧或一帧对零帧的错位。
    // 复位进入 ST_IDLE 并清零 rx_valid/sof/eof，保证上电无毛刺字节进入以太网。
    // 唯一驱动 rx_req/rx_valid/rx_data 的总是本状态机，消除多驱动竞争。

    // 单一状态机负责请求、应答与逐字节输出，避免多驱动与优先级歧义。
    localparam [1:0] ST_IDLE = 2'd0; // 等待一帧就绪
    localparam [1:0] ST_REQ  = 2'd1; // 已发请求，等待下游应答
    localparam [1:0] ST_OUT  = 2'd2; // 正在逐字节输出
    reg [1:0] rx_out_state;  // 单一状态机，消除多驱动

    // ---- 同步/异步串口编译期选择 ----
    // 老源码的 SYC_ASYNC_SW(0x04 bit0) 只是悬空寄存器开关：
    // axi_eth2uart_reg.v:651 输出的 syc_asyc_switch 接到 uart_rx_eth_tx.asy_asyc_switch
    // 与 eth_rx_uart_tx.sync_async_sw，但两处均从未读取，收发始终走异步核心；
    // clk_generator.v 生成的 clk_syc/clk_syc_phase 也没有接入任何采样逻辑。
    // 按 DEC-44 改为编译期 parameter C_SYNC_MODE，用 generate 在综合期裁掉
    // 未使用的分支，避免运行期切换带来的亚稳态与「假开关」问题。
    // A1 §2 B 只要求异步串口，故顶层统一实例化 C_SYNC_MODE=0。
    generate
        if (C_SYNC_MODE == 0) begin : GEN_ASYNC_UART

    // ---- 接收核心例化 ----
    // 按 DEC-43 优先复用规范化后的老串口接收状态机，而不是从零重写，
    // 既保留已验证的 bit 级采样与 3.5 字符自适应断帧，又满足工程规范门禁。
    // 两路 FIFO 的读时钟接本通道 125M，与内部统一时钟域一致（DEC-11），
    // 因此 async_fifo 在此实际上工作于同频同相状态，仍保留跨域能力以备扩展。
    // 新增的 parity/frame/overflow 输出直接送到本层统计计数，实现 DEC-35 错误分类。

    // 直接复用规范化后的老串口接收状态机，仓库外原件未修改（DEC-43）。
    uart_rx_core #(
        .C_DATA_FIFO_AW   (7),
        .C_LENGTH_FIFO_AW (6),
        .INITIAL_CONFIG   (C_DEFAULT_BAUD_DIV)
    ) u_uart_rx (
        .sys_clk          (clk),
        .rx_fifo_clk      (clk),
        .sys_rst_n        (rst_n),
        .uart_config      (cfg_uart_config),
        .uart_mode        (cfg_uart_mode),
        .uart_rx          (uart_rx),
        .rx_data_rden     (core_rx_rden),
        .rx_data_rdata    (core_rx_data),
        .rx_data_empty    (core_rx_empty),
        .rx_length_rden   (core_rx_len_rden),
        .rx_length_data   (core_rx_len),
        .rx_length_empty  (core_rx_len_empty),
        .receive_byte_cnt (core_rx_byte_cnt),
        .rx_delay_time    (cfg_rx_delay),
        .rx_parity_err    (core_parity_err),
        .rx_frame_err     (core_frame_err),
        .rx_overflow      (core_overflow)
    );

    // ---- 发送核心例化 ----
    // cfg_tx_delay 来自用户寄存器表串口通道「帧间隔(ns)」换算值（DEC-32），
    // 单位为 125M 时钟周期数，物理意义是两帧之间的最小空闲时间，
    // 不是 UART→以太网打包切分间隔，也不是 485 方向切换等待时间。
    // 485 方向选择由 cfg_iface_type=1 映射得到，422 方向由单通道 cfg_422_dir 提供。
    // 老源码默认分频 5208 属于 100M/115200 的历史值，此处统一按 125M/1085 复位（DEC-11）。

    // 帧间间隔由软件下发的 cfg_tx_delay 控制，满足 DEC-32 可配置要求。
    uart_tx_core #(
        .C_TX_FIFO_AW  (7),
        .INITIAL_SETUP (C_DEFAULT_BAUD_DIV)
    ) u_uart_tx (
        .sys_clk          (clk),
        .sys_rst_n        (rst_n),
        .uart_config      (cfg_uart_config),
        .uart_mode        (cfg_uart_mode),
        .tx_wren          (core_tx_wren),
        .tx_wrda          (core_tx_wrda),
        .tx_delay_time    (cfg_tx_delay),
        .uart_485_422_sel (uart_485_422_sel),
        .uart_422_dir     (uart_422_dir),
        .uart_tx_enable   (uart_tx_enable),
        .uart_rx_enable   (uart_rx_enable),
        .uart_tx          (uart_tx),
        .tx_finish_asyc   (),
        .send_byte_cnt    (),
        .tx_overflow      (core_tx_overflow)
    );

        end else begin : GEN_SYNC_UART_RESERVED
            // 同步串口的时钟源、帧头/帧尾字节定义未在 A1 与 DEC 中给出（P-10 不编造），
            // 因此不允许把异步路径误综合成同步路径；负位宽在编译期直接报错。
            wire [-1:0] sync_uart_protocol_not_defined;
            initial begin
                // 仿真期给出明确提示，避免只看到综合器的位宽报错难以定位。
                $display("ERROR: C_SYNC_MODE=1 同步串口协议未定义，禁止实例化（DEC-44）");
                $finish;
            end
        end
    endgenerate

    // ---- 接收字节 FIFO 读使能 ----
    // 好帧与丢弃帧共用同一个读端口，但条件互斥：丢弃帧只看字节 FIFO 非空，
    // 好帧还要看 2048B 上行缓存未满，避免把好帧写溢出。
    // 丢弃帧排空过程中不再读取帧长 FIFO，防止缓存不足时后续帧被连锁误判。
    // 该读使能由指针与计数器组合生成，不依赖自身输出，彻底消除组合反馈环。

    // 丢弃帧与好帧互斥读同一个字节 FIFO，保证帧边界不错位。
    assign core_rx_rden = rx_drop_frame ?  // 丢弃与好帧互斥读同一 FIFO
                          (!core_rx_empty && (rx_drop_remain > 11'd0)) :
                          (!core_rx_empty && !rx_buf_full);
    // 帧长 FIFO 仅在空闲且无待处理帧长时读取，保证长度与帧一一对应。
    assign core_rx_len_rden = !core_rx_len_empty && !rx_pending_valid &&  // 仅空闲态取下一帧长度，保证帧序
                              !rx_drop_frame && (rx_out_state == ST_IDLE);

    // ---- 帧长判决与整帧丢弃 ----
    // 收到帧长后先做两项检查：是否超过 1440B 协议上限（DEC-12），
    // 以及当前 2048B 缓存剩余空间是否足以容纳整帧（DEC-14）。
    // 任一不满足即进入整帧丢弃，rx_drop_start 单拍脉冲驱动丢包计数，
    // 随后按 rx_drop_remain 逐字节排空接收核心 FIFO，直到帧边界恢复对齐。
    // 仅当 rx_out_state 空闲时才读取下一帧长度，避免两帧长度同时挂起。
    // 该逻辑保证「宁可整帧丢包，也不向以太网输出半帧或拼接错帧」。

    // 帧长 >1440B 或剩余缓存不足时整帧丢弃，不向以太网输出半帧（DEC-12/14）。
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_pending_len   <= 11'd0;
            rx_pending_valid <= 1'b0;  // 下游确认后消费帧长
            rx_drop_frame    <= 1'b0;
            rx_drop_remain   <= 11'd0;
            rx_drop_start    <= 1'b0;
        end else begin
            rx_drop_start <= 1'b0;  // 默认单拍，仅判决失败时置位
            if (rx_drop_frame) begin
                // 丢弃帧逐字节排空接收核心 FIFO，排空后回到正常帧处理。
                if (core_rx_rden) begin
                    if (rx_drop_remain <= 11'd1) begin
                        rx_drop_frame  <= 1'b0;
                        rx_drop_remain <= 11'd0;
                    end else begin
                        rx_drop_remain <= rx_drop_remain - 1'b1;
                    end
                end
            end else if (core_rx_len_rden) begin
                rx_pending_len   <= core_rx_len;
                rx_pending_valid <= 1'b1;
                if ((core_rx_len > C_UART_MAX_FRAME) ||
                    (core_rx_len > rx_buf_free)) begin
                    rx_drop_frame  <= 1'b1;
                    rx_drop_remain <= core_rx_len;
                    rx_drop_start  <= 1'b1;
                end
            end else if ((rx_out_state == ST_REQ) && rx_ack) begin
                // 下游确认后消费该帧长，进入逐字节输出。
                rx_pending_valid <= 1'b0;
            end
        end
    end

    // ---- 上行缓存存储体与输出状态机 ----
    // 写指针在好帧字节到达时推进；读指针在下游 Ack 且缓存非空时推进。
    // ST_REQ 期间若下游持续不回 Ack，输出保持请求状态并施加自然背压，
    // 上游缓存满后接收核心停止读字节 FIFO，最终通过 485/串口线形成流控。
    // rx_sof 在首字节拉高、rx_eof 在剩余字节数为 1 时拉高，
    // 使下游 §3.15 可以直接按 Sof/Eof 还原帧边界而无需再解析长度字段。
    // 输出寄存器在每拍先默认清零 rx_valid，防止状态跳转后残留有效脏字节。

    // 双端口寄存器阵列，读写同属 125M 域，避免跨时钟域指针同步开销。
    reg [7:0] rx_buf_mem [0:C_FIFO_DEPTH-1];
    reg [7:0] tx_buf_mem [0:C_FIFO_DEPTH-1];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_buf_wr_ptr    <= 12'd0;
            rx_buf_rd_ptr    <= 12'd0;
            rx_out_state     <= ST_IDLE;
            rx_req           <= 1'b0;
            rx_valid         <= 1'b0;
            rx_sof           <= 1'b0;
            rx_eof           <= 1'b0;
            rx_data          <= 8'd0;
            rx_frame_first   <= 1'b0;
            rx_frame_remain  <= 11'd0;
        end else begin
            // 写端口：仅好帧写入缓存，丢弃帧仅排空不落盘。
            if (rx_buf_wr_allow) begin
                rx_buf_mem[rx_buf_wr_ptr[C_FIFO_ADDR_WIDTH-1:0]] <= core_rx_data;
                rx_buf_wr_ptr <= rx_buf_wr_ptr + 1'b1;
            end
            // 读端口与 Req/Ack 握手：DEC-08 规定上游发 Req、下游回 Ack。
            rx_valid <= 1'b0;  // 默认无效，防止状态跳转残留脏数据
            case (rx_out_state)
                ST_IDLE: begin
                    rx_req <= 1'b0;
                    if (rx_pending_valid && !rx_drop_frame) begin
                        rx_req       <= 1'b1;
                        rx_out_state <= ST_REQ;
                    end
                end
                ST_REQ: begin
                    if (rx_ack) begin
                        rx_req          <= 1'b0;
                        rx_frame_first  <= 1'b1;  // 首字节标记，用于生成 Sof
                        rx_frame_remain <= rx_pending_len;  // 按帧长计数逐字节输出
                        rx_out_state    <= ST_OUT;
                    end
                end
                ST_OUT: begin
                    if (rx_buf_rd_allow) begin
                        rx_valid        <= 1'b1;
                        rx_data         <= rx_buf_mem[rx_buf_rd_ptr[C_FIFO_ADDR_WIDTH-1:0]];
                        rx_sof          <= rx_frame_first;
                        rx_eof          <= (rx_frame_remain == 11'd1);  // 末字节标记，用于生成 Eof
                        rx_frame_first  <= 1'b0;
                        rx_frame_remain <= rx_frame_remain - 1'b1;
                        rx_buf_rd_ptr   <= rx_buf_rd_ptr + 1'b1;
                        if (rx_frame_remain == 11'd1) rx_out_state <= ST_IDLE;
                    end
                end
                default: begin
                    rx_req       <= 1'b0;
                    rx_valid     <= 1'b0;
                    rx_out_state <= ST_IDLE;
                end
            endcase
        end
    end

    // ---- 下行缓存读写 ----
    // 下行帧起始时检查剩余空间不小于 1440B，不足则置 tx_drop_frame 并等待 tx_eof；
    // 这样丢弃同样以「整帧」为单位，不会把半帧发到串口线上造成对端粘包。
    // tx_frame_active 记录当前帧是否已开始但未结束，避免帧中间重复触发空间检查。
    // 发送侧读指针在缓存非空时连续推进，由发送核心的 128 深度 FIFO 吸收速率差。
    // tx_ack 为组合指示，上游据此施加背压，与 A1 附.5 的 Req/Ack 链路一致。

    // 只在缓存有 1440B 以上余量时接纳新帧，否则置丢弃标志直到 tx_eof。
    assign tx_ack = !tx_buf_full && !tx_drop_frame;  // 组合背压，上游据此暂停写入

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_buf_wr_ptr   <= 12'd0;
            tx_drop_frame   <= 1'b0;
            tx_frame_active <= 1'b0;
        end else if (tx_drop_frame) begin
            if (tx_valid && tx_eof) tx_drop_frame <= 1'b0;
        end else if (tx_no_room) begin
            tx_drop_frame <= 1'b1;
        end else if (tx_valid && tx_ack) begin
            tx_buf_mem[tx_buf_wr_ptr[C_FIFO_ADDR_WIDTH-1:0]] <= tx_data;
            tx_buf_wr_ptr <= tx_buf_wr_ptr + 1'b1;
            if (tx_sof) tx_frame_active <= 1'b1;
            if (tx_eof) tx_frame_active <= 1'b0;
        end
    end

    assign core_tx_wren = tx_buf_rd_allow;  // 发送核心按字节消费缓存
    assign core_tx_wrda = tx_buf_mem[tx_buf_rd_ptr[C_FIFO_ADDR_WIDTH-1:0]];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) tx_buf_rd_ptr <= 12'd0;
        else if (tx_buf_rd_allow) tx_buf_rd_ptr <= tx_buf_rd_ptr + 1'b1;
    end

    // ---- 32 位读清零统计 ----
    // DEC-20/35 要求端口帧数、字节数、丢包与错误分类统一 32 位、软件读清零、
    // 溢出自然回绕；本层把统计直接落在 125M 域，避免跨时钟域同步计数器。
    // 上行帧/字节在真正送出缓存且下游 Ack 后累加，反映已交付给网关的数据量；
    // 下行帧/字节在写入缓存时累加，反映已交给物理串口的数据量。
    // 校验错、帧错与溢出分别计数，使软件可区分线路质量与缓存背压两类问题。
    // 所有统计共用 stat_clr 一次清零，保证软件读快照时各字段口径一致。
    // 计数器不设饱和上限：长时间运行达到 2^32-1 后自然回绕，
    // 避免为防饱和而额外增加比较器与停止计数开销（DEC-20）。
    // 软件读清零脉冲由 reg_ctrl.v 在 AXI 读响应拍产生，
    // 与 125M 时钟同步，故无需跨时钟域同步计数器当前值。
    // 各统计位在 stat_clr 时同拍清零，使软件一次读回的快照口径一致。

    // 统计与错误分类按 DEC-20/35 落位用户寄存器表，软件读后清零。
    // 计数器不设饱和上限：长时间运行达到 2^32-1 后自然回绕，
    // 避免为防饱和而额外增加比较器与停止计数的逻辑资源。
    // 软件读清零脉冲由 reg_ctrl.v 在 AXI 读响应拍产生，
    // 与 125M 时钟同步，故无需跨时钟域同步计数器当前值。
    wire inc_rx_drop  = rx_drop_start;  // 丢包计数取判决单拍脉冲
    wire inc_tx_drop  = tx_no_room;
    wire inc_tx_frame = tx_valid && tx_ack && tx_eof;  // tx_eof 且被接纳才算一帧
    wire inc_tx_byte  = tx_valid && tx_ack;
    wire inc_rx_frame = (rx_out_state == ST_OUT) && rx_buf_rd_allow && rx_eof;  // 下游 Ack 且本帧末字节才算交付
    wire inc_rx_byte  = (rx_out_state == ST_OUT) && rx_buf_rd_allow;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stat_rx_frames  <= 32'd0;
            stat_rx_bytes   <= 32'd0;
            stat_tx_frames  <= 32'd0;
            stat_tx_bytes   <= 32'd0;
            stat_rx_drop    <= 32'd0;
            stat_tx_drop    <= 32'd0;
            stat_parity_err <= 32'd0;
            stat_frame_err  <= 32'd0;
            stat_overflow   <= 32'd0;
        end else if (stat_clr) begin
            stat_rx_frames  <= 32'd0;
            stat_rx_bytes   <= 32'd0;
            stat_tx_frames  <= 32'd0;
            stat_tx_bytes   <= 32'd0;
            stat_rx_drop    <= 32'd0;
            stat_tx_drop    <= 32'd0;
            stat_parity_err <= 32'd0;
            stat_frame_err  <= 32'd0;
            stat_overflow   <= 32'd0;
        end else begin
            if (inc_rx_frame)    stat_rx_frames  <= stat_rx_frames + 1'b1;
            if (inc_rx_byte)     stat_rx_bytes   <= stat_rx_bytes + 1'b1;
            if (inc_tx_frame)    stat_tx_frames  <= stat_tx_frames + 1'b1;
            if (inc_tx_byte)     stat_tx_bytes   <= stat_tx_bytes + 1'b1;
            if (inc_rx_drop)     stat_rx_drop    <= stat_rx_drop + 1'b1;
            if (inc_tx_drop)     stat_tx_drop    <= stat_tx_drop + 1'b1;
            if (core_parity_err) stat_parity_err <= stat_parity_err + 1'b1;  // 线路干扰类错误，DEC-35
            if (core_frame_err)  stat_frame_err  <= stat_frame_err + 1'b1;  // 波特率或帧同步类错误，DEC-35
            if (core_overflow || core_tx_overflow)  // 缓存溢出类错误，DEC-35
                                 stat_overflow <= stat_overflow + 1'b1;
        end
    end

endmodule
