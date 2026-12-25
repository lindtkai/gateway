`timescale 1ns / 1ps

/*
=============================================================================
文件名    : reg_ctrl.v
文件说明  : A1 网关寄存器控制模块，由 rtl/top/gateway_top.v 例化；
            对应《寄存器手册》v5.0 §一~§九、A1 §3.18（DEC-20/35/36/37/40/41）
功能      : AXI4-Lite 100M 软件接口、用户拟定寄存器表全地址译码、32 位读清零统计、
            AXI 100M 与内部 125M 间 CDC 及 ICB 四类配置分发接口
创建日期  : 2026-12-24 21:30
最后修改  : 2026-12-25 22:15
语言      : Verilog-2005
版本      : v1.2
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 21:30  lindt  创建，按《寄存器手册》v5.0 实现本机信息、
                              128 项转发表、16 行中继表、8 路 CAN/UART 通道表、
                              统计计数与错误分类，以及 ICB 分发接口
v1.1  2026-12-25 16:10  lindt  PRB-035 改为共享单套 32bit 绝对地址 AXI 总线，
                                新增 s_axi_sel 片选门控，内部取低 13 位译码
v1.2  2026-12-25 22:15  lindt  PRB-039 新增 0x1C/0x20 编译期端口数只读能力寄存器
                                （C_CAN_PORT/C_UART_PORT），125M→100M 应答 CDC
                                改为翻转位沿检测，消除快时钟单拍脉冲漏采
=============================================================================
*/
/*
【模块设计说明】
1. 地址口径（PRB-035）：本模块与 UART IP 窗口从机共享单套 32bit 绝对地址
    AXI 总线，由 s_axi_sel=1 片选；内部取绝对地址低 13 位作为用户表窗口
    （0x4000_0000~0x4000_11FF）内偏移，逐地址对应《寄存器手册》v5.0 §二~§六、§八：
   0x0000~0x005C 本机信息与 12 个全局逻辑计数（§二、§八.1）；
   0x0100~0x013C 标准网关模式转发表（表项编号 + 128 项字段，§三）；
   0x0150~0x018C 中继转发表 16 行 8bit 目的掩码（§四）；
   0x0200+n*0x100 每 CAN 通道配置/错误分类/统计计数（§五、§八.2、§八.3）；
   0x0A00+n*0x100 每 UART 通道配置/错误分类/统计计数（§六、§八.2、§八.3）。
   窗口内未列地址返回 SLVERR (2'b10)，符合《寄存器手册》§九。
2. 寄存器文件与时钟域：所有配置与统计寄存器集中在 clk_core（125M）域，
   AXI 前端在 s_axi_aclk（100M）域，通过单拍请求脉冲 + 应答脉冲双向双寄存器
   同步与数据保持实现 CDC。100M 慢于 125M，单拍请求脉冲宽度大于核心时钟周期，
   且请求串行（等应答后才发下一笔），数据总线在握手期间保持稳定，无多信号偏斜。
3. 统计计数器：全部 32 位、读时自动清零、溢出回绕（DEC-20）。读清零在 125M 域
   与读写译码同拍完成，若同一拍有 CNT 事件则读清零优先，事件增量由下一拍累加。
4. 转发表配置流程（§三）：先写表项编号 0x0100（0~127），配置完该表项全部字段后
   最后写表项有效使能 0x0134；配置过程中表项编号不可切换，由软件保证。
5. ICB 分发（§九）：CFG 为各通道配置向量总线，RLY 为 16 行中继掩码总线，
   TBL 为 128 项转发表查表请求/响应接口，CNT 为统计事件汇总输入。
   CAN IP 窗口及 UART IP 老源码兼容窗口由顶层解码器与 rtl/uart/src/uart_ip_reg_array.v 处理，
   本模块不代理写 IP 寄存器（DEC-31/39/40）。
*/
module reg_ctrl #(
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter integer C_S_AXI_ADDR_WIDTH = 32,
    parameter integer C_CAN_PORT = 8,
    parameter integer C_UART_PORT = 8,
    parameter integer C_FWD_ENTRY = 128
    )(
    input  wire                          s_axi_aclk,     // AXI 配置时钟 100M（DEC-36）
    input  wire                          s_axi_aresetn,  // AXI 域低有效复位
    input  wire  [1:0]                   s_axi_sel,      // 高位片选，1=用户表才响应
    input  wire                          clk_core,       // 内部统一时钟 125M（DEC-11）
    input  wire                          rst_core_n,     // 核心域低有效复位
    /*
    主设备写通道：AW 与 W 同拍握手，地址与数据锁存后发起一次核心域访问。
    */
    input  wire  [C_S_AXI_ADDR_WIDTH-1:0] s_axi_awaddr,     // 32bit 绝对字节地址
    input  wire  [2:0]                   s_axi_awprot,      // AXI 写保护属性，透传
    input  wire                          s_axi_awvalid,     // 写地址有效
    output wire                          s_axi_awready,     // 写地址就绪
    input  wire  [C_S_AXI_DATA_WIDTH-1:0] s_axi_wdata,      // 32bit 写数据
    input  wire  [(C_S_AXI_DATA_WIDTH/8)-1:0] s_axi_wstrb,  // 4bit 字节选通
    input  wire                          s_axi_wvalid,      // 写数据有效
    output wire                          s_axi_wready,      // 写数据就绪
    output wire  [1:0]                   s_axi_bresp,       // 写响应，OKAY/SLVERR
    output wire                          s_axi_bvalid,      // 写响应有效
    input  wire                          s_axi_bready,      // 主机写响应就绪
    /*
    主设备读通道：AR 握手后锁存地址，核心域返回快照与错误标志后给出 R 通道响应。
    */
    input  wire  [C_S_AXI_ADDR_WIDTH-1:0] s_axi_araddr,  // 32bit 绝对字节地址
    input  wire  [2:0]                   s_axi_arprot,   // AXI 读保护属性，透传
    input  wire                          s_axi_arvalid,  // 读地址有效
    output wire                          s_axi_arready,  // 读地址就绪
    output wire  [C_S_AXI_DATA_WIDTH-1:0] s_axi_rdata,   // 32bit 读数据
    output wire  [1:0]                   s_axi_rresp,    // 读响应，OKAY/SLVERR
    output wire                          s_axi_rvalid,   // 读数据有效
    input  wire                          s_axi_rready,   // 主机读数据就绪
    /*
    ICB CFG 接口（125M）：标准网关/中继回转全局互斥模式 1=标准、2=中继（DEC-19）。
    */
    output wire  [1:0]                   cfg_gateway_mode,     // 1=标准网关 2=中继（DEC-19）
    output wire  [47:0]                  cfg_local_mac,        // 本机 48bit MAC（§二）
    output wire  [31:0]                  cfg_local_ip,         // 全局单一源 IP（DEC-30）
    output wire  [15:0]                  cfg_can_bcast_port,   // CAN 广播 Dport（DEC-05）
    output wire  [15:0]                  cfg_uart_bcast_port,  // 串口广播 Dport（DEC-05）
    output wire  [C_CAN_PORT*16-1:0]     cfg_can_src_port,     // 8 路 CAN 源端口号打包
    output wire  [C_CAN_PORT*2-1:0]      cfg_can_match_mode,   // 8 路 CAN 匹配模式打包
    output wire  [C_CAN_PORT*16-1:0]     cfg_can_pack_len,     // 8 路 CAN 集合帧长打包
    output wire  [C_CAN_PORT*32-1:0]     cfg_can_timeout,      // 8 路 CAN 超时时间打包
    output wire  [C_UART_PORT*16-1:0]    cfg_uart_src_port,    // 8 路串口源端口号打包
    output wire  [C_UART_PORT*2-1:0]     cfg_uart_match_mode,  // 8 路串口匹配模式打包
    output wire  [C_UART_PORT*16-1:0]    cfg_uart_pack_len,    // 8 路串口集合帧长打包
    output wire  [C_UART_PORT*2-1:0]     cfg_uart_work_mode,   // 8 路串口工作模式打包
    output wire  [C_UART_PORT*2-1:0]     cfg_uart_type,        // 8 路串口物理类型打包
    output wire  [C_UART_PORT*24-1:0]    cfg_uart_baud_div,    // 8 路串口波特率分频打包
    output wire  [C_UART_PORT*32-1:0]    cfg_uart_frame_gap,   // 8 路串口帧间隔打包
    /*
    ICB TBL 接口（125M）：数据通路按源端口×8+目的序号发起查表，返回 151bit 表项内容。
    */
    input  wire                          tbl_req_valid,  // 查表请求有效，125M
    input  wire  [6:0]                   tbl_req_index,  // 表项编号 0..127
    output wire  [150:0]                 tbl_rsp_data,   // 151bit 表项内容快照
    /*
    ICB RLY 接口（125M）：CAN 8 行 + UART 8 行目的掩码，bit i=1 表示转发到 i+1 号口。
    */
    output wire  [16*8-1:0]              rly_mask, // 16 行 8bit 中继目的掩码
    /*
    ICB CNT 接口（125M）：全局与每通道统计事件汇总，value 为帧数或字节数增量。
    */
    input  wire                          cnt_event_valid,   // 统计事件单拍有效
    input  wire  [4:0]                   cnt_event_target,  // 0..7=CAN 8..15=串口 16=全局
    input  wire  [3:0]                   cnt_event_id,      // 统计计数器编号 0..11
    input  wire  [31:0]                  cnt_event_value
    );

    //-------------------------------------------------------------------------
    // 1. 常量、地址索引与状态编码
    //-------------------------------------------------------------------------
    localparam [31:0] C_GATEWAY_VERSION = 32'hA101_0101;  // A1 版本号（DEC-21）
    localparam [1:0]  C_MODE_STANDARD   = 2'd1;           // 标准网关模式默认值

    localparam integer C_IDX_MODE       = 0;    // 0x004 网关模式
    localparam integer C_IDX_MAC_HI     = 1;    // 0x008 本机 MAC 高 16 位
    localparam integer C_IDX_MAC_LO     = 2;    // 0x00c 本机 MAC 低 32 位
    localparam integer C_IDX_LOCAL_IP   = 3;    // 0x010 本机 IP 地址
    localparam integer C_IDX_CAN_BCAST  = 4;    // 0x014 CAN 广播端口号
    localparam integer C_IDX_UART_BCAST = 5;    // 0x018 串口广播端口号
    localparam integer C_IDX_GCNT_BASE  = 6;    // 0x030 全局 12 项逻辑计数
    localparam integer C_IDX_RLY_BASE   = 18;   // 0x150 中继 16 行掩码
    localparam integer C_IDX_FWD_SEL    = 34;   // 0x100 转发表项编号
    localparam integer C_IDX_FWD_RSV    = 35;   // 0x138 转发表保留 2 字
    localparam integer C_IDX_CAN_BASE   = 37;   // 0x200 起 8 路 CAN 通道表
    localparam integer C_IDX_UART_BASE  = 181;  // 0xa00 起 8 路串口通道表
    localparam integer C_REG_FILE_DEPTH = 341;  // 扁平寄存器文件总深度

    localparam [2:0] AXI_REG_STATE_IDLE         = 3'd0;  // AXI 前端空闲态
    localparam [2:0] AXI_REG_STATE_WRITE_WAIT   = 3'd1;  // 等待核心域写应答
    localparam [2:0] AXI_REG_STATE_WRITE_BVALID = 3'd2;  // 等待主机写响应握手
    localparam [2:0] AXI_REG_STATE_READ_WAIT    = 3'd3;  // 等待核心域读应答
    localparam [2:0] AXI_REG_STATE_READ_RVALID  = 3'd4;  // 等待主机读数据握手

    //-------------------------------------------------------------------------
    // 2. 寄存器文件与 CDC 同步信号
    //-------------------------------------------------------------------------
    /*
    扁平寄存器文件集中放置全部用户表配置与统计寄存器；128 项转发表的 13 个字段
    另以独立数组存放，避免二维非打包数组（Verilog-2005 不支持）。
    */
    reg  [31:0] reg_file [0:C_REG_FILE_DEPTH-1];   // 扁平寄存器文件，125M 域
    reg  [31:0] tbl_dst_mac_hi [0:C_FWD_ENTRY-1];  // 128 项目的 MAC 高 16 位
    reg  [31:0] tbl_dst_mac_lo [0:C_FWD_ENTRY-1];  // 128 项目的 MAC 低 32 位
    reg  [31:0] tbl_dst_ip     [0:C_FWD_ENTRY-1];  // 128 项目 IP 地址
    reg  [31:0] tbl_dst_port   [0:C_FWD_ENTRY-1];  // 128 项目 UDP 端口号
    reg  [31:0] tbl_dst_ch     [0:C_FWD_ENTRY-1];  // 128 项目标通道号
    reg  [31:0] tbl_pri_en     [0:C_FWD_ENTRY-1];  // 128 项优先级使能（DEC-40）
    reg  [31:0] tbl_pri_mode   [0:C_FWD_ENTRY-1];  // 128 项优先级模式 1=dscp 2=vlan
    reg  [31:0] tbl_dscp       [0:C_FWD_ENTRY-1];  // 128 项 DSCP 优先级 0..7
    reg  [31:0] tbl_vlan_id    [0:C_FWD_ENTRY-1];  // 128 项 VLAN ID 12bit
    reg  [31:0] tbl_tpid       [0:C_FWD_ENTRY-1];  // 128 项 TPID，复位 0x8100
    reg  [31:0] tbl_pcp        [0:C_FWD_ENTRY-1];  // 128 项 VLAN PCP 3bit
    reg  [31:0] tbl_dei        [0:C_FWD_ENTRY-1];  // 128 项 VLAN DEI 1bit
    reg  [31:0] tbl_valid      [0:C_FWD_ENTRY-1];  // 128 项表项有效使能

    reg  [2:0]  axi_state;      // AXI 前端状态寄存器，100M
    reg  [12:0] axi_req_addr;   // 100M 保持的窗口内地址
    reg         axi_req_rw;     // 1=写 0=读，100M 保持
    reg  [31:0] axi_req_wdata;  // 100M 保持的写数据
    reg  [3:0]  axi_req_wstrb;  // 100M 保持的字节选通
    reg         axi_req_pulse;  // 100M 单拍请求脉冲
    reg  [31:0] axi_rdata_reg;  // 100M 锁存的读数据快照
    reg         axi_rerr_reg;   // 100M 锁存的读错误标志
    reg  [1:0]  axi_bresp_reg;  // 100M 锁存的写响应

    reg         req_meta;         // 请求同步第一拍，125M
    reg         req_sync;         // 请求同步第二拍，125M
    reg         resp_tog_core;    // 125M 应答翻转位，每次请求翻转一次
    reg         resp_tog_meta;    // 应答翻转位同步第一拍，100M
    reg         resp_tog_sync;    // 应答翻转位同步第二拍，100M
    reg         resp_tog_d;       // 应答翻转位延迟拍，100M
    wire        resp_sync;        // 100M 单拍应答脉冲，翻转沿检测
    reg  [31:0] resp_data_reg;    // 125M 保持的读数据快照
    reg         resp_err_reg;     // 125M 保持的错误标志

    reg  [15:0] flat_idx;         // 扁平寄存器文件写/读索引
    reg         addr_valid;       // 当前偏移是否属于已定义地址
    reg         addr_readonly;    // 只读寄存器写访问标志
    reg         addr_read_clear;  // 统计计数读清零标志
    reg  [7:0]  tbl_field_sel;    // 转发表字段序号 1..13
    reg  [7:0]  ch_offset;        // 通道内字节偏移 0x00..0x4C
    reg  [2:0]  ch_index;         // 通道序号 0..7
    wire  [6:0]  fwd_idx;         // 当前表项编号 0..127
    wire  [4:0]  uart_ch;         // 串口通道号 0..7
    wire  [15:0] can_cnt_idx;     // CAN 通道统计计数索引
    wire  [15:0] uart_cnt_idx;    // 串口通道统计计数索引
    wire  [15:0] uart_err_idx;    // 串口通道错误分类索引
    integer     init_i;
    integer     byte_index;

    //-------------------------------------------------------------------------
    // 3. AXI4-Lite 100M 前端状态机
    //-------------------------------------------------------------------------
    /*
    IDLE 拍完成地址/数据握手并锁存请求，WRITE_WAIT/READ_WAIT 等待核心域应答脉冲，
    BVALID/RVALID 拍等待主机 ready；单拍事务串行执行，无 outstanding 写或读。
    */
    /*
        PRB-035 单总线片选门控：仅当解码器高位片选 s_axi_sel=1 时本从机驱动
        握手与响应信号，其余片选下全部输出 0，避免与 UART IP 窗口从机多驱动。
    */
    wire sel_user = (s_axi_sel == 2'd1);  // 本从机被片选

    assign s_axi_awready = sel_user && (axi_state == AXI_REG_STATE_IDLE) &&
                            s_axi_awvalid && s_axi_wvalid;
    assign s_axi_wready  = s_axi_awready;
    assign s_axi_arready = sel_user && (axi_state == AXI_REG_STATE_IDLE) && s_axi_arvalid;
    assign s_axi_bvalid  = sel_user && (axi_state == AXI_REG_STATE_WRITE_BVALID);
    assign s_axi_bresp   = sel_user ? axi_bresp_reg : 2'b00;
    assign s_axi_rvalid  = sel_user && (axi_state == AXI_REG_STATE_READ_RVALID);
    assign s_axi_rdata   = sel_user ? axi_rdata_reg : 32'd0;
    assign s_axi_rresp   = sel_user && axi_rerr_reg ? 2'b10 : 2'b00;

    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            axi_state      <= AXI_REG_STATE_IDLE;
            axi_req_addr   <= 13'd0;
            axi_req_rw     <= 1'b0;
            axi_req_wdata  <= 32'd0;
            axi_req_wstrb  <= 4'h0;
            axi_req_pulse  <= 1'b0;
            axi_rdata_reg  <= 32'd0;
            axi_rerr_reg   <= 1'b0;
            axi_bresp_reg  <= 2'b00;
        end else begin
            axi_req_pulse <= 1'b0; // 请求脉冲仅单拍有效
            case (axi_state)
                AXI_REG_STATE_IDLE: begin
                    if (s_axi_awvalid && s_axi_wvalid) begin
                        axi_req_addr  <= s_axi_awaddr[12:0];
                        axi_req_wdata <= s_axi_wdata;
                        axi_req_wstrb <= s_axi_wstrb;
                        axi_req_rw    <= 1'b1;
                        axi_req_pulse <= 1'b1;
                        axi_state     <= AXI_REG_STATE_WRITE_WAIT;
                    end else if (s_axi_arvalid) begin
                        axi_req_addr  <= s_axi_araddr[12:0];
                        axi_req_rw    <= 1'b0;
                        axi_req_pulse <= 1'b1;
                        axi_state     <= AXI_REG_STATE_READ_WAIT;
                    end
                end
                AXI_REG_STATE_WRITE_WAIT: begin
                    if (resp_sync) begin
                        axi_bresp_reg <= resp_err_reg ? 2'b10 : 2'b00;
                        axi_state     <= AXI_REG_STATE_WRITE_BVALID;
                    end
                end
                AXI_REG_STATE_WRITE_BVALID: begin
                    if (s_axi_bready) begin
                        axi_state <= AXI_REG_STATE_IDLE;
                    end
                end
                AXI_REG_STATE_READ_WAIT: begin
                    if (resp_sync) begin
                        axi_rdata_reg <= resp_data_reg;
                        axi_rerr_reg  <= resp_err_reg;
                        axi_state     <= AXI_REG_STATE_READ_RVALID;
                    end
                end
                AXI_REG_STATE_READ_RVALID: begin
                    if (s_axi_rready) begin
                        axi_state <= AXI_REG_STATE_IDLE;
                    end
                end
                default: begin
                    axi_state <= AXI_REG_STATE_IDLE;
                end
            endcase
        end
    end

    //-------------------------------------------------------------------------
    // 4. AXI 100M 与核心 125M 间 CDC（双寄存器同步 + 握手）
    //-------------------------------------------------------------------------
    /*
    请求脉冲由 100M 打两拍进入 125M；核心域每次执行翻转一次 resp_tog_core，
    翻转位经两拍同步到 100M 后做沿检测生成单拍 resp_sync。
    125M 快于 100M，核心域单拍脉冲可能被 100M 漏采，故采用翻转位 CDC，
    保证每笔请求恰得一个应答脉冲（PRB-039）。地址/数据在请求发出至应答返回
    期间由 100M 保持，响应数据在下一笔请求到达前由 125M 保持。
    */
    always @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) begin
            req_meta      <= 1'b0;
            req_sync      <= 1'b0;
            resp_tog_core <= 1'b0;
        end else begin
            req_meta <= axi_req_pulse;
            req_sync <= req_meta;
            if (req_sync) begin
                resp_tog_core <= ~resp_tog_core; // 每笔核心请求翻转一次
            end
        end
    end

    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            resp_tog_meta <= 1'b0;
            resp_tog_sync <= 1'b0;
            resp_tog_d    <= 1'b0;
        end else begin
            resp_tog_meta <= resp_tog_core;
            resp_tog_sync <= resp_tog_meta;
            resp_tog_d    <= resp_tog_sync;
        end
    end

    assign resp_sync = resp_tog_sync ^ resp_tog_d; // 翻转沿生成单拍应答

    //-------------------------------------------------------------------------
    // 5. 125M 域地址译码
    //-------------------------------------------------------------------------
    /*
    按 256B 块号 req_addr[12:8] 分组：块 0 为本机信息，块 1 为转发表与中继表，
    块 2~9 对应 CAN1~CAN8，块 10~17 对应串口 1~串口 8，其余全部判为未定义。
    只读寄存器（版本、统计计数）写访问返回 SLVERR；统计计数读访问置读清零标志。
    */
    always @* begin
        flat_idx        = 16'd0;
        addr_valid      = 1'b0;
        addr_readonly   = 1'b0;
        addr_read_clear = 1'b0;
        tbl_field_sel   = 8'd0;
        ch_index        = 3'd0;
        ch_offset       = 8'd0;
        case (axi_req_addr[12:8])
            5'd0: begin
                case (axi_req_addr[7:0])
                    8'h00: begin flat_idx = 16'd0; addr_valid = 1'b1; addr_readonly = 1'b1; end
                    8'h04: begin flat_idx = C_IDX_MODE; addr_valid = 1'b1; end
                    8'h08: begin flat_idx = C_IDX_MAC_HI; addr_valid = 1'b1; end
                    8'h0c: begin flat_idx = C_IDX_MAC_LO; addr_valid = 1'b1; end
                    8'h10: begin flat_idx = C_IDX_LOCAL_IP; addr_valid = 1'b1; end
                    8'h14: begin flat_idx = C_IDX_CAN_BCAST; addr_valid = 1'b1; end
                    8'h18: begin flat_idx = C_IDX_UART_BCAST; addr_valid = 1'b1; end
                    /*
                     0x1c/0x20 为编译期端口数只读能力寄存器（C_CAN_PORT / C_UART_PORT），
                     由 parameter 直出，不占用 reg_file 存储，软件写访问返回 SLVERR。
                    */
                    8'h1c: begin flat_idx = 16'd0; addr_valid = 1'b1; addr_readonly = 1'b1; end
                    8'h20: begin flat_idx = 16'd0; addr_valid = 1'b1; addr_readonly = 1'b1; end
                    default: begin
                        if (axi_req_addr[7:2] >= 6'h0c && axi_req_addr[7:2] <= 6'h17) begin
                            flat_idx = C_IDX_GCNT_BASE + (axi_req_addr[7:2] - 6'h0c); // 0x030 起全局逻辑
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                    end
                endcase
            end
            5'd1: begin
                case (axi_req_addr[7:0])
                    8'h00: begin flat_idx = C_IDX_FWD_SEL; addr_valid = 1'b1; end
                    8'h38: begin flat_idx = C_IDX_FWD_RSV; addr_valid = 1'b1; end
                    8'h3c: begin flat_idx = C_IDX_FWD_RSV + 1; addr_valid = 1'b1; end
                    default: begin
                        if (axi_req_addr[7:2] >= 6'h01 && axi_req_addr[7:2] <= 6'h0d) begin
                            tbl_field_sel = (axi_req_addr[7:2] - 6'h01); // 0x104~0x134 转发表字段
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end else if (axi_req_addr[7:2] >= 6'h14 && axi_req_addr[7:2] <= 6'h23) begin
                            flat_idx = C_IDX_RLY_BASE + (axi_req_addr[7:2] - 6'h14); // 0x150 起中继目的掩
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                    end
                endcase
            end
            default: begin
                if (axi_req_addr[12:8] >= 5'd2 && axi_req_addr[12:8] <= 5'd9) begin
                    ch_index = axi_req_addr[11:8] - 4'd2; // 块 2..9 映射 CAN1..CAN8
                    ch_offset = axi_req_addr[7:0]; // 通道内 256B 配置空间
                    // CAN 通道内偏移映射：配置与错误分类读/写，统计计数只读读清零
                    case (ch_offset)
                        8'h00: begin
                            flat_idx = 37 + ch_index * 18 + 0; // 通道内 0x00 源端口号
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h04: begin
                            flat_idx = 37 + ch_index * 18 + 1; // 通道内 0x04 匹配模式
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h08: begin
                            flat_idx = 37 + ch_index * 18 + 2; // 通道内 0x08 集合帧长
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h0c: begin
                            flat_idx = 37 + ch_index * 18 + 3; // 通道内 0x0c 超时时间
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h18: begin
                            flat_idx = 37 + ch_index * 18 + 4; // 通道内 0x18 位/填充错误
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h1c: begin
                            flat_idx = 37 + ch_index * 18 + 5; // 通道内 0x1c CRC 错误
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h20: begin
                            flat_idx = 37 + ch_index * 18 + 6; // 通道内 0x20 格式错误
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h24: begin
                            flat_idx = 37 + ch_index * 18 + 7; // 通道内 0x24 ACK 错误
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h28: begin
                            flat_idx = 37 + ch_index * 18 + 8; // 通道内 0x28 仲裁丢失
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h2c: begin
                            flat_idx = 37 + ch_index * 18 + 9; // 通道内 0x2c 总线关闭次数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h30: begin
                            flat_idx = 37 + ch_index * 18 + 10; // 通道内 0x30 RX 帧计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h34: begin
                            flat_idx = 37 + ch_index * 18 + 11; // 通道内 0x34 RX 字节计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h38: begin
                            flat_idx = 37 + ch_index * 18 + 12; // 通道内 0x38 TX 帧计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h3c: begin
                            flat_idx = 37 + ch_index * 18 + 13; // 通道内 0x3c TX 字节计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h40: begin
                            flat_idx = 37 + ch_index * 18 + 14; // 通道内 0x40 丢包计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h44: begin
                            flat_idx = 37 + ch_index * 18 + 15; // 通道内 0x44 错误计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h48: begin
                            flat_idx = 37 + ch_index * 18 + 16; // 通道内 0x48 合包计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h4c: begin
                            flat_idx = 37 + ch_index * 18 + 17; // 通道内 0x4c 扩展计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        default: begin addr_valid = 1'b0; end
                    endcase
                end else if (axi_req_addr[12:8] >= 5'd10 && axi_req_addr[12:8] <= 5'd17) begin
                    ch_index = axi_req_addr[11:8] - 4'd10; // 块 10..17 映射串口 1..8
                    ch_offset = axi_req_addr[7:0]; // 通道内 256B 配置空间
                    // UART 通道内偏移映射：配置与错误分类读/写，统计计数只读读清零
                    case (ch_offset)
                        8'h00: begin
                            flat_idx = 181 + ch_index * 20 + 0; // 通道内 0x00 源端口号
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h04: begin
                            flat_idx = 181 + ch_index * 20 + 1; // 通道内 0x04 匹配模式
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h08: begin
                            flat_idx = 181 + ch_index * 20 + 2; // 通道内 0x08 集合帧长
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h0c: begin
                            flat_idx = 181 + ch_index * 20 + 3; // 通道内 0x0c 保留
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h10: begin
                            flat_idx = 181 + ch_index * 20 + 4; // 通道内 0x10 工作模式
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h14: begin
                            flat_idx = 181 + ch_index * 20 + 5; // 通道内 0x14 接口类型
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h18: begin
                            flat_idx = 181 + ch_index * 20 + 6; // 通道内 0x18 波特率分频
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h1c: begin
                            flat_idx = 181 + ch_index * 20 + 7; // 通道内 0x1c 发送帧间间隔
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h20: begin
                            flat_idx = 181 + ch_index * 20 + 8; // 通道内 0x20 奇偶校验错误
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h24: begin
                            flat_idx = 181 + ch_index * 20 + 9; // 通道内 0x24 帧错误
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h28: begin
                            flat_idx = 181 + ch_index * 20 + 10; // 通道内 0x28 溢出错误
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h2c: begin
                            flat_idx = 181 + ch_index * 20 + 11; // 通道内 0x2c Break 检测
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                        end
                        8'h30: begin
                            flat_idx = 181 + ch_index * 20 + 12; // 通道内 0x30 RX 帧计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h34: begin
                            flat_idx = 181 + ch_index * 20 + 13; // 通道内 0x34 RX 字节计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h38: begin
                            flat_idx = 181 + ch_index * 20 + 14; // 通道内 0x38 TX 帧计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h3c: begin
                            flat_idx = 181 + ch_index * 20 + 15; // 通道内 0x3c TX 字节计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h40: begin
                            flat_idx = 181 + ch_index * 20 + 16; // 通道内 0x40 丢包计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h44: begin
                            flat_idx = 181 + ch_index * 20 + 17; // 通道内 0x44 错误计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h48: begin
                            flat_idx = 181 + ch_index * 20 + 18; // 通道内 0x48 合包计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        8'h4c: begin
                            flat_idx = 181 + ch_index * 20 + 19; // 通道内 0x4c 扩展计数
                            addr_valid = 1'b1; // 已定义偏移，允许访问
                            addr_readonly = 1'b1; // 只读，禁止软件改写
                            addr_read_clear = 1'b1; // 统计计数，读后清零
                        end
                        default: begin addr_valid = 1'b0; end
                    endcase
                end
            end
        endcase
    end

    //-------------------------------------------------------------------------
    // 6. 125M 域寄存器读写与复位
    //-------------------------------------------------------------------------
    /*
    写操作按 s_axi_wstrb 逐字节掩码更新，避免软件改写配置寄存器中的保留字段；
    读操作返回当前值，若命中统计计数寄存器则同拍清零；所有只读寄存器写访问
    与未定义地址访问返回 SLVERR。
    */
    /*
    组合别名缩短统计事件与转发表索引表达式，兼顾可读性与 100 列行宽约束。
    */
    assign fwd_idx      = reg_file[C_IDX_FWD_SEL][6:0];                                // 0x100 表项编号
    assign uart_ch      = cnt_event_target - 5'd8;                                     // 目标号 8..15
    assign can_cnt_idx  = C_IDX_CAN_BASE + cnt_event_target * 18 + 10 + cnt_event_id;  // 10+id 定位 C
    assign uart_cnt_idx = C_IDX_UART_BASE + uart_ch * 20 + 12 + cnt_event_id;          // 12+id 定位串口
    assign uart_err_idx = C_IDX_UART_BASE + uart_ch * 20 + 8 + cnt_event_id - 4'd8;    // 8+(id-8) 定

    always @(posedge clk_core or negedge rst_core_n) begin
        if (!rst_core_n) begin
            resp_data_reg   <= 32'd0;
            resp_err_reg    <= 1'b0;
            for (init_i = 0; init_i < C_REG_FILE_DEPTH; init_i = init_i + 1) begin
                reg_file[init_i] <= 32'd0; // 寄存器文件整体清零
            end
            for (init_i = 0; init_i < C_FWD_ENTRY; init_i = init_i + 1) begin
                tbl_dst_mac_hi[init_i] <= 32'd0;
                tbl_dst_mac_lo[init_i] <= 32'd0;
                tbl_dst_ip[init_i]     <= 32'd0;
                tbl_dst_port[init_i]   <= 32'd0;
                tbl_dst_ch[init_i]     <= 32'd0;
                tbl_pri_en[init_i]     <= 32'd0;
                tbl_pri_mode[init_i]   <= 32'd0;
                tbl_dscp[init_i]       <= 32'd0;
                tbl_vlan_id[init_i]    <= 32'd0;
                tbl_tpid[init_i]       <= 32'h0000_8100;
                tbl_pcp[init_i]        <= 32'd0;
                tbl_dei[init_i]        <= 32'd0;
                tbl_valid[init_i]      <= 32'd0;
            end
    /*
            复位默认值对应 A1/DEC 口径：标准网关模式；CAN 集合帧长 8 帧；
            串口集合帧长 1400B、匹配模式 1（按端口号）、波特率分频 1085（115200bps）、
            发送帧间间隔 512000（4.096ms @125M，DEC-11/31/32/33）。
    */
            reg_file[C_IDX_MODE] <= 32'd1; // 复位默认标准网关（DEC-19）
            for (init_i = 0; init_i < C_CAN_PORT; init_i = init_i + 1) begin
                reg_file[C_IDX_CAN_BASE + init_i * 18 + 1] <= 32'd1; // CAN 匹配模式默认按端口号
                reg_file[C_IDX_CAN_BASE + init_i * 18 + 2] <= 32'd8; // CAN 集合帧长默认 8 帧（DEC-33）
            end
            for (init_i = 0; init_i < C_UART_PORT; init_i = init_i + 1) begin
                reg_file[C_IDX_UART_BASE + init_i * 20 + 1] <= 32'd1; // 串口匹配模式默认按端口号
                reg_file[C_IDX_UART_BASE + init_i * 20 + 2] <= 32'd1400; // 串口集合帧长默认 1400B（DEC-33）
                reg_file[C_IDX_UART_BASE + init_i * 20 + 6] <= 32'd1085; // 115200bps 分频 125M/115200
                reg_file[C_IDX_UART_BASE + init_i * 20 + 7] <= 32'd512000; // 帧间隔 4.096ms@125M（DEC-3
            end
        end else begin
            if (cnt_event_valid) begin // 统计事件按目标与编号累加
                // CNT 事件累加：全局 12 项、每通道 8 项统计与 4 项错误分类
                if (cnt_event_target == 5'd16) begin
                    if (cnt_event_id < 4'd12) begin
                        reg_file[C_IDX_GCNT_BASE + cnt_event_id] <=
                            reg_file[C_IDX_GCNT_BASE + cnt_event_id] + cnt_event_value;
                    end
                end else if (cnt_event_target < 5'd8) begin
                    if (cnt_event_id < 4'd8) begin
                        reg_file[can_cnt_idx] <=
                            reg_file[can_cnt_idx] +
                            cnt_event_value;
                    end
                end else if (cnt_event_target < 5'd16) begin
                    if (cnt_event_id < 4'd8) begin
                        reg_file[uart_cnt_idx] <=
                            reg_file[uart_cnt_idx] +
                            cnt_event_value;
                    end else if (cnt_event_id < 4'd12) begin
                        reg_file[uart_err_idx] <=
                            reg_file[uart_err_idx] + cnt_event_value;
                    end
                end
            end
            if (req_sync) begin // 同步后请求在核心域执行
                resp_err_reg    <= 1'b0;
                resp_data_reg   <= 32'd0;
                if (!addr_valid || (axi_req_rw && addr_readonly)) begin
                    resp_err_reg <= 1'b1; // 非法访问返回 SLVERR
                end else if (axi_req_rw == 1'b0 && tbl_field_sel != 8'd0 &&
                                axi_req_addr[12:8] == 5'd1) begin
                    // 128 项转发表字段读：按当前表项编号索引，各字段按位宽掩码返回
                    case (tbl_field_sel)
                        8'd1:  resp_data_reg <= {16'd0, tbl_dst_mac_hi[fwd_idx]}; // 0x08 目的 MAC 高 1
                        8'd2:  resp_data_reg <= tbl_dst_mac_lo[fwd_idx]; // 0x0c 目的 MAC 低 32
                        8'd3:  resp_data_reg <= tbl_dst_ip[fwd_idx]; // 0x10 目的 IP
                        8'd4:  resp_data_reg <= {16'd0, tbl_dst_port[fwd_idx]}; // 0x14 目的 Port
                        8'd5:  resp_data_reg <= {16'd0, tbl_dst_ch[fwd_idx]}; // 0x18 目的通道
                        8'd6:  resp_data_reg <= {31'd0, tbl_pri_en[fwd_idx][0]}; // 0x1c 优先级使能
                        8'd7:  resp_data_reg <= {30'd0, tbl_pri_mode[fwd_idx][1:0]}; // 0x20 优先级模式
                        8'd8:  resp_data_reg <= {29'd0, tbl_dscp[fwd_idx][2:0]}; // 0x24 dscp
                        8'd9:  resp_data_reg <= {20'd0, tbl_vlan_id[fwd_idx][11:0]}; // 0x28 vlan_id
                        8'd10: resp_data_reg <= {16'd0, tbl_tpid[fwd_idx][15:0]}; // 0x2c tpid
                        8'd11: resp_data_reg <= {29'd0, tbl_pcp[fwd_idx][2:0]}; // 0x30 pcp
                        8'd12: resp_data_reg <= {31'd0, tbl_dei[fwd_idx][0]}; // 0x34 dei
                        8'd13: resp_data_reg <= {31'd0, tbl_valid[fwd_idx][0]}; // 0x38 表项有效使能
                        default: resp_err_reg <= 1'b1; // 非法访问返回 SLVERR
                    endcase
                end else if (axi_req_rw == 1'b1 && tbl_field_sel != 8'd0 &&
                                axi_req_addr[12:8] == 5'd1) begin
                    // 128 项转发表字段写：先写表项编号再逐字段写入，最后置表项有效使能
                    case (tbl_field_sel)
                        8'd1:  tbl_dst_mac_hi[fwd_idx][15:0] <= axi_req_wdata[15:0]; // 0x08 目的 MAC
                        8'd2:  tbl_dst_mac_lo[fwd_idx] <= axi_req_wdata; // 0x0c 目的 MAC 低 32
                        8'd3:  tbl_dst_ip[fwd_idx] <= axi_req_wdata; // 0x10 目的 IP
                        8'd4:  tbl_dst_port[fwd_idx][15:0] <= axi_req_wdata[15:0]; // 0x14 目的 Port
                        8'd5:  tbl_dst_ch[fwd_idx][15:0] <= axi_req_wdata[15:0]; // 0x18 目的通道
                        8'd6:  tbl_pri_en[fwd_idx][0] <= axi_req_wdata[0]; // 0x1c 优先级使能
                        8'd7:  tbl_pri_mode[fwd_idx][1:0] <= axi_req_wdata[1:0]; // 0x20 优先级模式
                        8'd8:  tbl_dscp[fwd_idx][2:0] <= axi_req_wdata[2:0]; // 0x24 dscp
                        8'd9:  tbl_vlan_id[fwd_idx][11:0] <= axi_req_wdata[11:0]; // 0x28 vlan_id
                        8'd10: tbl_tpid[fwd_idx][15:0] <= axi_req_wdata[15:0]; // 0x2c tpid
                        8'd11: tbl_pcp[fwd_idx][2:0] <= axi_req_wdata[2:0]; // 0x30 pcp
                        8'd12: tbl_dei[fwd_idx][0] <= axi_req_wdata[0]; // 0x34 dei
                        8'd13: tbl_valid[fwd_idx][0] <= axi_req_wdata[0]; // 0x38 表项有效使能
                        default: resp_err_reg <= 1'b1; // 非法访问返回 SLVERR
                    endcase
                end else if (axi_req_rw == 1'b0) begin
                    resp_data_reg <= (axi_req_addr == 13'd0) ? C_GATEWAY_VERSION :
                                    (axi_req_addr == 13'h001c) ? C_CAN_PORT[31:0] :
                                    (axi_req_addr == 13'h0020) ? C_UART_PORT[31:0] :
                                    reg_file[flat_idx];
                    if (addr_read_clear) begin
                        reg_file[flat_idx] <= 32'd0;
                    end
                end else begin
                    for (byte_index = 0; byte_index < 4; byte_index = byte_index + 1) begin // 按 wst
                        if (axi_req_wstrb[byte_index]) begin // 仅选通字节生效，保留其余位
                            reg_file[flat_idx][byte_index * 8 +: 8] <=
                                axi_req_wdata[byte_index * 8 +: 8];
                        end
                    end
                end
            end
        end
    end

    //-------------------------------------------------------------------------
    // 7. ICB 配置分发输出（125M）
    //-------------------------------------------------------------------------
    assign cfg_gateway_mode     = reg_file[C_IDX_MODE][1:0];                               // 模式寄存器直
    assign cfg_local_mac        = {reg_file[C_IDX_MAC_HI][15:0], reg_file[C_IDX_MAC_LO]};  // 高低两字拼接
    assign cfg_local_ip         = reg_file[C_IDX_LOCAL_IP];                                // 全局单一源
    assign cfg_can_bcast_port   = reg_file[C_IDX_CAN_BCAST][15:0];                         // 低 16 位
    assign cfg_uart_bcast_port  = reg_file[C_IDX_UART_BCAST][15:0];                        // 低 16 位

    generate
        genvar ch_i;
        for (ch_i = 0; ch_i < C_CAN_PORT; ch_i = ch_i + 1) begin : gen_can_cfg
            assign cfg_can_src_port[ch_i*16 +: 16] = // 源端口号 16bit
                reg_file[C_IDX_CAN_BASE + ch_i*18 + 0][15:0]; // 源端口号 16bit
            assign cfg_can_match_mode[ch_i*2 +: 2] = // 匹配模式 2bit
                reg_file[C_IDX_CAN_BASE + ch_i*18 + 1][1:0]; // 匹配模式 2bit
            assign cfg_can_pack_len[ch_i*16 +: 16] = // 集合帧长 16bit，默认 8
                reg_file[C_IDX_CAN_BASE + ch_i*18 + 2][15:0]; // 集合帧长 16bit，默认 8
            assign cfg_can_timeout[ch_i*32 +: 32] = // 超时时间 32bit
                reg_file[C_IDX_CAN_BASE + ch_i*18 + 3]; // 超时时间 32bit
            assign cfg_uart_src_port[ch_i*16 +: 16] = // 源端口号 16bit
                reg_file[C_IDX_UART_BASE + ch_i*20 + 0][15:0]; // 源端口号 16bit
            assign cfg_uart_match_mode[ch_i*2 +: 2] = // 匹配模式 2bit，默认 1
                reg_file[C_IDX_UART_BASE + ch_i*20 + 1][1:0]; // 匹配模式 2bit，默认 1
            assign cfg_uart_pack_len[ch_i*16 +: 16] = // 集合帧长 16bit，默认 1400
                reg_file[C_IDX_UART_BASE + ch_i*20 + 2][15:0]; // 集合帧长 16bit，默认 1400
            assign cfg_uart_work_mode[ch_i*2 +: 2] = // 工作模式 2bit，异步
                reg_file[C_IDX_UART_BASE + ch_i*20 + 4][1:0]; // 工作模式 2bit，异步
            assign cfg_uart_type[ch_i*2 +: 2] = // RS232/422/485 类型选择
                reg_file[C_IDX_UART_BASE + ch_i*20 + 5][1:0]; // RS232/422/485 类型选择
            assign cfg_uart_baud_div[ch_i*24 +: 24] = // 波特率分频 24bit，默认 1085
                reg_file[C_IDX_UART_BASE + ch_i*20 + 6][23:0]; // 波特率分频 24bit，默认 1085
            assign cfg_uart_frame_gap[ch_i*32 +: 32] = // 帧间隔 32bit，默认 512000
                reg_file[C_IDX_UART_BASE + ch_i*20 + 7]; // 帧间隔 32bit，默认 512000
            assign rly_mask[ch_i*8 +: 8] = // CAN 与串口各 8 行掩码
                reg_file[C_IDX_RLY_BASE + ch_i][7:0]; // CAN 与串口各 8 行掩码
            assign rly_mask[(ch_i + 8)*8 +: 8] = // CAN 与串口各 8 行掩码
                reg_file[C_IDX_RLY_BASE + ch_i + 8][7:0]; // CAN 与串口各 8 行掩码
        end
    endgenerate

    // 128 项转发表查表响应按表项编号组合输出，序号超界时表项有效位为 0
    assign tbl_rsp_data = {tbl_valid[tbl_req_index], tbl_pri_en[tbl_req_index][0], // 按表项编号组合输出 151b
                            tbl_pri_mode[tbl_req_index][1:0], tbl_dscp[tbl_req_index][2:0], // 按表项编号
                            tbl_vlan_id[tbl_req_index][11:0], tbl_tpid[tbl_req_index][15:0],
                            tbl_pcp[tbl_req_index][2:0], tbl_dei[tbl_req_index][0],
                            tbl_dst_mac_hi[tbl_req_index][15:0], tbl_dst_mac_lo[tbl_req_index],
                            tbl_dst_ip[tbl_req_index], tbl_dst_port[tbl_req_index][15:0],
                            tbl_dst_ch[tbl_req_index][15:0]};

endmodule
