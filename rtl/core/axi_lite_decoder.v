/*
=============================================================================
文件名    : axi_lite_decoder.v
文件说明  : A1 网关 AXI4-Lite 高位片选解码器，由 rtl/top/gateway_top.v 例化；
            对应《寄存器手册》v5.0 §一、§九（DEC-36/DEC-41/DEC-42）
功能      : 按 32bit 绝对地址高位片选用户表窗口与 UART IP 窗口，向下游输出
            单套 AXI 总线与 2bit 片选 m_sel；未定义地址返回 SLVERR
创建日期  : 2026-12-24 21:00
最后修改  : 2026-12-25 22:15
语言      : Verilog-2005
版本      : v2.1
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 21:00  lindt  创建，按《寄存器手册》v5.0 实现 m0/m1 双下游接口
v2.0  2026-12-25 16:10  lindt  PRB-035 按用户口径改为按地址高位片选 + 单套下游 AXI
                              总线，从机按 m_sel 门控响应，解码器集中合并响应与 SLVERR
v2.1  2026-12-25 22:15  lindt  PRB-039 IDLE 拍 m_sel 改按当前有效事务通道选择，
                              避免写地址残留片选阻塞读；b_resp_sel/r_resp_sel
                              显式声明 [1:0]，避免 Vivado 2018.3 推断成 1bit 截掉 SLVERR
=============================================================================
*/
/*
=============================================================================
模块设计说明（为什么这样实现）
1. 单总线口径（PRB-035）：软件侧只有一路 AXI4-Lite，下游同样只用一套 AXI
   请求总线（32bit 绝对地址 + 保护属性 + 读写数据与握手），另加 2bit 片选
   m_sel 指明当前事务归属哪个从机：1=用户表 reg_ctrl.v，2=UART IP 窗口
   uart_ip_reg_array.v，0=未命中任何窗口。
2. 高位片选：aw_sel/ar_sel 直接按 32bit 绝对地址范围比较得出，不依赖地址
   低位减法；用户表窗口 0x4000_0000~0x4000_11FF，UART IP 窗口
   0x4002_4000~0x4002_BFFF，CAN FD IP 窗口 0x4000_4000~0x4002_3FFF
   本阶段未实现返回 SLVERR（DEC-41/42）。
3. 片选锁存：AXI 允许地址握手后主机在下一拍改变 awaddr/araddr，而响应通道
   落后于地址握手，因此必须在握手拍锁存 wr_sel/rd_sel；m_sel 在响应拍输出
   锁存值，从机的 ready/valid 门控与解码器响应合并均使用同一锁存片选。IDLE
   拍按当前有效通道（AW/W 或 AR）选片选，避免上一次写地址残留的 aw_sel 误
   导后续读事务（PRB-039）。
4. 响应合并：两个从机共享同一套下游请求总线，但各自独立驱动 ready/valid/
   resp/data 回传线（s0 与 s1 两组回传信号），由解码器按 m_sel 选择回传主机；
   未命中时解码器直接给出 ready 与 SLVERR，不把总线交给从机，避免多驱动冲突。
5. 事务串行化：IDLE 拍完成地址/数据握手，WRITE_RESP/READ_RESP 拍等待响应
   握手后才回到 IDLE，期间主机侧 ready 为 0，保证无 outstanding 事务。
6. 本模块不跨时钟域：主从接口同在 s_axi_aclk（100M）域，reg_ctrl.v 内部
   完成 100M 与 125M 间 CDC，解码器不引入额外同步级数。
=============================================================================
*/
/*
【地址窗口片选规则（绝对地址按《寄存器手册》v5.0 §一）】
  0x4000_0000 ~ 0x4000_11FF  -> 片选 1（reg_ctrl.v，用户拟定寄存器表）
    含本机信息 0x0000~0x005C、标准网关转发表 0x0100~0x013C、
    中继转发表 0x0150~0x018C、CAN 通道表 0x0200~0x09FF、
    UART 通道表 0x0A00~0x11FF（详见《寄存器手册》§二~§六、§八）。
  0x4000_1200 ~ 0x4000_3FFF  -> SLVERR（16KB 对齐空隙，未定义保留区）
  0x4000_4000 ~ 0x4002_3FFF  -> SLVERR（CAN FD IP 8 设备窗口，本阶段按用户
    要求先不做；后续按 DEC-41/42 扩充片选 3 即可复用同一套单总线）
  0x4002_4000 ~ 0x4002_BFFF  -> 片选 2（uart_ip_reg_array.v，8 个 UART IP 窗口）
    每串口 4KB，片选 2 内部按绝对地址 [14:12] 选 8 个老串口 IP 寄存器从接口，
    窗口内 [6:2] 选 32 个 32bit 寄存器，与 axi_eth2uart_reg.v 保持一致。
  其余全部地址              -> SLVERR（2'b10），读数据返回 32'd0。
*/
`timescale 1ns / 1ps

module axi_lite_decoder #(
    parameter [31:0] C_USER_WIN_BASE = 32'h4000_0000,  // 用户表窗口起始绝对地址
    parameter [31:0] C_USER_WIN_END  = 32'h4000_11FF,  // 用户表窗口末地址
    parameter [31:0] C_UART_WIN_BASE = 32'h4002_4000,  // UART IP 窗口起始绝对地址
    parameter [31:0] C_UART_WIN_END  = 32'h4002_BFFF   // UART IP 窗口末地址
    )(
    input  wire         s_axi_aclk,       // AXI 配置时钟 100M
    input  wire         s_axi_aresetn,    // AXI 域低有效复位
    /*
    主机侧唯一一路 AXI4-Lite 从接口：32bit 字节地址与 32bit 数据。
    */
    input  wire [31:0]  s_axi_awaddr,     // 主机写地址（绝对地址）
    input  wire [2:0]   s_axi_awprot,     // 主机写保护属性
    input  wire         s_axi_awvalid,    // 主机写地址有效
    output wire         s_axi_awready,    // 主机写地址就绪
    input  wire [31:0]  s_axi_wdata,      // 主机写数据
    input  wire [3:0]   s_axi_wstrb,      // 主机写字节选通
    input  wire         s_axi_wvalid,     // 主机写数据有效
    output wire         s_axi_wready,     // 主机写数据就绪
    output wire [1:0]   s_axi_bresp,      // 主机写响应码
    output wire         s_axi_bvalid,     // 主机写响应有效
    input  wire         s_axi_bready,     // 主机写响应就绪
    input  wire [31:0]  s_axi_araddr,     // 主机读地址（绝对地址）
    input  wire [2:0]   s_axi_arprot,     // 主机读保护属性
    input  wire         s_axi_arvalid,    // 主机读地址有效
    output wire         s_axi_arready,    // 主机读地址就绪
    output wire [31:0]  s_axi_rdata,      // 主机读数据
    output wire [1:0]   s_axi_rresp,      // 主机读响应码
    output wire         s_axi_rvalid,     // 主机读数据有效
    input  wire         s_axi_rready,     // 主机读数据就绪
    /*
    下游单套 AXI 请求总线：32bit 绝对地址原样广播，由 m_sel 决定哪个从机响应。
    */
    output wire [31:0]  m_awaddr,         // 下游写地址（32bit 绝对地址）
    output wire [2:0]   m_awprot,         // 下游写保护属性
    output wire         m_awvalid,        // 下游写地址有效
    output wire [31:0]  m_wdata,          // 下游写数据
    output wire [3:0]   m_wstrb,          // 下游写字节选通
    output wire         m_wvalid,         // 下游写数据有效
    output wire         m_bready,         // 下游写响应就绪
    output wire [31:0]  m_araddr,         // 下游读地址（32bit 绝对地址）
    output wire [2:0]   m_arprot,         // 下游读保护属性
    output wire         m_arvalid,        // 下游读地址有效
    output wire         m_rready,         // 下游读数据就绪
    output wire [1:0]   m_sel,            // 高位片选 0=错误 1=用户表 2=UART IP
    /*
    从机 0（用户表 reg_ctrl.v）响应回传：仅在 m_sel=1 时有效。
    */
    input  wire         s0_awready,       // 从机 0 写地址就绪
    input  wire         s0_wready,        // 从机 0 写数据就绪
    input  wire [1:0]   s0_bresp,         // 从机 0 写响应码
    input  wire         s0_bvalid,        // 从机 0 写响应有效
    input  wire         s0_arready,       // 从机 0 读地址就绪
    input  wire [31:0]  s0_rdata,         // 从机 0 读数据
    input  wire [1:0]   s0_rresp,         // 从机 0 读响应码
    input  wire         s0_rvalid,        // 从机 0 读数据有效
    /*
    从机 1（UART IP 窗口 uart_ip_reg_array.v）响应回传：仅在 m_sel=2 时有效。
    */
    input  wire         s1_awready,       // 从机 1 写地址就绪
    input  wire         s1_wready,        // 从机 1 写数据就绪
    input  wire [1:0]   s1_bresp,         // 从机 1 写响应码
    input  wire         s1_bvalid,        // 从机 1 写响应有效
    input  wire         s1_arready,       // 从机 1 读地址就绪
    input  wire [31:0]  s1_rdata,         // 从机 1 读数据
    input  wire [1:0]   s1_rresp,         // 从机 1 读响应码
    input  wire         s1_rvalid         // 从机 1 读数据有效
    );

    //-------------------------------------------------------------------------
    // 1. 片选编码与状态编码
    //-------------------------------------------------------------------------
    localparam [1:0] C_SEL_ERROR = 2'd0;                  // 未命中任何窗口
    localparam [1:0] C_SEL_USER  = 2'd1;                  // 用户表寄存器窗口
    localparam [1:0] C_SEL_UART  = 2'd2;                  // UART IP 寄存器窗口

    localparam [1:0] AXI_DEC_STATE_IDLE       = 2'd0;     // 空闲，可接收新事务
    localparam [1:0] AXI_DEC_STATE_WRITE_RESP = 2'd1;     // 等待写响应握手
    localparam [1:0] AXI_DEC_STATE_READ_RESP  = 2'd2;     // 等待读响应握手

    //-------------------------------------------------------------------------
    // 2. 地址高位组合片选与片选锁存
    //-------------------------------------------------------------------------
    /*
    按 32bit 绝对地址窗口比较直接得出片选；握手拍锁存 wr_sel/rd_sel，
    避免响应拍主机改写地址导致片选漂移。m_sel 在响应拍固定为锁存值。
    */
    wire [1:0] aw_sel;  // 写地址高位片选结果
    wire [1:0] ar_sel;  // 读地址高位片选结果

    assign aw_sel = (s_axi_awaddr >= C_USER_WIN_BASE && s_axi_awaddr <= C_USER_WIN_END) ?
                    C_SEL_USER :
                    (s_axi_awaddr >= C_UART_WIN_BASE && s_axi_awaddr <= C_UART_WIN_END) ?
                    C_SEL_UART : C_SEL_ERROR;
    assign ar_sel = (s_axi_araddr >= C_USER_WIN_BASE && s_axi_araddr <= C_USER_WIN_END) ?
                    C_SEL_USER :
                    (s_axi_araddr >= C_UART_WIN_BASE && s_axi_araddr <= C_UART_WIN_END) ?
                    C_SEL_UART : C_SEL_ERROR;

    reg [1:0] dec_state;  // 解码器事务状态寄存器
    reg [1:0] wr_sel;     // 锁存的写事务片选
    reg [1:0] rd_sel;     // 锁存的读事务片选

    assign m_sel = (dec_state == AXI_DEC_STATE_WRITE_RESP) ? wr_sel :
                    (dec_state == AXI_DEC_STATE_READ_RESP)  ? rd_sel :
                    (s_axi_awvalid && s_axi_wvalid) ? aw_sel :
                    (s_axi_arvalid) ? ar_sel : C_SEL_ERROR;

    always @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
        if (!s_axi_aresetn) begin
            dec_state <= AXI_DEC_STATE_IDLE;
            wr_sel    <= C_SEL_ERROR;
            rd_sel    <= C_SEL_ERROR;
        end else begin
            case (dec_state)
                AXI_DEC_STATE_IDLE: begin
                    if (s_axi_awvalid && s_axi_awready && s_axi_wvalid && s_axi_wready) begin
                        wr_sel    <= aw_sel;
                        dec_state <= AXI_DEC_STATE_WRITE_RESP;
                    end else if (s_axi_arvalid && s_axi_arready) begin
                        rd_sel    <= ar_sel;
                        dec_state <= AXI_DEC_STATE_READ_RESP;
                    end
                end
                AXI_DEC_STATE_WRITE_RESP: begin
                    if (s_axi_bvalid && s_axi_bready) begin
                        dec_state <= AXI_DEC_STATE_IDLE;
                    end
                end
                AXI_DEC_STATE_READ_RESP: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        dec_state <= AXI_DEC_STATE_IDLE;
                    end
                end
                default: begin
                    dec_state <= AXI_DEC_STATE_IDLE;
                end
            endcase
        end
    end

    //-------------------------------------------------------------------------
    // 3. 下游单套请求总线透传
    //-------------------------------------------------------------------------
    /*
    仅命中合法窗口且处于 IDLE 时向下游发出 valid；错误窗口事务由解码器
    自行吸收并返回 SLVERR，不打扰下游从机。
    下面的 valid/ready 条件表达式均按 4 空格缩进续行，符合 §4.1 排版要求。
    */
    assign m_awaddr  = s_axi_awaddr;
    assign m_awprot  = s_axi_awprot;
    assign m_awvalid = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (aw_sel != C_SEL_ERROR) && s_axi_awvalid;
    assign m_wdata   = s_axi_wdata;
    assign m_wstrb   = s_axi_wstrb;
    assign m_wvalid  = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (aw_sel != C_SEL_ERROR) && s_axi_wvalid;
    assign m_bready  = (dec_state == AXI_DEC_STATE_WRITE_RESP) &&
                        (wr_sel != C_SEL_ERROR) && s_axi_bready;
    assign m_araddr  = s_axi_araddr;
    assign m_arprot  = s_axi_arprot;
    assign m_arvalid = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (ar_sel != C_SEL_ERROR) && s_axi_arvalid;
    assign m_rready  = (dec_state == AXI_DEC_STATE_READ_RESP) &&
                        (rd_sel != C_SEL_ERROR) && s_axi_rready;

    //-------------------------------------------------------------------------
    // 4. 主机侧握手与响应合并
    //-------------------------------------------------------------------------
    /*
    按锁存片选从 s0 与 s1 两组回传信号中选出当前事务的响应；未命中窗口时
    由本模块直接给出 ready 与 SLVERR（2'b10）及读数据 32'd0，主机不会挂起。
    中间 wire 显式拆分优先级选择，避免单行超过 §4.1 的 100 列上限。
    */
    wire aw_ready_sel = (aw_sel == C_SEL_USER) ? s0_awready : s1_awready;
    wire w_ready_sel  = (aw_sel == C_SEL_USER) ? s0_wready  : s1_wready;
    wire ar_ready_sel = (ar_sel == C_SEL_USER) ? s0_arready : s1_arready;
    wire b_valid_sel  = (wr_sel == C_SEL_USER) ? s0_bvalid  : s1_bvalid;
    wire r_valid_sel  = (rd_sel == C_SEL_USER) ? s0_rvalid  : s1_rvalid;
    wire [1:0] b_resp_sel = (wr_sel == C_SEL_USER) ? s0_bresp : s1_bresp;
    wire [1:0] r_resp_sel = (rd_sel == C_SEL_USER) ? s0_rresp : s1_rresp;
    wire [31:0] r_data_sel = (rd_sel == C_SEL_USER) ? s0_rdata :
                                (rd_sel == C_SEL_UART) ? s1_rdata : 32'd0;

    assign s_axi_awready = (dec_state != AXI_DEC_STATE_IDLE) ? 1'b0 :
                            (aw_sel == C_SEL_ERROR) ? 1'b1 : aw_ready_sel;
    assign s_axi_wready  = (dec_state != AXI_DEC_STATE_IDLE) ? 1'b0 :
                            (aw_sel == C_SEL_ERROR) ? 1'b1 : w_ready_sel;
    assign s_axi_arready = (dec_state != AXI_DEC_STATE_IDLE) ? 1'b0 :
                            (ar_sel == C_SEL_ERROR) ? 1'b1 : ar_ready_sel;
    assign s_axi_bvalid  = (dec_state != AXI_DEC_STATE_WRITE_RESP) ? 1'b0 :
                            (wr_sel == C_SEL_ERROR) ? 1'b1 : b_valid_sel;
    assign s_axi_bresp   = (wr_sel == C_SEL_ERROR) ? 2'b10 : b_resp_sel;
    assign s_axi_rvalid  = (dec_state != AXI_DEC_STATE_READ_RESP) ? 1'b0 :
                            (rd_sel == C_SEL_ERROR) ? 1'b1 : r_valid_sel;
    assign s_axi_rdata   = r_data_sel;
    assign s_axi_rresp   = (rd_sel == C_SEL_ERROR) ? 2'b10 : r_resp_sel;

endmodule
