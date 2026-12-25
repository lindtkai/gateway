/*
=============================================================================
文件名    : axi_lite_decoder.v
文件说明  : A1 网关 AXI4-Lite 顶层地址解码器，由 rtl/top/gateway_top.v 例化；
            对应《寄存器手册》v5.0 §一、§九（DEC-36/DEC-41/DEC-42）
功能      : 将软件单一基地址 0x4000_0000 的访问分发到用户表窗口与 UART IP 窗口，
            未定义地址及本阶段未实现的 CAN IP 窗口返回 SLVERR
创建日期  : 2026-12-24 21:00
最后修改  : 2026-12-24 21:00
语言      : Verilog-2005
版本      : v1.0
作者      : lindt
-----------------------------------------------------------------------------
修订记录
v1.0  2026-12-24 21:00  lindt  创建，按《寄存器手册》v5.0 实现 1→2 地址解码与 SLVERR
=============================================================================
*/
/*
【模块设计说明】
1. 窗口划分（绝对地址 = 0x4000_0000 + 偏移，DEC-41）：
   从口 0（用户表窗口）为 0x4000_0000 ~ 0x4000_11FF，低 12 位地址直送 reg_ctrl.v；
   从口 1（UART IP 窗口）为 0x4002_4000 ~ 0x4002_BFFF，每串口 4KB，低 12 位地址
   以 15bit 地址直送 rtl/uart/src/uart_ip_reg_array.v，由其 [14:12] 片选 8 个老串口 IP 寄存器从接口；
   CAN FD IP 窗口 0x4000_4000 ~ 0x4002_3FFF 按用户要求本阶段不实现，返回 SLVERR；
   其余全部未定义地址返回 SLVERR，符合《寄存器手册》§九。
2. 事务串行化：AXI4-Lite 读写按单拍事务处理，用状态机锁存本次事务的选路结果，
   保证响应通道 b/r 滞后于地址通道时仍能正确路由到发起事务的从口。
3. 握手约定：主从均为单拍 AW/W 同拍握手、无 outstanding 事务；两个从口都直接
   使用绝对地址低 13 位（用户表窗口覆盖到 0x11FF），不做地址减法，组合选路面积与时序开销最小。
4. 本模块不跨时钟域：主从接口同在 s_axi_aclk（100M）域，寄存器控制侧的
   100M 与 125M 间 CDC 由 reg_ctrl.v 内部完成，避免解码器引入额外同步级数。
*/
/*
【地址窗口译码规则（绝对地址按《寄存器手册》v5.0 §一）】
  0x4000_0000 ~ 0x4000_11FF  -> 从口 0（reg_ctrl.v，用户拟定寄存器表）
    含本机信息 0x0000~0x005C、标准网关转发表 0x0100~0x013C、
    中继转发表 0x0150~0x018C、CAN 通道表 0x0200~0x09FF、
    UART 通道表 0x0A00~0x11FF（详见《寄存器手册》§二~§六、§八）。
  0x4000_1200 ~ 0x4000_3FFF  -> SLVERR（16KB 对齐空隙，未定义保留区）
  0x4000_4000 ~ 0x4002_3FFF  -> SLVERR（CAN FD IP 8 设备窗口，本阶段按用户
    要求先不做；后续按 DEC-41/42 扩充为从口 2，窗口内偏移即 CAN 源码字节偏移）
  0x4002_4000 ~ 0x4002_BFFF  -> 从口 1（uart_ip_reg_array.v，8 个 UART IP 窗口）
    每串口 4KB，片选由绝对地址 [14:12] 决定，[11:0] 为窗口内偏移，窗口内 [6:2] 选 32 个 32bit 寄存器，
    与老串口源码 axi_eth2uart_reg.v 的 C_S_AXI_ADDR_WIDTH=7 保持一致。
  其余全部地址              -> SLVERR（2'b10），读数据返回 32'd0。
*/
/*
【单拍握手与选路锁存说明】
  IDLE 拍：aw_sel/ar_sel 由当前主机地址组合算出；仅命中从口时才把从机 ready
  回传主机，未命中时直接给出 ready 并在响应拍返回 SLVERR，主机不会被挂起。
  写事务在 awvalid/awready/wvalid/wready 同拍成立时锁存 wr_sel 并转入
  WRITE_RESP；由于从机 bvalid 比 AW/W 握手滞后一拍，锁存 wr_sel 才能保证
  b 通道仍路由到本次事务的从口，不会因主机下一拍改地址而串通道。
  读事务在 arvalid/arready 成立时锁存 rd_sel 并转入 READ_RESP；从机在下一拍
  输出 rvalid/rdata/rresp，解码器按 rd_sel 原样回传并在 rready 握手后回 IDLE。
  读写事务串行为之，同一时刻仅有一个从口占用总线；软件配置总线为低频访问，
  串行化对吞吐无影响，且省去跨从口仲裁与重叠响应合并逻辑。
*/
/*
【参数说明】
  四个窗口边界参数均取《寄存器手册》v5.0 中的绝对地址，供顶层按同一基地址统一例化；
  用户表窗口上界 0x4000_11FF 对应 8 路串口通道表最后一字 0x4000_114C 之后的 4KB 对齐余量。
  UART IP 窗口 4KB 步长与老串口 IP 的 7 位内部字节地址宽度匹配，无需地址重映射。
*/
module axi_lite_decoder #(
    parameter [31:0] C_USER_WIN_BASE = 32'h4000_0000,
    parameter [31:0] C_USER_WIN_END  = 32'h4000_11FF,
    parameter [31:0] C_UART_WIN_BASE = 32'h4002_4000,
    parameter [31:0] C_UART_WIN_END  = 32'h4002_BFFF
    )(
    input  wire                 s_axi_aclk,
    input  wire                 s_axi_aresetn,
    /*
    主设备写通道：AW 与 W 同拍握手后锁存选路，B 通道按锁存结果回传 OKAY 或 SLVERR。
    32bit 字节地址 high 20 位用于窗口片选，低 12 位作为窗口内偏移直送选中从口。
    */
    input  wire  [31:0]         s_axi_awaddr,
    input  wire  [2:0]          s_axi_awprot,
    input  wire                 s_axi_awvalid,
    output wire                 s_axi_awready,
    input  wire  [31:0]         s_axi_wdata,
    input  wire  [3:0]          s_axi_wstrb,
    input  wire                 s_axi_wvalid,
    output wire                 s_axi_wready,
    output wire  [1:0]          s_axi_bresp,
    output wire                 s_axi_bvalid,
    input  wire                 s_axi_bready,
    /*
    主设备读通道：AR 握手时锁存选路，R 通道在从机返回后按同一选路回传数据与响应；
    未命中窗口的读事务直接返回 32'd0 与 SLVERR，读响应时序仍保持一拍有效。
    */
    input  wire  [31:0]         s_axi_araddr,
    input  wire  [2:0]          s_axi_arprot,
    input  wire                 s_axi_arvalid,
    output wire                 s_axi_arready,
    output wire  [31:0]         s_axi_rdata,
    output wire  [1:0]          s_axi_rresp,
    output wire                 s_axi_rvalid,
    input  wire                 s_axi_rready,
    /*
    从口 0（用户表寄存器控制模块 reg_ctrl.v）：13bit 窗口内字节地址，32bit 数据，
    4bit 字节选通。本模块只做地址高位置选与信号直通，不改写低 13 位地址内容。
    */
    output wire  [12:0]         m0_awaddr,
    output wire  [2:0]          m0_awprot,
    output wire                 m0_awvalid,
    input  wire                 m0_awready,
    output wire  [31:0]         m0_wdata,
    output wire  [3:0]          m0_wstrb,
    output wire                 m0_wvalid,
    input  wire                 m0_wready,
    input  wire  [1:0]          m0_bresp,
    input  wire                 m0_bvalid,
    output wire                 m0_bready,
    output wire  [12:0]         m0_araddr,
    output wire  [2:0]          m0_arprot,
    output wire                 m0_arvalid,
    input  wire                 m0_arready,
    input  wire  [31:0]         m0_rdata,
    input  wire  [1:0]          m0_rresp,
    input  wire                 m0_rvalid,
    output wire                 m0_rready,
    /*
    从口 1（UART IP 8 路寄存器窗口 uart_ip_reg_array.v）：15bit 窗口地址（3bit 设备片选加 12bit 窗口内偏移），
    便于后续扩展 CAN FD IP 窗口时直接复用同一套解码状态机与选路编码。
    */
    output wire  [14:0]         m1_awaddr,
    output wire  [2:0]          m1_awprot,
    output wire                 m1_awvalid,
    input  wire                 m1_awready,
    output wire  [31:0]         m1_wdata,
    output wire  [3:0]          m1_wstrb,
    output wire                 m1_wvalid,
    input  wire                 m1_wready,
    input  wire  [1:0]          m1_bresp,
    input  wire                 m1_bvalid,
    output wire                 m1_bready,
    output wire  [14:0]         m1_araddr,
    output wire  [2:0]          m1_arprot,
    output wire                 m1_arvalid,
    input  wire                 m1_arready,
    input  wire  [31:0]         m1_rdata,
    input  wire  [1:0]          m1_rresp,
    input  wire                 m1_rvalid,
    output wire                 m1_rready
    );

    //-------------------------------------------------------------------------
    // 1. 选路编码与状态编码
    //-------------------------------------------------------------------------
    localparam [1:0] C_SEL_ERROR = 2'd0;
    localparam [1:0] C_SEL_USER  = 2'd1;
    localparam [1:0] C_SEL_UART  = 2'd2;

    localparam [1:0] AXI_DEC_STATE_IDLE       = 2'd0;
    localparam [1:0] AXI_DEC_STATE_WRITE_RESP = 2'd1;
    localparam [1:0] AXI_DEC_STATE_READ_RESP  = 2'd2;

    //-------------------------------------------------------------------------
    // 2. 组合选路与内部锁存
    //-------------------------------------------------------------------------
    /*
    地址落在用户表窗口时选从口 0，落在 UART IP 窗口时选从口 1；
    CAN IP 窗口及保留区返回 C_SEL_ERROR，由本模块直接产生 SLVERR 响应。
    */
    wire [1:0] aw_sel;
    wire [1:0] ar_sel;

    assign aw_sel = (s_axi_awaddr >= C_USER_WIN_BASE && s_axi_awaddr <= C_USER_WIN_END) ?
                    C_SEL_USER :
                    (s_axi_awaddr >= C_UART_WIN_BASE && s_axi_awaddr <= C_UART_WIN_END) ?
                    C_SEL_UART : C_SEL_ERROR;
    assign ar_sel = (s_axi_araddr >= C_USER_WIN_BASE && s_axi_araddr <= C_USER_WIN_END) ?
                    C_SEL_USER :
                    (s_axi_araddr >= C_UART_WIN_BASE && s_axi_araddr <= C_UART_WIN_END) ?
                    C_SEL_UART : C_SEL_ERROR;

    reg  [1:0] dec_state;
    reg  [1:0] wr_sel;
    reg  [1:0] rd_sel;

    //-------------------------------------------------------------------------
    // 3. 事务选路状态机
    //-------------------------------------------------------------------------
    /*
    IDLE 拍完成地址/数据握手并锁存选路，WRITE_RESP/READ_RESP 拍等待从机响应
    并回送主机；错误选路无需等待从机，直接在本拍给出 SLVERR 完成响应。
    */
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
    // 4. 主机侧握手与响应生成
    //-------------------------------------------------------------------------
    /*
    从口 0/1 的 ready 仅在 IDLE 且选路命中时回传给主机；未命中时主机写/读地址
    立即握手成功，响应通道返回 SLVERR，避免挂起 AXI 主设备。
    AWPROT/ARPROT 原样透传，供后续按安全访问属性扩展权限检查；本阶段软件配置
    总线仅使用特权安全访问，从机不校验 prot 位，避免拦断合法配置事务。
    响应通道采用组合选路而非寄存转发，使从机 bvalid/rvalid 到主机仅经过一级
    MUX，减少一拍延迟；wr_sel/rd_sel 已在地址握手拍锁存，组合选路不会产生毛刺
    传播到已握手事务的响应数据。
    SLVERR 写事务不需要从机 bready，读事务不需要从机 rready，因此错误路径与
    从机状态完全解耦，即使后续某从口暂未实现也能独立返回错误响应。
    */
    assign s_axi_awready = (dec_state != AXI_DEC_STATE_IDLE) ? 1'b0 :
                            (aw_sel == C_SEL_ERROR) ? 1'b1 :
                            (aw_sel == C_SEL_USER) ? m0_awready : m1_awready;
    assign s_axi_wready  = (dec_state != AXI_DEC_STATE_IDLE) ? 1'b0 :
                            (aw_sel == C_SEL_ERROR) ? 1'b1 :
                            (aw_sel == C_SEL_USER) ? m0_wready : m1_wready;
    assign s_axi_arready = (dec_state != AXI_DEC_STATE_IDLE) ? 1'b0 :
                            (ar_sel == C_SEL_ERROR) ? 1'b1 :
                            (ar_sel == C_SEL_USER) ? m0_arready : m1_arready;

    assign s_axi_bvalid = (dec_state != AXI_DEC_STATE_WRITE_RESP) ? 1'b0 :
                            (wr_sel == C_SEL_ERROR) ? 1'b1 :
                            (wr_sel == C_SEL_USER) ? m0_bvalid : m1_bvalid;
    assign s_axi_bresp  = (wr_sel == C_SEL_ERROR) ? 2'b10 :
                            (wr_sel == C_SEL_USER) ? m0_bresp : m1_bresp;

    assign s_axi_rvalid = (dec_state != AXI_DEC_STATE_READ_RESP) ? 1'b0 :
                            (rd_sel == C_SEL_ERROR) ? 1'b1 :
                            (rd_sel == C_SEL_USER) ? m0_rvalid : m1_rvalid;
    assign s_axi_rresp  = (rd_sel == C_SEL_ERROR) ? 2'b10 :
                            (rd_sel == C_SEL_USER) ? m0_rresp : m1_rresp;
    assign s_axi_rdata  = (rd_sel == C_SEL_ERROR) ? 32'd0 :
                            (rd_sel == C_SEL_USER) ? m0_rdata : m1_rdata;

    //-------------------------------------------------------------------------
    // 5. 从机侧信号直通
    //-------------------------------------------------------------------------
    /*
    地址低 12 位在两个窗口内均为窗口内偏移，无需重映射；
    非选中从机的 valid 恒为 0，其 ready 不被主机采纳。
    从口 0/1 的 awprot 与 arprot 直接来自主机同名信号，与地址同拍有效，
    不参与选路判定，保证两个从口看到的保护属性与软件下发值完全一致。
    */
    assign m0_awaddr  = s_axi_awaddr[12:0];
    assign m0_awprot  = s_axi_awprot;
    assign m0_awvalid = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (aw_sel == C_SEL_USER) && s_axi_awvalid;
    assign m0_wdata   = s_axi_wdata;
    assign m0_wstrb   = s_axi_wstrb;
    assign m0_wvalid  = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (aw_sel == C_SEL_USER) && s_axi_wvalid;
    assign m0_bready  = (dec_state == AXI_DEC_STATE_WRITE_RESP) &&
                        (wr_sel == C_SEL_USER) && s_axi_bready;
    assign m0_araddr  = s_axi_araddr[12:0];
    assign m0_arprot  = s_axi_arprot;
    assign m0_arvalid = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (ar_sel == C_SEL_USER) && s_axi_arvalid;
    assign m0_rready  = (dec_state == AXI_DEC_STATE_READ_RESP) &&
                        (rd_sel == C_SEL_USER) && s_axi_rready;

    assign m1_awaddr  = s_axi_awaddr[14:0];
    assign m1_awprot  = s_axi_awprot;
    assign m1_awvalid = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (aw_sel == C_SEL_UART) && s_axi_awvalid;
    assign m1_wdata   = s_axi_wdata;
    assign m1_wstrb   = s_axi_wstrb;
    assign m1_wvalid  = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (aw_sel == C_SEL_UART) && s_axi_wvalid;
    assign m1_bready  = (dec_state == AXI_DEC_STATE_WRITE_RESP) &&
                        (wr_sel == C_SEL_UART) && s_axi_bready;
    assign m1_araddr  = s_axi_araddr[14:0];
    assign m1_arprot  = s_axi_arprot;
    assign m1_arvalid = (dec_state == AXI_DEC_STATE_IDLE) &&
                        (ar_sel == C_SEL_UART) && s_axi_arvalid;
    assign m1_rready  = (dec_state == AXI_DEC_STATE_READ_RESP) &&
                        (rd_sel == C_SEL_UART) && s_axi_rready;

endmodule
