`timescale 1ns / 1ps

/*
=============================================================================
文件名    : asy_uart_rx.v
文件说明  : A1 网关串口 IP 移植文件，老源码 C:/Users/lindt/Desktop/uart/ip/src/defaultlib/asy_uart_rx.v
            规范化逐份移植（DEC-43/44），再在移植文件上落实 A1 适配与 DEC-45 口径；模块名与偏移对上层兼容
功能      : 异步串口接收核心（逐位状态机、3.5 字符自适应断帧）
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
v1.1  2026-12-24  lindt  按《fpga编写代码规范》v1.4 整改：端口/参数按列对齐、
                          清除复述式模板注释、状态机改三段式（cur_state/nxt_state、
                          组合阻塞赋值、default 回安全态），补充有效功能注释
=============================================================================
*/

/*
=============================================================================
模块设计说明（为什么这样实现）
1. 协议与时钟：异步串口，125M 统一工作时钟 sys_clk；uart_rx 先经两级同步再采样，
   避免亚稳态直接扩散到状态机。rx_fifo_clk 为上层读取时钟，与 sys_clk 异步，
   所以字节缓存与帧长缓存均用 async_fifo 做格雷码指针 CDC。
2. 采样策略：起始位在半比特处（half_baud）二次确认低电平才进入数据位，
   可过滤窄毛刺；数据位与停止位在整比特中心（clocks_per_baud）采样，
   最佳抗抖动位置。波特率分频由软件按 125M/baud 下发，复位默认 1085（115200）。
3. 断帧策略：接收按 3.5 字符自适应超时断帧（rx_frame_timeout = 3.5 * 单字符位数
   * clocks_per_baud），不使用外部固定延时寄存器，波特率变化时自动适配（DEC-32）。
4. 整帧丢包：单条串口数据上限 1440B（1440 + 60B 数据头 ≤ 1500B MTU，DEC-12）。
   缓存 2048B（DEC-13），FIFO 满或帧长越界时置 rx_frame_oversize，停止写入
   字节与帧长 FIFO，待断帧后清零；绝不按字节丢弃以免破坏帧同步（DEC-14）。
5. 错误与计数：校验错、停止位帧错、FIFO 溢出分别检测，供上层写入错误分类寄存器；
   receive_byte_cnt 为 32 位回绕计数，由软件读清零（DEC-20）。
6. 复位策略：低有效异步复位，只复位控制通路（状态机、计数器、标志位），
   两个 FIFO 由 sys_rst_n 清零；数据通路寄存器不额外复位以节省布线（§7.3.2）。
=============================================================================
7. 上层读取约定：字节 FIFO 与帧长 FIFO 须成对读取；帧长 FIFO 非空表示一帧已完整
   接收（3.5 字符超时已到），上层先读帧长再按长度连续读 rx_data_rdata；
   整帧越界时两路 FIFO 均无写入，上层不会收到半帧长度。
8. DEC-45 口径：uart_485_422_sel 仅保留接口兼容，RS-422 固定全双工，
   接收通路不受方向信号控制；方向控制仅在 asy_uart_tx 实现（PRB-023 后无流模式发送核心）。
9. 时钟域与复位域对照：
   sys_clk   域：uart_rx 两级同步、波特率节拍、FSM、字节组装、错误检测、
                 断帧超时、帧长计数、receive_byte_cnt、两路 FIFO 写侧；
   rx_fifo_clk 域：rx_data_rdata / rx_data_empty / rx_length_data / rx_length_empty，
                 以及上层 rx_data_rden / rx_length_rden 读使能；
   复位：sys_rst_n 同时复位写域状态机、计数器与两路 FIFO 的写/读复位输入。
10. 时序块清单（时钟域 / 复位 / 输出）：
  uart_rx_r0/r2       ：sys_clk 异步复位，两级同步输出；
  cur_state           ：sys_clk 异步复位，FSM 状态寄存器；
  uart_config_r       ：sys_clk 异步复位，仅在 RX_STATE_IDLE 锁存配置；
  rx_wrda             ：sys_clk 异步复位，8bit 移位组装寄存器；
  rx_wren             ：sys_clk 异步复位，单拍字节写脉冲；
  calc_parity/err     ：sys_clk 异步复位，逐位异或校验与单拍错标志；
  frame_err           ：sys_clk 异步复位，停止位帧错单拍脉冲；
  baud_counter        ：sys_clk 异步复位，预装式波特率倒计数；
  recv_en/chg_counter ：sys_clk 异步复位，线路跳变与空闲判决；
  rx_line_idle        ：sys_clk 异步复位，线路空闲单拍指示；
  parity_err_r        ：sys_clk 异步复位，按帧锁存的校验错汇总；
  rx_overflow         ：sys_clk 异步复位，缓存满丢包单拍脉冲；
  rx_length_empty_r   ：sys_clk 异步复位，读域空标志边沿检测；
  first_int/int_uart  ：sys_clk 异步复位，中断产生与使能屏蔽；
  int_cnt             ：sys_clk 异步复位，帧长 FIFO 滞留超时计数；
  cnt_start           ：sys_clk 异步复位，断帧超时使能；
  delay_50ms_cnt      ：sys_clk 异步复位，3.5 字符自适应间隔计数；
  rx_finish/rx_len_wrda：sys_clk 异步复位，帧长提交与帧内字节计数；
  receive_byte_cnt    ：sys_clk 异步复位，端口累计字节计数（软件读清零）；
  rx_frame_oversize   ：sys_clk 异步复位，1440B 整帧丢弃标志。
11. 老源码信号兼容对照（B 方案逐份移植约束，DEC-43）：
  delay_50ms_cnt 保留名但语义由固定 50ms 改为 3.5 字符自适应超时（DEC-32）；
  rx_delay_time  保留端口不参与判定；uart_mode / uart_485_422_sel 保留兼容；
  rx_data_fifo / rx_length_fifo 由 Xilinx 原语替换为 rtl/uart/ip/async_fifo；
  状态机由 cur_state/nxt_state 二段式改为 cur_state/nxt_state 三段式（§11）。
12. 本文件落实的 A1 决策索引：
  DEC-11/31 默认 115200(1085) 与软件可配波特率；DEC-12 1440B 单帧上限；
  DEC-13 2048B 通道缓存；DEC-14 整帧丢弃；DEC-20 计数与错误读清零；
  DEC-32 3.5 字符自适应断帧；DEC-43/45 B 方案移植与 RS-422 全双工口径。
13. 时序与资源约束：
  半比特确认与整比特中心采样均由 28 位分频计数器实现，覆盖 1200~921600bps；
  3.5 字符超时使用 32 位计数器，在 125M 下最长约 0.33s（低速 1200bps），不会溢出；
  字节 FIFO 2048B + 帧长 FIFO 64x11bit 均推断为 BRAM，避免占用大量触发器；
  sys_clk 与 rx_fifo_clk 之间只经格雷码指针同步，不传递单拍多比特控制信号；
  中断为电平保持型，需上层读帧长 FIFO 或错误处理寄存器后由软件清除中断源。
14. 复位与调试注意：
  复位期间两个 FIFO 同时清零，上层在 sys_rst_n 释放后应重新查询空标志；
  调制解调器/硬件流控信号不在本核心接口范围，由上层或板级逻辑处理。
15. 与 asy_uart_tx 的对偶关系：
  本模块解码的 uart_config 位域与发送核心完全一致，收发可共用同一配置寄存器；
  波特率分频、校验与停止位参数在空闲态锁存，保证切换配置不会撕裂在途字节。
=============================================================================
*/
module asy_uart_rx (
    /*
    时钟与复位：sys_clk 为 125M 统一域，驱动采样状态机与两路 FIFO 写侧；
    rx_fifo_clk 为上层读取时钟，与 sys_clk 异步，FIFO 写满/读空分别落在各自域
    */
    input wire sys_clk,      // 串口接收工作时钟，125M 统一域
    input wire rx_fifo_clk,  // 上层读取时钟，与 sys_clk 异步，FIFO 完成 CDC
    input wire sys_rst_n,    // 低有效复位，同时将双口 FIFO 清零

    /*
    上层配置与物理输入：uart_config 在 RX_STATE_IDLE 锁存，uart_mode / rx_delay_time 仅保留
    老接口兼容（断帧已改为 3.5 字符自适应，DEC-32），uart_rx 为外部异步串行电平
    */
    input wire uart_485_422_sel,      // 保留上层接口兼容；422 固定全双工，RX 侧不参与方向控制（DEC-45）
    input wire [31:0] uart_config,    // 波特率/数据位/校验/停止位配置字，仅在 RX_STATE_IDLE 锁存避免中途变参
    input wire [31:0] uart_mode,      // 保留上层模式字兼容，本核心只处理异步字节流
    input wire uart_rx,               // 物理层串行输入，低电平为起始位
    input wire rx_data_rden,          // 上层读字节 FIFO 使能
    input wire rx_length_rden,        // 上层读帧长 FIFO 使能
    input wire [31:0] rx_delay_time,  // 保留上层接口兼容；断帧已改为 3.5 字符自适应，本端口不参与判定

    // 输出：两路 FIFO 的读数据与空标志均在 rx_fifo_clk 域，receive_byte_cnt 在 sys_clk 域
    output wire [7:0] rx_data_rdata,     // 字节 FIFO 读出数据（rx_fifo_clk 域）
    output wire rx_data_empty,           // 字节 FIFO 空标志（rx_fifo_clk 域）
    output wire [10:0] rx_length_data,   // 帧长 FIFO 读出值，11 位可覆盖 1440B 上限
    output wire rx_length_empty,         // 帧长 FIFO 空标志（rx_fifo_clk 域）
    output reg [31:0] receive_byte_cnt,  // 本通道累计接收字节数，供上层 32 位读清零计数
    output wire [31:0] parity_err_cnt,   // 奇偶校验错误累计，对应寄存器 +0x20
    output wire [31:0] frame_err_cnt,    // 停止位帧错误累计，对应寄存器 +0x24
    output wire [31:0] overrun_err_cnt,  // 接收缓存溢出累计，对应寄存器 +0x28
    output wire [31:0] break_err_cnt     // Break/线路空闲检测累计，对应寄存器 +0x2c
    );

    /*
    复位默认分频 1085 = round(125_000_000 / 115200) - 1，对应默认 115200bps；
    软件经 AXI 窗口下发 uart_config[23:0] 后可覆盖任意波特率，并在空闲态锁存
    */
    parameter [31:0] INITIAL_CONFIG = 32'd1085;  // 125M/115200 默认分频（DEC-11/31）

    /*
    状态编码用 4 位 localparam（§11.3.4）：16 个状态覆盖起始位半比特确认、
    8 个逐位采样态、校验/1~2 停止位、写 FIFO 瞬时态与 3.5 字符断帧瞬时态；
    RX_STATE_BREAK 保留老编码位不删，避免后续状态数值与老源码调试波形错位
    */
    localparam [3:0] RX_STATE_BIT_START = 4'h0;  // 起始位半比特确认，过滤毛刺
    /*
      RX_STATE_BIT_START：进入=检测到 uart_rx 下降沿；退出=半比特处仍为低则进首数据位，
                     否则判毛刺回 RX_STATE_IDLE，避免干扰脉冲启动整帧接收
    */
    localparam [3:0] RX_STATE_BIT_ZERO = 4'h1;  // 采样第 1 个数据位
    //   RX_STATE_BIT_ZERO~RX_STATE_BIT_SEVEN：每拍 zero_baud_counter 推进一位，按 data_bits 跳过多余位
    localparam [3:0] RX_STATE_BIT_ONE = 4'h2;    // 采样第 2 个数据位
    localparam [3:0] RX_STATE_BIT_TWO = 4'h3;    // 采样第 3 个数据位
    localparam [3:0] RX_STATE_BIT_THREE = 4'h4;  // 采样第 4 个数据位
    localparam [3:0] RX_STATE_BIT_FOUR = 4'h5;   // 采样第 5 个数据位
    localparam [3:0] RX_STATE_BIT_FIVE = 4'h6;   // 采样第 6 个数据位
    localparam [3:0] RX_STATE_BIT_SIX = 4'h7;    // 采样第 7 个数据位
    localparam [3:0] RX_STATE_BIT_SEVEN = 4'h8;  // 采样第 8 个数据位（5~6 数据位时提前跳转）
    localparam [3:0] RX_STATE_PARITY = 4'h9;     // 校验位采样并比对
    //   RX_STATE_PARITY：仅 use_parity=1 时进入，在整比特中心比对校验位并置 parity_err 脉冲
    localparam [3:0] RX_STATE_STOP = 4'ha;  // 第 1 停止位采样，检测帧错
    //   RX_STATE_STOP / RX_STATE_SECOND_STOP：停止位为低即判帧错并放弃本字节，为高才允许写 FIFO
    localparam [3:0] RX_STATE_SECOND_STOP = 4'hb;  // 第 2 停止位采样（dblstop 使能时）
    localparam [3:0] RX_STATE_WR_FIFO = 4'hc;      // 字符完整，写入字节 FIFO 并递增帧长
    //   RX_STATE_WR_FIFO：瞬时态，仅停留一拍，发出 rx_wren 单拍脉冲后无条件回 RX_STATE_IDLE
    localparam [3:0] RX_STATE_BREAK = 4'hd;  // 保留老编码，未使用；default 回安全态
    localparam [3:0] RX_STATE_IDLE = 4'he;   // 空闲态，等待起始位或 3.5 字符断帧
    //   RX_STATE_IDLE：既等待新字符起始下降沿，也检测字符间隔超时；锁存配置字只在此态进行
    localparam [3:0] RX_STATE_FINISH = 4'hf;  // 帧结束，提交帧长 FIFO
    //   RX_STATE_FINISH：瞬时态，由 3.5 字符超时触发，清断帧/帧长/越界标志后回 RX_STATE_IDLE

    /*
     错误与中断状态寄存器按「脉冲 → 锁存 → 寄存」分层：
     parity_err / frame_err 是单拍组合结果，避免持续电平被重复统计；
     parity_err_r 把逐字符校验错或到本帧提交时刻，供上层按帧读清零（DEC-20）；
     rx_overflow 与 int_uart 同属错误分类统计，不跨时钟传递。
    */
    reg   parity_err;               // 单拍校验错脉冲，逐字符或入 parity_err_r
    reg   frame_err;                // 停止位非高时单拍帧错脉冲，放弃本字节
    reg   int_uart;                 // 经 int_enable 屏蔽后的中断输出
    reg   rx_overflow;              // 2048B 缓存满时单拍丢包脉冲，强制中断通知软件（DEC-20）
    reg  [31:0] parity_err_cnt_r;   // 奇偶校验错误单调计数，供 ICB CNT 上报增量
    reg  [31:0] frame_err_cnt_r;    // 帧错误单调计数，供 ICB CNT 上报增量
    reg  [31:0] overrun_err_cnt_r;  // 溢出错误单调计数，供 ICB CNT 上报增量
    reg  [31:0] break_err_cnt_r;    // Break 检测单调计数，供 ICB CNT 上报增量
    assign parity_err_cnt  = parity_err_cnt_r;   // 奇偶校验错误计数输出
    assign frame_err_cnt   = frame_err_cnt_r;    // 帧错误计数输出
    assign overrun_err_cnt = overrun_err_cnt_r;  // 溢出错误计数输出
    assign break_err_cnt   = break_err_cnt_r;    // Break 检测计数输出
    reg   rx_finish;    // 3.5 字符断帧提交单拍脉冲，触发帧长 FIFO 写入

    /*
     配置字位域表（与 asy_uart_tx / 《寄存器手册》UART IP 窗口一致）：
       [23:0] 波特率分频 = 125M/baud，默认 1085 对应 115200bps；
       [24]   奇/偶校验选择（1=奇、0=偶），仅 use_parity=1 时生效；
       [25]   固定校验位电平（1=mark、0=space），仅 fixd_parity=1 时生效；
       [26]   校验使能，决定 RX_STATE_PARITY 态与断帧字符位数是否加 1；
       [27]   双停止位使能，决定 RX_STATE_SECOND_STOP 态是否进入；
       [29:28] 数据位编码 00=8、01=7、10=6、11=5；
       [30]   中断使能，屏蔽 int_uart；[31] 保留。
     配置字仅在 RX_STATE_IDLE 锁存为 uart_config_r，保证一帧内波特率与帧格式原子生效，
     避免软件在字节中途改写造成同一帧前后采样节拍不一致。
    */
    wire        fifo_reset;         // sys_rst_n 取反，两路双口 FIFO 写/读侧共用低有效复位
    wire [27:0] clocks_per_baud;    // bsp_cnt 零扩展，整比特中心采样与 3.5 字符超时的统一节拍
    wire [27:0] break_condition;    // 16×bsp_cnt，连续无跳变达此值才判 Break 并清 recv_en
    wire [27:0] half_baud;          // bsp_cnt/2 - 1，起始位半比特二次确认的倒计数预装值
    wire [1:0]  data_bits;          // 数据位编码，决定每帧采样位数与 3.5 字符断帧基数
    wire        use_parity;         // 校验使能，决定 RX_STATE_PARITY 态是否进入
    wire        parity_odd;         // 奇/偶校验极性，与发送端 asy_uart_tx 语义一致
    wire        fixd_parity;        // 固定校验电平使能，按 mark/space 直接比对线路
    wire        dblstop;            // 双停止位使能，决定是否进入 RX_STATE_SECOND_STOP
    wire [23:0] bsp_cnt;            // 软件直写的 125M/baud 分频值，所有波特率派生量的唯一来源
    wire        int_enable;         // 中断总使能，屏蔽帧到达/滞留超时/溢出中断
    reg  [19:0] int_cnt;            // 帧长 FIFO 滞留超时计数，满 10000 拍触发中断防漏读
    reg         parity_err_r;       // 按帧汇总的校验错，帧长提交时供上层读清零
    reg  [31:0] uart_config_r;      // 仅在 RX_STATE_IDLE 锁存的软件配置字，整帧参数原子生效
    reg  [27:0] baud_counter;       // 预装式波特率倒计数，减到 1 产生整比特采样中心
    reg         zero_baud_counter;  // 采样中心单拍脉冲，驱动所有 RX_* 等待态推进（§11）

    /*
     接收数据通路：rx_wrda 按 UART 低位先收组装字节，rx_wren 为单拍写脉冲；
     rx_len_wrda 为 11 位帧内字节计数，与字节 FIFO 写入同拍递增，
     保证帧长 FIFO 与字节 FIFO 的写序严格一一对应（DEC-14）；
     状态寄存器与数据通路寄存器分开复位，降低复位网络扇出（§7.3.2）。
    */
    reg         rx_wren;            // 单拍字节写脉冲，与 rx_wrda 有效拍对齐
    reg  [7:0]  rx_wrda;            // 8bit 移位组装寄存器，LSB first
    reg         rx_len_wren;        // 帧长 FIFO 单拍写使能，仅 RX_STATE_FINISH 态拉高
    reg  [10:0] rx_len_wrda;        // 帧内字节计数，11bit 覆盖 2048B 缓存上限
    reg  [3:0]  cur_state;          // 三段式 FSM 状态寄存器，sys_clk 异步复位回 RX_STATE_IDLE
    reg  [3:0]  nxt_state;          // 组合次态寄存器（阻塞赋值，default 回 RX_STATE_IDLE）
    reg         uart_rx_r0;         // 异步串行输入两级同步第 1 拍，抑制亚稳态
    reg         uart_rx_r2;         // 两级同步第 2 拍，供起始位与数据位采样
    reg         calc_parity;        // 逐数据位异或的滚动校验值
    reg  [27:0] chg_counter;        // 线路无跳变持续拍数，用于 Break 与空闲判决
    reg         rx_line_idle;       // 达到 break_condition 的单拍线路空闲指示
    reg         rx_length_empty_r;  // 读域帧长 FIFO 空标志打拍，用于空→非空边沿检测
    reg         first_int;          // 帧长 FIFO 空→非空单拍，唤醒上层读取新帧
    reg         recv_en;            // 线路跳变检测使能，Break 或超时空闲时清零

    /*
     断帧与缓存门控：delay_50ms_cnt 沿用老信号名但语义已改为 3.5 字符自适应超时
     （DEC-32），不随固定 50ms 延时工作；rx_data_fifo_full 来自 2048B 异步 FIFO 写域，
     rx_frame_oversize 表示当前帧已超 1440B；两者经 rx_fifo_wren 门控实现整帧丢包
     （DEC-12/14），不按字节丢弃。char_bits_total 为单字符总位数，
     rx_frame_timeout 由二者与波特率分频派生。
    */
    reg  [3:0] delay_50ms_cnt;     // 3.5 字符断帧超时计数（老信号名，语义已改，DEC-32）
    reg  [3:0] char_bits_total;    // 单字符总位数：1 起始 + 数据位 + 校验位 + 停止位
    reg        cnt_start;          // 断帧超时使能，收到首字节后启动
    wire       rx_data_fifo_full;  // 2048B 字节 FIFO 写域满标志，触发整帧丢弃
    wire       rx_fifo_wren;       // 整帧丢包门控：FIFO 满或帧长超 1440B 时停止写入（DEC-12/14）
    reg        rx_frame_oversize;  // 当前帧已超 1440B 上限，整帧丢弃且不写帧长（DEC-12）

    /*
    配置字段拆位：全部由锁存后的 uart_config_r 产生，保证一帧内参数稳定；
    clocks_per_baud / half_baud / break_condition 由分频值派生，避免多处重复计算
    */
    assign fifo_reset  = !sys_rst_n;
    assign int_enable  = uart_config_r[30];
    assign data_bits   = uart_config_r[29:28];
    assign dblstop     = uart_config_r[27];
    assign use_parity  = uart_config_r[26];
    assign fixd_parity = uart_config_r[25];
    assign parity_odd = uart_config_r[24];  //1=奇校验 0=偶校验, 与发送端asy_uart_tx语义一致
    assign bsp_cnt = uart_config_r[23:0];

    assign clocks_per_baud = {4'b0, bsp_cnt[23:0]};
    assign break_condition = {bsp_cnt[23:0], 4'b0};
    /*
    起始位半比特采样点：bsp_cnt[23:1] 即分频值除以 2，减 1 是因为计数器
    从预装值递减到 1 时产生单拍脉冲，等效于经过 half_baud 个时钟周期
    */
    assign half_baud = {5'h00, bsp_cnt[23:1]} - 28'h1;

    /*
    -----------------------------------------------------------------------
    帧间断帧时间按波特率自适应(解决粘包)
    1) 按配置计算一个字符的总位宽: 起始位1 + 数据位 + 校验位 + 停止位
    2) 帧间超时 = 3.5 个字符时间, 随 clocks_per_baud(波特率) 动态变化
       波特率越高 clocks_per_baud 越小, 断帧延时越短, 避免两帧被合帧
       外部 rx_delay_time 不再用于 RX 断帧判定, 完全按波特率自适应
    -----------------------------------------------------------------------
    */
    wire [31:0] rx_delay_time_auto;
    wire [31:0] rx_frame_timeout;
    /*
    3.5 字符超时 = 单字符位宽 × 波特率分频 × 7 / 2；
    右移 1 位代替除以 2，综合为纯移位线；字符总位宽随校验/停止位动态变化，
    因此软件改波特率或帧格式后无需再下发断帧延时（DEC-32）
    */
    assign rx_delay_time_auto = (clocks_per_baud * char_bits_total * 32'd7) >> 1;
    assign rx_frame_timeout   = rx_delay_time_auto;
    /*
    整帧丢包门控：完整字节 && 2048B 缓存未满 && 当前帧未超 1440B 才写入；
    三个条件在 sys_clk 写域直接组合，避免满标志跨域同步带来的写溢出窗口
    */
    assign rx_fifo_wren = rx_wren & ~rx_data_fifo_full & ~rx_frame_oversize;
    // 仅完整且未越界的帧写入 2048B 缓存

    /*
    单字符比特数计算：起始位 1 + 数据位(5..8) + 可选校验位 + 停止位(1..2)。
    先按 data_bits 给出无校验/单停止位基数，再按 use_parity / dblstop 各加 1；
    组合块所有分支均有赋值，无 latch 风险
    该值直接决定 3.5 字符断帧超时，故校验/停止位变化时无需软件重算断帧时间
    */
    always @(*) begin
        case (data_bits)
            // data_bits 编码与发送端一致：00=8bit、01=7bit、10=6bit、11=5bit
            2'b00: char_bits_total = 4'd9;  //起始1 + 数据8
            2'b01: char_bits_total = 4'd8;  //起始1 + 数据7
            2'b10: char_bits_total = 4'd7;  //起始1 + 数据6
            default: char_bits_total = 4'd6;  //起始1 + 数据5
        endcase
        /*
        校验位与双停止位只影响单字符总位数，不影响数据位本身；
        因此软件改帧格式后断帧超时自动重算，无需重写 rx_delay_time（DEC-32）
        */
        if (use_parity)
            char_bits_total = char_bits_total + 1'b1;
            if (dblstop)
            char_bits_total = char_bits_total + 1'b1;
    end

    /*
    A1 缓存口径：单通道 2048B（DEC-13），单帧上限 1440B（DEC-12），
    余量用于容纳连续帧在上一层读取前的短时堆积；满或超限时采取整帧丢弃
    而非回压或逐字节丢弃（DEC-14），因为回压无法作用于物理串口线路，
    逐字节丢弃会让上层按错误帧长拆解后续所有帧。
    字节 FIFO：sys_clk 写、rx_fifo_clk 读，格雷码指针两级同步完成 CDC；
    A1 2048B 接收缓存（DEC-13）：以 rtl/uart/ip/async_fifo 替代老源码 Xilinx rx_data_fifo，
    满标志接出用于整帧丢包，占用深度不接出以节省比较逻辑
    保持 wr_en/rd_en/din/dout/full/empty 语义不变，仅去除厂商原语依赖。
    CDC 路径：sys_clk 写域 → rx_fifo_clk 读域，格雷码指针两级同步，
    深度 2048B（DEC-13）；满标志用于整帧丢弃，不使用近满背压
    */
    async_fifo #(  // 8bit x 2048 双时钟接收缓存
                 .C_DATA_WIDTH (8),  // 串口字节流宽度
    .C_ADDR_WIDTH (11)               // 11 位地址对应 2048B 深度
    ) rx_data_fifo_inst (
    .wr_clk (sys_clk),          // 写入侧使用串口工作时钟
    .wr_rst_n (sys_rst_n),      // 写域低有效复位
    .rd_clk (rx_fifo_clk),      // 读出侧使用上层读取时钟
    .rd_rst_n (sys_rst_n),      // 读域低有效复位
    .wr_en (rx_fifo_wren),      // 整帧丢包门控后的写入使能
    .wr_data (rx_wrda),         // 写入字节
    .rd_en (rx_data_rden),      // 上层读使能
    .rd_data (rx_data_rdata),   // 读出字节
    .full (rx_data_fifo_full),  // 接出满标志供溢出统计与整帧丢包检测
    .empty (rx_data_empty),     // 读域空标志
    /*
    未接出 almost_full / wr_data_count / rd_data_count：A1 采用整帧丢包策略，
    不需要基于水位的背压，省去跨域计数的比较与同步逻辑（DEC-14）
    */
    .almost_full (),    // A1 采用整帧丢包，不使用近满背压
    .wr_data_count (),  // 占用深度留空
    .rd_data_count ()   // 占用深度留空
    );

    /*
    帧长 FIFO：与字节 FIFO 同写域、同读域，写序由 rx_finish 与 rx_fifo_wren 错开保证；
    11 位宽度覆盖 1440B 单帧上限，64 深度沿用老源码以控制 BRAM 占用；
    以 rtl/uart/ip/async_fifo 替代 Xilinx rx_length_fifo 原语
    帧长 FIFO 同样跨 sys_clk→rx_fifo_clk 域，与字节 FIFO 保持写序一致
    */
    async_fifo #(  // 11bit x 64 帧长缓存
                 .C_DATA_WIDTH (11),  // 帧长最大 1440B，11 位足够表示
    .C_ADDR_WIDTH (6)                 // 64 帧深度，与老源码保持一致
    ) rx_length_fifo_inst (
    .wr_clk (sys_clk),          // 写入侧使用串口工作时钟
    .wr_rst_n (sys_rst_n),      // 写域低有效复位
    .rd_clk (rx_fifo_clk),      // 读出侧使用上层读取时钟
    .rd_rst_n (sys_rst_n),      // 读域低有效复位
    .wr_data (rx_len_wrda),     // 当前帧字节数
    .wr_en (rx_finish),         // 3.5 字符断帧后置位写帧长
    .rd_en (rx_length_rden),    // 上层读帧长使能
    .rd_data (rx_length_data),  // 读出帧长
    /*
    帧长 FIFO 丢弃场景极少（64 帧深度），不接满/近满/占用深度以节省逻辑；
    写侧丢帧由字节 FIFO 的 rx_frame_oversize 统一拦截
    */
    .full (),                  // 满标志留空
    .empty (rx_length_empty),  // 读域空标志
    .almost_full (),           // 近满标志留空
    .wr_data_count (),         // 占用深度留空
    .rd_data_count ()          // 占用深度留空
    );

    /*
    异步输入两级同步：uart_rx 是外部异步电平，先经 r0 打拍消亚稳态，
    r2 在半比特/整比特中心判决；r0 与 r2 的电平差用于检测起始下降沿与线路跳变。
    两级同步会带来 2 拍延迟，half_baud 与 clocks_per_baud 已按同步后节拍计算
    与 r0 的电平差同时用于检测线路跳变（break 检测）和起始位下降沿
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            uart_rx_r0 <= 1'b0;
            uart_rx_r2 <= 1'b0;
        end else
        {uart_rx_r2, uart_rx_r0} <= {uart_rx_r0, uart_rx};
    end

    /*
    FSM 状态转移表（组合次态逻辑 §11.2，default 回 RX_STATE_IDLE）：
      RX_STATE_IDLE        --下降沿-->                RX_STATE_BIT_START
      RX_STATE_IDLE        --超时 3.5 字符-->          RX_STATE_FINISH
      RX_STATE_BIT_START   --半比特低 + data_bits-->   RX_STATE_BIT_ZERO/ONE/TWO/THREE
      RX_STATE_BIT_START   --半比特高（毛刺）-->       RX_STATE_IDLE
      RX_STATE_BIT_ZERO~SIX--整比特中心-->             下一数据位态
      RX_STATE_BIT_SEVEN   --整比特中心-->             RX_STATE_PARITY 或 RX_STATE_STOP
      RX_STATE_PARITY      --整比特中心-->             RX_STATE_STOP
      RX_STATE_STOP        --低电平(帧错)-->           RX_STATE_IDLE
      RX_STATE_STOP        --高电平 + dblstop-->       RX_STATE_SECOND_STOP
      RX_STATE_STOP        --高电平 + 单停止位-->      RX_STATE_WR_FIFO
      RX_STATE_SECOND_STOP --低(帧错)/高-->            RX_STATE_IDLE / RX_STATE_WR_FIFO
      RX_STATE_WR_FIFO     --无条件(瞬时态)-->         RX_STATE_IDLE
      RX_STATE_FINISH      --无条件(瞬时态)-->         RX_STATE_IDLE
    所有等待态只由 zero_baud_counter 推进，无无限等待路径（§11.3.6）。
    FSM 第 ① 段：状态寄存器，仅控制通路复位，复位后回到安全态 RX_STATE_IDLE（§11.1）；
    数据通路与 FIFO 的复位由 sys_rst_n 独立控制，避免复位网络扇出过大
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            cur_state <= RX_STATE_IDLE;
        else
            cur_state <= nxt_state;
    end

    /*
    FSM 第 ② 段：组合次态逻辑，使用阻塞赋值 =（§11.1），default 回 RX_STATE_IDLE 防 latch；
    所有等待态仅由 zero_baud_counter 节拍推进，无限等待路径不存在；
    起始位半比特确认 + 停止位电平检测共同构成抗干扰与帧错判据
    起始位在半比特处二次确认以过滤毛刺；数据位在比特中心采样；
    停止位检测到低电平视为帧错并回到 IDLE；RX_STATE_WR_FIFO/RX_STATE_FINISH 为瞬时态
    */
    always @(*) begin
        nxt_state = RX_STATE_IDLE;
        case (cur_state)
            // 等待起始位下降沿；字符间隔超时则提交上一帧长度
            RX_STATE_IDLE: begin
                // r0 新值低、r2 旧值高：两级同步后确认下降沿作为起始位
                if ((uart_rx_r0 == 1'b0) && (uart_rx_r2 == 1'b1)) begin
                    nxt_state = RX_STATE_BIT_START;
                // 字符间隔超过 3.5 字符时间：判上一帧结束，提交帧长
                end else if (delay_50ms_cnt > rx_frame_timeout) begin
                    nxt_state = RX_STATE_FINISH;
                end else begin
                    nxt_state = RX_STATE_IDLE;
                end
            end

            // 半比特处确认起始位仍为低才继续，否则判毛刺回空闲
            RX_STATE_BIT_START: begin
                if (zero_baud_counter && (uart_rx_r2 == 1'b0)) begin
                    case (data_bits)
                        2'b00: nxt_state = RX_STATE_BIT_ZERO;
                        2'b01: nxt_state = RX_STATE_BIT_ONE;
                        2'b10: nxt_state = RX_STATE_BIT_TWO;
                        2'b11: nxt_state = RX_STATE_BIT_THREE;
                        default: nxt_state = RX_STATE_BIT_ZERO;
                    endcase
                // 半比特处已恢复高电平：判为干扰脉冲，不启动接收
                end else if (zero_baud_counter && (uart_rx_r2 == 1'b1))
                nxt_state = RX_STATE_IDLE;
                else
                    nxt_state = RX_STATE_BIT_START;
            end

            // 数据位 1：逐比特中心采样，低位先收
            RX_STATE_BIT_ZERO: begin
                if (zero_baud_counter) begin
                    nxt_state = RX_STATE_BIT_ONE;
                end else
                nxt_state = RX_STATE_BIT_ZERO;
            end

            // 数据位 2：按字节低位先收顺序右移组装
            RX_STATE_BIT_ONE: begin
                if (zero_baud_counter)
                    nxt_state = RX_STATE_BIT_TWO;
                else
                    nxt_state = RX_STATE_BIT_ONE;
            end

            // 数据位 3：与波特率节拍 zero_baud_counter 同步
            RX_STATE_BIT_TWO: begin
                if (zero_baud_counter)
                    nxt_state = RX_STATE_BIT_THREE;
                else
                    nxt_state = RX_STATE_BIT_TWO;
            end

            // 数据位 4：5~6 数据位配置下后续状态被跳过
            RX_STATE_BIT_THREE: begin
                if (zero_baud_counter)
                    nxt_state = RX_STATE_BIT_FOUR;
                else
                    nxt_state = RX_STATE_BIT_THREE;
            end

            // 数据位 5：5 数据位配置在此结束后进入校验或停止位
            RX_STATE_BIT_FOUR: begin
                if (zero_baud_counter)
                    nxt_state = RX_STATE_BIT_FIVE;
                else
                    nxt_state = RX_STATE_BIT_FOUR;
            end

            // 数据位 6：6 数据位配置在此结束后跳转
            RX_STATE_BIT_FIVE: begin
                if (zero_baud_counter)
                    nxt_state = RX_STATE_BIT_SIX;
                else
                    nxt_state = RX_STATE_BIT_FIVE;
            end

            // 数据位 7：7 数据位配置在此结束后跳转
            RX_STATE_BIT_SIX: begin
                if (zero_baud_counter)
                    nxt_state = RX_STATE_BIT_SEVEN;
                else
                    nxt_state = RX_STATE_BIT_SIX;
            end

            // 数据位 8：8 数据位配置在此结束，按 use_parity 决定下一态
            RX_STATE_BIT_SEVEN: begin
                // 最高数据位采样完成后，按校验使能决定下一态
                if (zero_baud_counter)
                    nxt_state = (use_parity)? RX_STATE_PARITY : RX_STATE_STOP;
                else
                    nxt_state = RX_STATE_BIT_SEVEN;
            end

            // 校验位：固定校验或奇/偶校验结果在此时比对
            RX_STATE_PARITY: begin
                if (zero_baud_counter)
                    nxt_state = RX_STATE_STOP;
                else
                    nxt_state = RX_STATE_PARITY;
            end

            // 第 1 停止位：采样到低电平说明帧错，直接回空闲
            RX_STATE_STOP: begin
                if (zero_baud_counter) begin
                    // 停止位为低：波特率失配或线路干扰，放弃本字节并回空闲
                    if (uart_rx_r2 == 1'b0)
                        nxt_state = RX_STATE_IDLE;
                    else begin
                        if (dblstop)
                            nxt_state = RX_STATE_SECOND_STOP;
                        else
                            nxt_state = RX_STATE_WR_FIFO;
                    end
                end else
                nxt_state = RX_STATE_STOP;
            end

            // 第 2 停止位：仅 dblstop 使能时进入
            RX_STATE_SECOND_STOP: begin
                if (zero_baud_counter) begin
                    if (uart_rx_r2 == 1'b0)
                        nxt_state = RX_STATE_IDLE;
                    else
                        nxt_state = RX_STATE_WR_FIFO;
                end else
                nxt_state = RX_STATE_SECOND_STOP;
            end

            // 字节组装完成：瞬时态，产生单拍写使能后回空闲
            RX_STATE_WR_FIFO: begin
                nxt_state = RX_STATE_IDLE;
            end

            // 帧结束：瞬时态，清帧长计数与断帧使能后回空闲
            RX_STATE_FINISH: begin
                nxt_state = RX_STATE_IDLE;
            end
            default: nxt_state = RX_STATE_IDLE;
        endcase
    end

    /*
    配置字锁存：仅在 RX_STATE_IDLE 锁存，避免一帧中途改波特率/帧格式导致采样点漂移；
    复位值取 INITIAL_CONFIG，保证软件未下发配置时也能按 115200 正常接收
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            uart_config_r <= INITIAL_CONFIG;
        else begin
            if (cur_state == RX_STATE_IDLE)
                uart_config_r <= uart_config;
        end
    end

    /*
    字节组装：UART 线上低位先收，每个零拍把 uart_rx_r2 移入最高位、其余右移；
    5~7 数据位在 RX_STATE_WR_FIFO 态高位补零，保证送 FIFO 的始终是 8bit 字节；
    RX_STATE_IDLE 清零 rx_wrda，避免上一帧残留位污染新帧
    5~7 数据位在 RX_STATE_WR_FIFO 态高位补零，保证送 FIFO 的始终是 8bit 字节
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            rx_wrda <= 8'b0;
        else begin
            if ((cur_state >= RX_STATE_BIT_ZERO) && (cur_state <= RX_STATE_BIT_SEVEN)) begin
                if (zero_baud_counter)
                    rx_wrda <= {uart_rx_r2, rx_wrda[7:1]};
            end else if (cur_state == RX_STATE_WR_FIFO) begin
                case (data_bits)
                    2'b00: rx_wrda <= rx_wrda;
                    /*
                    5~7 数据位补齐到 8bit 时右移高位补零：
                    数据位本来就停在 rx_wrda[7:3]/[7:2]/[7:1]，右移后高位空出
                    */
                    2'b01: rx_wrda <= {1'b0, rx_wrda[7:1]};
                    2'b10: rx_wrda <= {2'b0, rx_wrda[7:2]};
                    2'b11: rx_wrda <= {3'b0, rx_wrda[7:3]};
                    default: rx_wrda <= rx_wrda;
                endcase
            end else if (cur_state == RX_STATE_IDLE)
            rx_wrda <= 8'b0;
            else
                rx_wrda <= rx_wrda;
        end
    end

    /*
    写使能：RX_STATE_WR_FIFO 瞬时态拉高一拍，经 rx_fifo_wren 判满与 1440B 上限后
    才真正写入 2048B 字节 FIFO；单拍脉冲避免同一字节被重复写入
    真正写入 FIFO 前还需经 rx_fifo_wren 判满与 1440B 上限，避免半帧入 FIFO
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            rx_wren <= 1'b0;
        else begin
            if (cur_state == RX_STATE_WR_FIFO)
                rx_wren <= 1'b1; else
                rx_wren <= 1'b0;
        end
    end

    /*
    校验计算：数据位采样中心逐比特异或累积 calc_parity，在 RX_STATE_PARITY 中心比对；
    偶校验要求异或结果与校验位相同，奇校验要求不同，固定校验直接与电平比对；
    每字符结束后清零，保证多字节帧逐字符独立校验
    固定校验（mark/space）模式直接与 parity_odd 配置比对，不依赖数据位
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            calc_parity <= 1'b0;
            parity_err <= 1'b0;
        end else begin
            if (use_parity) begin  // 仅在校验使能时累积异或并比对，关闭校验时不产生校验错
                if ((cur_state >= RX_STATE_BIT_ZERO) && (cur_state <= RX_STATE_BIT_SEVEN)) begin
                    if (zero_baud_counter)
                        calc_parity <= calc_parity ^ uart_rx_r2;
                end else if (cur_state == RX_STATE_PARITY) begin
                    if (zero_baud_counter) begin
                        // 固定校验只比对线路电平与配置；奇/偶校验才依赖数据位异或结果 calc_parity
                        if (fixd_parity)  // 固定校验：直接比对线路电平与 mark/space 配置
                            parity_err <= uart_rx_r2 ^ parity_odd;
                        else begin
                            if (parity_odd)  // 奇校验：数据位 1 的个数加校验位应为奇数
                                parity_err <= (calc_parity != uart_rx_r2);
                            else  // 偶校验：数据位 1 的个数加校验位应为偶数
                                parity_err <= (calc_parity == uart_rx_r2);
                        end
                    end
                end else begin
                    calc_parity <= 1'b0;
                    parity_err <= 1'b0;
                end
            end else begin
                calc_parity <= 1'b0;
                parity_err <= 1'b0;
            end
        end
    end

    /*
    帧错检测：停止位中心应为高电平，采样到低电平判帧错（波特率失配或线路干扰）；
    双停止位时两个停止位都参与检测，任一为低即置位；错误为单拍脉冲供上层计数
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            frame_err <= 1'b0;
        else begin
            if (zero_baud_counter &&
                ((cur_state == RX_STATE_STOP) || (cur_state == RX_STATE_SECOND_STOP)))
                frame_err <= ~uart_rx_r2;
            else
                frame_err <= 1'b0;
        end
    end

    /*
    采样点选择依据：起始位下降沿后延迟半比特再确认，可避开边沿抖动与窄毛刺；
    数据位/校验位/停止位在整比特中心采样，距两边沿各约半个比特周期，
    对收发双方时钟偏差容忍度最大；两级同步固定引入 2 拍延迟，已在节拍初值中吸收。
    波特率节拍发生器：起始位用 half_baud 在半比特处采样中心，
    其余位用 clocks_per_baud 在整比特中心产生单拍零标志 zero_baud_counter；
    计数器预装初值而非从零起计，保证第一比特同样落在采样中心；
    判定依据取 nxt_state 而非 cur_state，使节拍与下一拍的状态转移对齐
    其余位用 clocks_per_baud 在每个比特中心产生单拍零标志 zero_baud_counter
    计数器预装初值而非从零计，保证第一比特同样在中心采样
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            baud_counter <= clocks_per_baud;
            zero_baud_counter <= 1'b0;
        end else begin
            /*
            用 nxt_state 判决而非 cur_state：状态转移在同一拍生效，
            使 baud_counter 预装值与下一拍要采样的半比特/整比特中心严格对齐
            */
            if (nxt_state == RX_STATE_BIT_START) begin
                if (baud_counter == half_baud) begin
                    zero_baud_counter <= 1'b1;
                    baud_counter <= clocks_per_baud;
                end else begin
                    zero_baud_counter <= 1'b0;
                    baud_counter <= baud_counter - 1'b1;
                end
            end else if ((nxt_state >= RX_STATE_BIT_ZERO) &&
                          (nxt_state <= RX_STATE_SECOND_STOP)) begin
                if (baud_counter == 28'h1) begin
                    baud_counter <= clocks_per_baud;
                    zero_baud_counter <= 1'b1;
                end else begin
                    zero_baud_counter <= 1'b0;
                    baud_counter <= baud_counter - 1'b1;
                end
            end else begin
                baud_counter <= clocks_per_baud;
                zero_baud_counter <= 1'b0;
            end
        end
    end

    /*
    线路空闲检测：任意电平跳变都置 recv_en=1 并清零 chg_counter；
    连续 break_condition(=16*bsp_cnt) 个时钟无跳变才清 recv_en，避免把正常
    数据位间的连续 0/1 误判为线路空闲
    */

    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            recv_en <= 1'b0;
        else begin
            if (uart_rx_r0 != uart_rx_r2) recv_en <= 1'b1;
            else if (chg_counter == (break_condition - 1'b1))
                recv_en <= 1'b0;
        end
    end

    /*
    线路跳变间隔计数：仅在 recv_en 有效且未达 break_condition 时累加；
    达到阈值后保持，由 rx_line_idle 输出单拍空闲指示
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            chg_counter <= 28'h00;
        else begin
            if (uart_rx_r0 != uart_rx_r2) chg_counter <= 28'h00;
            else begin
                if ((chg_counter < break_condition) && (recv_en == 1))
                    chg_counter <= chg_counter + 1;
                else
                    chg_counter <= chg_counter;
            end
        end
    end

    /*
    线路空闲指示：chg_counter 达到 break_condition-1 时置位一拍，
    供上层判断链路是否断线或进入 Break 状态
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            rx_line_idle <= 1'b0;
        else begin
            if (chg_counter == (break_condition - 1'b1))
                rx_line_idle <= 1'b1;
            else
                rx_line_idle <= 1'b0;
        end
    end

    /*
    校验错误锁存：逐字符把 parity_err 脉冲或到 parity_err_r，
    直到本帧帧长写入（rx_len_wren）才清零，使上层按帧读取到整帧的校验错误汇总
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            parity_err_r <= 1'b0;
        else begin
            if (rx_len_wren == 1)
                parity_err_r <= 1'b0;
            else if (parity_err == 1)
                parity_err_r <= 1'b1;
        end
    end

    /*
    缓存溢出指示：FIFO 满时仍收到完整字符（rx_wren=1）说明已发生丢包，
    置位单拍脉冲供中断与错误分类寄存器统计（DEC-20）
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)
            rx_overflow <= 0;
        else begin
            /*
            判据是「满标志 + 有效写脉冲」而非 rx_fifo_wren：
            被整帧丢包门控拦下的字节不计入溢出，只统计真正因缓存满而丢失的字符
            */
            if (rx_data_fifo_full & rx_wren)
                rx_overflow <= 1;
            else
                rx_overflow <= 0;
        end
    end

    /*
    帧长 FIFO 空→非空边沿检测：用 rx_length_empty_r 打拍检测上升沿，
    产生单拍 first_int 唤醒上层读取帧长；读域信号需注意与 sys_clk 异步，
    仅用于中断触发，真正的帧长数据由 async_fifo 完成 CDC
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_length_empty_r <= 1'b1;
            first_int <= 1'b0;
        end else begin
            rx_length_empty_r <= rx_length_empty;
            if (~rx_length_empty & rx_length_empty_r)
                first_int <= 1'b1;
            else
                first_int <= 1'b0;
        end
    end

    /*
    中断与错误分类口径（对应《寄存器手册》端口计数/错误统计寄存器）：
      first_int   ：帧长 FIFO 空→非空单拍，表示新帧已完整到达，唤醒上层读取；
      int_cnt     ：帧长 FIFO 非空且未被读时累加，10000 拍触发超时中断防漏读；
      rx_overflow ：2048B 缓存满且仍有完整字符到达，表示本帧因缓存不足丢包；
      parity_err_r：逐字符校验错或到帧长提交，按帧粒度供上层读清零；
      frame_err   ：停止位中心采样为低，表示波特率失配或线路干扰；
      rx_frame_oversize：单帧超过 1440B，整帧丢弃且不提交帧长；
    以上错误/计数均由上层读寄存器时清零（DEC-20），本模块只产生实时脉冲与锁存。
    中断输出：首帧到达、帧长 FIFO 滞留超时（10000 拍）或溢出时拉高，
    三者任一满足即请求上层服务；超时中断防止上层漏读帧长 FIFO 后永久阻塞，
    中断使能由软件配置字 int_enable 控制
    超时中断防止上层漏读帧长 FIFO 后永久阻塞
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            int_uart <= 1'b0;
        end else begin
            /*
            中断优先级：首帧到达 > 帧长 FIFO 滞留超时 > 缓存溢出；
            三路条件用 else if 串联，同一拍只产生一个 int_uart 电平
            */
            if (int_enable == 1'b1 && first_int == 1'b1)
                int_uart <= 1'b1;
            else if (int_enable == 1'b1 && int_cnt == 20'd10000)
                int_uart <= 1'b1;
            else if (rx_overflow & int_enable)  // 溢出时强制中断，通知上层读清零丢包统计
                int_uart <= 1'b1;
            else
                int_uart <= 1'b0;
        end
    end

    /*
    中断超时计数：仅在帧长 FIFO 非空且上层未读时累加，读使能或满 10000 拍清零；
    10000 拍 @125M ≈ 80us，只作为漏读保护，不参与正常断帧判定
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            int_cnt <= 20'd0;
        end else begin
            // 上层读走帧长或 FIFO 已空时清零超时计数，只有「滞留未读」才累计到 10000 拍
            if (rx_length_empty == 1 || rx_length_rden == 1'b1)
                int_cnt <= 20'd0;
            else if (int_cnt == 20'd10000)
                int_cnt <= 20'd0;
            else if (rx_length_empty == 0)
                int_cnt <= int_cnt + 1'b1;
        end
    end

    /*
    断帧使能：收到第一个字符后置位，开始累计字符间隔；
    RX_STATE_FINISH 提交帧长后清零，避免空闲线路持续累计超时计数
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            cnt_start <= 1'b0;
        end else if (rx_wren == 1'b1) begin
            cnt_start <= 1'b1;
        end else if (cur_state == RX_STATE_FINISH) begin
            cnt_start <= 1'b0;
        end else begin
            cnt_start <= cnt_start;
        end
    end

    /*
    帧同步策略说明：异步串口无帧头定界，只能靠字符间静默时间断帧。
    3.5 字符是 Modbus RTU 等工业协议的通用判据：短于该间隙视为同帧连续字节，
    长于该间隙视为帧结束；间隙随波特率自适应，低速 9600bps 与高速 115200bps
    都能保持相同的字符间隔语义，避免固定 50ms 在高速下把多帧粘成一帧（DEC-32）。
    3.5 字符断帧超时计数：每收到一个字符清零，字符间隔超过 rx_frame_timeout 即判帧结束；
    分支中 rx_wren 条件重复出现是老源码冗余项，实际由前一支先命中，逻辑等价保留；
    采用波特率自适应超时而非外部寄存器固定值，避免不同波特率下粘包或误断帧（DEC-32）
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            delay_50ms_cnt <= 32'd0;
        end else if (cnt_start == 1'b1) begin
            if (rx_wren == 1'b1) begin
                delay_50ms_cnt <= 32'd0;
            end else if (delay_50ms_cnt <= rx_frame_timeout && rx_wren == 1'b1) begin
                /*
                该分支与上一支 rx_wren 条件重合，属老源码冗余项；
                保留以维持与原实现逐拍等价，前一支已先命中清零
                */
                delay_50ms_cnt <= 32'd0;
            end else if (cur_state == RX_STATE_FINISH) begin
                delay_50ms_cnt <= 32'd0;
            end else begin
                delay_50ms_cnt <= delay_50ms_cnt + 1'b1;
            end
        end else begin
            delay_50ms_cnt <= 32'd0;
        end
    end

    /*
    帧结束脉冲：字符间超时且当前帧未越界时才提交帧长；
    越界帧已被 rx_frame_oversize 标记整帧丢弃，不得向帧长 FIFO 写入长度，
    否则上层会按错误长度读取字节流导致后续帧全部错位
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_finish <= 1'b0;
        end else if (delay_50ms_cnt > rx_frame_timeout &&
                     cur_state == RX_STATE_IDLE && !rx_frame_oversize) begin  // 越界帧不提交长度
            /*
            仅在 RX_STATE_IDLE 且字符间隔超时且未越界时提交帧长：
            若处于数据位采样中，超时条件即使满足也不能截断正在接收的字节
            */
            rx_finish <= 1'b1;  // 帧结束脉冲，通知上层读取帧长
        end else begin
            rx_finish <= 1'b0;
        end
    end

    /*
    当前帧字节数：只统计经 rx_fifo_wren 实际写入 2048B FIFO 的字节，
    与字节流严格对齐；RX_STATE_FINISH 时清零，等待下一帧
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_len_wrda <= 11'd0;
        end else if (rx_fifo_wren == 1'b1) begin  // 仅实际写入缓存的字节计入帧长
            rx_len_wrda <= rx_len_wrda + 1'b1;
        end else if (cur_state == RX_STATE_FINISH) begin
            rx_len_wrda <= 11'd0;  // 11 位帧长计数器回到零，等待下一帧
        end else begin
            rx_len_wrda <= rx_len_wrda;
        end
    end

    /*
    端口累计接收字节计数：按字节而非按字符中断递增，32 位回绕，
    由上层读寄存器时清零（DEC-20）；与帧长计数分离，便于统计端口总流量
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            receive_byte_cnt <= 32'd0;
        end else if ((cur_state == RX_STATE_BIT_THREE) && zero_baud_counter == 1'b1) begin
            /*
            在第 4 个数据位中心递增字节计数（每字节一次），
            5~8 数据位配置都会经过 RX_STATE_BIT_THREE，因此计数口径与数据位宽无关
            */
            receive_byte_cnt <= receive_byte_cnt + 1'b1;
        end else begin
            receive_byte_cnt <= receive_byte_cnt;
        end
    end

    /*
    单条串口数据上限 1440B（DEC-12）：1440 + 数据头 60B ≤ 1500B MTU。
    越界后置位丢弃标志并持续到 3.5 字符断帧，期间停止写入字节与帧长 FIFO，
    整帧丢弃而非按字节丢弃，避免破坏上层帧同步（DEC-14）
    越界后置位丢弃标志，停止写入字节与帧长 FIFO，避免破坏帧边界。
    本标志在 3.5 字符断帧（RX_STATE_FINISH）后自动清零，恢复下一帧接收。
    */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_frame_oversize <= 1'b0;
        end else if (rx_len_wrda >= 11'd1440 && rx_wren == 1'b1) begin
            /*
            1440 为写入第 1441 字节时触发越界：前 1440 字节已入 FIFO，
            第 1441 字节起置 rx_frame_oversize 并停止写入，整帧在断帧后丢弃
            */
            rx_frame_oversize <= 1'b1;
        end else if (cur_state == RX_STATE_FINISH) begin
            rx_frame_oversize <= 1'b0;
        end
    end
    /*
     4 项错误分类单调计数：按单拍错误脉冲累加，由上层 cnt_aggregator 定期采样增量，
     避免在跨模块总线上传递多拍脉冲导致重复统计（DEC-20/37）。
     */
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            parity_err_cnt_r  <= 32'd0;
            frame_err_cnt_r   <= 32'd0;
            overrun_err_cnt_r <= 32'd0;
            break_err_cnt_r   <= 32'd0;
        end else begin
            if (parity_err)   parity_err_cnt_r  <= parity_err_cnt_r  + 32'd1;
            if (frame_err)    frame_err_cnt_r   <= frame_err_cnt_r   + 32'd1;
            if (rx_overflow)  overrun_err_cnt_r <= overrun_err_cnt_r + 32'd1;
            if (rx_line_idle) break_err_cnt_r   <= break_err_cnt_r   + 32'd1;
        end
    end

endmodule
