# FPGA 代码编写规范

> **效力**：本文档对本工程内所有 RTL、仿真与脚本代码具有**强制**约束力（含 AI 辅助生成的代码）。
> 新增或修改代码必须符合本规范；不符合的代码在评审中一律打回。
> 唯一的例外通道见 [§0.3 例外流程](#03-例外流程)——不允许"口头同意"或"以后再说"。

| 项 | 内容 |
| --- | --- |
| 版本 | v1.15 |
| 生效日期 | 2026-11-07 |
| **语言** | **只允许 Verilog-2005。SystemVerilog 与 VHDL 一律禁止（§1）** |
| 适用范围 | `rtl/`（含 `rtl/ip/`、`rtl/uart/ip/`、`rtl/lib/`）、`sim/`、`prj/` 下所有以及新增的代码 |
| 管辖范围 | 命名、格式、建模风格、可综合性、时钟复位、CDC、注释、质量门禁 |

**修订记录**

- v1.15（2026-12-25，PRB-039）：§4.1 强制多 bit 组合中间量显式声明位宽 `wire [N:0]`（Vivado 2018.3 对 `wire x = (cond) ? a : b;` 会推断为 1bit 并截掉 `SLVERR=2'b10`）；§8 CDC 补「快时钟域单拍脉冲不得直接进慢时钟域同步器，必须用翻转位或展宽握手」；§16.1 补仿真挂起限时抓状态定位与 AXI testbench 沿后 `#1` 驱动要求
- v1.14（2026-12-25，PRB-038）：新增 §16.1「写完即检」强制条款与门禁 12 `prj/script/check_syntax.sh`、一键门禁 `prj/script/check_all.sh`——每写完或修改完任一 `.v`/`.vh` 必须立即自动执行真实编译器语法检查（本机 Vivado 2018.3 `xvlog` + `xelab`），不得积攒到提交前；依据 PRB-037/038 教训，语言/注释率/排版三项门禁全过仍可能存在真实语法错误
- v1.13（2026-12-25，PRB-032）：§16 门禁 11 `prj/script/check_format.sh` 增加「禁止组合自赋值」与「实例参数/端口列表相邻项必须带逗号」两项检查，防止行尾注释吞掉逗号或 `assign x = x;` 造成无驱动

| 版本 | 日期 | 变更 |
| --- | --- | --- |
| v1.0 | 2026-11-07 | 初版 |
| v1.1 | 2026-11-07 | 删除 SystemVerilog 允许子集，语言白名单收紧为仅 Verilog-2005；新增 §1.2 扩展名白名单、§1.3 SV/VHDL 写法对照；§16 门禁 1 增加语言检查脚本 |
| v1.2 | 2026-11-07 | §14.1 明确文件头四要素（时间/功能/修改记录/文件说明）；新增 §14.1.1 注释率 ≥ 70%；附录 A 模板增加文件说明与最后修改；§17 检查表增加注释率与四要素两项 |
| v1.3 | 2026-11-07 | §12.3 IP 使用规则重写为 12.3.1–12.3.11：能用官方 IP 就必须用官方 IP、提供源码时优先复用、`source.md` 与文件头溯源、与 §1.1 的 VHDL/SV 冲突处理；§17 检查表增加 IP 使用两项 |
| v1.4 | 2026-11-09 | 新增 §14.4 源文件与注释编码（P-16）：`.v`/`.vh` 统一 GB2312，防止 Vivado 编辑器中文注释乱码；§17 检查表增加编码项 |
| v1.5 | 2026-12-24 | §4.3 对齐由「允许但不强制」改为**强制按列纵向对齐**；§14.1.1 明确禁止逐行复述式模板注释并声明「门禁通过不代表注释合格」；§17 检查表新增对齐与模板注释两项（PRB-015） |
| v1.6 | 2026-12-24 | §14.2/§14.3 强制长注释（≥2 行成段说明、文件头、模块设计说明）用 `/* ... */`，禁止连续 `//` 逐行堆成长注释；§17 检查表同步（PRB-018） |
| v1.7 | 2026-12-24 | §14.3/§17 禁止保留 Vivado/ISE 空模板注释头与未加注释符的裸文本段落（PRB-019） |
| v1.8 | 2026-12-24 | §4.3/§17 明确声明块行尾 `,`/`;` 紧跟标识符、禁止填空格拉齐标点，无位宽声明需补齐位宽列以对齐标识符列（PRB-020） |
| v1.9 | 2026-12-25 | §4.3/§17 明确端口映射、端口/内部声明、参数/`localparam`、`assign` 的**行尾 `//` 注释必须按连续块对齐到同一列**，禁止按各自代码长度随意错落（PRB-025） |
| v1.10 | 2026-12-24 | §3.1/§11/§17 强制状态机寄存器与状态编码常量均须含 `state`/`STATE`，编码统一 `<PREFIX>_STATE_<NAME>`；全库 6 个状态机 477 处状态常量改名（PRB-026） |
| v1.12 | 2026-12-25 | §4.3/§16 门禁 11 增加 `localparam` 行尾 `;` 不得被 `//` 注释吞掉检查；PRB-031 修正全库 40 处参数/状态常量声明语法并新增 11 个 A1 全链路模块 |
| v1.11 | 2026-12-24 | §16 新增门禁 11 `prj/script/check_format.sh`，把 §4.1/§4.2/§4.3 的缩进、K&R、标点、行宽与行尾注释列对齐做成自动检查；全库 17 个文件过程块缩进与排版系统性整改（PRB-027） |
| v1.13 | 2026-12-25 | §16 门禁 11 增补「禁止组合自赋值」与「实例参数/端口相邻项逗号」检查（PRB-032） |
| v1.14 | 2026-12-25 | §16 新增门禁 12 `prj/script/check_syntax.sh` 与 §16.1「写完即检」强制条款、一键门禁 `prj/script/check_all.sh`；Vivado 2018.3 `xvlog` + `xelab` 真实编译展开，所有 `.v` 统一 `` `timescale 1ns / 1ps ``（PRB-038） |
| v1.15 | 2026-12-25 | §4.1 多 bit 组合中间量显式位宽、§8 跨时钟域脉冲翻转位握手、§16.1 AXI testbench 驱动时序与限时抓状态定位（PRB-039） |

---

## 0. 总则

### 0.1 三条不可协商的原则

1. **先能综合，再谈性能**。可综合的代码是底线，反例见 §13。
2. **一个模块只有一个时钟域**。跨域必须在模块边界上显式隔离，不允许模块内部"顺手打两拍"。
3. **代码要被不认识它的人读懂**。命名和注释的第一服务对象是三个月后的自己和同事，不是综合工具。

### 0.2 冲突裁决顺序

```
本规范 > 团队口头约定 > 个人习惯 > 参考代码里抄来的风格
```

拿第三方代码（`rtl/lib/`）改的时候：**第三方目录内保持原风格不动**，只在目录下 `source.md` 记录改动点；一旦搬到 `rtl/core/` 或 `rtl/common/`，必须按本规范重写风格。

### 0.3 例外流程

确实必须违反某条规则时，在该行代码上方的注释里写明：

```verilog
// [STD-EXCEPTION §7.3] 该复位必须为异步：PLL 未锁定前时钟不存在，
//                       同步复位无法生效。已与 <姓名> 于 2026-11-07 评审通过。
```

同时在本文件的 [§18 附录 D 例外登记表](#附录-d例外登记表) 追加一行。**没有登记表的例外视为违规。**

---

## 1. 语言基线

### 1.1 语言白名单：只允许 Verilog-2005

| 语言 | 规定 |
| --- | --- |
| **Verilog-2005**（IEEE 1364-2005） | **唯一允许的语言**。全工程 RTL 与 TB 都必须用此标准书写 |
| **SystemVerilog**（IEEE 1800） | **禁止**。含 `.sv`/`.svh` 扩展名、`logic`、`always_ff`/`always_comb`、`typedef enum`、`interface`、断言属性等，一律不得出现在本工程任何文件中 |
| **VHDL** | **禁止**。不得新建 `.vhd`/`.vho`，不得与 Verilog 混用、不得混合语言仿真 |

> 选 Verilog-2005 而非 Verilog-2001，是因为本规范强制使用 `$clog2`/`$size`（§9.1.3、§10.4、§11.3.4）——这两个系统函数是 IEEE 1364-2005 引入的，Verilog-2001 没有。除此之外**不得使用任何 2005 之后的语法**。

### 1.2 文件扩展名白名单

| 扩展名 | 允许 | 用途 |
| --- | --- | --- |
| `.v` | ✅ | 唯一允许的源码与 testbench 扩展名 |
| `.vh` | ✅ | Verilog 头文件（`` `include `` 用） |
| `.sv` `.svh` | ❌ | SystemVerilog，禁止 |
| `.vhd` `.vhdl` | ❌ | VHDL，禁止 |

### 1.3 SystemVerilog / VHDL 写法对照（一律改写为 Verilog-2005）

| 禁止的写法（SV/VHDL） | 必须改成（Verilog-2005） |
| --- | --- |
| `logic sig;` | `wire sig;` / `reg sig;`（按驱动方式选） |
| `output logic [7:0] d` | `output reg [7:0] d` |
| `always_ff @(posedge clk)` | `always @(posedge clk)` |
| `always_comb` | `always @(*)` |
| `always_latch` | **不允许**。改造逻辑消除 latch（§6.3） |
| `typedef enum {IDLE, RUN} state_t;` | `localparam [1:0] FSM_STATE_IDLE = 2'd0;` …（§11.2） |
| `interface` 封装总线 | 端口逐个列全，或 `include` 头文件里的 `` `define ``/`parameter` |
| `$bits(x)` | `$size(x)`，或直接写 `parameter` 位宽 |
| `unique case` / `priority case` / `casez` 之外的 `case inside` | 普通 `case` + `default` |
| `struct` / `packed struct` | 拆成独立信号，或拼接为 `wire [N-1:0]` |
| `assert property (...)` (SVA) | TB 里用 `if (!cond) $display/@error` 过程式检查 |
| `.sv` / `.svh` 文件 | 改名 `.v` / `.vh`，并按上表改写内容 |

> VHDL 不做对照——不允许编写，遇到 VHDL IP 只能用工具生成的 Verilog 包装或改用纯 Verilog 替代件。

### 1.4 文件头必须声明

每个文件首行起必须有 `timescale` 与文件头注释块（模板见 §18 附录 A）：

```verilog
`timescale 1ns / 1ps
`default_nettype none        // 文件末尾恢复 `default_nettype wire
```

> `default_nettype none` 是**强制**要求。它能拦住"信号名拼错自动生成 1 bit 线"这类最难查的 bug。文件末尾必须写 `` `default_nettype wire `` 以免影响后续文件。

---

## 2. 文件与目录

| 规则 | 要求 |
| --- | --- |
| 2.1 | **一个文件一个模块**。文件名 = 模块名。`uart_rx.v` 里只有一个 `module uart_rx` |
| 2.2 | 文件名全小写，用下划线分词。**禁止**中文文件名、空格、大小写混排 |
| 2.3 | 一个文件**最多**包含一个 `module` + 若干 `localparam`/`function`/`task` |
| 2.4 | 文件放置位置按 `doc/00-engineering/00-directory-structure.md` 执行，不得自建平行目录 |
| 2.5 | 扩展名只许 `.v`（源码）与 `.vh`（头文件），**禁止** `.sv`/`.svh`/`.vhd`（§1.2）。头文件只放 `parameter`、`` `define ``、`function`，**不得**放模块 |
| 2.6 | 禁止在 `rtl/` 下放 testbench、仿真模型、`initial` 激励 |
| 2.7 | 禁止循环 `include`，头文件必须有 include guard |

```verilog
// project_params.vh
`ifndef PROJECT_PARAMS_VH
`define PROJECT_PARAMS_VH
    // 内容
`endif // PROJECT_PARAMS_VH
```

---

## 3. 命名规范

### 3.1 强制命名表

| 对象 | 规则 | 正例 | 反例 |
| --- | --- | --- | --- |
| 模块 | 小写 + 下划线，`<功能>_<子功能>` | `uart_rx`, `fifo_async` | `UART_RX`, `uartrx`, `m1` |
| 文件名 | = 模块名 | `uart_rx.v` | `uart.v`, `rx.v` |
| 实例名 | 小写，`u_<模块名简写>` | `u_rx`, `u_fifo_tx` | `inst1`, `U1` |
| 信号 | 小写 + 下划线 | `data_valid` | `DataValid`, `dv` |
| 参数 | `UPPER_SNAKE_CASE` | `DATA_WIDTH` | `dataWidth`, `dw` |
| 常量/localparam | `UPPER_SNAKE_CASE` | `RX_STATE_IDLE`, `BAUD_DIV` | `idle`, `Idle` |
| 宏 | `UPPER_SNAKE_CASE` | `` `SIM_EN `` | `` `simEn `` |
| 低有效信号 | 加 `_n` 后缀 | `rst_n`, `cs_n` | `rst`, `rstN` |
| 时钟 | `clk_<域>` | `clk_sys`, `clk_125m` | `clk`, `clock`, `clk1` |
| 复位 | 全局 `rst_n`；分域 `rst_<域>_n` | `rst_sys_n` | `reset`, `rstN` |
| 跨域打拍 | `_meta` / `_sync` 后缀 | `tx_req_meta`, `tx_req_sync` | `tx_req_d1`, `tx_req_r` |
| 使能 | `_en` | `wr_en` | `we`, `write_enable` |
| 有效/就绪 | 统一 `_valid` / `_ready` | `din_valid`, `din_ready` | `vld`, `rdy`, `ack_n` |
| 计数器 | `_cnt` | `bit_cnt` | `i`, `counter`, `count1` |
| 状态机寄存器 | 必须含 `state`；三段式用 `cur_state` / `nxt_state`，多状态机加模块前缀 `<prefix>_cur_state` / `<prefix>_nxt_state` | `cur_state`, `ethtx_cur_state` | `cs`, `ns`, `fsm`, `curr` |
| 状态编码常量 | 必须含 `STATE`，统一 `<PREFIX>_STATE_<NAME>` 全大写（§11.3.1） | `RX_STATE_IDLE`, `ETH_TX_STATE_HEAD_SEND` | `RX_IDLE`, `S_IDLE`, `eth_tx_idle`, `idle` |

### 3.2 命名禁区

- **禁止拼音**（`shizhong`、`fuwu`）。用英文；实在不会拼就查，别用拼音。
- **禁止无意义前缀/后缀**：`tmp`、`temp`、`data1`、`data2`、`new_`、`old_`、`xxx`。
- **禁止单字母信号名**，仅允许 `for` 循环变量 `i`、`j`、`k`。
- **禁止把位宽编进名字**：写 `addr` 不写 `addr32`（换参数时会全是谎言）。
- **禁止同一信号在不同层级改名**（`din` → `d_in` → `data_in`），连线错误的主要来源。

### 3.3 缩写白名单

只允许这些缩写，其余一律写全：`clk` `rst` `addr` `len` `cnt` `ptr` `buf` `pkt` `crc` `fifo` `ram` `rom` `reg` `en` `valid` `sync` `meta` `ack` `req` `rx` `tx` `dout` `din` `sel` `cfg` `stat` `err`。

---

## 4. 代码格式

### 4.1 硬性格式

| 项 | 规定 |
| --- | --- |
| 缩进 | **4 空格**。禁止 Tab（`.gitattributes` 中 `*.v -text` 或编辑器配置保证） |
| 行宽 | ≤ **100** 字符（含缩进） |
| 行尾 | 无多余空格；文件以单个换行结尾（LF） |
| 空行 | 模块之间 2 行；`always`/`function`/`task` 之间 1 行 |
| 括号 | `if (` / `case (` 左括号后无空格，右括号前无空格 |
| 组合中间量位宽 | 多 bit 组合结果必须显式声明 `wire [N:0]`；禁止 `wire x = (cond) ? a : b;` 省略位宽（Vivado 2018.3 会推断为 1bit 并截掉高位，PRB-039） |

### 4.2 begin/end 风格（K&R）

```verilog
// 正确
if (a == b) begin
    x <= 1'b1;
end else begin
    x <= 1'b0;
end

// 错误：begin 独占一行（浪费行宽），或 end 后无 else
if (a == b)
begin
    x <= 1'b1;
end
else
begin
    x <= 1'b0;
end
```

### 4.3 对齐（强制）

端口声明、内部 `wire`/`reg` 声明、参数/`localparam` 列表、连续赋值 `assign`、端口映射 `.port(sig)` **必须纵向对齐**，块内不允许出现个别行错位；同一文件内的同类块采用同一对齐列宽。对齐以**列**为单位：方向/类型列、位宽列、标识符列、赋值/连接符列、注释起始列分别对齐；**行尾标点（`,`、`;`）必须紧跟标识符或表达式，禁止为对齐标点而在标识符与标点之间填充空格**（无位宽声明的标识符列与有位宽声明保持同一列，位宽列以空格补齐而不是省去分隔符）。

**行尾 `//` 注释对齐（强制）**：上述五类语句中，连续相邻的带行尾 `//` 注释的行必须把 `//` 对齐到同一列（取块内最长代码行长度 + 2 空格，且不超过 100 列）；块与块之间以空行、块注释或不同语句类型分隔后各自对齐。端口映射中的 `.port(sig),  // 说明` 与端口声明、内部声明、参数定义、连续赋值一视同仁，禁止按每行代码长度把注释写成阶梯状。

```verilog
module uart_rx #(
    parameter integer CLK_FREQ_HZ = 100_000_000,  // 输入时钟频率，单位 Hz
    parameter integer BAUD_RATE   = 115_200       // 目标波特率，单位 bps
) (
    input  wire       clk_sys,      // 系统时钟
    input  wire       rst_n,        // 低有效复位
    input  wire       rx_pin,       // 串行数据输入，低电平起始
    output reg  [7:0] rx_data,      // 接收到的数据字节
    output reg        rx_valid      // 字节有效脉冲，单拍
);

localparam [3:0] UART_STATE_IDLE    = 4'd0;  // 等待起始位
localparam [3:0] UART_STATE_HEADER  = 4'd1;  // 解析帧头
localparam [3:0] UART_STATE_PAYLOAD = 4'd2;  // 接收净荷
```

**禁止**下列写法：

- 端口列表里 `input wire [31:0] a,`、`output wire [7:0] bb ,` 方向/位宽/标识符/逗号列参差；
- `reg  [15:0] rs232_leng_reg      ;` 这类为对齐分号而在标识符与 `;` 间拉空格的写法（正确：`reg  [15:0] rs232_leng_reg;`）；
- 无位宽声明 `reg        gmii_crc_en;` 比同块有位宽声明 `reg  [15:0] eth_tx_cnt;` 的标识符列少 1 列；
- 同一 `localparam` 块中某几行对齐、某几行不对齐；
- 用增加空格把注释硬推到很远的位置，导致代码行超过 100 列（§4.2 行宽限制优先，此时应换行分块）。


### 4.4 空行与分块

用注释横幅把文件切成逻辑块，块间空 1 行：

```verilog
//-----------------------------------------------------------------------------
// 1. 参数与常量
//-----------------------------------------------------------------------------
//-----------------------------------------------------------------------------
// 2. 内部信号
//-----------------------------------------------------------------------------
//-----------------------------------------------------------------------------
// 3. 时序逻辑
//-----------------------------------------------------------------------------
```

---

## 5. 端口与模块接口

### 5.1 端口声明

- **强制** ANSI 风格（端口列表内声明类型），**禁止**旧式端口再声明一次。
- 每个端口**一行**，禁止多个信号挤一行。
- 端口顺序固定：**`clk` → `rst` → 输入 → 输出 → `inout`（尽量没有）**。
- 输入用 `input wire`，输出时序用 `output reg`，输出组合用 `output wire`。**禁止 `output logic` 等 SV 类型**（§1.3）。

```verilog
module uart_rx #(
    parameter integer CLK_FREQ_HZ = 100_000_000,
    parameter integer BAUD_RATE   = 115_200
) (
    input  wire       clk_sys,
    input  wire       rst_n,

    input  wire       rx_pin,

    output reg  [7:0] rx_data,
    output reg        rx_valid
);
```

### 5.2 接口规则

| 规则 | 要求 |
| --- | --- |
| 5.2.1 | **强制**命名端口例化 `.port(sig)`，禁止位置例化 |
| 5.2.2 | 一个模块的输出端口数量建议 ≤ 32；过多说明职责不清，应拆分 |
| 5.2.3 | 禁止用 `inout` 做模块间通信。`inout` 只允许出现在**顶层**对接 IO 缓冲（`IOBUF`/`ALT_IOBUF`） |
| 5.2.4 | 内部禁止三态（`1'bz`）。内部总线用 mux + valid 仲裁 |
| 5.2.5 | 端口必须全部被使用；未使用需在例化处注释原因 |
| 5.2.6 | 参数必须有默认值，且默认值必须可综合（不得依赖仿真宏） |

### 5.3 例化格式

```verilog
uart_rx #(
    .CLK_FREQ_HZ (CLK_FREQ_HZ),
    .BAUD_RATE   (BAUD_RATE)
) u_rx (
    .clk_sys  (clk_sys),
    .rst_n    (rst_n),
    .rx_pin   (rx_pin),
    .rx_data  (rx_data),
    .rx_valid (rx_valid)
);
```

---

## 6. 赋值与建模

### 6.1 时钟沿与赋值方式（唯一正确配对）

| 建模对象 | 事件控制 | 赋值符号 | 强制 |
| --- | --- | --- | --- |
| 时序逻辑（寄存器） | `always @(posedge clk)`，**只能用这一种** | **非阻塞 `<=`** | ✅ |
| 组合逻辑 | `always @(*)`，**只能用这一种** | **阻塞 `=`** | ✅ |

> `always_ff` / `always_comb` 是 SystemVerilog 语法，本工程禁止（§1.3）。想靠工具自动查 latch，只能靠 §6.3 的默认值写法 + §16 的 lint 门禁。

**在时序块里用 `=` 是严重违规**（仿真与综合不一致，竞态的最常见来源）。**在组合块里用 `<=` 同样违规**。

### 6.2 一个 always 块只做一件事

一个 `always` 块**只驱动一类信号**，且**一个信号只能在一个 `always` 块里赋值**。多驱动是 X 传播和综合报错的根源。

### 6.3 组合逻辑必须防 latch

`always @(*)` 块内的**每一条输出信号**都必须：

- 在块首赋**默认值**，或
- 在 `if/case` 的所有分支（含 `else`/`default`）中都被赋值

```verilog
// 正确：先给默认值
always @(*) begin
    nxt_state = cur_state;      // 默认保持
    case (cur_state)
        UART_STATE_IDLE : if (start) nxt_state = UART_STATE_RUN;
        UART_STATE_RUN  : if (done)  nxt_state = UART_STATE_IDLE;
        default         :           nxt_state = UART_STATE_IDLE;
    endcase
end
```

自检手段：仿真在时间 0 检查 latch（VCS `+rad`、Verilator `--lint-only -Wall` 的 `LATCH` 告警），或对综合日志 grep `latch`，**必须零匹配**。

### 6.4 禁止的建模方式

| 禁止 | 原因 | 替代 |
| --- | --- | --- |
| 同一 `always` 混用 `<=` 和 `=` | 竞态、仿真综合不一致 | 拆成两个块 |
| 两个 `always` 驱动同一信号 | 多驱动 | 单驱动 + mux |
| `always @(posedge clk or posedge clk2)` | 双时钟沿 | 拆成两个时钟域 + CDC |
| `always @(posedge clk or negedge rst_n or posedge set)` | 多异步控制 | 用寄存器 + 优先级组合 |
| 组合逻辑反馈成环 | 组合环，综合报 loop | 打断成寄存器级 |
| `assign x = x + 1;` | 自赋值环 | 时序块 |
| `always @(a, b)` 手写敏感表 | 易漏信号 → 仿真/综合不一致 | 一律 `always @(*)` |

### 6.5 位选择与拼接

- 常量索引优先：`data[7:0]`；变量索引必须保证不越界，或使用掩码。
- **禁止**可变部分选择（`data[base +: 8]`）出现在会被综合的关键路径上——若工具支持且确有需要，用 `for` + `generate` 展开。
- 拼接左边为高位：`{hi, lo}` 中 `hi` 在高位。

---

## 7. 时钟与复位

### 7.1 时钟规则

| 规则 | 要求 |
| --- | --- |
| 7.1.1 | 时钟**只能**由时钟专用网络驱动（全局时钟缓冲/PLL 输出）。**禁止**用逻辑门产生时钟 |
| 7.1.2 | **禁止**门控时钟。需要暂停就用时钟使能 `if (ce) q <= d;` |
| 7.1.3 | **禁止**用 `clk` 当数据用（`assign d = clk;`） |
| 7.1.4 | **禁止**用 LUT 分频产生的信号当时钟。分频只用于产生**使能脉冲** |
| 7.1.5 | 一个模块**只有一个**时钟输入（PLL/MMCM 例化模块除外） |
| 7.1.6 | 时钟频率用 `parameter` 传入，用于计算分频/计数，不硬编码魔数 |

```verilog
// 正确：分频产生使能，不产生时钟
always @(posedge clk_sys) begin
    if (!rst_n) begin
        div_cnt <= 0;
        tick_1k <= 1'b0;
    end else if (div_cnt == CLK_FREQ_HZ / 1000 - 1) begin
        div_cnt <= 0;
        tick_1k <= 1'b1;
    end else begin
        div_cnt <= div_cnt + 1'b1;
        tick_1k <= 1'b0;
    end
end
```

### 7.2 复位策略（工程统一）

**默认方案：异步置位、同步释放**。顶层用复位同步器产生全局 `rst_n`，**各功能模块内部一律使用同步复位**：

```verilog
always @(posedge clk_sys) begin
    if (!rst_n) begin
        // 复位值
    end else begin
        // 正常工作
    end
end
```

顶层复位同步器（放 `rtl/common/reset_sync.v`）：

```verilog
module reset_sync (
    input  wire clk,
    input  wire arst_n,
    output wire rst_n
);
    reg [1:0] sync;
    always @(posedge clk or negedge arst_n) begin
        if (!arst_n) begin
            sync <= 2'b00;
        end else begin
            sync <= {sync[0], 1'b1};
        end
    end
    assign rst_n = sync[1];
endmodule
```

### 7.3 复位规则细则

| 规则 | 要求 |
| --- | --- |
| 7.3.1 | 复位**低有效**，命名 `_n`。全工程不得混用高有效 |
| 7.3.2 | 复位只用于**控制通路**（状态机、计数器、valid 标志）。**数据通路的流水寄存器禁止复位**——复位数据寄存器浪费布线资源且拖慢时序 |
| 7.3.3 | 每个寄存器有且仅有一个复位源 |
| 7.3.4 | 禁止在复位分支里写非复位值（"复位时顺便初始化计算"是反模式） |
| 7.3.5 | 复位释放必须与时钟同步（由 §7.2 的同步器保证），**禁止**把异步复位直接接到各模块 |
| 7.3.6 | 上电初始化（FPGA 支持）与复位是两件事：不得依赖 `initial` 给寄存器赋值代替复位 |

---

## 8. 跨时钟域（CDC）

### 8.1 硬性要求

| 规则 | 要求 |
| --- | --- |
| 8.1.1 | **所有**跨域信号必须经过同步处理。没有例外 |
| 8.1.2 | CDC 处理必须收敛在**独立模块**里（`rtl/common/`，子系统专用的自研 FIFO 可就近放 `<子系统>/ip/`，如 `rtl/uart/ip/async_fifo.v`，PRB-028），不允许散落在业务逻辑中打拍 |
| 8.1.3 | **单 bit 电平信号**：两级触发器同步（`sync_2ff`），且只能传"慢变/电平"信号，不能传脉冲 |
| 8.1.4 | **单 bit 脉冲/事件**：`toggle` 翻转同步 或 握手（req/ack），不得直接两级同步 |
| 8.1.5 | **多 bit 数据**：**禁止**逐位打两拍（各 bit 到达时刻不同，会撕出非法值）。必须用：异步 FIFO、握手 + 稳定数据、或 Gray 码（仅限递增/递减计数） |
| 8.1.6 | 同步链的触发器**禁止被综合优化掉**：加 `(* ASYNC_REG = "TRUE" *)` 或工具等效属性 |
| 8.1.7 | 同步后的信号必须打 `_sync` 后缀，中间级 `_meta` |

### 8.2 单 bit 电平同步模板

```verilog
module sync_2ff (
    input  wire clk_dst,
    input  wire rst_n,
    input  wire sig_async,
    output wire sig_sync
);
    (* ASYNC_REG = "TRUE" *) reg meta;
    (* ASYNC_REG = "TRUE" *) reg sync;

    always @(posedge clk_dst) begin
        if (!rst_n) begin
            meta <= 1'b0;
            sync <= 1'b0;
        end else begin
            meta <= sig_async;
            sync <= meta;
        end
    end

    assign sig_sync = sync;
endmodule
```

### 8.3 CDC 检查门禁

综合前必须跑 CDC 检查（Vivado `report_cdc`、SpyGlass CDC、或自建脚本扫描 `_sync` 命名），**每条跨域路径要么有同步器、要么有 `set_false_path`/`set_clock_groups` 的书面理由**。`report_cdc` 中的 `Critical` 级必须为 0。

---

## 9. 位宽、数值与符号

### 9.1 位宽

| 规则 | 要求 |
| --- | --- |
| 9.1.1 | 所有信号**显式声明位宽**。`reg a;` 是一位的，不是"未知宽度"——但仍然要求写 `reg a;` 时明确是 1 bit，或写 `reg [0:0]`? **规定：1 bit 信号写 `reg a;` 不加范围，多 bit 必须写 `[W-1:0]`** |
| 9.1.2 | 位宽用 `parameter` 定义并集中声明，禁止各处硬编码 `[31:0]` |
| 9.1.3 | 地址位宽用 `$clog2(DEPTH)` 计算，不要手算 |
| 9.1.4 | 赋值时位宽必须**显式**匹配。扩展显式写 `{{(W-8){1'b0}}, byte}`，截断显式写 `wide[7:0]` |
| 9.1.5 | **禁止**依赖隐式位宽推断做扩展/截断（工具不报错，但语义容易错） |

### 9.2 数值字面量

| 规则 | 要求 |
| --- | --- |
| 9.2.1 | 必须写**位宽 + 基数**：`32'd1000`、`8'hFF`、`4'b1010`。**禁止**裸数字 `1000`（默认 32 bit 有符号，与向量比较时符号扩展出错） |
| 9.2.2 | 十进制用 `'d`，十六进制用 `'h`，二进制仅用于位模式（掩码、编码） |
| 9.2.3 | 禁止使用 `x`/`z` 作为驱动值（仿真例外：testbench 允许 `1'bx` 做强制未知） |
| 9.2.4 | 比较时两侧位宽必须一致；`cnt == 8'd255` 而不是 `cnt == 255` |

```verilog
// 错误：溢出判断永远不成立，因为 255 是 32 位有符号
if (cnt8 == 255) ...

// 正确
if (cnt8 == 8'd255) ...
```

### 9.3 有符号运算

- 默认全部按**无符号**处理。
- 必须做有符号运算时：`$signed()` 显式转换，且**两侧都是**有符号，禁止一有一无混算。
- 触发"有符号陷阱"的写法（一侧有符号一侧无符号 → 整体变无符号）：`if (signed_a < 0)` 里的 `0` 是 32 位有符号，`signed_a` 是 8 位有符号 → 结果按无符号比较，负数判断失效。必须写 `if (signed_a < 8'sd0)`。

---

## 10. 参数与常量

| 规则 | 要求 |
| --- | --- |
| 10.1 | 用 `parameter` 做**可配置**项（位宽、深度、分频比），必须有默认值 |
| 10.2 | 用 `localparam` 做**内部**常量（状态编码、派生值），禁止外部覆盖 |
| 10.3 | **禁止**用 `` `define `` 做参数传递。`` `define `` 只用于：编译开关（`` `SIM ``）、include guard、跨文件宏 |
| 10.4 | 派生参数必须由源参数算出，禁止二次硬编码：`localparam integer ADDR_W = $clog2(DEPTH);` |
| 10.5 | 参数必须有合法性检查（仿真期）：

```verilog
// synthesis translate_off
initial begin
    if (DATA_WIDTH % 8 != 0) begin
        $display("ERROR: DATA_WIDTH must be a multiple of 8");
        $finish;
    end
end
// synthesis translate_on
```

| 规则 | 要求 |
| --- | --- |
| 10.6 | 禁止在可综合代码里用 `$display`/`$finish` 之外的系统任务，且必须用 `// synthesis translate_off` … `// synthesis translate_on` 包住（**禁止用 `` `ifdef SYNTHESIS `` 代替**，宏在各工具下不一定定义） |

---

## 11. 状态机（FSM）

### 11.1 强制三段式

| 段 | 内容 | 赋值 |
| --- | --- | --- |
| ① 状态寄存器 | `cur_state <= nxt_state` | 时序 `<=` |
| ② 次态逻辑 | 组合，`default` 必须回到 `FSM_STATE_IDLE` 或安全态 | 组合 `=` |
| ③ 输出逻辑 | **优先时序输出**（避免组合毛刺送到模块外部） | 时序 `<=` |

### 11.2 FSM 模板

```verilog
//-----------------------------------------------------------------------------
// 状态编码
//-----------------------------------------------------------------------------
localparam [1:0] FSM_STATE_IDLE  = 2'd0;
localparam [1:0] FSM_STATE_START = 2'd1;
localparam [1:0] FSM_STATE_DATA  = 2'd2;
localparam [1:0] FSM_STATE_STOP  = 2'd3;

reg [1:0] cur_state;
reg [1:0] nxt_state;

//-----------------------------------------------------------------------------
// ① 状态寄存器
//-----------------------------------------------------------------------------
always @(posedge clk_sys) begin
    if (!rst_n) begin
        cur_state <= FSM_STATE_IDLE;
    end else begin
        cur_state <= nxt_state;
    end
end

//-----------------------------------------------------------------------------
// ② 次态逻辑
//-----------------------------------------------------------------------------
always @(*) begin
    nxt_state = cur_state;                  // 默认保持，防 latch
    case (cur_state)
        FSM_STATE_IDLE  : if (start_pulse)     nxt_state = FSM_STATE_START;
        FSM_STATE_START :                      nxt_state = FSM_STATE_DATA;
        FSM_STATE_DATA  : if (bit_cnt == 3'd7) nxt_state = FSM_STATE_STOP;
        FSM_STATE_STOP  :                      nxt_state = FSM_STATE_IDLE;
        default         :                      nxt_state = FSM_STATE_IDLE;
    endcase
end

//-----------------------------------------------------------------------------
// ③ 输出（时序输出）
//-----------------------------------------------------------------------------
always @(posedge clk_sys) begin
    if (!rst_n) begin
        rx_valid <= 1'b0;
    end else begin
        rx_valid <= (cur_state == FSM_STATE_STOP);
    end
end
```

### 11.3 FSM 规则

| 规则 | 要求 |
| --- | --- |
| 11.3.1 | 状态编码用 `localparam`，必须含 `STATE` 并统一 `<PREFIX>_STATE_<NAME>`，禁止裸数字（`case (cur_state) 2'd1:` 是违规） |
| 11.3.2 | `case` 必须有 `default`，且 `default` 必须落到**安全状态**（通常是 IDLE），不能落到中间态 |
| 11.3.3 | 单 bit 编码用于小状态机（≤ 8 态，追求速度）；`gray`/`one-hot` 用于大状态机（FPGA 上 one-hot 天然友好，状态 > 8 时优先 one-hot） |
| 11.3.4 | 状态数量 ≤ 16 时用 `[3:0]`，编码值留余量便于扩展；禁止 `[N:1]` 这种 `$clog2` 精确位宽（加态就改位宽，易漏改） |
| 11.3.5 | 禁止在状态机里做长组合运算（乘除、大 mux）；把运算提到状态机外面，状态机只做跳转判断 |
| 11.3.6 | 超时保护：所有等待外部响应的状态必须有超时跳转，超时计数必须可参数化 |

---

## 12. 存储器与 IP 推断

### 12.1 BRAM 推断模板

**一个 `always` 块只描述一个 memory 端口**，读写分支清晰，工具才认得出 BRAM：

```verilog
// 简单双端口：写端口 A，读端口 B
always @(posedge clk) begin
    if (wr_en) begin
        mem[wr_addr] <= wr_data;
    end
end

always @(posedge clk) begin
    rd_data <= mem[rd_addr];        // 输出寄存，时序更好
end
```

### 12.2 存储器规则

| 规则 | 要求 |
| --- | --- |
| 12.2.1 | **禁止**在同一 `always` 块内混写多个端口 |
| 12.2.2 | 读优先/写优先的**同址同时读写**行为必须显式写明（标准不同工具推断结果不同），文档里列出来 |
| 12.2.3 | 深度 ≤ 64 且位宽窄的存储不要用 BRAM 推断，用分布式 RAM 或直接寄存器堆（避免浪费整块 BRAM） |
| 12.2.4 | ROM 初值用 `$readmemh`，必须带 `translate_off/on`? **不**——`$readmemh` 是可综合的（工具支持），但**路径必须相对**，且该文件必须入库；禁止 `initial` 循环赋值给 ROM |
| 12.2.5 | 存储器的 `initial` 清零只在仿真中做；FPGA 上依赖内置初始化或外部写入 |
| 12.2.6 | 大于 1 块 BRAM 的存储**必须**用 IP 核（`rtl/ip/`）或显式例化，不要靠代码推断让工具自己拼 |

### 12.3 IP 使用规则

| 规则 | 要求 |
| --- | --- |
| 12.3.1 | **能用官方 IP 就必须用官方 IP**。Vivado 工程中，只要 Xilinx 官方 IP（IP Catalog 内置 IP、官方 IP 包）能实现该功能，一律用官方 IP，**不自研重复实现**。典型场景：同步/异步 FIFO、BRAM/ROM、时钟管理（MMCM/PLL）、DSP48 乘加、串行收发器（GT）、以太网 MAC、CAN/AXI 外设、CDC 同步器 |
| 12.3.2 | 自研的前提是官方 IP **确实不满足**（功能、位宽、时序、资源、许可证中任一项不匹配）。此时必须在 wrapper 文件头写明「为什么不用官方 IP」，否则评审打回 |
| 12.3.3 | **提供源码的 IP 优先复用**。若 IP 随附可综合源码（官方源码包、开源核、厂商参考设计），其中已有可直接复用的模块，则复用而不是自己重写；「自己写更干净/更可控」不作为重写理由 |
| 12.3.4 | 但**不照搬不适用的**：复用前必须确认位宽、接口协议、时钟域、复位极性（§7.3.1 低有效）与本工程一致；不一致时优先改接口包装（wrapper），而不是把对方内部逻辑改得面目全非 |
| 12.3.5 | **存放位置**：Vivado 生成的 IP 与 `.xci` 配置放 `rtl/ip/`；**子系统专属 IP 放 `rtl/<子系统>/ip/`**（如 UART 用到的 IP 放 `rtl/uart/ip/`）；复用/引入的第三方可综合源码放 `rtl/lib/<组件名>/`（见目录说明 §二） |
| 12.3.6 | **不得直接改第三方原文件**。必须修改时：要么在 wrapper 层做适配，要么复制到 `rtl/` 按本规范重写风格（§0.2），并在 `source.md` 逐条记录改动点 |
| 12.3.7 | 每个复用的第三方源码目录**必须**有 `source.md`：出处 URL / 版本或 commit / 许可证 / 本地改动点 / 被谁例化 |
| 12.3.8 | 复用的模块**同样适用本规范**：文件头四要素（§14.1）必须齐全，「文件说明」里注明「来源：<项目> <版本>」 |
| 12.3.9 | 例化 IP 必须封装 wrapper（`rtl/core/xxx_wrapper.v`），业务代码只例化 wrapper；换器件/IP 版本时只改一处。**禁止**在业务代码直接例化厂商原语（`RAMB36E1`、`M9K`） |
| 12.3.10 | **与 §1.1 的冲突处理**：官方 IP 若以 **VHDL / SystemVerilog 源码**形式交付，优先改用其 `.xci` 生成的网表/加密形式，避免引入非 Verilog-2005 源码。确实必须引入源码参与综合时，走 §0.3 例外流程，并在附录 D 登记「为何无法用网表形式」 |
| 12.3.11 | IP 生成的产物（综合网表、`*_sim_netlist.v`、`.dcp`）**不入库**（`.gitignore` 已排除），但 `.xci` 与 wrapper 必须入库——保证 clone 后能重现工程 |

---

## 13. 可综合性禁区

以下写法在仿真里能过、综合时行为不同或直接报错，**全部禁止**出现在 `rtl/` 下：

| 禁止项 | 说明 |
| --- | --- |
| `#10` 延迟 | 可综合代码中无意义，综合工具忽略，造成仿真/板级不一致 |
| `initial` 块 | FPGA 上仅允许：ROM 初始化、寄存器初值（工具明确支持时）。其余场景一律用复位 |
| `while` / `repeat` / `forever` | 不可综合（`generate` + 常量边界 `for` 可以） |
| `fork/join` | 不可综合 |
| `real` / `time` / `realtime` | 不可综合 |
| 非常量边界的 `for` | 循环次数必须编译期确定 |
| 递归 `function` | 不可综合 |
| `force` / `release` | 仅调试，禁止提交 |
| 动态数组/队列/关联数组 | 不可综合 |
| `$random` 在 RTL | 仅 testbench |
| 未初始化即使用 | 仿真得 `x`，综合得 0 → 行为不一致 |
| 依赖 `casex` / `casez` 的通配 | 优先 `casez`，`casex` 会把 `x` 也当通配，掩盖问题 |
| 三态内部总线 | 见 §5.2.4 |
| 组合环 | 见 §6.4 |
| **SystemVerilog / VHDL 语法** | `logic`、`always_ff`/`always_comb`、`typedef`、`interface`、`$bits` 等一律禁止（§1.1、§1.3）。部分工具会"宽容"接受，但换工具/换版本即失败 |

**`for` 循环规则**：边界必须是 `localparam`/`parameter` 的整数表达式，循环体不得有跨迭代的状态依赖；例化场景一律用 `generate for`。

---

## 14. 注释规范

### 14.1 文件头（强制，模板见 §18 附录 A）

必须包含**四要素**（依据 `工程规范.md` §2.2，P-02）：

| 要素 | 字段 | 要求 |
| --- | --- | --- |
| **时间** | `创建日期` / `最后修改` | 格式 `YYYY-MM-DD HH:MM`；改代码必同步更新「最后修改」 |
| **功能** | `功能` | 一句话，≤ 50 字 |
| **修改记录** | `修订记录` | 累积不删，每条含版本/日期/人/改动摘要 |
| **文件说明** | `文件说明` | 文件在工程中的角色：属于哪个子系统、被谁例化、对应哪条需求编号 |

其余必填字段：文件名、模块名、语言（固定 `Verilog-2005`）、时钟域、复位策略、参数、作者、版本、依赖模块。

### 14.1.1 注释率 ≥ 70%

注释行 / 代码行 ≥ **70%**（口径与检查脚本见 `工程规范.md` §2.1、`prj/script/check_comment_ratio.sh`）。低于 70% 的模块按**未完成**处理。

> 注：70% 靠写「为什么这么写」达成，不是靠复述代码。**复述式注释不计入有效注释，评审时按无效处理，门禁通过不代表注释合格。**
>
> **明确禁止的复述式模板注释**（逐行贴标签刷注释率）：
> - 「端口声明，接口语义不变」「内部信号声明，保留命名与位宽」「参数常量，集中定义便于例化覆盖」
> - 「组合连接，保持信号语义」「逻辑实现，行为与老源码等价」「条件判决，维持时序边界」
> - 「时序/组合块，保持触发条件与行为」「分支译码，保留优先权顺序」「端口映射，按原实例连接关系保留」
> - 「低有效复位，保证上电进入确定状态」「工作时钟，决定时序推进节拍」「计数器用于超时或帧间隔判决」
>
> 正确做法是**按功能块写一行「这段在做什么、为什么这么做」**（§14.2），在非显然的位运算、魔数、CDC 路径、状态跳转条件处解释原因；显然的 `input`/`wire`/`assign` 无需逐行注释。

### 14.2 注释级别

| 位置 | 要求 |
| --- | --- |
| **长注释（≥2 行成段说明）** | **一律用 `/* ... */` 块注释，禁止用连续 `//` 逐行堆成长注释**；文件头块、模块设计说明、状态转移表、配置位域表、时钟域/中断口径表均属长注释（§14.3） |
| 单行短注释 / 行尾注释 | 可用 `//`，只写一行「为什么」，不用于成段说明 |
| `module` 前 | 文件头块（必填全部字段，用 `/* ... */`） |
| 每个 `always` / `assign` 组前 | 一行说明"这段在做什么"（**做什么**，不是"这是一个 if 语句"） |
| 每个 `parameter` | 行尾注释单位与含义：`parameter integer CLK_FREQ_HZ = 100_000_000, // 单位 Hz` |
| 每个非显然的位运算/魔数 | 说明为什么是这个数 |
| `case` 分支 | 非自解释分支需注释触发条件 |
| CDC 路径 | 必须注释源域/目的域/同步方式 |
| 时序例外 | 必须注释对应的 `set_false_path` 理由 |

### 14.3 注释禁区

- **禁止**用连续 `//` 写长注释：两行及以上的成段说明（含文件头、模块说明、表格）必须用 `/* ... */` 块注释；`/* */` 内不得嵌套 `/*`。
- **禁止**保留 Vivado/ISE 自动生成的空模板注释头（`Company:`、`Engineer:`、`Design Name:`、`Tool Versions:`、`Description:`、`Dependencies:`、`Revision 0.01 - File Created`、`Additional Comments:` 等字段未填写）；文件头按 §14.1 四要素统一填写，空模板头整块删除。
- **禁止**未加注释符的裸文本段落（如「【模块设计说明】」直接写在代码里）；所有说明文字必须位于 `/* ... */` 或 `//` 内。
- **禁止**注释掉的旧代码（用 git 找回，不要留在文件里）。
- **禁止**与代码矛盾的注释（改代码必须同步改注释，注释错误比没注释更危险）。
- **禁止**写成编译器日记（"改了一下这里"）——修订记录统一放文件头。
- 注释语言：**中文或英文任选但同一文件内统一**；专有名词、信号名保持原文。

```verilog
// 正确：说明为什么
localparam integer BAUD_DIV = CLK_FREQ_HZ / BAUD_RATE;   // 16 倍过采样的采样间隔

// 错误：复述代码
// 如果 baud_cnt 等于 BAUD_DIV 减 1 则清零
if (baud_cnt == BAUD_DIV - 1) ...
```

### 14.4 源文件与注释编码（P-16）

所有 `.v` / `.vh` 文件统一保存为 **GB2312**（Windows 中文 ANSI / 代码页 936；GBK 为其超集，保存为 GBK 同样兼容），与 `工程规范.md` §2.4 一致。

| 项 | 要求 |
| --- | --- |
| 编码 | 整个源文件 GB2312；代码本体只允许 ASCII，中文只出现在注释与文件头 |
| 禁止 | UTF-8（含 BOM）、UTF-16、一个文件内多种编码 |
| 原因 | Vivado 在中文 Windows 下按 ANSI/GBK 打开文件，UTF-8 中文注释会乱码 |
| 存量文件 | 历史 UTF-8 文件在下次修改时一并转码；新增文件首次保存即选 GB2312 |
| 提交前 | VSCode 右下角编码显示 `GB2312`，且文件无乱码 |

> 编码是**文件级**属性，不存在"只给注释用 GB2312"的写法。Git 按字节存储、不做转码；GitHub 网页预览中文可能乱码，以本地 Vivado / VSCode 显示为准。

---

## 15. 综合、时序与实现相关

| 规则 | 要求 |
| --- | --- |
| 15.1 | 顶层输出必须**寄存**（打一拍再出 IO），除非有明确理由（如 DDR 接口时序要求） |
| 15.2 | 关键路径上的组合逻辑层数 ≤ 4（LUT 级）；超了要插流水线 |
| 15.3 | 扇出 > 100 的信号必须复制寄存器（`max_fanout` 属性）或加缓冲，并在文档记录 |
| 15.4 | 跨模块的时序例外必须写在 `prj/constraints/` 里，**禁止**用代码里的 `(* keep *)` 掩盖时序问题 |
| 15.5 | 用于调试的 ILA/VIO 例化必须能一键关闭（用 `` `ifdef DEBUG_ILA `` 包住），交付版本不得含调试核 |
| 15.6 | 禁止使用厂商专属属性（`ASYNC_REG` 除外）在 `rtl/core`；厂商属性只允许出现在 `rtl/top` 或 wrapper |
| 15.7 | 综合日志必须检查：`latch` 数量 = 0、`Critical Warning` 逐条评审、时序 WNS ≥ 0 |

---

## 16. 质量门禁

提交前**必须**全部通过，任何一项失败不得提交：

| # | 门禁 | 命令/手段 | 通过标准 |
| --- | --- | --- | --- |
| 1 | 语言/扩展名 | `prj/script/check_lang.sh`（见下） | 无 `.sv`/`.svh`/`.vhd` 文件，无 SV 关键字 |
| 2 | 编译 | `prj/script/check_syntax.sh` 自动调用 Vivado `xvlog` + `xelab`（无 Vivado 时回退 `iverilog -g2005` / `verilator --lint-only`） | 0 error；warning 逐条说明 |
| 3 | Lint | `verilator --lint-only -Wall -Wno-fatal --language 1364-2005` | 0 error；warning 逐条说明 |
| 4 | Latch 检查 | 综合日志 / lint | 0 个推断 latch |
| 5 | 位宽检查 | lint `WIDTH` 类告警 | 0 条未说明的位宽告警 |
| 6 | 仿真回归 | `prj/script/` 下回归脚本 | 全部用例 pass，且是自查 pass（有 `$error`/assert） |
| 7 | CDC | `report_cdc` / 人工评审 | `Critical` = 0 |
| 8 | 复位检查 | 人工评审 §7.3 | 数据通路无复位 |
| 9 | 时序 | `report_timing_summary` | WNS ≥ 0，WHS ≥ 0 |
| 10 | 命名自检 | 人工评审 §3 | 无禁区命名 |
| 11 | 排版/缩进 | `prj/script/check_format.sh`（见下） | 无 Tab、行尾空格、超 100 列、`)begin`、独立 `begin`、`end`/`else` 分行、标点前填空格、缩进错位、行尾注释列未对齐、`localparam` 行尾 `;` 被 `//` 吞掉 |
| 12 | 写完即检（自动语法） | `prj/script/check_syntax.sh`（见 §16.1） | 每次写完/修改完立即执行，`xvlog` + `xelab` 0 error；提交前再跑 `prj/script/check_all.sh` 全通过 |

第 1 项的实现（纯 Verilog 的唯一硬性保证——其它门禁都查不出 SV 混入），落盘为 `prj/script/check_lang.sh`：

```bash
#!/usr/bin/env bash
# prj/script/check_lang.sh — 门禁 1：只允许 Verilog-2005，禁止 SystemVerilog / VHDL
set -u
rc=0
dirs="rtl sim"

# 1) 扩展名白名单
bad=$(find $dirs -type f \( -name '*.sv' -o -name '*.svh' \
                          -o -name '*.vhd' -o -name '*.vhdl' \) 2>/dev/null)
if [ -n "$bad" ]; then
    echo "ERROR: 出现禁止的扩展名:"; echo "$bad"; rc=1
fi

# 2) SV 关键字黑名单（改规则时同步更新本条 pattern）
pat='\b(always_ff|always_comb|always_latch|logic|typedef|interface|modport|clocking|program|unique[[:space:]]+case|priority[[:space:]]+case|\$bits)\b'
hits=$(grep -rnE --include='*.v' --include='*.vh' "$pat" $dirs 2>/dev/null)
if [ -n "$hits" ]; then
    echo "ERROR: 检测到 SystemVerilog 语法:"; echo "$hits"; rc=1
fi

if [ $rc -eq 0 ]; then echo "PASS: 全部文件符合 Verilog-2005"; fi
exit $rc
```

> `logic` 等词出现在英文注释里会误报。处理方式：**改写注释措辞**（例如把 "the logic of ..." 改成 "the function of ..."），不要加白名单机制——白名单一旦开口，禁用就形同虚设。

第 11 项的实现（把 §4.1/§4.2/§4.3 的格式要求做成自动门禁，避免「门禁通过但排版未对齐」），落盘为 `prj/script/check_format.sh`：

```bash
#!/usr/bin/env bash
# prj/script/check_format.sh — 门禁 11：缩进、K&R、标点、行宽与行尾注释列对齐
# 检查项：Tab/行尾空格/行宽≤100、)begin 与独立 begin、end/else 同行、
#         标点紧跟标识符、语句起始行 4 空格缩进、连续块行尾 // 注释同列
set -u
bash prj/script/check_format.sh [目录...]   # 缺省检查 rtl sim
```

> 历史教训（PRB-015/020/021/025/027）：此前多次依赖「人工对齐 + 词法指纹」，但过程块内部缩进与 `)begin` 粘连不在注释率/语言门禁覆盖范围内，导致同一类问题反复出现。今后任何 RTL 改动提交前必须同时运行 `check_lang.sh`、`check_comment_ratio.sh` 与 `check_format.sh`，三项全通过方可提交。

### 16.1 写完即检（强制自动化，PRB-038）

**每写完或修改完任一 `.v`/`.vh` 文件，必须立即自动执行一次语法检查，不得先攒着、等全部改完或提交前才检查。** 提交前再运行一次一键门禁 `prj/script/check_all.sh`，四项全通过方可提交。

| 项 | 规则 |
| --- | --- |
| 触发时机 | ① 写完/修改完**每一个** `.v`/`.vh` 文件后立即执行；② 每次提交前执行一次全套 |
| 自动命令 | `"C:\Program Files\Git\bin\bash.exe" prj/script/check_syntax.sh`（单文件改完即时检）或 `prj/script/check_all.sh`（四项门禁一键检） |
| 编译器定位 | 优先本机 Vivado 2018.3 `D:/software/XILINX/vivado2018/Vivado/2018.3/bin/xvlog`、`xelab`；可用环境变量 `VIVADO_BIN` 覆盖；无 Vivado 时回退 `iverilog -g2005` / `verilator --lint-only`；均缺失时**直接报错退出，不得宣称通过** |
| 检查范围 | `xvlog` 编译 `rtl/` 与 `sim/` 全部 `.v`（`.vh` 由 `` `include `` 展开，不单独作为编译单元），随后 `xelab work.tb_gateway_top` 静态展开全部层次，捕获语法、类型、参数覆盖、端口连接与 timescale 冲突 |
| 失败处理 | 任何 `ERROR:` 必须当场修复并复跑至 **0 error**，方可继续写下一个文件或提交；`WARNING:` 按 §16 门禁 5 逐条说明，越界索引与位宽截断须核实是否为有意行为 |
| 产物隔离 | 编译日志与 `xsim.dir` 统一落在 `out/sim/syntax/`（已 gitignore），不污染工程根目录 |
| timescale | 所有 `.v` 文件统一在注释头前声明 `` `timescale 1ns / 1ps ``，避免 XSIM `43-4099` 混合 timescale 报错 |

> 历史教训（PRB-037/038）：PRB-037 时语言、注释率、排版三项门禁与自写 token 级静态审查全部 0 错误，但调用 Vivado `xvlog` 后仍暴露出 12 处真实编译期错误（端口列表缺逗号、参数列表多余分号、`genvar` 误置于过程块、`wire`/`reg` 驱动方向颠倒、Verilog 关键字 `buf` 作信号名、声明先使用后定义、游离 `*/`、无名块内声明）及 `xelab` 参数覆盖错误。**静态门禁 ≠ 真实编译通过**，故自 v1.14 起把真实编译器语法检查前移到「每写完/改完立即执行」，不再等到提交前。
>
> 仿真与 Testbench 教训（PRB-039）：仿真挂起时**不得空等超时**，须用 `xsim -tclbatch` 辅以限时 `run` 逐周期抓取状态机与握手信号定位卡点；AXI4-Lite 主机 testbench 应在时钟沿后 `#1` 驱动地址/valid 以避免与 DUT 组合片选产生 delta 竞争，且 `bready`/`rready` 应在响应握手后持续保持或在下一拍用非阻塞赋值释放，不得在握手同拍阻塞式拉低；跨时钟域脉冲按 §8.1.4 采用翻转位或展宽握手，禁止快时钟单拍脉冲直接进慢时钟域两级同步器。

---


## 17. 代码评审检查表

评审人逐条打勾，任何一条为「否」即打回：

- [ ] 文件名 = 模块名，一个文件一个模块
- [ ] 有完整文件头，`timescale` 与 `` `default_nettype none `` 都在，`语言` 字段填 `Verilog-2005`
- [ ] **纯 Verilog-2005**：无 `logic`/`always_ff`/`always_comb`/`typedef enum`/`interface`/`$bits`，扩展名非 `.sv`/`.svh`/`.vhd`（§1.2、§1.3）
- [ ] 命名符合 §3 命名表，无拼音、无 `tmp`/`data1`
- [ ] 4 空格缩进，行宽 ≤ 100，无 Tab
- [ ] 端口声明、内部 `wire`/`reg` 声明、参数/`localparam`、连续赋值、端口映射按列纵向对齐；`,`/`;` 紧跟标识符，不填空格拉齐标点；连续块内行尾 `//` 注释对齐到同一列，无阶梯状注释（§4.3）
- [ ] 端口 ANSI 声明，顺序 clk→rst→in→out，命名端口例化
- [ ] 时序块用 `<=`，组合块用 `=`，一个信号只在一个块里赋值
- [ ] 所有组合块有默认值或完整分支，无 latch
- [ ] 一个模块只有一个时钟域
- [ ] 复位低有效、统一同步复位，数据通路未复位
- [ ] 跨域信号全部经 `rtl/common/` 或子系统 `ip/` 的独立 CDC/FIFO 单元，有 `_sync` 后缀和注释
- [ ] 所有字面量带位宽基数，无裸数字
- [ ] 状态机三段式；状态寄存器与状态编码常量均含 `state`/`STATE`（`<PREFIX>_STATE_<NAME>`），`localparam` 编码，`default` 回安全态，有超时保护（§3.1、§11）
- [ ] 无 §13 禁区写法（`#delay`、`initial`、不可综合循环等）
- [ ] **能用官方 IP 的已用官方 IP**（FIFO/BRAM/时钟管理/DSP/GT/MAC 等）；未用时 wrapper 头已写明理由（§12.3.1、§12.3.2）
- [ ] 可复用的 IP 源码已复用而非重写；复用的源码目录有 `source.md`，文件头注明来源与版本（§12.3.3、§12.3.6–12.3.8）
- [ ] `always` 块上方有一句话说明其功能；无「端口声明，接口语义不变」等逐行复述式模板注释（§14.1.1）
- [ ] 长注释（≥2 行成段说明、文件头、模块设计说明）均用 `/* ... */`，无连续 `//` 堆成的长注释（§14.2、§14.3）
- [ ] 无 Vivado/ISE 空模板注释头，无未加注释符的裸文本段落（§14.3）
- [ ] 注释率 ≥ 70%（`prj/script/check_comment_ratio.sh` 通过，且注释均为有效说明）
- [ ] 文件头四要素齐全：时间（含最后修改）、功能、修改记录、文件说明（§14.1）
- [ ] 源文件编码为 GB2312（VSCode 右下角确认），无 UTF-8/BOM（§14.4、P-16）
- [ ] `prj/script/check_format.sh` 通过（缩进、K&R、标点、行宽、行尾注释列，§16 门禁 11）
- [ ] 多 bit 组合中间量均显式声明 `wire [N:0]`，无省略位宽的 `wire x = cond ? a : b;`（§4.1，PRB-039）
- [ ] **每写完/修改完已立即执行 `prj/script/check_syntax.sh`，提交前 `prj/script/check_all.sh` 四项全通过**，`xvlog` + `xelab` 0 error、warning 逐条说明（§16.1 门禁 12）
- [ ] 所有 `.v` 均声明 `` `timescale 1ns / 1ps ``，无 XSIM 混合 timescale 报错
- [ ] lint / 仿真回归 / 综合日志 全部干净
- [ ] 无注释掉的旧代码，无与代码矛盾的注释

---

## 18. 附录

### 附录 A：文件头模板

```verilog
//=============================================================================
// 文件名    : uart_rx.v
// 文件说明  : A1 网关的串口数据接收模块（§3.14），被 rtl/top/gateway_top.v 例化；
//             对应《需求手册》REQ-A1-02、A1 方案 §3.14
// 模块名    : uart_rx
// 功能      : UART 接收器，8N1 格式，16 倍过采样，带帧错误检测
// 语言      : Verilog-2005                      ← 固定填这个，禁止填 SystemVerilog / VHDL
// 时钟域    : clk_sys（单时钟域）
// 复位      : 同步复位，低有效 rst_n
// 参数      : CLK_FREQ_HZ - 系统时钟频率(Hz)
//             BAUD_RATE   - 波特率(bps)
// 作者      : <姓名>
// 创建日期  : 2026-11-07 14:30
// 最后修改  : 2026-11-07 16:05
// 版本      : v0.2
// 依赖      : rtl/common/sync_2ff.v
//-----------------------------------------------------------------------------
// 修订记录（累积不删，依据工程规范 P-02）
// v0.1  2026-11-07 14:30  <姓名>  创建，实现基本接收功能
// v0.2  2026-11-07 16:05  <姓名>  增加帧错误检测（REQ-A1-02）
//=============================================================================
`timescale 1ns / 1ps
`default_nettype none
```

### 附录 B：模块骨架

```verilog
module uart_rx #(
    parameter integer CLK_FREQ_HZ = 100_000_000,    // 系统时钟频率，单位 Hz
    parameter integer BAUD_RATE   = 115_200         // 波特率，单位 bps
) (
    input  wire       clk_sys,
    input  wire       rst_n,

    input  wire       rx_pin,

    output reg  [7:0] rx_data,
    output reg        rx_valid,
    output reg        frame_err
);

//-----------------------------------------------------------------------------
// 1. 参数与派生常量
//-----------------------------------------------------------------------------
localparam integer BAUD_DIV = CLK_FREQ_HZ / BAUD_RATE;    // 每位采样间隔（时钟数）

//-----------------------------------------------------------------------------
// 2. 内部信号
//-----------------------------------------------------------------------------
reg [15:0] baud_cnt;
reg [3:0]  bit_cnt;

//-----------------------------------------------------------------------------
// 3. 逻辑
//-----------------------------------------------------------------------------
// ...

//-----------------------------------------------------------------------------
// 4. 仿真期参数合法性检查
//-----------------------------------------------------------------------------
// synthesis translate_off
initial begin
    if (CLK_FREQ_HZ / BAUD_RATE < 16) begin
        $display("ERROR: CLK_FREQ_HZ/BAUD_RATE must be >= 16");
        $finish;
    end
end
// synthesis translate_on

endmodule

`default_nettype wire
```

### 附录 C：常见反例 → 正确写法

```verilog
//──────────────────────────────────────────────────────────────────────────────
// 反例 1：位宽不匹配导致溢出判断失效
if (cnt8 == 255)                  // 255 是 32 bit 有符号，永远不相等
if (cnt8 == 8'd255)               // 正确

//──────────────────────────────────────────────────────────────────────────────
// 反例 2：组合块漏默认值 → 推断 latch
always @(*) begin
    if (sel) y = a;               // sel=0 时 y 保持 → latch！
end
always @(*) begin
    y = 1'b0;                     // 先给默认值
    if (sel) y = a;
end

//──────────────────────────────────────────────────────────────────────────────
// 反例 3：时序块里用阻塞赋值
always @(posedge clk) begin
    q1 = d;   // 仿真可能对，多级移位时与综合不一致
    q2 = q1;
end
always @(posedge clk) begin
    q1 <= d;  // 正确
    q2 <= q1;
end

//──────────────────────────────────────────────────────────────────────────────
// 反例 4：多 bit 信号逐位打两拍（撕裂）
always @(posedge clk_b) begin
    bus_sync[0] <= bus_a[0];
    bus_sync[1] <= bus_a[1];      // 各 bit 到达时刻不同，可能采到非法组合
end
// 正确：多 bit 走异步 FIFO / 握手 / Gray 码

//──────────────────────────────────────────────────────────────────────────────
// 反例 5：用逻辑产生时钟
assign clk_div = clk & en;        // 门控时钟，时钟树变形
// 正确：用时钟使能
always @(posedge clk) if (en) q <= d;

//──────────────────────────────────────────────────────────────────────────────
// 反例 6：把参数当宏
`define DATA_WIDTH 32               // 不可被例化覆盖、无类型检查
parameter integer DATA_WIDTH = 32;    // 正确

//──────────────────────────────────────────────────────────────────────────────
// 反例 7：复位数据通路
always @(posedge clk) begin
    if (!rst_n) data_pipe <= 0;   // 32 深流水线全复位 → 布线爆炸、时序变差
    else       data_pipe <= data_pipe_nxt;
end
// 正确：数据通路不复位，只复位 valid 标志
```

### 附录 D：例外登记表

| # | 条款 | 位置（文件:行） | 理由 | 批准人 | 日期 | 状态 |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | — | — | — | — | — | — |
