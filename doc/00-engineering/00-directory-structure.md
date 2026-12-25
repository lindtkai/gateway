# 目录结构说明

本文档说明工程中每一个文件夹的**职责边界**——里面应该放什么、不该放什么、文件如何命名、以及是否纳入版本管理。新建文件前先查这张表，避免放错位置。

## 一、总览

顶层**只有 5 个目录**，其余全部下放到第二层：

```
.
├── doc/              文档中心（按类别分文件夹，见下表）
│   ├── readme.md           文档总索引
│   ├── 00-engineering/     工程组：规范 + 过程记录
│   ├── 10-requirements/    需求手册
│   ├── 15-protocols/       报文手册（帧协议，依据 A1）
│   ├── 20-design/          网关设计方案_a1_26121801.md（最终定稿基准）+ images/ + 技术手册
│   ├── 30-registers/       寄存器手册
│   ├── 40-proposals/       实施方案（未定稿）
│   └── 90-archive/         废止文档（旧架构，保留备查）
├── rtl/              可综合的设计源码
│   ├── top/                顶层封装
│   ├── core/               核心功能逻辑
│   ├── common/             可复用公共单元
│   ├── ip/                 IP 核（`.xci` 配置 + 例化模板）
│   └── lib/                第三方可综合源码与参考模型
├── sim/              仿真环境（不可综合）
│   ├── tb/                 Testbench
│   └── models/             仿真模型与厂商仿真库
├── prj/              工程与流程（工具工程 + 约束 + 脚本）
│   ├── vivado/             工具工程文件（按工具建子目录：vivado/quartus/modelsim/vcs）
│   ├── constraints/        物理与时序约束
│   └── script/             构建、回归、门禁、CI 脚本
└── out/              所有产物（整棵不入库）
    ├── build/              综合与仿真中间产物
    ├── release/            交付物（bit/sof/网表）
    ├── log/                运行日志与回归报告
    └── wave/               仿真波形
```

分三层理解：

| 层 | 目录 | 是否入库 |
| --- | --- | --- |
| **源码层** | `doc` `rtl` `sim`（`rtl/ip`、`rtl/uart/ip`、`rtl/lib` 也在这一层） | ✅ 入库 |
| **工程层** | `prj` —— 工具工程描述、约束、脚本 | ✅ 入库（工具生成的运行态目录除外） |
| **产物层** | `out` 整棵 | ❌ 不入库，删了能从源码层完整重建 |

### 为什么这样合并（旧路径 → 新路径）

| 原顶层目录 | 现在的位置 | 合并理由 |
| --- | --- | --- |
| `ip/` | `rtl/ip/` | IP 是设计资源，跟 RTL 放一起，综合时一起进文件列表 |
| `lib/` | `rtl/lib/` | 第三方可综合源码同样是设计输入 |
| `constraints/` | `prj/constraints/` | 约束只在工程流程里生效，跟工具工程放在一起 |
| `script/` | `prj/script/` | 脚本服务于工程流程（综合/仿真/门禁），不是设计 |
| `build/` `release/` `log/` `sim/wave/` | `out/build/` `out/release/` `out/log/` `out/wave/` | 四者都是产物，统一收进一个可整体删除的目录 |

## 二、逐目录说明

### `doc/` — 文档中心

**按类别分文件夹，禁止把所有文档平铺在 `doc/` 根目录下。**

| 目录 | 只放这些 | 不许放这些 |
| --- | --- | --- |
| `doc/00-engineering/` | **与工程本身有关的文件**：工程规范、代码规范、目录结构说明；过程记录（修改记录=问题与解决、工作状态） | 具体项目的设计内容 |
| `doc/10-requirements/` | 需求手册：功能/性能/接口/验收标准 | 实现方案 |
| `doc/15-protocols/` | 报文手册：线上报文帧格式定义（依据 A1 附.1~附.5） | 需求条文、架构设计、寄存器字段 |
| `doc/20-design/` | **最终定稿设计方案**（`网关设计方案_a1_26121801.md`，含 Mermaid 流程图、表格及配图 `images/`）+ 技术手册：架构、18 模块划分、时钟复位、决策记录（ADR） | 需求条文 |
| `doc/30-registers/` | 寄存器手册：配置寄存器、转发表、中继策略（依据 A1 §4） | 其它协议说明 |
| `doc/40-proposals/` | 未定稿方案，命名 `YYYY-MM-DD-主题.md` | 已定稿内容（定稿后并入对应手册或单独留存于 `20-design/`） |
| `doc/90-archive/` | 已废止文档（旧架构手册），只保留备查 | 仍生效的任何内容 |

**命名**：目录名用序号前缀控制阅读顺序（`00-` 工程 → `10-` 需求 → `15-` 报文协议 → `20-` 设计 → `30-` 寄存器 → `40-` 方案 → `90-` 归档），目录名用英文以保证工具与脚本兼容；文档正文用中文名（`工程规范.md`、`需求手册.md`）。

**下列做法禁止**：

- 新建 `doc/md/` 这一层（已取消）
- 把需求/技术/寄存器手册与规范、过程记录混放在同一目录
- 在 `doc/` 根目录新建散装 `.md`（根目录只允许 `readme.md`；用户明确要求置于根目录的 `文件调用关系图.md` 与 `文件调用关系.xmind` 为例外）

**不确定放哪**：先查 `doc/readme.md` 的文档索引；仍然不确定就按"这份文档的读者是谁"判断——评审与交接看 `00-engineering`，开发看 `10/15/20/30`。

**不放什么**：仿真波形截图以外的二进制大文件（配图放各文档同级 `images/`，如 `doc/20-design/images/`）；对某一版工具的临时笔记（进 `out/log/` 或丢弃）。

---

### `rtl/top/` — 顶层

**放什么**：整个设计或某个子系统的顶层文件，只做**端口定义 + 子模块例化 + 连线和 IO 原语（IBUF/OBUF/MMCM）例化**。一个工程通常只有一两个文件。当前已落地 `rtl/top/gateway_top.v`（AXI4-Lite 配置顶层，例化解码器、寄存器控制与 UART IP 窗口；CAN 侧按用户要求本阶段暂不实现）。

**不放什么**：任何功能逻辑（计数器、状态机、FIFO 读写控制）——那些属于 `rtl/core/`。顶层一旦有逻辑，综合报告里的层级就失去意义，也无法单独复用。

**判断标准**：顶层文件里出现 `always @(posedge ...)` 且不是例化原语，就是放错了。

---

### `rtl/core/` — 核心逻辑

**放什么**：实现功能的主体 RTL，按功能块拆文件。一个模块一个文件，文件名与小写模块名一致（`uart_rx.v` ↔ `module uart_rx`）。

**不放什么**：testbench、仿真专用模型、纯第三方代码。

**当前清单（PRB-033）**：寄存器/解码 `axi_lite_decoder.v`、`reg_ctrl.v`，汇聚与选路 `internal_mux8.v`、`ch_select.v`、`internal_mux2.v`、`data_demux8.v`，封装解包 `eth_pkt_encap.v`（8 目的遍历查表）、`gmii_encap.v`、`gmii_mux2.v`、`gmii_demux2.v`、`gmii_to_internal.v`，统计汇总 `cnt_aggregator.v`（108 路），全链集成 `gateway_data_path.v`，全局参数 `project_params.vh`。（公共 2048B 缓存 `core_sync_fifo.v` 已按 PRB-033 迁回 `rtl/common/`；UART IP 窗口分发 `uart_ip_reg_array.v` 已按 PRB-033 移入 `rtl/uart/src/`。）

**要求**：必须可综合、无延迟语句（`#10`）、无 `initial`（FPGA 上仅限寄存器初值这种固件明确支持的用法）、复位策略统一。

---

### `rtl/common/` — 公共单元

**放什么**：与具体业务无关、可跨项目复用的纯 RTL 小件——异步 FIFO、CDC 两级同步器、复位同步器、分频/倍频、边沿检测、跨时钟握手、CRC 并行计算、Gray 码转换等。

**当前状态**：`core_sync_fifo.v`（PRB-031 抽象、PRB-033 由 `rtl/core/` 迁回）为本目录现有公共单元，被 `rtl/core/` 下 8 个汇聚/选路/封装模块例化共 9 处；UART 子系统专用的自研 FIFO（`async_fifo.v`、`sync_fifo.v`）仍按 PRB-028 就近放在 `rtl/uart/ip/`，待出现跨子系统复用需求时再升入本目录。

**与 `rtl/core/` 的区别**：`core/` 是"这个项目要做什么"，`common/` 是"任何项目都可能用到什么"。放进来的东西应当能独立单元测试，且不依赖 `core/` 里任何模块。

**与 `rtl/lib/` 的区别**：`common/` 是本工程自己写的、可综合的；`rtl/lib/` 是别人写的，或不可综合的参考实现。

---

### `rtl/uart/src/` — A1 流程图串口数据通路与底层核心

**放什么**：① UART IP 寄存器窗口 1→8 分发模块 `uart_ip_reg_array.v`（PRB-033 由 `rtl/core/` 移入，对应《寄存器手册》v5.0 §九）；② 按 A1 §1.1/§1.2 流程图的串口主链模块（PRB-030）：`uart_rx.v`（§3.14 串口数据接收）、`uart_rx_fmt_conv.v`（§3.15 接收格式转换 + PTP 时间戳）、`uart_payload_hdr.v`（数据填包头 `F2`+`n`+长度）、`uart_tx_fmt_conv.v`（§3.16 发送格式转换，去 14B 内部头）、`uart_tx.v`（§3.17 串口数据发送）、`uart_channel.v`（单通道链路封装，顶层例化 8 份）；③ B 方案（DEC-43）规范化移植并保留的底层核心 `asy_uart_rx.v`、`asy_uart_tx.v` 与软件寄存器兼容 `axi_eth2uart_reg.v`。老 UDP/GMII 一体化链模块（`axi_eth2uart.v`、`uart_rx_eth_tx.v`、`eth_rx_uart_tx.v`、`eth_tx_top.v`、`eth_rx_top.v`、`eth_tx_ifs.v`、`frame_tx_asyc.v`、`dwc_eqos_crc.v`、`udp_chksum_gen.v`、`clk_generator.v`）已在 PRB-030 删除，不再由单串口 IP 自行封装/解包 UDP/IP。

**不放什么**：UART 专用 IP 配置与例化模板（放 `rtl/uart/ip/`）、UART testbench（放 `rtl/uart/tb/`）、仓库外老源码原件（不修改、不入库）。

---

### `rtl/ip/` 与 `rtl/uart/ip/` — IP 核

**放什么**：IP 的配置文件与例化模板，如 Vivado 的 `.xci`、Quartus 的 `.ip`/`.qsys`、Gowin IP 的配置，以及例化所需的端口说明；**UART 专用自研 FIFO RTL**（`async_fifo.v`、`sync_fifo.v`，PRB-028 从 `rtl/common/` 就近迁入）也放此处，来源与例化位置记于 `source.md`。

**按子系统归置**：`rtl/ip/` 放跨子系统或暂未归属的 IP；**UART 用到的 IP 统一放 `rtl/uart/ip/`**（每个 IP 一个同名子目录，含 `.xci`/`.veo`/`.vho`，并附 `source.md` 记录来源、参数与例化位置）。其余子系统如需独占 IP，按同一规则建 `<子系统>/ip/`。

**不放什么**：IP 生成的综合网表与仿真网表（`*_sim_netlist.v`、综合出的 `.dcp`/`_syn.v`）——已在 `.gitignore` 中排除，重新生成即可。

**要点**：

- `.xci` 是描述文件不是产物，**必须入库**；纯自动生成的大目录不入库
- **能用官方 IP 就必须用官方 IP**（代码规范 §12.3.1）；自研须在 wrapper 头写明理由
- IP 例化一律包一层 wrapper（`rtl/core/xxx_wrapper.v`），业务代码不直接例化厂商原语

---

### `rtl/lib/` — 第三方与参考模型

**放什么**：开源 IP 源码（保留原 `LICENSE` 与来源说明）、算法 C/Python 参考模型及其黄金向量、厂商原语库源码、加密 IP 的仿真桩。

**不放什么**：本工程自己写的 RTL（进 `rtl/core/` 或 `rtl/common/`）；能通过包管理器或 git submodule 获取的大仓库（优先用 submodule，避免污染主仓库历史）。

**要点**：每个第三方目录下必须有 `source.md`，记录出处、版本、许可证、以及"改过哪里"（代码规范 §12.3.7）。**不得直接改第三方原文件**（§12.3.6）。

---

### `sim/tb/` — Testbench

**放什么**：`tb_<被测模块名>.v`，与被测模块一一对应，包含激励生成、时钟复位产生、断言/自查（`$display`、`$error` 或自建 scoreboard）。当前已落地顶层集成回归测试台 `sim/tb/tb_gateway_top.v`（PRB-034，例化 `rtl/top/gateway_top.v`，覆盖 AXI 窗口译码、寄存器读写、SLVERR 与 UART 顶层连线）。

**子系统就近归置**：UART 子系统自带 testbench 放 `rtl/uart/tb/`（按用户要求，与 `rtl/uart/ip/` 同级）；其余新增 testbench 放 `sim/tb/`。

**不放什么**：设计源码（哪怕是为了绕过综合限制抄一份）、波形文件。

**要求**：能无人值守跑完并给出 pass/fail 结论（用 `$finish` + 退出码或日志关键字），这样 `prj/script/` 里的回归脚本才有意义。

---

### `sim/models/` — 仿真模型

**放什么**：仿真期才需要、但不可综合的东西——存储器行为模型、ADC/DAC 行为模型、厂商仿真库（Vivado 的 `unisim`/`xpm`、Quartus 的 `altera_mf`）、总线 VIP、用于比对的理想参考模型。

**不放什么**：需要综合进芯片的逻辑。这里的文件只进仿真文件列表，不进综合文件列表。

---

### `prj/` — 工程与流程

**放什么**：跟"怎么把设计跑出来"有关的三类东西，各占一个子目录：

```
prj/
├── vivado/        *.xpr、综合/实现策略、IP 生成配置（按工具建子目录）
│   （quartus/ modelsim/ vcs/ 同理，用到再建）
├── constraints/   *.xdc / *.sdc / *.lpf 约束文件
└── script/        Makefile、Tcl、Python、门禁脚本、selftest
```

**不放什么**：工具自动生成的缓存与中间目录（`.Xil/`、`incremental_db/`、`db/`、`output_files/`、`.cache/`）——已在 `.gitignore` 中排除；产物一律去 `out/`。

**要点**：工程文件里的源码**用相对路径**引用 `rtl/`、`sim/`、`prj/constraints/`，保证工程目录换机器后还能打开。**源码不要拷进 `prj/` 下。**

---

### `prj/constraints/` — 约束

**放什么**：引脚与电平标准、时钟定义与 `create_clock`、输入输出延迟、`set_false_path` / `set_clock_groups`、物理约束（位置、区域、布线限制）。

| 扩展名 | 工具 |
| --- | --- |
| `.xdc` | Vivado |
| `.sdc` | 通用时序（Quartus/VCS/Synopsys） |
| `.lpf` / `.fdc` / `.ucf` | Quartus 早期 / Gowin / ISE |

**命名建议**：按角色拆分并给序号，`01-clocks.xdc`、`02-io.xdc`、`03-timing-exceptions.xdc`、`04-pins.xdc`，工具里按顺序加载。

**不放什么**：与具体板卡无关的通用约束（那些属于 `rtl/lib/`）；被注释掉的历史约束（用版本管理找回，别堆在文件末尾）。

---

### `prj/script/` — 脚本

**放什么**：把"怎么跑"固化下来，让任何人一条命令复现——仿真回归脚本、综合/实现 Tcl 批处理、比特流生成、覆盖率收集、lint（Verilator `--lint-only`）、格式化、CI 入口，以及规范里规定的门禁脚本。

当前已落地的门禁脚本：

| 脚本 | 作用 |
| --- | --- |
| `prj/script/check_lang.sh` | 只允许 Verilog-2005，禁 SV/VHDL（代码规范 §16 门禁 1） |
| `prj/script/check_comment_ratio.sh` | 注释率 ≥ 70%（工程规范 §2.1） |
| `prj/script/check_format.sh` | 缩进、K&R、标点、行宽 ≤100 与连续块行尾注释列对齐（代码规范 §16 门禁 11） |
| `prj/script/selftest/` | 故意违规的样本，证明门禁会报错 |

**推荐的入口形式**：`prj/script/Makefile` 提供 `make sim`、`make lint`、`make regress`、`make bit` 等目标，内部调用具体工具脚本。工具可替换，入口保持稳定。

**不放什么**：一次性调试用的临时脚本（用完就删或进 `out/log/`）；含明文密钥/许可证的配置。

---

### `out/` — 产物（整棵不入库）

| 子目录 | 内容 | 生命周期 |
| --- | --- | --- |
| `out/build/` | 综合与仿真的中间产物：网表、`.dcp`、对象文件、仿真可执行 | 每次全量构建前可清空 |
| `out/release/` | 交付物：`.bit` `.sof` `.bin` 网表、发布版文档、校验和 | 按版本归档；靠发布流程存到制品库 |
| `out/log/` | 仿真/综合/实现日志、回归报告 | 可随时清空；CI 上作为 artifact 上传 |
| `out/wave/` | 波形：`.vcd` `.wlf` `.fsdb` `vsim.wlf` | 可随时清空 |

整个 `out/` 已写入 `.gitignore`，**不放 `.gitkeep`**（clone 下来不存在，构建脚本自行创建）。需要给别人复现时，提交脚本和 testbench 让别人自己跑，不要提交几十 MB 的波形。

**不放什么**：手工整理过的波形截图（那些是文档，属于 `doc/`）；任何需要入库的源码或配置。

## 三、放文件时的快速判断

1. 要综合进芯片吗？→ 是：`rtl/`（自己写的进 `core/`/`common/`/`top/`，复用的第三方进 `rtl/lib/`，厂商 IP 进 `rtl/ip/`）
2. 只在仿真时用（模型、VIP、厂商库）？→ `sim/models/`
3. 是激励与自查？→ `sim/tb/`（UART 子系统的 tb 放 `rtl/uart/tb/`）
4. 是给别人看的说明？→ `doc/`（按 §二 的分类选子目录：与工程本身相关→`00-engineering`、需求→`10-requirements`、报文协议→`15-protocols`、设计→`20-design`、寄存器→`30-registers`）
5. 是工具工程配置或约束？→ `prj/<工具>/`、`prj/constraints/`
6. 是"怎么跑"的命令？→ `prj/script/`
7. 是运行后自动产生、删了能重建的东西？→ `out/`（build / release / log / wave 四选一）

## 四、跨目录约定

- **一个模块一个文件**，文件名 = 模块名（小写加下划线），`rtl` 与 `sim/tb` 用 `tb_` 前缀对应：`rtl/core/uart_rx.v` ↔ `sim/tb/tb_uart_rx.v`；UART 子系统 tb 就近对应 `rtl/uart/` ↔ `rtl/uart/tb/`
- **时钟复位统一**：`clk_<域>`、`rst_n`（低有效）/ `rst`（高有效），全工程不得混用
- **参数常量**：`UPPER_SNAKE_CASE`，集中放各模块 `parameter` 或 `rtl/lib/` 下的公共 `.vh` 头文件（Verilog-2005，**禁止 `.sv`/`.svh`**）
- **端口命名**：输入无前缀、输出无前缀，避免 `i_`/`o_` 之外的第二套风格；同一信号在不同层级保持同名，减少连线错误

## 五、数据流

```
doc/20-design/网关设计方案_a1_26121801.md（唯一设计基准）→ doc/10-requirements + doc/15-protocols + doc/20-design/技术手册 + doc/30-registers 细化接口  →  rtl/core 写逻辑  →  rtl/top 例化
                        ↓
              sim/tb 激励 + sim/models 模型
                        ↓  prj/script 驱动
                  out/wave 波形 / out/log 报告
                        ↓  功能通过
        prj/constraints 约束  →  prj/vivado 综合实现  →  out/release 交付
```
