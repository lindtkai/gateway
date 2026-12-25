# Verilog 工程

## 目录结构

| 目录 | 用途 |
| --- | --- |
| `doc/` | 文档中心，**按类别分文件夹**：`00-engineering/` 工程组（规范 + 过程记录）、`10-requirements/` 需求手册、`15-protocols/` 报文手册、`20-design/` 技术手册与**最终设计方案 A1**、`30-registers/` 寄存器手册、`40-proposals/` 方案、`90-archive/` 归档（旧架构已废止文档） |
| `rtl/` | 可综合设计源码：`top/` 顶层封装、`core/` 核心逻辑、`common/` 公共单元、`ip/` IP 核与 `.xci`、`lib/` 第三方可综合源码与参考模型；`uart/` 子系统（`src/` 按 A1 流程图分段的串口主链 6 模块 + 底层核心 `asy_uart_rx.v`/`asy_uart_tx.v`/`axi_eth2uart_reg.v`、`ip/` UART 专用 IP、`tb/` 子系统 testbench） |
| `sim/` | 仿真环境：`tb/` Testbench、`models/` 行为模型与厂商仿真库 |
| `prj/` | 工程与流程：`vivado/`（及其他工具）工程文件、`constraints/` 约束、`script/` 构建与门禁脚本 |
| `out/` | **所有产物**，整棵不入库：`build/` 中间产物、`release/` 交付物、`log/` 日志、`wave/` 波形 |

> **唯一设计基准：`doc/20-design/网关设计方案_a1_26121801.md`**（由 `网关设计方案_a1_26121801.docx` 转换，含 Mermaid 流程图与表格、原图 `doc/20-design/images/`）。所有需求、报文、技术、寄存器文档与代码均须与 A1 及其文末 DEC-01~DEC-46 确认口径一致；寄存器地址以用户拟定表、基地址 `0x4000_0000` 及 CAN 源码 8 设备展开（《寄存器手册》v5.0，DEC-40/41）为准；CAN 侧按工程规范重写，串口侧在老代码基础上逐份规范化移植入 `rtl/uart/src/`（`C:/Users/lindt/Desktop/uart/ip/src/defaultlib` 下原件不修改、不直接例化）并补功能、去除两 485 合一 422，不引入 AXIS（DEC-42/43、PRB-011）；串口主链已按 A1 §1.1/§1.2 流程图分段落地（PRB-030），§3.4~§3.12 全链路数据通路与 108 路统计汇总已落盘并由 `rtl/core/gateway_data_path.v` 串联接入 `rtl/top/gateway_top.v`；PRB-032 补齐 8 组播/单播、中继 1→7 复制、动态源端口、串口集合帧合包与 4 项错误分类计数（CAN 侧暂缓）。
> 每个目录的职责边界（放什么 / 不放什么 / 是否入库 / 放错时怎么判断）见 **`doc/00-engineering/00-directory-structure.md`**。
> 写任何 RTL / testbench 代码前必须先读 **`doc/00-engineering/fpga编写代码规范.md`**，它是强制规范，不是建议。
> **语言：只允许 Verilog-2005（`.v` / `.vh`）。SystemVerilog（`logic`/`always_ff`/`always_comb`/`typedef`/`interface`）与 VHDL 一律禁止。**

## 文档索引

> 完整索引、按角色的阅读顺序、旧路径映射见 **`doc/readme.md`**。

| 文档 | 作用 | 状态 |
| --- | --- | --- |
| `doc/20-design/网关设计方案_a1_26121801.md` | **最终设计基准**：8 CAN/CANFD + 8 串口、两全局互斥模式、三次解包、18 模块、流程图与表项（附原图） | **A1 26121801 定稿** |
| `doc/00-engineering/工程规范.md` | **流程规范**：中文、注释≥70%、问题必录、收工必录、方案先行、文档先行、联动同步（P-01…P-16） | v1.2 生效 |
| `doc/00-engineering/fpga编写代码规范.md` | **代码规范**：仅 Verilog-2005；命名/建模/时钟复位/CDC/FSM/门禁；IP 使用 | v1.12 生效 |
| `doc/00-engineering/00-directory-structure.md` | 目录职责边界 | 生效 |
| `doc/10-requirements/需求手册.md` | 要做什么、验收标准（对应 A1 §2 A~G） | v3.4 已定稿 |
| `doc/15-protocols/报文手册.md` | 线上报文帧格式（A1 附.1~附.5） | v1.0 已定稿 |
| `doc/20-design/技术手册.md` | 架构、18 模块接口、时钟复位、决策记录（A1 §1~§3） | v2.5 已定稿 |
| `doc/30-registers/寄存器手册.md` | 用户拟定寄存器表（`0x4000_0000` 基地址）、CAN 源码 8 设备展开与统计计数（A1 §4、DEC-40/41） | v5.0 已定稿 |
| `doc/40-proposals/2026-11-18-网关编码实施方案.md` | A1 版分批评编码计划 | 待裁决 |
| `doc/00-engineering/修改记录.md` | 问题与解决（PRB 编号） | 已启用 |
| `doc/00-engineering/工作状态.md` | 做到哪、卡在哪、待确认 | 已启用 |
| `doc/90-archive/` | 旧架构已废止文档（v2.8/v0.3/v1.4/v1.0 等），仅留备查 | 已废止 |

## 工作方式（开工前必读）

1. **每次开工先读文档**：`工作状态.md` → `修改记录.md` → 相关手册 → 两份规范
2. **方案先行**：先给方案，由人裁决，确认后才写代码（工程规范 P-05）
3. **全中文**：思考、回复、文档、注释、提交信息一律中文；代码标识符用英文
4. **问题必录、收工必录**：遇到问题记 `修改记录.md`（PRB 编号），收工更新 `工作状态.md`；两者均已启用，记录 A1 口径同步与问题处置
5. **联动同步**：改一个文件必须同步检查并修改其他受影响文件，引用双向一致（工程规范 P-15）
6. **门禁脚本**：`prj/script/check_lang.sh`（只许 Verilog-2005）、`prj/script/check_comment_ratio.sh`（注释率 ≥ 70%）、`prj/script/check_format.sh`（缩进/K&R/标点/行宽/行尾注释列对齐），提交前三项须全通过

## 命名约定

- 模块：`<功能>_<子功能>`，小写加下划线，如 `fifo_async`、`uart_rx`
- Testbench：`tb_` 前缀，`tb_<被测模块名>`
- 参数/常量：`UPPER_SNAKE_CASE`
- 时钟/复位：`clk_<域>`、`rst_n`（低有效）/ `rst`（高有效），全工程统一

## 推荐工作流

1. 在 `doc/10-requirements/` 与 `doc/20-design/` 写需求与模块划分、接口定义
2. 在 `rtl/core/` 写逻辑，`rtl/top/` 做例化
3. 在 `sim/tb/` 写 testbench，用 `prj/script/` 里的脚本跑仿真
4. 波形落到 `out/wave/`，看波形定位问题
5. 跑通后加约束到 `prj/constraints/`，在 `prj/vivado/` 下综合与实现
6. 产物出到 `out/release/`
