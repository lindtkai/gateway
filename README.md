# Verilog 工程

## 目录结构

| 目录 | 用途 |
| --- | --- |
| `doc/` | 文档中心，**按类别分文件夹**：`00-engineering/` 工程组（规范 + 过程记录）、`10-requirements/` 需求手册、`20-design/` 技术手册、`30-registers/` 寄存器手册、`40-proposals/` 方案、`90-archive/` 归档 |
| `rtl/` | 可综合设计源码：`top/` 顶层封装、`core/` 核心逻辑、`common/` 公共单元、`ip/` IP 核与 `.xci`、`lib/` 第三方可综合源码与参考模型 |
| `sim/` | 仿真环境：`tb/` Testbench、`models/` 行为模型与厂商仿真库 |
| `prj/` | 工程与流程：`vivado/`（及其他工具）工程文件、`constraints/` 约束、`script/` 构建与门禁脚本 |
| `out/` | **所有产物**，整棵不入库：`build/` 中间产物、`release/` 交付物、`log/` 日志、`wave/` 波形 |

> 每个目录的职责边界（放什么 / 不放什么 / 是否入库 / 放错时怎么判断）见 **`doc/00-engineering/00-directory-structure.md`**。
> 写任何 RTL / testbench 代码前必须先读 **`doc/00-engineering/fpga编写代码规范.md`**，它是强制规范，不是建议。
> **语言：只允许 Verilog-2005（`.v` / `.vh`）。SystemVerilog（`logic`/`always_ff`/`always_comb`/`typedef`/`interface`）与 VHDL 一律禁止。**

## 文档索引

> 完整索引、按角色的阅读顺序、旧路径映射见 **`doc/README.md`**。

| 文档 | 作用 | 状态 |
| --- | --- | --- |
| `doc/00-engineering/工程规范.md` | **流程规范**：中文、注释≥70%、问题必录、收工必录、方案先行、文档先行、联动同步（P-01…P-15） | v1.1 生效 |
| `doc/00-engineering/fpga编写代码规范.md` | **代码规范**：仅 Verilog-2005；命名/建模/时钟复位/CDC/FSM/门禁；IP 使用 | v1.3 生效 |
| `doc/00-engineering/00-directory-structure.md` | 目录职责边界 | 生效 |
| `doc/10-requirements/需求手册.md` | 要做什么、验收标准 | 空（v0.0） |
| `doc/20-design/技术手册.md` | 架构、模块划分、时钟复位、决策记录 | 空（v0.0） |
| `doc/30-registers/寄存器手册.md` | 寄存器地址/字段/读写属性 | 空（v0.0） |
| `doc/00-engineering/修改记录.md` | 问题与解决（PRB 编号） | 空（未启用） |
| `doc/00-engineering/工作状态.md` | 做到哪、卡在哪、待确认 | 空（未启用） |

## 工作方式（开工前必读）

1. **每次开工先读文档**：`工作状态.md` → `修改记录.md` → 相关手册 → 两份规范
2. **方案先行**：先给方案，由人裁决，确认后才写代码（工程规范 P-05）
3. **全中文**：思考、回复、文档、注释、提交信息一律中文；代码标识符用英文
4. **问题必录、收工必录**：遇到问题记 `修改记录.md`（PRB 编号），收工更新 `工作状态.md`；两者均**从《需求手册》开工那天起启用**，目前为空
5. **联动同步**：改一个文件必须同步检查并修改其他受影响文件，引用双向一致（工程规范 P-15）
6. **门禁脚本**：`prj/script/check_lang.sh`（只许 Verilog-2005）、`prj/script/check_comment_ratio.sh`（注释率 ≥ 70%）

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
