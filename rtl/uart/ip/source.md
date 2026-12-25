# UART IP 来源与迁移清单

| 项 | 内容 |
| --- | --- |
| 存放目录 | `rtl/uart/ip/`（UART 用到的 IP 统一归置于此，按用户要求建立；含 Xilinx FIFO 的 `.xci`/`.veo`/`.vho` 配置与自研 FIFO RTL `async_fifo.v`、`sync_fifo.v`；`rtl/ip/` 留给后续非 UART IP） |
| 来源工程 | `C:/Users/lindt/Desktop/uart/ip/src/`（老串口工程，仓库外原件不修改，DEC-42/43） |
| IP 类型 | `xilinx.com:ip:fifo_generator:13.2`（原 8 个实例，PRB-023 删除 AXIS 专属 2 个，PRB-030 老 UDP/GMII 一体化链删除后 6 个配置全部仅留档；A1 串口主链统一使用自研 `async_fifo.v`/`sync_fifo.v`） |
| 迁移范围 | 每个 IP 的 `.xci` 配置描述 + `.veo`（Verilog 例化模板）+ `.vho`（VHDL 例化模板） |
| 不迁移 | Vivado 生成的 `.xml` 元数据（每个约 572KB，可由 Vivado 依据 `.xci` 重新生成）、仿真网表 `*_sim_netlist.v`、综合 `.dcp` |
| 目录规范 | 见 `doc/00-engineering/00-directory-structure.md` §`rtl/uart/ip/`；`.xci` 是描述文件不是产物，必须入库 |

## 一、迁移清单与关键参数

参数由各 `.xci` 的 `PARAM_VALUE.Input_Data_Width` / `Input_Depth` / `Fifo_Implementation` 提取；每个 IP 的配置与模板位于 `rtl/uart/ip/<IP 实例名>/`。

| IP 实例 | 数据宽度 | 深度 | 时钟实现 | 当前例化位置（`rtl/uart/`） | 状态 |
| --- | --- | --- | --- | --- | --- |
| `eth_rx_data_fifo` | 8 | 4096 | 独立时钟 Block RAM | 无（PRB-030 删除 `eth_rx_top.v`） | 仅留档，A1 各级缓存统一 2048B |
| `eth_rx_length_fifo` | 11 | 1024 | 独立时钟 Block RAM | 无（PRB-030 删除 `eth_rx_top.v`） | 仅留档 |
| `eth_tx_fifo` | 8 | 2048 | 共同时钟 Block RAM | 无（PRB-030 删除 `eth_tx_ifs.v`） | 仅留档 |
| `rx_data_fifo` | 8 | 2048 | 独立时钟 Block RAM | 无（已替换） | `asy_uart_rx.v` 改用 `rtl/uart/ip/async_fifo`（8bit×2048B，DEC-13） |
| `rx_length_fifo` | 11 | 1024 | 独立时钟 Block RAM | 无（已替换） | `asy_uart_rx.v` 改用 `rtl/uart/ip/async_fifo`（11bit×64） |
| `tx_fifo` | 8 | 1024 | 共同时钟 Block RAM | 无（已替换） | `asy_uart_tx.v` 改用 `rtl/uart/ip/sync_fifo`（8bit×2048B）；PRB-023 删除 AXIS 发送核心后本配置仅留档 |

## 二、其余 Xilinx 原语与 IP 说明

| 来源 | 调用 | 处理方式 |
| --- | --- | --- |
| `rtl/uart/src/clk_generator.v`（PRB-030 已删除） | `BUFG`（`BUFG_inst1`/`BUFG_inst2`） | Xilinx 原语，无 `.xci` 配置文件；A1 统一外部 125M/100M 时钟，不再需要老时钟发生器 |
| `C:/Users/lindt/Desktop/can` | 无 `.xci`/`.xcix` 文件 | CAN 工程为纯 RTL（含少量 VHDL 与 XPM CDC 调用），无独立 Xilinx IP 配置可迁移；CAN 侧按 DEC-42 由规范重写 RTL 实现 |

## 三、使用约束

1. **不修改仓库外原件**：`C:/Users/lindt/Desktop/uart/ip/src/` 与 `C:/Users/lindt/Desktop/can` 下所有文件保持原样（DEC-42/43）。
2. **IP 例化包 wrapper**：按 `doc/00-engineering/fpga编写代码规范.md` §12.3，业务代码不直接例化厂商原语，须在 wrapper 中封装并注明 IP 来源与版本；当前 `rtl/uart/` 中保留的老例化属于 B 方案阶段一原样移植状态，后续 A1 适配阶段逐项处理。
3. **A1 缓存口径**：A1 各级缓存统一 2048B（DEC-13）。上表老 IP 中深度非 2048 的实例（`eth_rx_data_fifo` 4096、`eth_rx_length_fifo` 1024、`rx_length_fifo` 1024、`tx_fifo` 1024）在 A1 适配时须调整深度或改用 `rtl/uart/ip/async_fifo` / `sync_fifo`，不得直接沿用老深度。
4. **不引入 AXIS（PRB-023 已落实）**：DEC-42 规定以太网侧只保留 GMII；`eth_tx_ifs_stream.v`、`stream_eth_tx_top.v`、`stream_uart_tx.v`、`stream_valid_tx.v` 与 AXIS 专属 `fifo_ethtx_ready`、`tx_fifo_64` IP 配置已从仓库删除，`axi_eth2uart.v` 的 `C_PIF_TYPE_GMII_AXIS` 参数与 `s_axis_*`/`m_axis_*`/`s_mac*`/`d_mac*` 端口已收口。
5. **不再由单串口 IP 封装 UDP/IP（PRB-030 已落实）**：`axi_eth2uart.v`、`uart_rx_eth_tx.v`、`eth_rx_uart_tx.v`、`eth_tx_top.v`、`eth_rx_top.v`、`eth_tx_ifs.v`、`frame_tx_asyc.v`、`dwc_eqos_crc.v`、`udp_chksum_gen.v`、`clk_generator.v` 已从仓库删除，串口主链严格按 A1 §1.1/§1.2 流程图分段；上表 6 个 Xilinx FIFO 配置仅作老工程溯源留档，不再被综合顶层例化。

## 四、自研 FIFO RTL（PRB-028 从 `rtl/common/` 迁入）

| 文件 | 参数化能力 | 例化位置 | 作用 |
| --- | --- | --- | --- |
| `async_fifo.v` | `C_DATA_WIDTH`、`C_ADDR_WIDTH`，格雷码指针 CDC | `rtl/uart/src/asy_uart_rx.v`（2 处） | 8bit×2048B 接收字节缓存、11bit×64 帧长缓存，替代老 Xilinx `rx_data_fifo`/`rx_length_fifo` |
| `sync_fifo.v` | `C_DATA_WIDTH`、`C_ADDR_WIDTH`，共同时钟 | `rtl/uart/src/asy_uart_tx.v`（1 处）、`uart_rx_fmt_conv.v`、`uart_payload_hdr.v`、`uart_tx_fmt_conv.v`（各 1 处，PRB-030） | 8bit×2048B 各级整帧缓存，替代老 Xilinx `tx_fifo`；A1 串口主链统一整帧写入后再读出 |

两者目前仅由 UART 子系统使用，故按「UART 用到的 IP 统一归置 `rtl/uart/ip/`」就近存放；若后续其他子系统复用，再按目录规范升回 `rtl/common/`。PRB-033 已将跨子系统共用的 `core_sync_fifo.v` 由 `rtl/core/` 迁回 `rtl/common/`（与此处 UART 专用 FIFO 不是同一文件），`rtl/common/` 不再为空。
