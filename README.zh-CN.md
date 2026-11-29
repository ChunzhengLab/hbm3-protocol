[English](README.md) | 简体中文

# HBM3 Protocol Model

[![CI](https://github.com/ChunzhengLab/hbm3-protocol/actions/workflows/ci.yml/badge.svg)](https://github.com/ChunzhengLab/hbm3-protocol/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

基于 **JEDEC JESD238B.01（HBM3）** 实现的确定性数字行为仿真器，使用 Rust 编写。模型接收带时间戳的命令批次或四态数字引脚波形，维护协议状态与稀疏存储阵列，推进飞秒级离散事件时间，并输出读写数据、因果事件轨迹、VCD 波形以及带标准条款出处的结构化诊断，主要用于开发、调试与验证 HBM3 存储控制器的协议行为。

本项目的核心设计是**从操作的前提、资源占用、时序约束与未来义务推导组合后果，而非静态查表**。每条命令在接纳时编译为显式操作计划，声明状态前提、绑定的模式寄存器快照、总线与时间区间占用、产出的状态事实以及控制器或器件的未来义务。公共账本据此求值候选操作——既能捕获未预先枚举的跨操作组合冲突（例如同 bank `WRITE` 后过早发出满足 `tWTR` 的 `READ with Auto-Precharge`，其未来的自动关行会早于前序写恢复完成），又不会为了拦住错误序列而串行化标准允许的跨伪通道、跨 bank group 或行/列半独立总线并行。

## 核心特性

- **离散事件仿真，而非被动查表**：即使不再输入新命令，时间推进仍会驱动预定的 READ 输出、自动预充电、预充电与刷新完成、采样窗口确认，以及缺沿或刷新超期等自主截止失败。
- **五态组合判定与因果溯源**：只读查询（`Simulator::evaluate`）与正式命令提交共用同一求值器，返回 `Allowed`、`BlockedUntil`、`Indeterminate`、`NeedsAction` 或 `Unsupported`，并附带 `RuleRef` 标准出处、阻断原因链与条件最早开始下界。
- **强制参数来源**：每个配置参数都携带显式证据（`Jedec`、`Vendor`、`System` 或 `Synthetic` 及文档定位信息）。缺失参数绝不静默补默认值；未声明参数或未认证频点统一返回 `Indeterminate` 或 `Unsupported`。
- **四态逻辑与可信度解耦**：引脚与阵列区分 `0`、`1`、`X`、`Z`。未写入的存储位保持未知（`known_mask = 0`）而非填零；`DataEvidence` 将数值已知性与协议/物理违例可信度严格分离。
- **双入口同核与差分验证**：命令级入口直接向 `Simulator` 提交逻辑命令与理想 beat；引脚级入口对差分 `CK`、`R[9:0]`、`C[7:0]`、`WDQS`、`DQ/DBI/DPAR/ECC/SEV/RD` 及 IEEE 1500 `WSP` 凸点执行建立/保持/脉宽采样与多沿组装后进入同一个 `Simulator`，并通过差分测试套件锁定两条路径的投影一致性。
- **器件后果与宿主策略正交**：对标准规定“报错但照常执行”的情形（如触发 `AERR` 的 CA 奇偶校验错误），模型保留命令执行效果，同时允许宿主选择继续运行或在提交后暂停检查（`ReportPolicy::Pause`）。
- **逐字节可复现与构建绑定快照**：同一配置、输入字节与构建身份产生逐字节一致的 JSONL 轨迹。单通道与多通道会话均支持带 SHA-256 校验与编译器/源码摘要核验的二进制快照恢复。

## 协议覆盖范围

| 领域 | 已建模行为 |
|---|---|
| **拓扑与存储阵列** | Table 4 全部 16 种密度配置（每通道 2 Gb–32 Gb、1–4 SID、每 PC/SID 16 bank）、双伪通道（`PC0`/`PC1`）、BL8 稀疏存储（256 位 DQ + 16 位用户 metadata） |
| **命令总线与核心时序** | 半独立 `R[9:0]` / `C[7:0]` 解码、三沿 `ACT`（区分 `first_rise` 与 `actual_activation`）、双沿 `PREpb`/`PREab` 与 Table 32 相邻矩阵、`RD`/`WR`/`RDA`/`WRA`、Table 33 与 Table 93 时序及恢复组合 |
| **上电复位与模式寄存器** | §4.1 冷启动全流程（`PowerStable` → `RESET_n`/`WRST_n` → 静态 `CK` → `PDE`/`CNOP` → `PDX` → `MRS` → `Ready`）、Table 7 时间界、Figure 7 浮空 `CK` 禁用分支、`RESET_n` 与 `HBM_RESET` 逻辑或功能复位、`MR0–9` / `11` / `13–15`、按频点核对速度档延迟适用性 |
| **刷新、RFM 与热耦合** | `REFab`/`REFpb`、每 `(PC, SID)` 16-bank 遍历轮次与 Table 34 混用刷新计数器、`tRAS(max)`/`tPD(max)` 上限、逐 bank 刷新债务记账、四档 `RFM`/`ARFM` RAA 计数与跨通道一致性检查、Table 44 `TEMP[1:0]` 倍率换档与粘滞 `CATTRIP` |
| **低功耗与时钟纪元** | 激活/预充电低功耗（`PDE`/`PDX`）、自刷新（`SRE`/`SRX`）、`tCKPDE`/`tCKSRE` 有效沿计数、停钟、任意相位重启（5 周期稳定）、自刷新中变频、跨频点的实际沿计数与物理时间规则 |
| **数据通路与奇偶校验** | Write DBI 与 Read DBIac 编解码及复位规则、数据奇偶校验（`DPAR`、`PL = 0..4`、`n nCK + fs` 型 `tPARDQ`、`DERR` 窗口合并）、CA 奇偶校验（20 位双沿、`AERR`、`tPARAC`、Figure 57 过渡、无条件 `APAR`/`ARFU` 有效电平监视）、用户 metadata（`MR9 OP0`） |
| **On-Die ECC 与 Auto ECS** | 基于外部引擎结果的读严重度编码（`SEV[1:0]`，Table 59）与 `ERRTH` 阈值过滤（Table 60）、§6.9.6 ECC 引擎测试模式（`CW0`/`CW1`）、Auto ECS 回写、`ERRCNT` 双窗口、Table 57 错误日志优先级、`18h` 读出、逻辑扫描覆盖与 `tECSint` 平均供给评估 |
| **链路训练与时钟质量** | WDQS-to-CK 相位对齐训练（`/2` 分频相位检测输出至 `DERR`，`PDX`/`SRX` 复位分频器）、占空比监测与调节（`DCM`/`DCA`、`MR8 OP1`、`MR11` 七档非线性曲线） |
| **IEEE 1500（WSP）、测试与修复** | 物理 WSP 端口 AC（`tCKTP`、`tWRSTL`、`tWINIT1`、setup/hold、`tOVWSO`）、Table 108 通道选择与 Table 133 破坏性分级；`BYPASS`、`DEVICE_ID`、温度读出、`MBIST` 外壳、`HBM_RESET`、`CHANNEL_ID`（含 `RD[3:0]`）、`MODE_REGISTER_DUMP_SET`、软/硬 Lane 与行修复（`HS_REP_CAP`、`SELF_REP`、`FuseOutcome`、`SelfRepairOutcome`）、`DWORD`/`AWORD` Galois MISR/LFSR 回环、122 位 `EXTEST_RX`/`TX`、`CHANNEL_DISABLE`、`WOSC`、`DA` 锁定与选择外壳 |
| **物理引脚与多通道容器** | Table 92 CA（`tIS`/`tIH`/`tCIPW`）、WRITE（`tWDQS2DQ_I` 延时锁存、`tDIVW`/`tDIPW`、Table 39 分组）与 READ（`tDQSS`、`tWDQS2DQ_O`、`tQH`/`tQW`、Table 38 分组）数字窗口、由驱动占用导出的 `READ → WRITE` 换向、VCD 导出、`Stack` 与 `PinStack` 多通道器件容器 |

## 适用边界与非目标

- **随附参数均为 Synthetic**：`profiles/` 下的配置全部采用 `kind: Synthetic` 用于机制验证，不构成任何商业 HBM3 芯片的合规签核。`kind: Device` 目前在 `Config::validate` 中显式门控，需对照具体器件规格书审核参数后解锁（见 [Profile 配置参考与真实器件适配指南](docs/zh-CN/profiles-and-adaptation.md)）。
- **纯数字行为边界**：模型验证离散事件协议时序、数字采样孔径、四态总线驱动竞争与偏斜分组极差；不模拟模拟电压斜坡、信号完整性、眼图、抖动、PVT 漂移或 `IDD` 功耗，也不可用于逻辑综合。
- **厂商私有逻辑仅以显式证据输入**：ECC 校验矩阵与码字排布、MBIST 内部算法、`DA[39:1]` 协议、`MR10`/`MR12` 字段及 `TCSR` 内部振荡曲线均不虚构；影响可见协议状态的厂商结果通过类型化运行期证据（`ecc_reads`、`ecs_cycles`、`FuseOutcome`、`SelfRepairOutcome`）提供，缺失时保持 `X` 或 `Indeterminate`。

## 快速开始

需安装 **Rust 1.100.0**（已在 [`rust-toolchain.toml`](rust-toolchain.toml) 中固定；多工具链环境下可加 `+stable`，离线缓存环境可加 `--offline`）。

```sh
# 构建、静态检查、格式检查与单文件集成测试
cargo build --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all --check
cargo test -p hbm3-model --test write_contracts

# 校验 Profile 配置
cargo run -p hbm3-cli -- validate-profile profiles/synthetic.json

# 命令级运行：ACT -> WRITE -> READ
cargo run -p hbm3-cli -- run scenarios/basic-rw.jsonl \
  --profile profiles/synthetic.json --until-fs 60000000 > /tmp/basic.trace.jsonl

# 引脚级运行：双伪通道读写并导出 1 fs 精度 VCD 波形
cargo run -p hbm3-cli -- run-pins scenarios/pin-rw.jsonl \
  --profile profiles/synthetic.json --vcd /tmp/pin-rw.vcd > /tmp/pin-rw.trace.jsonl

# 命令级多通道堆叠运行
cargo run -p hbm3-cli -- run-stack scenarios/stack-rw.jsonl > /tmp/stack.trace.jsonl

# 从原始输入回放并逐字节核对参考轨迹
cargo run -p hbm3-cli -- replay scenarios/basic-rw.jsonl \
  --profile profiles/synthetic.json --until-fs 60000000 --expect /tmp/basic.trace.jsonl
```

> **全量测试提示**：`cargo test --workspace` 会执行 100 余个集成测试二进制（含毫秒级物理冷启动与命令/引脚差分套件），在多核机器上耗时数分钟；日常开发请使用 `--test <目标名>` 按模块运行。

命令级输入为每行一个 `InputBatch` 的 JSONL（时间单位为整数飞秒 `fs`）：

```json
{"at": 0, "commands": [{"id": "act", "command": {"Activate": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "row": 7}}}], "writes": []}
{"at": 12000000, "commands": [{"id": "write", "command": {"Write": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "column": 3}}}], "writes": []}
{"at": 16000000, "commands": [], "writes": [{"transfer": "write", "index": 0, "beat": {"value": 100, "known_mask": 4294967295}}]}
```

## 仓库目录结构

| 路径 | 内容 |
|---|---|
| [`crates/hbm3-model/`](crates/hbm3-model) | 核心仿真库：离散事件内核、`Simulator`、公共 `Ledger`、各协议子系统、`ActPinSession`、`WspPinSession`、`Stack`、`PinStack` 及集成测试 |
| [`crates/hbm3-cli/`](crates/hbm3-cli) | `hbm3` 命令行工具：批量运行、交互单步、快照保存/恢复、确定性回放、Profile 校验与溯源哈希 |
| [`spec-data/jesd238b01/`](spec-data/jesd238b01) | 编译期嵌入的 Table 4 地址几何（16 种密度码）与 Figure 17 / Table 30 `ACT` 引脚槽目录 |
| [`profiles/`](profiles) | Synthetic 器件配置示例（覆盖核心读写、低功耗、奇偶校验、ECC/ECS、训练与 WSP） |
| [`scenarios/`](scenarios) | 命令级、引脚级、WSP 与多通道 JSONL 场景及确定性波形生成脚本 |
| [`scripts/`](scripts) | 构建身份审计与语义变异测试脚本 |
| [`docs/`](docs) | 英文发布文档（`docs/*.md`）、中文发布文档（`docs/zh-CN/*.md`）与回归夹具（`docs/review-cases/`） |

## 文档导航

| 文档 | 读者与内容范围 | English |
|---|---|---|
| [**架构设计与内部机制**](docs/zh-CN/architecture.md) | 事件内核、`Simulator` 事务生命周期、`OperationPlan` 与 `Ledger` 组合求值、四态与可信度、物理引脚流水线、多通道容器、快照机制与源码地图 | [Architecture and Internals](docs/architecture.md) |
| [**HBM3 协议建模参考手册**](docs/zh-CN/protocol-reference.md) | 按 JESD238B.01 子系统组织的精确行为规范：拓扑、时序、冷启动与复位、选通窗口、刷新/RFM/热耦合、时钟纪元、DBI/奇偶校验/ECC/ECS、训练与 IEEE 1500 | [Protocol Model Reference](docs/protocol-reference.md) |
| [**CLI、数据格式与 Rust API 指南**](docs/zh-CN/usage-and-api.md) | 构建流程、全部 13 个 `hbm3` 子命令、JSONL 输入/输出/诊断 Schema、Rust 库调用方式与 `profiles/` ↔ `scenarios/` 配对索引 | [CLI, Schemas, and Rust API](docs/usage-and-api.md) |
| [**Profile 配置参考与真实器件适配指南**](docs/zh-CN/profiles-and-adaptation.md) | 参数证据约束、时钟与地址可表示性、`hbm3-profile-0.1` 全字段字典、特性依赖图及商业器件规格书适配步骤 | [Profiles and Device Adaptation](docs/profiles-and-adaptation.md) |
| [**标准歧义裁决、模型契约与已知限制**](docs/zh-CN/standards-and-limits.md) | JESD238B.01 标准内部冲突裁决、显式数字实现策略、厂商外部证据边界与当前实现限制 | [Standards Rulings and Known Limits](docs/standards-and-limits.md) |

## 许可证

本项目采用 **Apache License, Version 2.0** 开源许可（见 [`LICENSE`](LICENSE) 与 [`NOTICE`](NOTICE)）。

## 标准版权说明

本项目依据 **JEDEC JESD238B.01**（HBM3）与 **IEEE Std 1500** 建模。标准原文受各自组织版权保护，不随项目发布分发；所有文档均以标准章节号、表号与图号给出引用，供读者在合法授权的标准文本中核对。

标准可从发布机构获取：JESD238B.01 见 [JEDEC 标准目录](https://www.jedec.org/document_search?search_api_views_fulltext=JESD238)，IEEE Std 1500 见 [IEEE SA](https://standards.ieee.org/ieee/1500/7704/)。
