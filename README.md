# HBM3 Protocol Model

依据 JEDEC JESD238B.01 实现的 HBM3 数字行为模型，用 Rust 编写。它接收带时间的命令或引脚激励，维护器件的协议状态与存储内容，推进时间，并输出数据、事件记录，以及带标准出处的违例与诊断。主要用于开发、调试和验证 HBM3 控制器的协议行为。

模型的核心思路是**由操作推导后果，而不是逐条查表**：每个命令声明自己的前提、效果、资源占用和未来义务，模型由这些事实的组合推出命令是否合法、何时合法、执行后会发生什么。这样既能发现未逐条列举的组合错误（例如 WRITE 之后过早的 READ with AP 会让自动预充电早于写恢复），又不会为了拒绝错误序列而误拒标准允许的并行操作。

## 特点

- **仿真，而非静态检查**：维护 bank 状态与存储内容；没有新命令时，时间推进也会产生数据输出、自动预充电、恢复完成、义务超期等后果。
- **组合约束**：所有命令共用一套判定，给出 `Allowed / BlockedUntil / Indeterminate / NeedsAction / Unsupported` 五种结论，并附带规则出处、阻断原因和条件最早开始时间。
- **参数带来源**：每个时序参数都写明来源（JEDEC、厂商、系统或 synthetic）；缺失的参数不会被默认值补上，而是让相关判定返回 Indeterminate。
- **未知保持未知**：四态逻辑（0/1/X/Z）；未写入的存储是未知而非 0；标准未定义的情形明确报告为不确定或不支持，不替器件猜答案。
- **两种入口，一个核心**：命令级入口直接输入逻辑命令；引脚级入口输入 CA、DQ、WDQS 等引脚电平，经 setup/hold 采样与命令组装后进入同一个核心。两条路径有差分测试保证一致。
- **可复现**：同一配置、输入和构建产生逐字节相同的 trace；支持单步执行、快照与跨进程恢复、按参考 trace 逐字节回放校验。

## 功能范围

| 领域 | 内容 |
|---|---|
| 命令与时序 | ACT/READ/WRITE/PRE/PREab、自动预充电、Table 32/33/93 的命令间隔与恢复组合、同刻命令的兼容性 |
| 模式寄存器与初始化 | MR0–9/11/14/15；§4.1 冷启动全流程与 Table 7 时间界；RESET_n 与 HBM_RESET 功能复位 |
| 刷新 | REFab/REFpb、每 SID 刷新轮次、刷新债务记账、RFM/ARFM、温度补偿刷新档位与 CATTRIP |
| 低功耗与时钟 | power-down、自刷新、停钟与重启、自刷新中变频 |
| 数据通路 | WRITE/READ DBI、数据 parity 与 DERR、CA parity 与 AERR、用户 metadata |
| ECC | on-die ECC 的可见读行为（SEV 编码、阈值过滤）、ECC 引擎测试模式、Auto ECS 的回写/计数/日志/扫描评估（厂商引擎结果作为输入） |
| 训练 | WDQS-to-CK 对齐、DCM/DCA |
| IEEE1500 | BYPASS、DEVICE_ID、温度读出、MBIST 外壳、HBM_RESET、CHANNEL_ID、MODE_REGISTER_DUMP_SET、ECS 日志、lane repair、行修复与自修复、loopback MISR/LFSR、EXTEST、CHANNEL_DISABLE、WOSC；物理 WSP 端口 |
| 引脚层 | R/C 命令总线解码、CK 双沿、WDQS/RDQS、DQ/DBI/DPAR/ECC/SEV/RD、setup/hold、四态总线解析、VCD 输出 |
| 多通道 | 共享复位、IEEE1500 端口与器件级事实的多通道容器（Rust API；命令行 `run-stack` 与 `run-pin-stack`） |

各项的确切边界与未覆盖部分见 [能力与支持范围](docs/guide/02-capabilities.md)。

## 快速开始

需要 Rust 1.100.0（见 `rust-toolchain.toml`）。

```sh
# 构建与测试
cargo build --workspace
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all --check

# 校验一个 profile
cargo run -p hbm3-cli -- validate-profile profiles/synthetic.json

# 命令级：ACT → WRITE → READ
cargo run -p hbm3-cli -- run scenarios/basic-rw.jsonl --profile profiles/synthetic.json --until-fs 60000000 > basic.trace.jsonl

# 引脚级：双 PC 读写，并输出 VCD 波形
cargo run -p hbm3-cli -- run-pins scenarios/pin-rw.jsonl --profile profiles/synthetic.json --vcd pin-rw.vcd > pin-rw.trace.jsonl

# 回放并逐字节核对
cargo run -p hbm3-cli -- replay scenarios/basic-rw.jsonl --profile profiles/synthetic.json --until-fs 60000000 --expect basic.trace.jsonl
```

全量测试较慢（部分引脚级测试文件单独就要几分钟）；开发时可以只跑相关的测试文件，例如 `cargo test -p hbm3-model --test mode_register_port`。离线环境加 `--offline`。

命令级输入是每行一个批次的 JSONL：

```json
{"at": 0, "commands": [{"id": "act", "command": {"Activate": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "row": 7}}}], "writes": []}
{"at": 12000000, "commands": [{"id": "write", "command": {"Write": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "column": 3}}}], "writes": []}
{"at": 16000000, "commands": [], "writes": [{"transfer": "write", "index": 0, "beat": {"value": 100, "known_mask": 4294967295}}]}
```

时间单位是飞秒。输出 trace 第一行是记录来源与检查范围的头部，之后每行一个事件（命令接受与提交、数据 beat、自动预充电、诊断等），最后一行是结束记录。全部子命令、输入输出格式与 Rust API 见 [使用方法与开发流程](docs/guide/05-workflows.md)。

## 仓库结构

| 路径 | 内容 |
|---|---|
| `crates/hbm3-model` | 模拟核心库：事件内核、器件模型、共同约束账本、各功能部件、引脚会话、多通道容器 |
| `crates/hbm3-cli` | 命令行工具 `hbm3`：运行、单步、回放、checkpoint/恢复、profile 校验 |
| `profiles/` | 器件配置示例（全部为 synthetic 参数） |
| `scenarios/` | 命令级、引脚级与 WSP 的输入场景 |
| `spec-data/` | 嵌入的标准数据：ACT 编码与 Table 4 地址几何 |
| `docs/` | 规格（`SPEC.md`）、标准歧义登记（`JEDEC-REVIEW.md`）与开发者指南（`guide/`） |
| `scripts/` | 构建身份审计与变异检查脚本 |

## 文档

从 [开发者入门指南](docs/guide/README.md) 开始：

1. [项目意图与建模原则](docs/guide/01-intent.md)
2. [能力与支持范围](docs/guide/02-capabilities.md)
3. [架构](docs/guide/03-architecture.md)
4. [代码地图](docs/guide/04-code-map.md)
5. [使用方法与开发流程](docs/guide/05-workflows.md)
6. [在真实 HBM3/HBM3E 器件 spec 上适配](docs/guide/06-device-adaptation.md)
7. [未裁决项与后续开发指南](docs/guide/07-open-items.md)

规范性的设计要求见 [docs/SPEC.md](docs/SPEC.md)；标准内部的歧义、冲突及本模型采用的读法见 [docs/JEDEC-REVIEW.md](docs/JEDEC-REVIEW.md)。

## 状态与限制

- **参数是 synthetic 的**。随附的 profile 只用于验证机制，不代表任何真实器件；模型输出不能作为器件合规的证明。
- **真实器件 profile 尚未开放**：`kind: Device` 的 profile 目前会被拒绝，需要先补上 profile 自身频点的速度档/MR 校验，并按器件资料审核 strobe 偏移。适配步骤见 [06](docs/guide/06-device-adaptation.md)。
- **引脚层是数字模型**：strobe 偏移（tDQSS、tWDQS2DQ_O）由 profile 声明，未声明时为零；采用数字 setup/hold 窗口，不模拟电平、抖动、信号完整性或功耗。
- **厂商内部内容保持未知**：ECC 算法、MBIST 引擎、自修复结果等由厂商定义的内容不会被虚构；需要时以外部输入提供（例如每次 READ 的 ECC 引擎结果）。
- **命令级多通道的查询与单步**只能通过 Rust API；命令行的多通道入口（`run-stack`、`run-pin-stack`）只做批量运行。
- 尚未完成的部分与待定的设计决策见 [07](docs/guide/07-open-items.md)。

## 标准资料

模型依据 JEDEC JESD238B.01。标准文本受版权保护，不随发行包分发；文档中引用的章节号、表号与图号可直接在原文中查找（标注为 REF 的行号指项目内部使用的原文转换稿）。
