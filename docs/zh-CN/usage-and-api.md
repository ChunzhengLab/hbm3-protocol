[English](../usage-and-api.md) | 简体中文

# CLI、数据格式与 Rust API 指南

本文介绍工作区构建与测试方法、`hbm3` 全部 13 个子命令、五类 JSONL 输入格式、输出轨迹与诊断 Schema、从 Rust 代码直接驱动 `hbm3-model` 库的方式，以及随附 `profiles/` 与 `scenarios/` 的配对表。

---

## 1. 环境、构建与测试流程

- **工具链**：Rust **1.100.0**（固定于 [`rust-toolchain.toml`](../../rust-toolchain.toml)）。本机装有多套工具链时可显式加 `+stable`，已有本地依赖缓存时可加 `--offline`。
- **`git blame` 忽略格式整理提交**：执行一次 `git config blame.ignoreRevsFile .git-blame-ignore-revs`。

```sh
# 构建工作区二进制（生成 target/debug/hbm3）
cargo build --workspace

# Clippy 静态检查（禁止 unsafe、生产代码 unwrap/println 及未受检核心时间算术）
cargo clippy --workspace --all-targets -- -D warnings

# 代码格式检查
cargo fmt --all --check

# 日常迭代运行单个测试目标（秒级完成）
cargo test -p hbm3-model --test write_contracts
cargo test -p hbm3-cli --test cli_errors

# 运行全量测试套件（100 余个集成测试二进制，耗时数分钟）
cargo test --workspace
```

---

## 2. `hbm3` 命令行子命令速查

| 子命令 | 用法 | 输出 Schema 与行为说明 |
|---|---|---|
| `run` | `hbm3 run <scenario.jsonl> --profile <profile.json> [--until-fs <fs>]` | 单通道命令级轨迹（`hbm3-command-0.5`）。未传 `--until-fs` 时默认 `u64::MAX`；启用 `refresh_accounting` 或 `ecs` 时必须显式传入 |
| `run-pins` | `hbm3 run-pins <pins.jsonl> --profile <profile.json> [--vcd <out.vcd>]` | 单通道引脚级轨迹（`hbm3-pin-trace-0.21`）及可选 `1 fs` 时间刻度 VCD（拒绝覆盖已存在文件） |
| `run-wsp` | `hbm3 run-wsp <wsp.jsonl> --profile <profile.json>` | 物理 IEEE 1500 `WSP` 引脚 + 逻辑任务命令批次（`hbm3-wsp-trace-0.2`） |
| `run-stack` | `hbm3 run-stack <stack.jsonl>` | 多通道命令级堆叠轨迹（`hbm3-stack-trace-0.1`）：带通道号的观察、`WSO`、`TEMP`/`CATTRIP`、器件事实与诊断 |
| `run-pin-stack` | `hbm3 run-pin-stack <stack.jsonl>` | 多通道引脚级堆叠轨迹（`hbm3-pin-stack-trace-0.1`）：带通道号的观察、`WSO`、`TEMP`/`CATTRIP`、诊断与单通道故障隔离记录 |
| `step` | `hbm3 step <scenario.jsonl> --profile <profile.json>` | 命令级交互单步（`hbm3-step-0.1`）；从 stdin 接收 `next`/`n`、`status`/`s`、`save <新路径>`、`quit`/`q` |
| `step-pins` | `hbm3 step-pins <pins.jsonl> --profile <profile.json>` | 引脚级交互单步（`hbm3-pin-step-0.1`），沿外部驱动与内部唤醒截止点推进 |
| `resume` | `hbm3 resume <checkpoint>` | 核验 `build_identity` 一致后恢复命令级（`hbm3-command-checkpoint-0.1`）或引脚级（`hbm3-pin-checkpoint-0.1`）快照 |
| `replay` | `hbm3 replay <inputs.jsonl> --profile <profile.json> [--expect <trace.jsonl>] [--until-fs <fs>]` | 按输入头部自动识别 `run`/`run-pins`/`run-wsp`；指定 `--expect` 时核验标准哈希、完整溯源并逐字节比对轨迹（`hbm3-replay-result-0.1`） |
| `validate-profile` | `hbm3 validate-profile <profile.json>` | 校验 Profile 并输出 `kind`、`density_code`、`startup` 与校验摘要 |
| `act` | `hbm3 act <density-code> <rise1\|fall1\|rise2> <R0..R9>` | 查询嵌入的 Table 4 / Figure 17 `ACT` 引脚含义（如 `hbm3 act 0011 rise1 R5` → `"SID1"`） |
| `profiles` | `hbm3 profiles` | 输出全部 16 种嵌入式 Table 4 地址几何定义 |
| `schedule` | `hbm3 schedule <synthetic.jsonl>` | 演示底层事件内核 `(at, delta, region, sequence)` 排序（`hbm3-scheduler-0.1`），不执行协议校验 |

**退出码与输出保障**：
- `0`：正常完成；`1`：文件读取失败、Profile 校验不通过或仿真因协议违例/故障停止（`stderr` 输出 `文件:行号: 原因`）；`2`：命令行参数语法错误。
- 所有标准输出均经可失败写入器缓冲（管道下游如 `head` 提前关闭时优雅返回，绝不因 `EPIPE` panic），`save` 与 `--vcd` 绝不覆盖已有文件。

---

## 3. JSONL 输入格式规范

所有时间戳与时长均为**无符号整数飞秒（`fs`）**，逐行严格递增。

### 3.1 命令级场景（`run`、`step`、`replay`）

无文件头，每行一个 `InputBatch`：

```json
{"at": 0, "commands": [{"id": "act", "command": {"Activate": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "row": 7}}}], "writes": []}
{"at": 12000000, "commands": [{"id": "wr0", "command": {"Write": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "column": 3}}}], "writes": []}
{"at": 16000000, "commands": [], "writes": [{"transfer": "wr0", "index": 0, "beat": {"value": 305419896, "known_mask": 4294967295}}]}
```

- `commands`：`{ "id": "<全局唯一非空字符串>", "command": <Command> }`，同批内按 `id` 字典序确定性处理。
- `writes`：`{ "transfer": "<WRITE 的 id>", "index": 0..7, "beat": { "value": u32, "known_mask": u32, "metadata"?: { "value": u8, "known_mask": u8 } }, "raw"?: { "dbi"?: u8, "sev"?: u8 } }`。第 `i` 拍到达时刻为 `T + WL × tCK + i × (tCK / 4)`。
- 可选字段：`parities`（`{ "transfer", "index": 0..7, "value": Logic, "dbi"?: u8 }`）、`ecc_reads`（不晚于首拍到达的厂商读 ECC 结果）、`ecs_cycles`（已完成的厂商 Auto ECS 周期）。

| `Command` 变体 | JSON 形态（Serde 外部标签） |
|---|---|
| 单 Bank 行/列操作 | `{"Activate": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "row": 7}}`、`{"Read": {"bank": {...}, "column": 3}}`、`{"Write": {...}}`、`{"ReadAuto": {...}}`、`{"WriteAuto": {...}}`、`{"Precharge": {"bank": {...}}}`、`{"RefreshBank": {"bank": {...}}}`、`{"RefreshManagementBank": {"bank": {...}}}` |
| 按 PC 广播操作 | `{"PrechargeAll": {"pc": 0}}`、`{"RefreshAll": {"pc": 0}}`、`{"RefreshManagementAll": {"pc": 0}}` |
| 模式寄存器写入 | `{"ModeRegisterSet": {"address": 2, "value": 6}}` |
| 无参命令 | `"RowNop"`、`"ColumnNop"`、`"PowerDownEnter"`、`"PowerDownExit"`、`"SelfRefreshEnter"`、`"SelfRefreshHold"`、`"SelfRefreshExit"` |
| 初始化与复位（`Initialize`） | `{"Initialize": {"action": {"PowerStable": {"reset_low": true, "wrst_low": true}}}}`、`"ClockStatic"`、`"ClockUnstable"`、`"ClockFloating"`、`"ReleaseReset"`、`"DrivePdeCnop"`、`"StartClock"`、`{"ExitPowerDown": {"wdqs_static": true}}`、`"Complete"`、`{"FunctionalReset": {"wrst_low": false}}` |
| 逻辑 IEEE 1500（`TestPort`） | `{"TestPort": {"event": {"Rising": {"select_wir": true, "capture": false, "shift": true, "input": "One"}}}}`、`{"Falling": {"select_wir": true, "update": true}}`、`"Reset"`、`"ReleaseReset"`、`{"Sensors": {"readings": {"global": {"celsius": 45, "valid": true}, "by_sid": [null, null, null, null]}}}` |
| AWORD 回环帧 | `{"AwordLoopbackCycle": {"rise": [<19 个 Logic>], "fall": [<19 个 Logic>]}}` |

`Logic` 取值为 `"Zero"`、`"One"`、`"X"` 或 `"Z"`。

### 3.2 单通道引脚场景（`run-pins`、`step-pins`、`replay`）

第 1 行为头部，后续每行为一批引脚驱动：

```json
{"schema": "hbm3-pin-input-0.1", "window_source": "synthetic Table 92 window", "until_fs": 41010000}
{"at": 0, "power_stable": false, "drives": [{"pin": "CK_t", "driver": "Controller", "value": "Zero"}, {"pin": "CK_c", "driver": "Controller", "value": "One"}]}
```

- 头部的 `setup_fs` / `hold_fs` 可省略（CA 的 `tIS`/`tIH`/`tCIPW` 唯一取自 `profile.ca_input`；若写出则必须与之完全一致）。
- `WRITE` 数据的电平窗口须对准 `WDQS_edge + tWDQS2DQ_I + lane_offset`（`profile.write_input`），而非裸 `WDQS` 边沿。
- **规范引脚名**（非规范写法如 `DQ05`、`DQ+5` 一律拒绝）：
  - 控制与时钟：`CK_t`、`CK_c`、`RESET_n`、`WRST_n`、`R0`..`R9`、`C0`..`C7`、`ARFU`、`APAR`；
  - 数据通路（前半属 `PC0`，后半属 `PC1`）：`WDQS0_t`、`WDQS0_c`、`WDQS1_t`、`WDQS1_c`、`DQ0`..`DQ63`、`DBI0`..`DBI7`、`ECC0`..`ECC3`、`SEV0`..`SEV3`、`DPAR0`、`DPAR1`、`RD0`..`RD3`；
  - 物理 IEEE 1500（声明 `profile.wsp` 时）：`WRCK`、`WSI`、`SelectWIR`、`CaptureWR`、`ShiftWR`、`UpdateWR`。
- 波形脚本示例见 [`scenarios/generate_pin_rw.py`](../../scenarios/generate_pin_rw.py)。

### 3.3 混合 WSP 场景（`run-wsp`）

首行 `{"schema": "hbm3-wsp-input-0.1", "until_fs": <u64>}`，后续每行 `{"at": <u64>, "drives": [<WSP PinDrive>...], "mission"?: <InputBatch>}`（`mission.at` 须等于 `at`）。

### 3.4 多通道堆叠场景（`run-stack` 与 `run-pin-stack`）

- **命令级多通道（`hbm3-stack-input-0.1`）**：首行指定可用通道映射（`0..15` 对应 `a..p`，路径相对场景文件）与 `until_fs`；后续每行为 `StackBatch`（器件级 `stack` 事件 + 各通道 `InputBatch`）或运行期厂商修复证据 `{"at": T, "channel": 0, "evidence": {"SelfRepair": ...} | {"Fuse": ...}}`。
- **引脚级多通道（`hbm3-pin-stack-input-0.1`）**：首行附带 `window_source`；后续每行为 `PinStackStep`（`at`、共享引脚 `shared`、各通道驱动 `channels`［不可用通道只能驱动 `"Z"`］、`power_stable` 及可选 `power_off`、`ecc_reads`、`ecs_cycles`、`repair_evidence`）。

---

## 4. 输出轨迹与诊断 Schema

所有轨迹首行输出 `type: "header"`（含模型版本、`build_identity`、标准哈希、输入/配置文件精确字节 SHA-256 及各功能域检查范围），末行输出 `type: "end"`：
- **命令级轨迹（`hbm3-command-0.5`）**：逐条输出 `Observation`（`CommandAccepted`、`CommandCommitted`、`WriteBeatCommitted`、`ReadBeatProduced`、`AutoPrechargeStarted`、`DerrChanged`、`ReadSeverityProduced`、`ModeRegisterChanged`、`PowerStateChanged`、`Diagnostic`、`Violation` 等）。其中 `OperationPlanned`、`FactConfirmed`、`BackgroundStarted` 为内部账本调试注释，独立验证器应以输入输出事件为准。
- **引脚级轨迹（`hbm3-pin-trace-0.21`）**：区分 `observed_at`（确认交付时刻）与 `event.at`（协议参考时刻），并输出按 PC 的 `pins` 输出快照（呈现 Table 92 有效窗口与拍间 `X`）、`ca_parity`、`ca_pins` 与 `wso`。
- **多通道轨迹（`hbm3-stack-trace-0.1` / `hbm3-pin-stack-trace-0.1`）**：输出带通道号的观察、`wso`、`thermal`（`TEMP`/`CATTRIP`）、`stack_fact`、`diagnostic` 以及 `PinStack` 的单通道 `fault` 隔离记录。

---

## 5. 使用 Rust API 驱动 `hbm3-model`

需要只读合法性查询（`evaluate`）、乐观并发版本校验（`state_version`）、报告暂停恢复或动态时钟纪元控制时，可直接调用 `hbm3-model` 库：

```rust
use hbm3_model::{
    config::Config,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    memory::BurstAddress,
    response::ReportPolicy,
    types::SimTime,
};

fn main() -> hbm3_model::Result<()> {
    let raw = std::fs::read_to_string("profiles/synthetic.json").map_err(|e| e.to_string())?;
    let config: Config = serde_json::from_str(&raw).map_err(|e| e.to_string())?;
    let mut sim = Simulator::new(config.validate()?);
    sim.set_report_policy(ReportPolicy::Continue);

    let bank = BankKey { pc: 0, sid: 0, bank: 0 };
    let act = CommandInput {
        id: "act0".into(),
        command: Command::Activate { bank, row: 7 },
    };

    // 只读组合求值 + 状态指纹并发保护
    let view = sim.state_version()?;
    let eval = sim.evaluate(SimTime(0), &act)?;
    assert!(eval.decision.allowed());

    sim.enqueue_if_version(
        InputBatch {
            at: SimTime(0),
            commands: vec![act],
            ..Default::default()
        },
        &view,
    )?;
    sim.run_until(SimTime(20_000_000))?;

    let burst = sim.read_memory(BurstAddress { pc: 0, sid: 0, bank: 0, row: 7, column: 0 });
    assert_eq!(burst[0].known_mask, 0); // 未写入区域保持未知掩码
    Ok(())
}
```

核心会话常用接口包括：`Simulator::{evaluate, state_version, enqueue_batch, enqueue_if_version, step, run_until, inspect, read_memory, start_clock_epoch, stop_clock, enqueue_refresh_band, declare_fuse_outcome, declare_self_repair_outcome, set_report_policy, resume_after_report, snapshot_bytes, from_snapshot_bytes}`，以及 `ActPinSession`、`WspPinSession`、`Stack` 与 `PinStack` 上的对应推进与快照方法。

---

## 6. 随附 `profiles/` 与 `scenarios/` 配对速查表

配置了 `refresh_accounting` 或 `ecs` 的 Profile 在 `hbm3 run` / `replay` 下必须显式传入 `--until-fs`。

| Profile（`profiles/`） | 配对场景（`scenarios/`） | 运行入口与仿真终点说明 |
|---|---|---|
| `synthetic.json` | `basic-rw.jsonl`, `pin-rw.jsonl`, `stack-rw.jsonl` | `run --until-fs 60000000`、`run-pins`、`run-stack` |
| `synthetic-pin-offsets.json` | `pin-offsets-rw.jsonl` | `run-pins`（`tDQSS = 150 ps`、`tWDQS2DQ_O = 2.3 ns`） |
| `synthetic-ap.json` | `read-ap.jsonl`, `preab-after-read-ap.jsonl` | `run --until-fs 150000000` |
| `synthetic-mrs.json` / `synthetic-init.json` | `mrs-latency.jsonl` / `initialize-read.jsonl` | `run`（`synthetic-init` 为 `startup: Reset`） |
| `synthetic-refresh.json` / `synthetic-accounting.json` | `refresh-round.jsonl` / `refresh-debt.jsonl` | `run`（`refresh-debt`：`--until-fs 999000000`） |
| `synthetic-power-down.json` / `synthetic-self-refresh.json` | `power-down-read.jsonl` / `self-refresh-debt.jsonl` | `run --until-fs 36000000` / `--until-fs 2199000000` |
| `synthetic-pin-power.json` / `synthetic-clock-epoch.json` | `pin-power-rw.jsonl` / `clock_epoch` 测试 | `run-pins`（停钟重启、多频点速度档） |
| `synthetic-rfm.json` / `synthetic-arfm.json` | `rfm-rw.jsonl` / `arfm-rw.jsonl` | `run --until-fs 100000000` |
| `synthetic-dbi.json` / `synthetic-write-dbi.json` | `pin-dbi-rw.jsonl` / `pin-write-dbi.jsonl` | `run-pins` |
| `synthetic-ca-parity.json` | `pin-ca-parity-rw.jsonl` | `run-pins` |
| `synthetic-data-parity.json` / `synthetic-pin-data-parity.json` | `data-parity-rw.jsonl` / `pin-data-parity-rw.jsonl` | `run --until-fs 80000000` / `run-pins` |
| `synthetic-metadata.json` | `pin-metadata-rw.jsonl` | `run-pins` |
| `synthetic-ecc-read.json` / `synthetic-ecc-test.json` | `pin-ecc-read-rw.jsonl` / `pin-ecc-engine-test.jsonl` | `run-pins` |
| `synthetic-ecs.json` / `synthetic-ecs-coverage.json` | `ecs-rw-log.jsonl` / `ecs-supply-gap.jsonl` | `run --until-fs 1500000000` / `--until-fs 1000000000` |
| `synthetic-mode-register-port.json` | `mode-register-port-rw.jsonl` | `run --until-fs 80000000` |
| `synthetic-wdqs-alignment.json` / `synthetic-duty-cycle.json` | `pin-wdqs-alignment-rw.jsonl` / `pin-duty-cycle-rw.jsonl` | `run-pins`（`synthetic-duty-cycle` 为 `tCK = 0.5 ns`） |
| `synthetic-device-id.json` / `synthetic-channel-id.json` | `device-id-rw.jsonl` / `channel-id-hbm-reset-rw.jsonl` | `run` |
| `synthetic-mbist.json` | `mbist.jsonl`, `mbist-hbm-reset-rw.jsonl`, `temperature-rw.jsonl` | `run`（逻辑 `TestPort`） |
| `synthetic-wsp.json` | `wsp-mbist-reset-rw.jsonl` | `run-wsp`（`4002280000000 fs`） |
| `synthetic-joint-wsp.json` | `pin-wsp-mbist.jsonl` | `run-pins`（`550000000 fs`） |
| `synthetic-pin-initialization.json` | `pin-wsp-mbist-reset-rw.jsonl`, `pin-mbist-hbm-reset-rw.jsonl` | `run-pins`（真实 4 ms `tINIT3` 恢复） |
| `synthetic-pin-powerup.json` | `pin-powerup-rw.jsonl`, `pin-stack-fault.jsonl` | `run-pins` / `run-pin-stack`（`startup: Reset`） |
