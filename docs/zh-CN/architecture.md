[English](../architecture.md) | 简体中文

# 架构设计与内部机制

本文阐述 `hbm3-protocol` 如何将一条外部命令或引脚电平跳变转化为因果一致的器件后果、公共约束账本如何在不引入命令特判的前提下推导跨操作交互，以及整个 Rust 工作区的模块结构与扩展守则。

各协议子系统的具体行为规范见 [HBM3 协议建模参考手册](protocol-reference.md)；命令行、数据格式与库调用示例见 [CLI、数据格式与 Rust API 指南](usage-and-api.md)。

---

## 1. 设计命题：离散事件仿真器，而非查表器

常见的 DRAM 协议检查工具多采用**查表器（table-driven checker）**结构：收到解码后的命令流，查找同一 bank 或通道上的前序命令并核对 `now - last >= delay`。查表器只回答“这条命令此刻是否合法”，不维护存储内容，没有新命令到来时什么也不做。

`hbm3-protocol` 是一个**离散事件数字行为仿真器**，回答“这条输入进入器件后会发生什么”。这一边界决定了代码库的四条核心机制：

1. **无新输入时的自主演进**：即使宿主不再提交输入，推进时间仍会按期产生 READ 数据与 `RDQS` 边沿、触发内部自动预充电（`AP`）、完成预充电与刷新恢复、关闭建立/保持窗口、翻转 `ECS` 计数周期，并在截止点自主发现缺失的控制器 `WDQS` 边沿或超期的 `9 × tREFI` 刷新债务。
2. **由共同事实推导未枚举冲突**：JESD238B.01 Table 33 规定同 bank `WRITE → READ with Auto-Precharge (RDA)` 至少间隔 `WL + 2 + max(ceil(tWR / tCK) - tRTP, tWTR)`。只检查即时 `tWTR` 会放过那些未来 `AP` 关行时刻早于写恢复完成的 `RDA`。在本模型中，`WRITE` 在 `Capability::CloseRow` 上发布 `RowCloseReady` 限制，`RDA` 为其计划中的 `AP` 附带一条 `forecast` 的 `CloseRow` 需求；账本在解码阶段直接求交拒绝，无需在 `READ` 或 `PRE` 中手写针对 `WRITE` 的序列分支。
3. **精细作用域保留合法并行**：行总线 `R[9:0]` 与列总线 `C[7:0]` 半独立解码，`PC0` 与 `PC1` 各自拥有独立的 32 位 `DWORD` 数据通路，且单个 bank 不是互斥锁——对已有挂起 `AP` 的 bank 发出显式 `PRE`，或在 bank 内部 `ACT`/`PRE`/`REF` 恢复期间发出 `PDE`，均按标准原意放行。
4. **分型的错误执行后果**：CA 奇偶校验错误在 `tPARAC` 后拉高 `AERR`，但**照常执行**当拍命令（§6.4.1）；`WRITE` 数据含有未知位（`X`/`Z`）时按掩码写入未知位并发出 `DataUncertainty` 报告，不中断后续 beat 或 `AP`。错误报告、器件状态转移与宿主停止策略彼此正交。

---

## 2. 系统分层与入口拓扑

```mermaid
flowchart TD
    CLI["hbm3 CLI<br/>run / step / replay · run-pins / step-pins · run-wsp · run-stack / run-pin-stack"]
    CLI -->|InputBatch| Sim["Simulator<br/>(单通道核心，device.rs)"]
    CLI -->|PinDrive + power/ECC/ECS| Pin["ActPinSession<br/>(CA/DWORD + 联合 WSP，act_pin_session.rs)"]
    CLI -->|WSP PinDrive + InputBatch| Wsp["WspPinSession<br/>(物理 WSP + 逻辑 mission，wsp.rs)"]
    CLI -->|StackBatch| Stack["Stack<br/>(命令级多通道容器，stack.rs)"]
    CLI -->|PinStackStep| PinStack["PinStack<br/>(引脚级多通道容器，pin_stack.rs)"]

    Pin -->|已确认命令、数据 beat、选通与时钟证据| Sim
    Wsp -->|已确认 PortEvent + InputBatch| Sim
    Stack -->|每通道一个 Simulator + DeviceState| Sim
    PinStack -->|每通道一个 ActPinSession + DeviceState| Pin

    Sim --> Kernel["Kernel&lt;Event&gt;<br/>(time, delta, region, sequence — sim.rs)"]
    Sim --> Ledger["Ledger<br/>(计划、事实、义务、资源、因果溯源 — contracts.rs)"]
    Sim --> Eval["CommandDecision<br/>(查询与提交共用的组合判定 — command_evaluation.rs)"]
    Sim --> Sub["协议功能部件<br/>registers · lifecycle · refresh/RFM · memory/DBI/parity · ECC/ECS · training · IEEE 1500 · repair · loopback"]
```

所有入口最终汇入单通道核心 `Simulator`：
- **命令级**（`Simulator`、`Stack`）直接注入逻辑命令与理想 `WriteInput` / `WriteParityInput`。
- **引脚级**（`ActPinSession`、`PinStack`）对物理凸点做四态多驱动解析，核查 `tIS`/`tIH`/`tCIPW` 与 `tWDQS2DQ_I`/`tDIVW`/`tDIPW` 窗口，组装多沿 `R`/`C` 命令并跟踪 `WDQS`/`RDQS` 脉冲链，将确认后的证据送入 `Simulator`。
- **混合 WSP**（`WspPinSession`）对物理 IEEE 1500 引脚做采样确认，与逻辑任务命令进入同一 `Simulator`。

---

## 3. 离散事件内核（`sim.rs`）

### 3.1 时间表示

仿真时间采用无符号整数飞秒 `SimTime(pub u64)`，时长使用独立类型 `SimDuration(pub u64)`，禁止使用浮点数或宿主墙钟时间；Release 构建同样开启整数溢出检查（[`Cargo.toml`](../../Cargo.toml) 中 `overflow-checks = true`）。由于 BL8 数据突发步进为 `1 UI = tCK / 4`，所有配置的 `ck_period_fs` 必须是正的 `4 fs` 整数倍，且不超过 `20 ns`（JESD238B.01 Table 92 `tCK(max)`）。

### 3.2 事件键与十个执行区域（`Region`）

`Simulator`、`ClockMonitor`、`ActPinSession` 与 `hbm3 schedule` 共用 `Kernel<T>`，事件严格按 `EventKey { at, delta, region, sequence }` 字典序调度：

| 顺序 | `Region` | 承载事件与因果职责 |
|---:|---|---|
| 0 | `AsyncReset` | 异步 `RESET_n` 断言与 `PowerStable` 供电声明；抢占同一时刻的全部内部完成与输出 |
| 1 | `Completion` | 内部里程碑到期（`Milestone`）、`PrechargeDone`、`RefreshDone`、`BackgroundDone`、`EcsPeriod` 翻转与 `ChannelIdOutput` 输出切换 |
| 2 | `Drive` | 当前时刻到达的外部引脚驱动变化 |
| 3 | `Resolve` | 四态多驱动总线解析与差分信号交越检测 |
| 4 | `Sample` | 任务命令批次接纳、采样到的写数据/奇偶校验 beat、外部 `ecc_reads`/`ecs_cycles` 以及 `ClockEpoch` / `ClockStop` |
| 5 | `Evaluate` | 命令在自身最后一个总线槽位解码（`Decode(Issued)`） |
| 6 | `Commit` | 原子提交状态变化、履行或审计 `ObligationDue` 数据义务、发出 `WriteBeatCommitted` / `ReadBeatProduced` |
| 7 | `Audit` | 同刻输出之后的截止审计（`RefreshAudit`、`DerrBoundary`、`EcsScanDue`） |
| 8 | `Wrapper` | IEEE 1500 `TestPort` 事件、物理 `WSP` 确认操作与 `AwordLoopbackCycle`（同刻任务工作优先于端口更新） |
| 9 | `Release` | `RESET_n` 释放（`ReleaseReset`）及 `PDE`/`SRE` 首沿入口资格检查（`PowerEntryCheck`），确保 `RESET_n` 与 `HBM_RESET` 同刻交接时不出现零宽释放毛刺 |

`sequence` 仅保证确定性平局决胜，协议语义绝不依赖入队先后。在 `(at, delta, r)` 处理事件时若向同一时刻 `at` 调度 `r' <= r` 的事件，内核将其推入 `delta + 1`（`r' > r` 留在当前 `delta`）；同一时刻超过 `DELTA_LIMIT = 1024` 立即报错终止以防零时间死循环。

### 3.3 `open_through` 与 `seal`

`Simulator::run_until(t)` 依次调用 `open_through(t)` 与 `seal(t)`：
- `open_through(t)` 执行所有 `<= t` 的事件组，但保持时刻 `t` 打开，允许联合仿真对端在后续 `delta` 插入零延迟响应；
- `seal(t)` 封闭 `<= t` 的时间前沿（拒绝任何后续 `<= t` 输入），结算按时间完成的修复（`tSLREP`/`tHLREP`/`tSREP`/`tHREP`），并执行有界计划退役与压缩。

---

## 4. `Simulator` 中的命令事务生命周期（`device.rs`、`transaction.rs`）

### 4.1 参数绑定快照（`Issued`）

命令在起始 `CK` 边沿接纳时捕获一份 `Issued` 模式快照（`MR0`、`MR7`、`MR8`、`MR9`、`RL`、`WL`、`WR`、`RAS`、`RTP`、`PL`、`CAPAR` 以及当前 `ClockEpoch` 的周期与原点）。此后发生的 `MRS` 或 `10h` 端口更新只作用于新命令，不回溯改动在途操作。

### 4.2 接纳与槽位预留（`enqueue_batch` → `accept_input`）

1. **`enqueue_batch`**：校验特性开关、地址合法性、时间戳单调性与全局唯一命令 ID；将 `ReadAuto`/`WriteAuto` 归一为带自动预充电标记的 `Read`/`Write`；把 `Initialize`、`TestPort`、`AwordLoopbackCycle` 拆入对应区域；并为每条命令写入一条 `InputObserved` 控制事实（仅代表“收到输入请求”，不代表已被接受或执行）。
2. **`accept_input`（`Region::Sample`）**：整批原子预留行/列半周期槽位（`ACT` 占 3 个行槽 `rise1`/`fall1`/`rise2`；`RD`/`WR`/`MRS`/`CNOP`/`PDE`/`SRE`/`SelfRefreshHold` 占 2 槽；其余单沿命令占 1 槽），在命令**最末槽位**排入 `Decode(Issued)`（`Region::Evaluate`），并为 `PDE`/`SRE` 在**首沿**排入 `PowerEntryCheck`（防止借第二沿才完成的恢复通过入口检查）。

### 4.3 不可变解码组准备与同刻对端相容性（`commit_decodes`）

同一 `(at, delta, Region::Evaluate)` 内的全部 `Decode(Issued)` 作为一个原子事务组处理：

1. **`prepare_decode(&self)`**：在**同一个不可变视图**上运行 `assess_command`，生成 `PreparedCommand`（拟议的 bank 状态、列计划、后续事件、寄存器/生命周期更新与后台事实），期间不修改任何实时状态。
2. **`check_command_peers`（`transaction.rs`）**：每个候选声明带时间戳的 `StateContract { requirements, effects }`（例如 `ACT` 要求第二上升沿为 `Idle`，`RD`/`WR` 要求解码时刻为 `Active`，`PRE` 要求 `NotRefreshing`）。仅当某对端的效果在需求时刻之前破坏谓词，或两个效果在同一时刻对同一对象写入冲突状态时才判为互斥；同时将各候选的数据需求对包含同组对端计划的临时账本求值。
3. **`apply_prepared(&mut self)`**：全组候选与对端检查全部通过后，统一提交控制事实、状态来源、操作计划及定时事件，并发出 `CommandCommitted`。

### 4.4 回滚隔离边界（`step_group`）

在评估时刻 `t` 的新候选命令之前，`step_group` 先独立校验并接纳归属**既有已接受操作**的数据证据（`writes`、`parities`、`ecc_reads`、`ecs_cycles`），随后才建立候选命令的回滚快照。因此：
- 时刻 `t` 被拒绝的新命令回滚时，绝不会抹掉同刻合法到达的既有 `WRITE` beat 或 `ECC` 结果；
- 恰好落在被复位或破坏性 IEEE 1500 更新取消的槽位时刻、且格式合法的 `WRITE` 数据或 `ECC` 结果会被忽略并记为 `InputIgnoredAfterCancellation`，而指向错误操作或错时的输入仍判为 `InputError`。

---

## 5. 公共账本与五态组合判定

### 5.1 账本核心原语（`contracts.rs`、`background_facts.rs`）

| 类型 | 职责 |
|---|---|
| `OperationPlan` | 单次列访问的唯一权威计划：包含 `facts`、`resources`、`obligations`、`restrictions`、`requirements`、`scheduled_close`（`AP`）、`mode_snapshot` 与物理沿绑定 |
| `Fact` | 因果里程碑（`DataStart`、`DataEnd`、`RowCloseReady`、`ReadSameGroupReady`、`ReadOtherGroupReady`、`PowerDownReady`、`SelfRefreshReady`、`ModeRegisterReady`、`AutoPrechargeStart`、`AutoPrechargeDone`、`ParityStart`、`ParityEnd`、`WriteParityDisableReady`） |
| `Status` | 仅四种状态：`Planned`、`Confirmed`、`Failed { reason }`、`Cancelled { at, reason }` |
| `Obligation` | 精确时刻的履行承诺（`Controller` 输入 beat/奇偶校验，或 `Device` 输出 beat/奇偶校验） |
| `Restriction` | 生产者约束：“`Scope` 内的 `Capability` 在某 `Fact` 确认前不可用”（`CloseRow`、`ReadColumn`、`PowerDown`、`SelfRefresh`、`DisableWriteParity`、`ProgramModeRegister`） |
| `Requirement` | 消费者请求：“候选操作需要 `Scope` 内的 `Capability` 在时刻 `t` 可用”（计划未来效果如 `AP` 置 `forecast = true`） |
| `ResourceClaim` | 按 PC 划分的半开区间 `[start, end)`，覆盖逻辑 `Dq`/`Dpar` 突发与物理 `DqDevice`/`DqHost`/`DparDevice`/`DparHost` 总线驱动占用 |
| `BackgroundFact` | `REFab`、`REFpb`、`SelfRefresh` 与 `EccEngineTest` 的后台执行窗口；刷新债务记账与 `Auto ECS` 供给直接由这些事实投影重建 |
| `ControlFact` 与 `state_sources` | 状态溯源表（`StateSubject -> FactRef`），记录每个 bank、模式寄存器或电源状态最后一次由哪条事实改写 |

### 5.2 五态决策与条件最早开始时间（`decision.rs`）

`Ledger::evaluate` 与 `assess_command_with` 按严格全序聚合阻断项：

```text
Unsupported > NeedsAction > Indeterminate > BlockedUntil > Allowed
```

- **`Allowed`**：状态、总线、时序、资源与账本约束全部满足。
- **`BlockedUntil`**：仅剩可随时间消解的间隔或恢复约束；`conditional_earliest_start` 取所有时间阻断项下界的最大值。
- **`Indeterminate`**：缺少判定依据——前序 `WRITE` 的控制器数据尚未到达、当前频点未声明速度档延迟范围，或共享作用域上仍有已入队但未解码的命令。
- **`NeedsAction`**：单靠等待无法满足（如 bank 状态不符、前序必需数据义务已失败、`RAA` 已达 `RAAMMT`，或破坏性指令要求先复位）。已失败的界**不生成** `conditional_earliest_start`。
- **`Unsupported`**：命令或模式组合超出模型支持范围或未启用对应特性。

`conditional_earliest_start` 始终是**当前前提下的条件下界，而非执行承诺**；后续新输入、合法时钟沿对齐或总线槽占用都可能推迟实际可执行时刻。

### 5.3 查询与提交共用的 14 步流水线（`command_evaluation.rs`）

只读查询 `Simulator::evaluate(at, candidate)` 与正式解码 `prepare_decode` 执行同一个 `assess_command_with` 函数（不克隆仿真器试跑）：依次核查（1）Table 133 复位/禁用/修复器件锁硬门槛、（2）修复后空闲/`tOZCHN`/`tUPDMRS` 软门槛、（3）初始化 `Ready`、（4）时钟网格/槽冲突/`MRS` 行窗口/Table 32 相邻、（5）低功耗进出与 5 周期重启稳定、（6）`Core`/`Mrs`/`Refresh` 时序算子、（7）训练/ECC 测试/回环命令集与频点延迟适用性、（8）bank 状态谓词（只读预测模式下投影挂起的 `PRE`/`REF`/`AP`）、（9）同 bank 未完结 `AP`、（10）列计划编译与 `Ledger::evaluate` 求交（并将命中的 `checked_facts` 记入 `AP` 依赖）、（11）`PDE`/`MRS`/`SRE` 数据完结条件、（12）`assess_control` 控制状态准备、（13）队列未决命令不确定性检查，以及（14）写故障与物理选通故障的因果补全。

`Simulator::state_version()` 对完整合法性视图（不含与合法性无关的阵列数据值）计算 SHA-256 指纹；`enqueue_if_version(batch, version)` 在指纹过期时原子拒绝入队。

### 5.4 实例推演：`WRITE → READ with Auto-Precharge`

设已激活 bank 上 `tCK = 1 ns`、`WL = 4`、`tWR = 20 ns`、`tWTR = 4 nCK`、`tRTP = MR5.RTP = 4 nCK`（`docs/review-cases/write-rda-recovery.json`）：

1. **`100 ns` 发出 `WRITE`**：生成 `DataStart = 104 ns`、`DataEnd (E) = 106 ns`（依赖 8 个控制器 beat 义务），并以 `RowCloseReady = E + tWR = 126 ns` 限制 `(Capability::CloseRow, Scope::Bank(b))`。
2. **`110 ns` 候选 `RDA`**：虽满足 `tWTR`（`110 >= 106 + 4`），但其 `AutoPrechargeStart = 114 ns` 附带的 `forecast` `CloseRow` 需求与 `RowCloseReady = 126 ns` 求交失败，判定为 `BlockedUntil`（`conditional_earliest_start = 110 + (126 - 114) = 122 ns`），候选被原子拒绝，不残留任何计划或 `AP` 定时事件。
3. **`122 ns` 候选 `RDA`**：放行提交，`AutoPrechargeStart = 126 ns` 将 `write:RowCloseReady` 记录进 `close.dependencies`。
4. **`126 ns` 自主执行**：若 8 个 `WRITE` beat 均按时确认，里程碑确认 `RowCloseReady` 并启动预充电（`AutoPrechargeStarted`）；若第 7 个 beat 缺失导致 `DataEnd → RowCloseReady → AutoPrechargeStart` 级联失败，`126 ns` 发出 `FactEffectSuppressed` 而不非法关行。

### 5.5 有界保留与压缩（`retire_completed` 与 `compact`）

`seal(t)` 期间，`Ledger::retire_completed` 在越过时序规则回溯视界后退役已完结的列计划，但保留仍被未完成 `AutoPrecharge` 引用的生产者计划，以及每个 `(Capability, Scope)` 前沿的主导生产者；更早的终态计划由 `Ledger::compact` 折叠为摘要，使活跃列计划内存规模与命令流长度无关（可通过 `Simulator::retention()` 检查）。

---

## 6. 四态逻辑、数据可信度与分型诊断

- **四态解析与稀疏存储**：`Logic::{Zero, One, X, Z}`。`PinBus::resolve` 跟踪驱动源身份，多个非 `Z` 驱动即使电平相同也判为总线竞争；`DifferentialReceiver` 仅将干净互补交越识别为有效边沿。`SparseMemory` 按页惰性分配，未写入位 `known_mask = 0`。
- **数值确定性与协议可信度分离**：`DataEvidence` 将逐位未知原因（未初始化、输入 `X`/`Z`、MBIST、破坏性指令、ECC 测试、传输失败、采样故障等）与协议/物理故障记录分开保存，绝不用清零 `known_mask` 掩盖选通违例。
- **诊断不变量（`hbm3-diagnostic-0.37`）**：每条 `Diagnostic` 创建时强制核验所有 `FactRef` 在账本中可解析且 `RuleRef` 具备来源元数据（否则必须声明类型化的 `EvidenceLimit`），并将器件后果（`CandidatesRejected`、`DataCommitted`、`ObligationFailed`、`CaParityReported` 等）与宿主动作（`Continue` / `Pause` / `Stop`）完全解耦。

---

## 7. 物理引脚流水线与四种时间（`act_pin_session.rs`、`wsp.rs`）

物理引脚路径严格区分四种时间：
1. **物理边沿时刻（`at`）**：凸点上实际发生交越的飞秒时刻；
2. **窗口确认时刻（`hold_until`）**：建立、保持与最小脉宽窗口全部关闭的时刻；
3. **跨域确认前沿（`confirmed_until`）**：核心 `Simulator` 可安全推进到的上界（落后于未确认采样、未锁存 `WRITE` 帧及可能作用于本通道的未确认 `WSP` 边沿）；
4. **约束允许时刻**：账本与时序算子求交得出的协议可执行时刻。

`ActPinSession` 在每个活跃时刻按 `Resolve → Sample → Evaluate → Commit → Audit` 调度内部 `Kernel<PinWork>`，并为所有待关闭采样窗口、延时 `WRITE` 锁存、READ 有效窗口边界、端口输出切换与缺沿截止注册类型化唤醒源（`WakeSource`），确保仿真结果与宿主轮询粒度完全无关。

---

## 8. 多通道器件容器（`stack.rs`、`pin_stack.rs`）

- **`Stack`（命令级）与 `PinStack`（引脚级）**：每个可用通道（`a = 0 .. p = 15`）实例化独立的 `Simulator` / `ActPinSession`，按可用通道集合生成 `DEVICE_ID.CHANNEL_AVAILABLE`，并在 `PinStack` 中强制不可用通道凸点保持浮空（`Z`）。
- **`Scope::Device` 跨通道事实与原子步事务**：通道间不直接互读内部状态，仅通过共享供电、合并复位（`RESET_n || HBM_RESET`）、IEEE 1500 广播、粘滞 `CATTRIP` 或门、`TEMP` 刷新倍率、`ARFM` 一致性检查与 Table 133 note 4 修复/DA 器件锁耦合。含共享输入或触发器件级锁违例的时间步是原子事务：任一通道拒绝即整步回滚，失败尝试记为 `withdrawn` 诊断，不污染已提交轨迹。
- **单通道故障窄路径隔离与断电重建（`PinStack`）**：仅由单通道自身输入或待办引起、无待确认共享输入且无器件级耦合依赖的失败只令该通道进入 `faulted`（`WSO = X`），其余健康通道继续执行；`power_off` 步重建全部通道，保留硬熔丝及其不确定性与已耗资源，清除软修复、DA 锁、CATTRIP 传感器锁存与通道故障。

---

## 9. 快照、构建身份与可复现性

五种会话容器均支持确定性快照封装（[`snapshot.rs`](../../crates/hbm3-model/src/snapshot.rs)：`魔数 ‖ SHA-256(payload) ‖ bincode(兼容身份, 状态)`）：

| 容器类型 | 快照魔数头 |
|---|---|
| `Simulator` | `HBM3-SNAPSHOT-39\0` |
| `ActPinSession` | `HBM3-PINSTATE47\0` |
| `WspPinSession` | `HBM3-WSPSTATE37\0` |
| `Stack` | `HBM3-STACK-29\0` |
| `PinStack` | `HBM3-PINSTACK-35\0` |

[`crates/hbm3-cli/build.rs`](../../crates/hbm3-cli/build.rs) 在编译期对清单、锁文件、工具链、`crates/*/src` 与 `spec-data/` 下的全部 `.rs`/`.json` 文件及 `rustc -vV` 编译参数计算带长度前缀的 SHA-256（`hbm3-build-identity-0.1`），由 `hbm3 resume` 与 `hbm3 replay --expect` 严格核验。

---

## 10. 代码地图与扩展守则

### 10.1 模块划分

| 子系统 | `crates/hbm3-model/src/` 文件 | 核心职责 |
|---|---|---|
| **内核与基础类型** | `types.rs`, `sim.rs`, `clock.rs`, `snapshot.rs` | `SimTime`/`SimDuration`、十区域 `Kernel`、无漂移 `RationalClock`、SHA-256 快照封装 |
| **配置、目录与寄存器** | `config.rs`, `act.rs`, `device_id.rs`, `registers.rs` | `hbm3-profile-0.1` 校验、嵌入 `act.json` 目录、`DEVICE_ID` 编码、`MR0–15` 寄存器语义 |
| **核心与公共账本** | `device.rs`, `transaction.rs`, `contracts.rs`, `background_facts.rs`, `column_plan.rs`, `timing.rs`, `timing_bindings.rs`, `command_evaluation.rs`, `control_evaluation.rs`, `decision.rs`, `decision_sources.rs` | 单通道 `Simulator`、同刻 `StateContract`、列计划编译、`Ledger`、时序算子与 `CommandDecision` |
| **生命周期与时钟** | `lifecycle.rs`, `initialization_contract.rs`, `initialization_evaluation.rs`, `pin_initialization.rs`, `clock_edges.rs`, `clock_monitor.rs`, `pin_power.rs` | §4.1/§4.3 冷启动与复位状态机、Table 7 边界、`ClockEdges` 有效沿计数、`ClockMonitor` 停钟/重启/变频 |
| **数据通路、校验与 ECC** | `memory.rs`, `data_trust.rs`, `dbi.rs`, `data_parity.rs`, `ca_parity.rs`, `ecc.rs`, `ecc_test.rs`, `ecs.rs`, `ecs_execution.rs`, `response.rs` | 稀疏 BL8+metadata 存储、DBIac、`DPAR`/`DERR`、`CAPAR`/`AERR`、On-Die ECC `SEV`、测试模式、Auto ECS、分型 `Diagnostic` |
| **刷新与热管理** | `refresh.rs`, `duration_bounds.rs`, `rfm.rs`, `thermal.rs` | 每 SID 轮次与 Table 34 计数器、刷新债务、`tRAS(max)`/`tPD(max)`、`RFM`/`ARFM`、`TEMP` 与 `CATTRIP` |
| **物理引脚与训练** | `pins.rs`, `sampling.rs`, `clocked.rs`, `act_assembler.rs`, `row_assembler.rs`, `column_assembler.rs`, `write_strobe.rs`, `read_strobe.rs`, `read_pins.rs`, `act_pin_session.rs`, `wdqs_alignment.rs`, `duty_cycle.rs` | 四态总线、`tIS`/`tIH`/`tCIPW` 与延时 `tWDQS2DQ_I` 采样器、行列组装器、选通接收器、Table 92 读窗口、对齐训练与 `DCM`/`DCA` |
| **IEEE 1500 与多通道** | `ieee1500.rs`, `wsp.rs`, `test_port_evaluation.rs`, `mode_register_port.rs`, `lane_repair.rs`, `lane_repair_port.rs`, `row_repair.rs`, `row_repair_port.rs`, `loopback.rs`, `loopback_port.rs`, `boundary.rs`, `wosc.rs`, `misc_port.rs`, `stack.rs`, `pin_stack.rs` | 逻辑与物理 `WSP`、`MBIST` 外壳、`10h` 寄存器读写、lane/行/自修复、`AWORD`/`DWORD` MISR/LFSR、122 位 `EXTEST`、`CHANNEL_DISABLE`、`WOSC`、`DA`、`Stack` 与 `PinStack` |

### 10.2 扩展模型的七条架构守则

1. **参数进 `Config`，严禁硬编码常数**：新增参数以带 `Evidence` 的 `Parameter` 写入 `config.rs` 并在 `Config::validate` 中核验单位、范围与来源类别。
2. **跨操作交互经计划与事实表达**：生产者声明 `Fact`、`Restriction`、`ResourceClaim` 或 `BackgroundFact`，消费者声明 `Requirement` 或 `timing_bindings.rs` 规则，禁止在消费者分支里重扫命令历史。
3. **未定义情形显式返回未知**：标准未规定或缺少参数时返回带 `RuleRef` 的 `Indeterminate`、`Unsupported` 或 `Logic::X`。
4. **取消终态不可复活**：复位与 Table 133 破坏性操作统一经 `cancel_pending` / `reset_mission_state` 清理队列与账本，确保被取消的定时事件或输出绝不复活。
5. **协议裁决留在核心 `Simulator`**：引脚层只负责电平解析、窗口采样与串行移位并提交证据，不在引脚会话中复制协议时间计算。
6. **变更可序列化布局必升魔数**：修改任何可快照结构体字段时递增其 `HBM3-*` 魔数，并补齐“快照恢复 == 连续执行”断言。
7. **测试期望独立于模型求值**：按标准公式手算 `±1 fs` / `±1 tCK` 边界，绝不调用 `Simulator::evaluate` 作为测试标准答案。
