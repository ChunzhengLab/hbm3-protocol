[English](../standards-and-limits.md) | 简体中文

# 标准歧义裁决、模型契约与已知限制

针对 **JEDEC JESD238B.01** 正文、表格与图注之间的内部冲突，以及标准留给芯片实现的开放细节，`hbm3-protocol` 均采用有测试锚点锁定的显式数字契约，绝不依赖隐式猜测。以下裁决仅代表本仿真器的现行契约，不宣称为 JEDEC 官方勘误；适配具体商业 HBM3/HBM3E 芯片时，应以厂商规格书为准（见 [Profile 配置参考与真实器件适配指南](profiles-and-adaptation.md)）。

---

## 1. JESD238B.01 标准内部冲突与选定读法

| 主题 | 标准内部冲突 | 模型选定裁决 | 器件规格书可能的另一读法 |
|---|---|---|---|
| **`MRS` 前提与 `tMOD`** | §5 笼统禁止 `tMOD` 内命令，而 §6.3.3.4（Annex A 明载更新）规定全 bank 空闲、`tRDMRS`、`tWRMRS`、`MRS → MRS` 用 `tMRD` 且豁免 `RNOP`/`CNOP` | 采用 §6.3.3.4；`RNOP`/`CNOP` 不受 `tMOD` 限制，`10h` WDR 更新独立使用 `tUPDMRS` | — |
| **`WRST_n` 提前释放与 `tINIT3` 早期子集** | §4.1 步骤 4 允许 `tINIT3` 内拉高 `WRST_n` 执行未列名的指令“subset”并提及未定义的 `tWINIT2`；Table 7 将 `tINIT3` 标为 `WRST_n` 低电平时间，§4.4 / §13.2 仅规定 `tINIT3` 后开放指令 | 允许 `tINIT3` 前拉高 `WRST_n`（采用 Table 134 `tWINIT1 = 3 tCKTP`）；`tINIT3` 前仅放行 `BYPASS`（及自清 `HBM_RESET`），其余指令判 `Unsupported` | 按厂商上电流程在 `tINIT3` 内放行 Table 133 第一组只读指令 |
| **功能复位与端口复位关系** | §4 暗示功能复位一并复位测试端口，而 Figure 5 与 §13.5.3 规定 `RESET_n` 期间 `WSP` 保持活动 | 稳定供电下 `RESET_n` 与 `WRST_n` 彼此独立（仅冷启动 `PowerStable` 要求二者同为 `LOW`） | — |
| **`CATTRIP` 粘滞保持与 `MR7 OP7`** | Table 7 规定上电 `CATTRIP = LOW`，§4.3 / Figure 5 规定功能复位保持粘滞；§6.6.2 称 `MR7 OP7 = 0` 输出 `LOW`，与 Table 18 取决于传感器冲突 | 真实过温仅断电清除，功能复位保持复位前状态至 `tINIT3` 结束；`MR7 OP7 = 1` 强制拉高、写 `0` 仅撤销强制而不清除传感器粘滞 | — |
| **自动预充电 `RTP` 寄存器号** | §6.3.2.3.1 正文误写 `MR6` 为 `RTP`，与 Tables 10/16/17（`MR5 = RTP`、`MR6 = 驱动强度`）冲突 | 依寄存器定义表采用 `MR5.RTP`、`MR6` 为驱动强度 | — |
| **双沿 `PREpb` 编码许可与 `tPPD`** | Table 32 编码表允许连续半周期发两条 `PREpb`，而 §6.3.2.3 与 Table 93 要求同 PC `tPPD = 2 nCK` | 编码许可与时序求交：同 PC 半周期第二条 `PRE` 被 `tPPD` 阻断，异 PC 半周期连续 `PRE` 放行 | — |
| **`REFab` 阻塞范围与 Figure 23 注 1** | Figure 23 note 1 写 `REFab` 期间仅允许 NOP，而 Table 3、§6.3.2.5 与 §6.3.4.1 允许另一 PC 正常操作及通道 `PDE` | `tRFCab` 仅阻塞目标 PC，另一 PC 照常运行且允许通道 `PDE` | — |
| **`REFpb` 轮末屏障的 `SID` 作用域** | §6.3.2.6–6.3.2.7 末尾禁止句未写 `SID` 限定，而 Table 35 notes 3/4 明确写“within an SID” | 轮末 `tRFCpb` 屏障按 `(PC, SID)` 隔离，跨 `SID` 仅受 `tRREFD` 与目标 bank 恢复约束 | 全 PC 跨所有 `SID` 共享屏障（需按真实器件确认） |
| **`ACT` 双参考沿** | §6.3.2.2 泛称第二上升沿激活，Figure 18 note 4 规定 `tXP`/`tXS` 对齐首上升沿、`tRFC`/`tMOD` 对齐第二上升沿 | `tXP`/`tXS` 取 `rise1`，`tRCD`/`tRAS`/`tRC`/`tRRD`/`tFAW`/`tRFC`/`tMOD` 取 `rise2` | — |
| **下降沿 `PRE` 取整与单一 `tRTP`** | §6.3.2.4 公式为 `0.5 × ceil(2 · tXX / tCK)`（附带不一致的 `T2` 示例文字），Table 93 note 32 残句暗示 `ceil(tXX / tCK) + 0.5 tCK`；Figure 37 note 6 提及未定义的 `tRTPL`/`tRTPS` | 采用 §6.3.2.4 公式 `0.5 × ceil(2 · tXX / tCK)` 及 Table 93 的单一量化 `tRTP`（`CkCycles`） | — |
| **自刷新变频后的 `MRS`** | §6.5 称参数需变时“可能需要”发 `MRS`，§6.3.4.2 引出 Table 41 的正文写变频后“需”发 `MRS` | 采用 §6.5 条件式规则：仅当原 `RL`/`WL`/`PL` 或 `AP` 周期字段不满足新周期 `latency_ranges`/AC 下限时要求 `MRS`（受 `tXSMRSF` 约束） | 每次变频后无条件强制 `MRS` |
| **`SRE` 多前提组合** | §6.3.4.2 使用“or”连接空闲/读/MRS 延迟，而 Figure 56 要求三者同时满足 | 要求全 bank 预充电完成（`tRP`）、`tRDSRE` 与 `tMOD` 同时成立 | — |
| **去偏斜表号引用与 `Figure 31 tLZ`** | Figure 86 note 6 写偏斜误引 Table 38（§6.3.3.3.4 明确读用 Table 38、写用 Table 39）；Figure 31 的 `tLZ` 箭头起点与 Table 92 公式量级不符 | 读采用 Table 38、写采用 Table 39；奇/偶字节预驱动对齐第 4/6 个 `WDQS` 沿（`RD0`/`RD2` 提前 1 个 `RDQS` 脉冲，`RD1`/`RD3` 提前 2 个脉冲，§6.7.2） | — |
| **Metadata 使能位与 ECC 测试 `UE`/`MD`** | Table 43 note 1 将 `MD` 误写为 `MR0 OP3`（Table 21 / §6.4.2 均为 `MR9 OP0`）；§6.9.6 步骤 3A 称 `UE` 回显写数据而 Table 62 写未指定；Figure 77 note 12 反写 `MD` 极性 | `MD` 取 `MR9 OP0`（`MR0 OP3` 为 RFU）；`UE` 测试返回默认未知（仅厂商结果可指定）；`MD == 1` 时纳入 metadata 段 | — |
| **`tCCDR` 范围措辞** | Table 93 note 17 写 `"tCCDS + 1 to 2nCK"`（字面读作 `..=2` 与 `tCCDS >= 2` 矛盾） | 解释为 `tCCDS + 1 ..= tCCDS + 2 nCK`（例如 `tCCDS = 2` 时为 `3..=4 nCK`） | — |
| **WSP 指令细节（`HBM_RESET`、`CHANNEL_ID`、`MR7 OP1`、`EXTEST`、`WOSC`、`MR8 OP0`）** | Table 134 note 8 无 WDR 提法 vs Table 111 1 位 WDR；Table 108 `CHANNEL_ID` 写 All TX vs Table 118 双向 `DWORD`；Table 18 vs Table 19 的 `MR7 OP1` 写行为；Figure 6 “may” vs Table 133 `EXTEST` 后必复位；Table 128 note 2 `[23:0]` 位号错位；Table 20 “a and e” vs §13.1.1 “a or e” | 采用 Table 111 1 位锁存 `HBM_RESET`、Table 118 双向 `DWORD` `CHANNEL_ID`、Table 19 `OP1 = 1` 忽略 `WRITE`、`EXTEST` 后强制功能复位、`WOSC` 启动清 24 位 `COUNT` 并置 `VALID = 0`、`a` 或 `e` 任一通道置 `MR8 OP0` 即建立全器件 `DA` 锁 | 可按厂商规格书改用双通道同置/镜像 `MR8 OP0`、`EXTEST` 后免复位或 Table 18 `MR7 OP1` 规则 |

---

## 2. 同刻事件裁决与显式数字实现策略

### 2.1 跨时钟域同刻裁决

| 同刻情形 | 确定性模型裁决 |
|---|---|
| `RESET_n` 与同刻内部完成 / READ 输出 | `Region::AsyncReset` 最先执行：同刻里程碑与 READ beat 被抑制，未完成工作立即取消 |
| `RESET_n` 落在 `WRITE` 的 `WDQS` 沿与锁存点之间 | 复位前已锁存的 beat 截断后续保持要求并提交；`WDQS` 沿已到但尚未到达 `tWDQS2DQ_I` 锁存点的 beat 记为全未知写入并发出 `DataUncertainty`；后续未到沿的 beat 取消 |
| 任务输出/截止审计 vs 同刻 `WSP` 破坏性更新 | 任务优先（`Region::Commit`/`Audit` 先于 `Region::Wrapper`）：同刻输出照常交付、同刻到期缺失照常报错，取消仅作用于严格更晚的工作 |
| `RESET_n` 与 `HBM_RESET` 同刻交接 | `ReleaseReset` 置于 `Region::Release`（晚于 `Region::Wrapper`）：合并复位连续保持，绝不产生零宽释放脉冲 |
| `WRST_n` 与 `WRCK` `UpdateWR` | 精确同刻：`WRST_n == LOW` 门控屏蔽 `WRCK` 采样，不装载破坏性指令；`WRST_n` 落入更早采样更新的保持窗口内（`U < F`）：承认破坏性后果并将 `WIR` 复位回 `BYPASS`、撤销未交付 `WSO` |
| 晚确认的端口取消 vs 物理选通尾部故障 | 按实际物理发生时刻比较（`U < F` 覆盖尾部故障；`U >= F` 保留故障） |

### 2.2 显式数字策略

- **保守 READ 有效窗口**：在 `[RDQS_edge + δ, RDQS_edge + max(tQH(min), δ + tQW(min)))` 之外驱动 `Logic::X`，强制控制器采样逻辑严格落在 Table 92 保证眼宽内。
- **基于占用的读写换向**：静态校验 Table 93 note 18 时保守取 `tWDQS2DQ_I(min) = 0`（单一标称 `wdqs2dq_i` 不证明器件最小值）；运行期按每次列操作的器件驱动区间 `[tLZ(min), tHZ(max))` 与主机接收区间实时求交。
- **异步 `WRST_n` 切断在途修复**：`WRST_n` 在 `tSLREP`/`tHLREP`/`tSREP`/`tHREP` 或 `SELF_REP` 运行期间拉低时照常复位端口并报告 `RepairInterrupted`，软修复至芯片复位前未知，硬熔丝与所在 bank 资源跨复位/断电持久未知（仅可由绑定该次中断的厂商 `FuseOutcome` 证据解除熔丝未知）。
- **温度换档与混用刷新记账**：Table 44 温度换档保持已累计整数债务与分数相位；混用 `REFab`/`REFpb` 时每次被接受的刷新对目标 bank 计一次服务。
- **跨越 CA 解码的 `10h` 更新与测试窗口**：落在非 NOP CA 命令首沿与解码沿之间的 `10h` `UpdateWR` 判为 `Indeterminate` 且不提交任何寄存器；`EXTEST` 与 `CHANNEL_DISABLE` 窗口限定在 `tINIT3` 后、复位释放后首个 `CK` 沿之前；`EXTEST_TX` 在任一 `tOVEXT` 移位稳定前令全部凸点输出 `X`；`DA` 选中期间可用通道 `WSO = X`（不可用通道 `LOW`），退出后须经 `RESET_n == LOW` 方可恢复任务操作。

---

## 3. 厂商私有边界（仅通过外部证据输入）

模型绝不虚构芯片私有微架构；下列行为在未提供外部运行期证据时保持 `Logic::X`、`Indeterminate` 或 `Unsupported`：
- **On-Die ECC 与 Auto ECS**：不推导私有 H 矩阵、符号划分、码字交织与内部巡检顺序，统一由 `ecc_reads` 与 `ecs_cycles` 输入引擎结果；
- **MBIST 与 Direct Access**：`MBIST`（`06h`）内部算法、耗时与寄存器位域保持 `X`；`DA0 = HIGH` 时对 `DA[39:1]` 的非 `Z` 驱动返回 `Unsupported`；
- **自修复与中断熔丝**：无厂商 `SelfRepairOutcome`（共享资源下按 Table 68 校验）或 `FuseOutcome` 声明时，自测结果与被切断熔丝状态保持未知；
- **热物理与厂商寄存器**：不模拟结温热传导、`TEMP` 跳变回滞、`TCSR`（`MR0 OP2`）内部自刷新速率、`TE` 额外刷新触发条件（Table 71 note 2）及非零 `MR10`/`MR12`。

---

## 4. 当前已知限制与工程待办

1. **`ProfileKind::Device` 签核门禁**：`Config::validate` 默认拒绝 `kind: Device`，待按目标器件规格书完成参数与差异项审核后解锁（见 [Profile 配置参考与真实器件适配指南](profiles-and-adaptation.md)）。
2. **延期的数字协议项**：
   - `mrs.mrd`（`tMRD`）与 `mrs.mode_delay`（`tMOD`）当前以 `Fs` 声明而非 `CkCycles`；
   - 初始化期间（`tINIT3` 后、`Ready` 前）的回环测试：`DWORD` 初始化回环原文流程明确但尚未接入初始化解码分支（现返回 `Unsupported`），`AWORD` 初始化回环因原文 `tINIT3`/`tINIT4` 冲突保持 `Unsupported`；
   - `refresh_accounting.epoch_fs` 当前仅支持 `0`（`Preinitialized` 纪元）；
   - `tCPDED` 之后多余的 `PDE` 在命令级保留一条保持收据，而在引脚级因输入缓冲关闭被忽略（二者均不改变器件状态）。
3. **物理数字抽象边界**：
   - 未认证 Lane Repair 重映射之后的 Table 38 / Table 39 去偏斜分组（标准两表均以无修复为前提）；
   - `DCA`（`MR11`）档位已接入 `DCM` 占空比测量，但尚未平移任务模式 `READ`/`WRITE` 引脚窗口；
   - 非理想 `CK`/`WDQS` 占空比畸变、`RDQS` 脉宽畸变、Note 34 的单芯片 `400 ps` `tWDQS2DQ_I` 跨度及 `_VOLT`/`_TEMP` 温压漂移不在标称数字时序范围内。
4. **工程性能与 CLI 待办**：
   - 候选解码组的回滚备份当前在每个事件组克隆整个 `Simulator`（`step_group`），构成毫秒级引脚差分测试的主要耗时；
   - 列 `OperationPlan` 已实现有界退役与压缩，但长稳态刷新流下的 `background`、`ecs_scans`、`ecs_effects` 向量尚未折入滚动基线压缩（可通过 `Simulator::retention()` 观测精确规模）；
   - `hbm3 run-pin-stack` 输出观察、`WSO`、热信号、诊断与通道故障，暂不输出各通道 `ReadPinSnapshot` 引脚快照或 VCD；
   - 只读 `evaluate()`、`inspect()` 等查询已由 Rust 库完整提供，CLI 尚未单列 `hbm3 inspect` / `explain` / `check` 子命令。
