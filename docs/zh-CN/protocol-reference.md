[English](../protocol-reference.md) | 简体中文

# HBM3 协议建模参考手册

本文按协议子系统详述 `hbm3-protocol` 实现的 **JEDEC JESD238B.01（HBM3）** 与 **IEEE Std 1500** 数字行为契约。文中全部采用当前已发布模型的精确行为表述；涉及标准内部条款矛盾、开放实现自由度或厂商私有边界的裁决见 [标准歧义裁决、模型契约与已知限制](standards-and-limits.md)。

---

## 1. 器件拓扑、地址几何与稀疏存储阵列

### 1.1 层级与资源归属（§3.1–3.2、Tables 1/3/5/6、Figure 2）

| 层级 | 作用域与硬件资源 | 模型归属规则 |
|---|---|---|
| **器件（Stack）** | 最多 16 个通道（`a = 0 .. p = 15`），共享供电状态、`RESET_n`、IEEE 1500 `WSP` 总线、`DA` 端口、`CATTRIP`、`TEMP[1:0]`、`WOSC` | 各通道拥有独立 `CK` 时钟，不发明任何跨通道 AC 时序；跨通道后果仅经器件级共享事实传递 |
| **通道（Channel）** | 差分 `CK_t`/`CK_c`、行总线 `R[9:0]`、列总线 `C[7:0]`、`APAR`/`ARFU`、`AERR`、模式寄存器 `MR0–15`、低功耗状态 | 两个伪通道共享同一套行/列命令总线与模式寄存器；`MRS`、`PDE`/`PDX`、`SRE`/`SRX` 同时核查两个 PC 的前提条件 |
| **伪通道（`PC` / `DWORD`）** | `PC0` ↔ `DWORD0`（`DQ[31:0]`），`PC1` ↔ `DWORD1`（`DQ[63:32]`）；各自独立的 `WDQS_t/c`、`RDQS_t/c`、`DBI[3:0]`、`ECC[1:0]`/`SEV[1:0]`、`DPAR`、`DERR`、`RD[1:0]` | `PC0` 与 `PC1` 的数据突发、选通脉冲链及读写换向占用彼此独立，允许自由重叠 |
| **堆叠标识（`SID`）与 Bank Group** | 0、1 或 2 位 `SID`（`1..4` 个逻辑裸片）；每个 `(PC, SID)` 含 16 个 bank（`BA[3:0]`），按 Table 5 划分为 4 个 bank group（每组 4 个 bank） | 时序算子严格区分同 bank、同组（`_L`）、异组（`_S`）与跨 `SID`（`tCCDR`、每 SID 刷新轮次屏障） |
| **行、列与突发（Burst）** | `RA[12:0]`–`RA[14:0]`；`CA[4:0]` 选择 32 个突发列之一；固定 `BL8` × 32 位 DQ = 32 B/突发（每 PC 页大小 1 KiB） | `BankKey { pc, sid, bank }` 唯一标识 bank；beat 序号 `0..7` 是时间轴上的 `UI` 槽位（`1 UI = tCK / 4`），不是额外列地址位 |

### 1.2 嵌入式 Table 4 密度目录

`spec-data/jesd238b01/act.json` 嵌入了 Table 4 全部 16 种密度编码（`0000`–`1111`，覆盖 4H/8H/12H/16H 堆叠下每通道 2 Gb 至 32 Gb）以及 Figure 17 / Table 30 的全部 30 个 `ACT` 引脚采样槽映射（`R0..R9 × {rise1, fall1, rise2}`）。地址校验自动拒绝越界字段及 Table 4 禁用组合（24 Gb 裸片配置下的 `RA[14:13] == 0b11`，以及 12H 堆叠下的 `SID == 3`）。

### 1.3 稀疏 BL8 与 Metadata 存储

`SparseMemory` 按 `(channel, pc, sid, bank, row, column)` 在首次写入时惰性分配。每个 BL8 突发包含 8 个 `Beat`，每个 `Beat` 保存 `value: u32`、`known_mask: u32` 以及 2 位用户 `Metadata`（`value: u8, known_mask: u8`）。未写入地址默认 `known_mask = 0`（引脚读出 `Logic::X`），绝不隐式填零。功能复位、进入 ECC 引擎测试模式、非自刷新下的 `DWORD` 回环以及 Table 133 第三组破坏性指令均会按具体 `UnknownCause` 撤销阵列已知性。

---

## 2. 命令总线、多沿组装与核心时序

### 2.1 多沿命令组装与时序参考沿（§6.3.2–6.3.3、Tables 30–32、Figure 18）

`R[9:0]` 与 `C[7:0]` 半独立并发解码，不使用通道全局忙标志：

| 命令 | 总线与占用槽数 | 协议时序参考点 |
|---|---|---|
| `ACT` | `R` 总线：3 沿（`rise1`、`fall1`、`rise2`） | 实际行激活发生在 `actual_activation = rise2`。依 Figure 18 note 4，`tXP`/`tXS` 对齐 `rise1`，而 `tRCDRD`/`tRCDWR`/`tRAS`/`tRC`/`tRRDL`/`tRRDS`/`tFAW`/`tRFC`/`tMOD` 全部对齐 `rise2` |
| `READ` / `WRITE` / `RDA` / `WRA` | `C` 总线：2 沿（`rise`、`fall`） | 在 `fall` 完成地址解码，但 `RL`/`WL` 及全部列命令间隔（`tCCDL`/`tCCDS`/`tCCDR`、`tRTW`、`tWTRL`/`tWTRS`、`tRTP`）仍以起始 `start_rise` 为基准 |
| `PREpb` / `PREab` | `R` 总线：1 沿（上升沿或下降沿） | 以该采样沿为基准；核查完整 Table 32 相邻行命令矩阵（`ACT` 按 `rise2` 配对；`PREab` 后下降沿禁止同 PC `PRE`；`PDX`/`SRX` 后下降沿禁止任何 PC `PRE`） |
| `REFab` / `REFpb` / `RFMab` / `RFMpb` | `R` 总线：1 个上升沿 | 以该上升沿为基准（下降沿按 Table 32 要求限制） |
| `MRS` | `C` 总线：2 沿（`rise`、`fall`），伴随 `R` 总线 `RNOP` | 以 `start_rise` 为基准；要求两个 PC 的全部 bank 在 `start_rise` 已空闲 |
| `PDE` / `SRE` | `R` 总线：2 沿（`rise`、`fall`），伴随 `C` 总线 `CNOP` | 在首沿 `rise` 核查进入资格（`PowerEntryCheck`），在第二沿 `fall` 切换低功耗状态 |
| `PDX` / `SRX` | `R` 总线：1 个上升沿（`R0 = H` 的 `RNOP` + `CNOP`） | 以该上升沿为基准 |

### 2.2 预充电、写恢复与自动预充电（§6.3.2.3–6.3.2.4、§6.3.3.3.3、Table 33）

- **显式 `PREpb` / `PREab`**：对空闲、激活或正在预充电的 bank 均合法；对预充电中的 bank 再次发 `PRE` 会将显式完成时刻更新为新 `PRE + tRP`，但绝不缩短在途自动预充电屏障（依 Table 33 note 8 取 `max(显式 PRE + tRP, AP 完成)`）。
- **写恢复参考点**：起始上升沿为 `T`、周期为 `C`、写延迟为 `WL` 的 `WRITE`，其逻辑数据窗口为 `[T + WL·C, T + (WL + 2)·C)`，写恢复起点固定为 `E = T + (WL + 2)·C`（非第 8 个采样点 `T + (WL + 1.75)·C`，Figure 44）。
- **下降沿显式 `PRE` 取整**：下降沿发出的显式 `PRE` 按 §6.3.2.4 公式 `0.5 × ceil(2 · tXX / C) × C` 取首个不早于模拟下界的有效半周期沿。
- **自动预充电（`RDA` / `WRA`）**：内部 `AP` 恒在 `CK` 上升沿启动，使用模式寄存器编程周期数（`MR3.WR`、`MR4.RAS`、`MR5.RTP`，不与同名 AC 参数混用）：
  - `RDA` 的 `AP` 起点：`max(A + MR4.RAS · C, T + MR5.RTP · C)`；
  - `WRA` 的 `AP` 起点：`max(A + MR4.RAS · C, T + (WL + 2 + MR3.WR) · C)`；
  - 再经 `tRP` 后 bank 回到 `Idle`。
- **`WRITE → RDA` 组合约束（Table 33）**：接纳 `RDA` 同时核查 Table 33 命令间隔 `WL + 2 + max(ceil(tWR / C) - tRTP, tWTR)` 与 `AP_start >= 前序 WRITE.RowCloseReady`，绝不私自推迟 `AP` 来掩盖过早的非法 `RDA`。

---

## 3. 冷启动初始化、复位与模式寄存器

### 3.1 冷启动状态机（§4.1、Table 7、Figures 6–7）

`startup: Reset` 下，`Lifecycle` 严格执行 JESD238B.01 §4.1 完整序列：

1. `PowerStable`：显式声明 Table 8 供电稳定，同时要求 `RESET_n == LOW` 且 `WRST_n == LOW`。声明前忽略任务输入（保持 `Unpowered`），`WSP` 仅记录原始电平而不生成复位或时钟事件。
2. `ResetHeld`：冷启动 `RESET_n` 保持 `LOW` 至少 `tINIT1 = 200 µs`（功能复位至少 `tPW_RESET = 1 µs`）；释放前 `CK_t = LOW / CK_c = HIGH` 静态保持至少 `tINIT2 = 10 ns`（中途翻转即撤销静态证据）。
   - **Figure 7 禁用分支**：`RESET_n` 释放时若 `CK_t`/`CK_c` 两端同为 `Hi-Z`（`Z`），以 `ClockFloating` 接受，仅允许通向 `CHANNEL_DISABLE`；该分支下尝试驱动 `PDE`/`CNOP` 或启动 `CK` 会被判为 `NeedsAction`，须以静态 `CK` 重新初始化。
3. `PrechargedPowerDown`：释放后启动 `CK` 前须保持 `PDE`/`CNOP` 至少 `tINIT7 = 2 tCK`；驱动初始 `PDX` 前须连续稳定运行 `CK` 至少 `tINIT4 = 10 tCK` 且距释放满 `tINIT3 = 4 ms`（`PDX` 时要求双 PC `WDQS` 静态 `LOW`/`HIGH`）。
4. `AwaitMrs → Ready`：初始 `PDX` 后等待 `tINIT5 = 200 ns` 方可发 CA `MRS`。物理路径要求显式编程全部受支持寄存器（`MR0–9`、`11`、`14`、`15`，可经普通 CA `MRS` 逐个写入或经 `10h` WDR 一次写入），并等待末次编程的 `tMOD` 或 `tUPDMRS` 到期后进入 `Ready`（`startup: Preinitialized` 按配置初值直接进入 `Ready`）。

### 3.2 功能复位（`RESET_n` 与 `HBM_RESET`，§4.3、§13.5.3、Tables 111–112）

内部任务复位为外部 `RESET_n == LOW` 与 IEEE 1500 `HBM_RESET`（`05h` 单比特锁存 WDR，置位保持 `tRES >= 1 µs`）的逻辑或。进入复位时：
- 在 `Region::AsyncReset` 抢占同刻内部完成与读输出，取消全部未完结列计划、接收器、选通与已排队任务事件（绝不复活），并撤销阵列数据已知性；
- 安排 `RDQS`、`DERR`、`AERR` 在 `tINIT6 = 100 ns` 从 `X` 回到默认 `LOW`；
- 只要 `WRST_n` 维持高电平，保留 IEEE 1500 `WSP` 状态与寄存器内容；
- 最后一个复位源解除后须重新走完 §4.3 初始化流程方可恢复 `Ready`。

### 3.3 模式寄存器（`MR0–15`，Tables 10–27）

支持 `MR0–9`、`11`、`13`、`14`、`15`：其中 `MR13` 全为 RFU（CA `MRS` 仅接受 `0x00` 且无副作用，非零报 `ReservedEncoding`；`10h` WDR 写忽略、读出 `X`）；`MR14`/`MR15` 保存合法 64 级 `VREF` 编码（RFU 位须为 `0`）；厂商寄存器 `MR10`/`MR12` 在 CA `MRS` 下拒绝，在 `10h` WDR 下仅接受 `0`/`X` 填充。声明 `clock_epochs.latency_ranges` 时，每次 `MRS` 写入（仅核查当次写入寄存器，允许分步调参）及列访问均按当前 `tCK` 核查 `RL`/`WL`/`PL`/`tCCDR` 适用范围；`mr_support` 可选限定 `MR3.WR`、`MR4.RAS`、`MR5.RTP` 的厂商连续支持子区间。

---

## 4. 物理数据通路、选通脉冲链与读写换向

### 4.1 CA 输入窗口（§8、Table 92）

Profile 的 `ca_input` 按频点声明 `tIS`、`tIH` 与 `tCIPW`（受半周期采样条件 `tIS + max(tIH, tCIPW - tIS) < tCK / 2` 约束）。每个采样的 `R[9:0]`、`C[7:0]`、`APAR`、`ARFU` 位统一在 `edge + max(tIH, tCIPW - tIS)` 确认：窗口内跳变使该位解析为 `X` 并分别记录建立/保持违例或 `PulseWidth` 脉宽违例；任务模式下未被采样沿命中的窄已知脉冲同样作为输入违例上报（低功耗下仅监视 `R0`）。

### 4.2 WRITE 不匹配路径与 Table 39 去偏斜分组（§6.3.3.3、Tables 39/92、Figure 86）

引脚级 `WRITE` 数据必须声明 `write_input`：
- `wdqs2dq_i` 给出内部延时 `tWDQS2DQ_I`（`150..=900 ps`），`lane_offsets` 给出 `DWORD` 内各信号相对基准的有符号锁存偏移，校验满足 Table 39 同组极差 `<= tDQ2DQtra_I (10 ps)`、整 `DWORD` 极差 `<= tDQ2DQter_I (40 ps)` 且单线总延时仍在 `150..=900 ps`。
- 第 `k` 拍（`WDQS` 沿位于 `E_k`）的信号线 `l` 在 `L = E_k + tWDQS2DQ_I + offset(l)` 处锁存（当 `tWDQS2DQ_I > 1 UI` 时可晚于后续选通沿，按帧身份归属原 beat）。
- 以 `L` 为中心对称拆分 `tDIVW = 0.30 UI`，并以 `tDIPW = 0.55 UI` 约束最小有效宽度；采样故障仅污染对应信号线（`DBI` 污染对应字节），同时令该 beat 义务失败并沿依赖链传播至 `DataEnd`、写恢复与后续 `AP`。
- 单次 `WRITE` 需要连续 `16 + 4·PL` 个 `WDQS` 边沿（2 脉冲前导、8 数据沿、`4·PL` 奇偶沿、2 脉冲后导）。

### 4.3 READ 保证输出窗口与 Table 38 去偏斜分组（§6.3.3.2、Tables 38/92/93、Figure 31）

- **选通与预驱动**：控制器自 `T + (RL - 2)·tCK + tDQSS`（`|tDQSS| <= min(200 ps, 0.2 tCK)`）驱动 `20 + 4·PL` 个 `WDQS` 边沿；器件延后 `tWDQS2DQ_O`（`0.5..=2.5 ns`，跨度 `<= 1.5 ns`）返回 `16 + 4·PL` 个 `RDQS` 边沿。奇字节在第 4 个 `WDQS` 沿 `+ tWDQS2DQ_O` 预驱动，偶字节与 `DPAR` 在第 6 个沿预驱动，并在第 16 个沿释放为 `Hi-Z`（`DPAR` 整体延后 `PL·tCK`）。缺 `WDQS` 沿在截止时刻失败，绝不凭空输出正常数据。
- **逐线保证窗口**：理想 `WDQS` 下 `tQH(min) = ceil(0.84 UI)`、`tQW(min) = ceil(0.77 UI)`。按 Table 38 声明偏移 `δ`（同组极差 `<= 10 ps`，含零基准 `RDQS` 的整 `DWORD` 极差 `<= 30 ps`），信号线在 `[RDQS_edge + δ, RDQS_edge + max(tQH(min), δ + tQW(min)))` 内驱动有效数据，两拍之间驱动保守未知态 `Logic::X`。

### 4.4 无缝 `BurstTrain` 与基于驱动占用的换向（Table 93 note 18）

同 PC 相邻同向突发共享 `BurstTrain` 前后导码，不重复计独占边沿。每条列操作在接受时声明同 PC 方向占用：`READ` 声明器件驱动 `[tLZ(min), tHZ(max))`，`WRITE` 声明控制器接收窗口 `[首锁存 - setup, 末锁存 + hold)`（含 `PL` 延后的 `DPAR`）；异向区间相交即与 `System tRTW` 一并拒绝，因此通过 `MRS` 增大 `RL` 或减小 `WL` 会动态收紧换向边界。引脚层允许后续 `WRITE` 的 `WDQS` 前导落入前序 `READ` 已收齐自身所需 `WDQS` 沿之后的 `tWDQS2DQ_O` 输出尾段。

---

## 5. 刷新、RFM/ARFM 与热耦合

- **`REFab` / `REFpb` 与 Table 34 混用轮次（§6.3.2.5–6.3.2.6）**：`REFab` 阻塞目标 PC `tRFCab`，另一 PC 照常运行且允许通道 `PDE`；`REFpb` 对同 bank 核查 `tRFCpb`、对异 bank `ACT`/`REFpb` 核查双下限 `tRREFD = max(3 tCK, 8 ns)`（同时满足 `>= 8 ns` 时间项与 3 个实际 `CK` 沿）。每个 `(PC, SID)` 独立维护 16-bank 遍历集合与轮末 `tRFCpb` 屏障；混用 `REFab`/`REFpb` 按 Table 34 更新每 `(PC, SID)` 相对刷新计数器（`SRE` 清零 bank 集合并令退出后计数器未知）。
- **刷新债务、`tRAS(max)`/`tPD(max)` 与温度档位（Table 44/93）**：逐 bank 债务账本限制最多推迟 8 次、服务间隔 `<= 9 × tREFI`、单 `tREFI` 窗内不超过 9 次，自刷新期间冻结相位；`tRAS(max)` 与 `tPD(max)` 监控 `9 × 有效 tREFI` 上限。外部热证据设置 Table 44 `TEMP[1:0]` 倍率（`00`=1×、`01`=0.5×、`11`=0.25× `tREFI`，换档保持累积相位）；`CATTRIP` 为粘滞过温锁存与各通道 `MR7 OP7` 的逻辑或，功能复位保持至 `tINIT3` 结束，唯断电可清。
- **`RFM` / `ARFM`（§6.3.2.7–6.3.2.8）**：逐 bank 统计 `RAA`（`ACT` +1，`REF` 减 `RAADEC`，`RFM` 减 `RAAIMT`，达 `RAAMMT` 阻断 `ACT`）；`MR8 OP[5:4]` 在全 bank `RAA == 0` 时切换四档阈值；自刷新满 `tRAASRF` 清零 `RAA`；多通道间 `ARFM` 档位不一致在执行 `ACT`/`RFM` 时产生非阻断的 `DeviceCoupling` 报告。

---

## 6. 低功耗模式与时钟纪元（Clock Epochs）

- **低功耗进出（§6.3.4、Figures 48/56）**：`PDE` 仅要求双 PC 无在途读写及奇偶尾部（允许 bank 内部恢复并行），核查 `tCPDED`、`tPD`、`tXP`；`SRE` 要求双 PC 全 bank 预充电完毕、满足 `tRDSRE` 与 `tMOD`，核查 `tCKSR`、`tXS`、`tXSMRS` 与变频后的 `tXSMRSF`。
- **停钟、重启与自刷新变频（§6.3.4.2、§6.5）**：满 `tCKPDE`/`tCKSRE = ceil(tCPDED / entry_tCK) + 1` 个有效周期后允许停钟（PD 须停在 `CK_t = LOW`，SR 电平不限）。允许任意相位重启，并在自刷新中切换至 `clock_epochs.periods_fs` 声明的新周期；`PDX`/`SRX` 前必须连续满足 5 个新周期稳定沿（同时将双 PC `WDQS` `/2` 分频器复位至 `divider_initial`）。跨停钟/变频时，`Fs` 规则按物理时间计，`CkCycles` 规则（`tPPD`、`tCCDL`/`S`/`R`）按同相位实际 `CK` 沿计数；被合法 PD 停钟截断的未启动 `MR4.RAS` 型 `AP`，在 `重启 + MR4.RAS × 新 tCK + tRP` 保守界前判为 `Indeterminate`。

---

## 7. DBI、奇偶校验、Metadata、On-Die ECC 与 Auto ECS

- **DBI 与用户 Metadata（§6.2、§6.9.2）**：支持写 DBI 与读 DBIac（`RESET_n`/`HBM_RESET`/`MRS`/`SRX` 复位双 PC 读历史，写后读换向仅复位本 PC）；`MR9 OP0 (MD)` 控制每 UI 两位 `ECC[1:0]` 用户元数据，不经 DBI 翻转，开启时计入 `DPAR`。
- **数据与 CA 奇偶校验（§6.4.1–6.4.2）**：`DPAR` 支持 `PL = 0..4`，以独立义务建模（不推迟 `PRE`/`AP` 写恢复），经 `tPARDQ = report_delay_cycles × write_tCK + report_delay` 输出合并的 `1 tCK` `DERR` 窗口且不阻断写入。CA 奇偶校验在每个 `CK` 上升/下降沿对 20 条输入做偶校验，错误不阻断命令执行，经 `tPARAC = report_delay_cycles × cycle_tCK + report_delay` 驱动 `AERR`（遵守 Figure 57 过渡与前序访问 `tPARAC` 内禁关 `CAPAR` 规则）；即便未配置 `ca_parity`，任务沿上的 `APAR`/`ARFU` 无效电平仍被无条件监视并报告。
- **On-Die ECC、测试模式与 Auto ECS（§6.9.4–6.9.6、§13.5.19）**：正常读消费外部 `ecc_reads` 并在后半突发驱动 Table 59 `SEV[1:0]`（按 Table 60 `ERRCNT > ERRTH` 过滤 `CEs`）；§6.9.6 测试模式在免 `ACT` 同址配对 `WR → RD` 上对全已知 `CW0`/`CW1` 的零/单比特错误推导 `NE`/`CEs`；Auto ECS 将 `ecs_cycles` 绑定到 `REFab`/`SRE` 后台事实，执行条件回写、`current`/`previous` 双 `tECS` 计数窗、Table 57 优先级日志更新、`18h` 216 位读出（含 `MR8 OP2` 捕获自清与 `MR9 OP7` 复位解锁），并在每个 `tECS` 检查点评估 Table 4 逻辑地址覆盖与 `tECSint` 平均 `REFab` 供给。

---

## 8. 链路训练与时钟质量

- **WDQS-to-CK 对齐训练（§6.1.1、Table 28）**：`MR8 OP3` 进出等待 `tMOD`，期间仅放行刷新、`RNOP`/`CNOP` 与退出 `MRS`；`WDQS` 上升沿翻转 `/2` 分频器，`CK` 上升沿采样后经 `tWDQS2PD` 输出至 `DERR`（同刻重合输出 `X`），退出 `MRS` 首沿检查每 PC 至少 8 个偶数脉冲且静态 `LOW`。
- **占空比监测与调节（`DCM` / `DCA`，§6.11、Tables 23/64/65）**：`tCK <= max_ck_period` 时允许编程 `MR11` 正负 7 档非线性曲线（核查每档 `2..=5 ps`、端点 `15..=35 ps`）并开启 `MR8 OP1` 经连续偶数脉冲 `tDCMM` 窗口将内部高电平占比比较结果锁存至 `DERR`。

---

## 9. IEEE 1500（WSP）指令集、测试修复与 DA 外壳

- **物理端口与破坏性分级（§13.2–13.4、Tables 106–108/133/134）**：按 `wsp` 参数检查 `tCKTP >= 20 ns`、`>= 0.45 tCKTP` 脉宽、`tWRSTL >= 100 ns`、`tWINIT1 = 3` 个实际 `WRCK` 上升沿、建立/保持与 `tOVWSO`；支持单通道 `00h..0Fh`、自修复组 `1Ch`/`1Dh` 与广播 `1Fh`（未定义 RFU 操作码按 Table 108 note 1 回到 `BYPASS`；`tINIT3` 前除 `BYPASS` 及自清 `HBM_RESET` 外判 `Unsupported`）。严格区分 Table 133 三组交互影响及 note 4 全器件锁定。
- **已建模指令与端口外壳**：
  - `BYPASS`（`00h`）、`DEVICE_ID`（`0Eh`，`CHANNEL_AVAILABLE` 由堆叠拓扑生成）、`TEMPERATURE` / `CHANNEL_TEMPERATURE`（`0Fh` / `15h`）、`HBM_RESET`（`05h`）、`MBIST`（`06h` 外壳，仅 `WRST_n` 终止）、`CHANNEL_ID`（`0Bh`，含 `RD[3:0]` 双向凸点 `tOVCHN`/`tOZCHN` 切换）、`MODE_REGISTER_DUMP_SET`（`10h`，128 位原子更新，核查 `tMRSS`、`tUPDMRS` 并拒绝跨越在途 CA 命令解码的更新）、`ECS_ERROR_LOG`（`18h`）。
  - **软/硬 Lane 修复（`12h`/`13h`）与行修复/自修复（`07h`/`08h`/`19h`/`1Ah`/`1Bh`）**：完整实现 40 位链式重映射（含 `RD0..3` 按物理字节奇偶提前 1/2 个 `RDQS` 脉冲预驱动）、26 位行组重映射与 Gray 码 `HS_REP_CAP`、`tSLREP`/`tHLREP`/`tSREP`/`tHREP`、跨断电熔丝保留、`WRST_n` 异步切断后的 `RepairInterrupted` 未知传播，以及通过运行期厂商证据 `FuseOutcome` 解除中断熔丝未知、通过 `SelfRepairOutcome` 按 Table 68 六行规则更新共享资源与 `SELF_REP_RESULTS`。
  - **回环测试（`09h`/`0Ah`/`0Dh`/`11h`）**：Figure 68 的 38 位 `AWORD` 与 8×40 位 `DWORD` Galois LFSR/MISR 及 99 位粘滞比较寄存器（作用于修复后逻辑线）。`AWORD` 在 `UpdateWR` 核查停钟与 `R0 = LOW` 并保持 `CA parity` 有效；`DWORD` 在 PD/SR 下保持缓冲开启、豁免 `tCCDR`、直通采样/输出原始 `DQ`/`DBI`/`ECC`/`SEV`、校验写 parity 并在 LFSR/Register 读时将逻辑 `DQ2` 复制至 `DPAR`。
  - **边界扫描 `EXTEST_RX`/`TX`（`01h`/`02h`）、`CHANNEL_DISABLE`（`14h`）、`WOSC`（`16h`/`17h`）与 `DA` 外壳**：122 位物理凸点 WBR（`TX` 强制主机浮空义务与 `tOVEXT` 输出队列，`RX` 核查 `tSEXT`/`tHEXT`）；`14h` 支持 `1Fh` 干净历史校验、`tCHDIS` 关断延迟与双复位同时拉低重使能；`WOSC` 器件级 24 位计数；`DA0` 选择外壳与 `a`/`e` 通道 `MR8 OP0` 断电前永久锁定。
