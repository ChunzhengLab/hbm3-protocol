[English](../profiles-and-adaptation.md) | 简体中文

# Profile 配置参考与真实器件适配指南

`hbm3-protocol` 的每次仿真均由一份 `hbm3-profile-0.1` JSON 配置文件参数化。本文给出参数证据约束、时钟周期与地址几何的可表示性条件、全字段配置字典，以及将本模型适配到商业 HBM3 或 HBM3E 器件数据手册的工程步骤。

---

## 1. 参数证据原则

1. **严禁静默默认值**：所有时序与能力参数统一表示为 `Parameter { value: u64, unit: Unit, evidence: Evidence }`（`Unit` 取 `Fs`、`CkCycles` 或 `Encoding`；`Evidence` 含 `kind` 及非空的 `document`、`locator` 字符串，全程启用 `deny_unknown_fields`）。
2. **四类证据来源（`EvidenceKind`）**：
   - `Jedec`：JESD238B.01 直接给出明确数值的界限（如 `tPPD >= 2 tCK`、`tCCDS >= 2 tCK`、`tRREFD >= 8 ns`）；
   - `Vendor`：器件规格书给定的芯片参数（Table 93 核心 AC 参数、各频点 `RL`/`WL`/`PL` 区间、Table 134 IEEE 1500 端口时序、`ECS` 参数、修复资源数等）；
   - `System`：由控制器与信道预算决定的系统级参数（`tRTW`、`tDQSS`）；
   - `Synthetic`：机制测试用人造参数——`kind == Device` 时**严禁出现**。
3. **三类完成度严格区分**：*模型功能支持*、*规格书参数审核入库*与*目标器件回归签核*独立记录；Synthetic 测试全绿绝不代表真实芯片合规。

---

## 2. 时钟周期与地址几何的可表示性

### 2.1 `4 fs` 四分之一周期整除规则

由于 BL8 数据突发步进为 `1 UI = tCK / 4`，`ck_period_fs`（以及 `clock_epochs.periods_fs` 中的每个频点）必须是正的 `4 fs` 整数倍，且 `<= 20,000,000 fs`（`20 ns`，JESD238B.01 Table 92 `tCK(max)`）：

| 单引脚数据速率（`4 / tCK`） | `CK` 频率 | 精确 `tCK` | `ck_period_fs` 能否直接精确表示 |
|---|---|---|---|
| 4.8 Gb/s | 1.2 GHz | `833,333.33... fs` | 需接入有理时钟适配器或显式记录取整误差 |
| 6.4 Gb/s | 1.6 GHz | `625,000 fs` | 可精确表示（`625000`，4 的倍数） |
| 8.0 Gb/s | 2.0 GHz | `500,000 fs` | 可精确表示（`500000`，4 的倍数） |
| 9.6 Gb/s | 2.4 GHz | `416,666.66... fs` | 需接入有理时钟适配器或显式记录取整误差 |

遇到无法整除 `4 fs` 的频点（如 1.2 GHz 或 2.4 GHz）时，可将 [`clock::RationalClock`](../../crates/hbm3-model/src/clock.rs)（分子/分母余数累积、长期零漂移）接入配置路径，或在确认不影响控制器裕量验证目标的前提下取 `4 fs` 整倍数并在 `evidence` 中写明量化边界。

### 2.2 Table 4 地址几何（`density_code`）

`density_code` 选取 JESD238B.01 Table 4 的 16 种组织之一（所有编码 `bank_bits = 4`；`sid_bits > 0` 时必填 `timings.CcdReadSid`）：

| `density_code` | 单通道容量 | 堆叠配置 | `row_bits` | `sid_bits` | 禁用地址编码 |
|---|---|---|---|---|---|
| `"0000"` | 2 Gb | 4 Gb 4H / base | 13 | 0 | — |
| `"0100"` | 4 Gb | 8 Gb 4H / base | 14 | 0 | — |
| `"1000"` | 6 Gb | 12 Gb 4H（24 Gb 裸片） | 15 | 0 | `RA[14:13] == 0b11` |
| `"1100"` | 8 Gb | 16 Gb 4H / base | 15 | 0 | — |
| `"0001"` | 4 Gb | 8 Gb 8H | 13 | 1 | — |
| `"0010"` | 6 Gb | 8 Gb 12H | 13 | 2 | `SID == 3` |
| `"0011"` | 8 Gb | 8 Gb 16H | 13 | 2 | — |
| `"0101"` | 8 Gb | 16 Gb 8H | 14 | 1 | — |
| `"0110"` | 12 Gb | 16 Gb 12H | 14 | 2 | `SID == 3` |
| `"0111"` | 16 Gb | 16 Gb 16H | 14 | 2 | — |
| `"1001"` | 12 Gb | 24 Gb 8H | 15 | 1 | `RA[14:13] == 0b11` |
| `"1010"` | 18 Gb | 24 Gb 12H | 15 | 2 | `RA[14:13] == 0b11`、`SID == 3` |
| `"1011"` | 24 Gb | 24 Gb 16H | 15 | 2 | `RA[14:13] == 0b11` |
| `"1101"` | 16 Gb | 32 Gb 8H | 15 | 1 | — |
| `"1110"` | 24 Gb | 32 Gb 12H | 15 | 2 | `SID == 3` |
| `"1111"` | 32 Gb | 32 Gb 16H | 15 | 2 | — |

---

## 3. 特性开关与依赖关系

`features` 仅接受 `config::Feature` 定义的 14 个无重复名称：`auto_precharge`、`refresh`、`rfm`、`mrs`、`self_refresh`、`power_down`、`write_dbi`、`read_dbi`、`mbist`、`ca_parity`、`data_parity`、`metadata`、`on_die_ecc`、`ecc_engine_test`。

- **同名配置节双向绑定**：`auto_precharge`、`refresh`、`rfm`、`mrs`、`self_refresh`、`power_down`、`ca_parity`、`data_parity` 八项必须满足“声明该 feature 当且仅当存在同名配置节”。
- **跨特性依赖**：
  - `startup: Reset`、`metadata`、`data_parity`、`on_die_ecc`、`mbist`、`wdqs_alignment`、`duty_cycle` 均依赖 `mrs`；
  - `ecc_engine_test` 依赖 `on_die_ecc`；`self_refresh` 与 `refresh_accounting` 依赖 `refresh`；
  - `ecs` 依赖 `mrs`、`refresh`、`on_die_ecc`、`mbist`（初始开启 `ECSSRF` 还需 `self_refresh`）；
  - `mode_register_port` 依赖 `mrs` 与 `mbist`；其余全部 IEEE 1500 相关配置节（`wsp`、`channel_id`、`lane_repair`、`row_repair`、`loopback`、`extest`、`channel_disable`、`wosc`、`direct_access`）均依赖 `mbist`，且在引脚会话（`run-pins`/`step-pins`/`PinStack`）中使用 `mbist` 时必须同时配置 `wsp`；
  - `rfm` 依赖 `device_identity`（且当 `rfm` 或 `arfm` 为真时依赖 `refresh`）。

---

## 4. `hbm3-profile-0.1` 全字段字典

### 4.1 顶层、核心时序与物理孔径

| 字段 | 单位 / 类型 | JEDEC 符号与校验契约 |
|---|---|---|
| `schema` / `standard` / `source_sha256` | `String` | 固定 `"hbm3-profile-0.1"`、`"JESD238B.01"` 与 `act::SOURCE_HASH` |
| `kind` | `ProfileKind` | `"Synthetic"` 或 `"Device"`（`Device` 门禁解锁见第 5 节） |
| `density_code` | `String` | 16 种 Table 4 编码之一 |
| `ck_period_fs` / `ck_origin_fs` | `u64` (`fs`) | 初始 `tCK`（正数、`4` 的整数倍、`<= 20 ns`）及上升沿相位原点（默认 `0`） |
| `read_latency` / `write_latency` | `CkCycles` | 初始 `RL`（`4..=90`）与 `WL`（`4..=19`）；`Device` 要求 `Vendor` 证据 |
| `input_mode` / `startup` | 枚举 | `"Command"`（命令级与引脚级通用）；`"Preinitialized"` 或 `"Reset"` |
| `violation_policy` / `transfer_failure_policy` | 枚举 | `"StrictStop"` / `"RejectAndContinue"`，`"Stop"` / `"InvalidateBeatAndContinue"`（引脚会话仅接受 `StrictStop` + `Stop`） |
| `timings.{Rc, Ras, RcdRead, RcdWrite, RrdLong, RrdShort, Faw, Rp, Wr}` | `Fs` | `tRC`、`tRAS`、`tRCDRD`、`tRCDWR`、`tRRDL`、`tRRDS`、`tFAW`、`tRP`、`tWR` |
| `timings.{Rtp, WtrLong, WtrShort}` | `CkCycles` | 已量化 `tRTP`、`tWTRL`、`tWTRS` |
| `timings.{Ppd, CcdLong, CcdShort, CcdReadSid}` | `CkCycles` | `tPPD >= 2`、`tCCDL >= max(4, ceil(2.5 ns / tCK))`、`tCCDS >= 2`、`tCCDR` 位于 `tCCDS + 1 ..= tCCDS + 2` |
| `timings.Rtw` | `Fs` | 系统换向 `tRTW`（`System` 证据；配置 `pin_timing` 时校验满足 Table 93 note 18） |
| `ca_input.{setup, hold, pulse_width, periods[]}` | `Fs` | Table 92 各频点 `tIS`、`tIH`、`tCIPW`（`tIS + max(tIH, tCIPW - tIS) < tCK / 2`）；引脚会话必填 |
| `write_input.{wdqs2dq_i, lane_offsets, offsets_evidence}` | `Fs` / `i64` | Table 92 `tWDQS2DQ_I`（`150..=900 ps`）与 Table 39 逐线偏移（组内 `<= 10 ps`、整 `DWORD` `<= 40 ps`）；引脚写数据必填 |
| `pin_timing.{dqss_fs, dqss_evidence, read_output, read_output_min, read_output_max, read_lane_offsets, read_offsets_evidence}` | `i64` / `Fs` | `|tDQSS| <= min(200 ps, 0.2 tCK)`、`tWDQS2DQ_O` 位于 `0.5..=2.5 ns`（跨度 `<= 1.5 ns`）及 Table 38 逐线读偏移（组内 `<= 10 ps`、含 `RDQS` 整 `DWORD` `<= 30 ps`，且窗口在下一拍前结束） |

### 4.2 功能子系统配置节

| 配置节与字段 | JEDEC 参数与约束 |
|---|---|
| `auto_precharge.{wr_cycles, ras_cycles, rtp_cycles}` / `mr_support.{wr, ras, rtp}` | 初始 `MR3.WR`（`4..=63`）、`MR4.RAS`（`4..=63`）、`MR5.RTP`（`2..=15`）及可选厂商连续支持子区间 |
| `clock_epochs.{periods_fs, evidence, latency_ranges[]}` | 允许频点集合及逐频点 `{ period_fs, read_latency, write_latency, parity_latency?, ccdr?, evidence }`（初始 `RL`/`WL`/`PL` 须落入自身频点条目） |
| `refresh.{rfc_ab, rfc_pb, rrefd}` / `refresh_accounting.{interval, epoch_fs, temperature?}` | `tRFCab`、`tRFCpb`、`tRREFD` 时间项（`>= 8 ns`）；基准 `tREFI`（`epoch_fs == 0`，启用 `temperature` 时须被 4 整除） |
| `rfm.{self_refresh_reset?}` / `mrs.{mrd, mode_delay, read_to_mrs, write_to_mrs}` | `tRAASRF`（`Fs`）；`tMRD`、`tMOD`（兼作 `tMRSS`）、`tRDMRS`、`tWRMRS`（`Fs`） |
| `power_down.*` / `self_refresh.*` | 低功耗时间项（`tCPDED >= 7.5 ns`、`tXP >= 7.5 ns`、`tXS >= tRFCab + 10 ns`、`tXSMRS >= 15 ns`）、`read_tail_cycles`、`tRDSRE`、可选 `tXSMRSF` |
| `ca_parity.{report_delay, report_delay_cycles}` / `data_parity.{latency*, read_tail_cycles, report_delay, report_delay_cycles}` | `tPARAC` 与 `tPARDQ` 的模拟延迟（`Fs`）+ **必填**的 `nCK` 周期数（Table 93 notes 25/26，为 0 也必须显式写 `0`） |
| `ecs.*` / `device_identity.*` | `MR9 OP[6:4]`、`tECSC < tECS`、可选 `tECSint`、`ERRTH`；Table 120 `DEVICE_ID` 全字段与四档 RFM 阈值 |
| `wdqs_alignment.*` / `duty_cycle.*` | `tWDQS2PD` 与 `/2` 分频初值；`tDCMM`（`Device` 要求 `>= 1 µs`）、`fCKDCA` 上限周期（`<= 833,333 fs`）及可选时钟树与 7 档 `DCA` 曲线 |
| `wsp.*` / `mode_register_port.*` / `channel_id.*` / `extest.*` / `loopback.*` / `lane_repair.*` / `row_repair.*` / `channel_disable.*` / `wosc.*` / `direct_access.*` | Table 134 全部端口与测试/修复时序（`tCKTP`、`tWRSTL`、`tSWRST`、`tSR`/`tHR`、`tSF`/`tHF`、`tOVWSO`、`tUPDMRS`、`tOVCHN`/`tOZCHN`、`tOVEXT`、`tSEXT`/`tHEXT`、`tSMISR`/`tCMISR`、`tSLREP`/`tHLREP`、`tSREP`/`tHREP`、每 bank 修复资源数、`1Ch`/`1Dh` 通道分组与 `tSELF_*`、`tCHDIS`、振荡器周期、`DA` 证据） |

---

## 5. 商业 HBM3 / HBM3E 规格书适配步骤

`Config::validate` 默认拦截 `kind: Device` 以防将未经签核的参数误标为真实芯片验证。按以下步骤完成真实器件适配：

1. **梳理器件差异表**：逐章比对器件规格书与 JESD238B.01。对于 HBM3E，将其视为“JESD238B.01 基线 + 器件规格书显式扩展”（如更高数据速率、超出 `90`/`19` 时的扩展 `RL`/`WL` 编码、厂商自定义寄存器位），逐条记录规格书表号。
2. **核查时钟与几何可表示性**：按 2.1 节核查 `tCK` 的 `4 fs` 整除性，按 2.2 节选定 `density_code`。
3. **填写 `Device` Profile**：以最接近的 `profiles/synthetic-*.json` 为模板，将 `"kind"` 设为 `"Device"`，全部参数替换为带 `Vendor` / `System` / `Jedec` 证据的实测规格值，并完整填写 `clock_epochs.latency_ranges`、`mr_support`、`ca_input`、`write_input` 与 `pin_timing`（解锁门禁前可暂留 `"kind": "Synthetic"` 先行试跑）。
4. **裁决厂商相关开放项**：对照 [标准歧义裁决、模型契约与已知限制](standards-and-limits.md) 中的备选读法（如 `tINIT3` 早期指令集、`HBM_RESET` 对硬修复/锁定修复的作用、修复后偏斜分组等），按芯片规定同步调整代码与回归测试。
5. **核查硬编码 JEDEC 常数并解除 `Device` 门禁**：核对 `initialization_contract.rs` 中的 Table 7 `tINIT1..tINIT7` 与 `clock_monitor.rs` 中的 `EXIT_STABLE_CYCLES = 5` 是否需要按芯片收紧；确认无误后移除 [`crates/hbm3-model/src/config.rs`](../../crates/hbm3-model/src/config.rs) 末尾的 `ProfileKind::Device` 拦截，并更新 [`crates/hbm3-cli/src/main.rs`](../../crates/hbm3-cli/src/main.rs) 中 `validate-profile` 的 `device_timing_validated` 字段。
6. **校验与分级签核**：执行 `hbm3 validate-profile` 并运行命令级与引脚级回归场景，将“功能支持”“参数核对”与“器件场景验收”分项归档。
