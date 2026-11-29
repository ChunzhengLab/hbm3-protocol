English | [简体中文](zh-CN/protocol-reference.md)

# Protocol Model Reference

This document specifies the **JEDEC JESD238B.01 (HBM3)** and **IEEE Std 1500** behavioral contracts implemented by `hbm3-protocol`. All descriptions state the exact present-tense behavior of the simulator. Where JESD238B.01 contains internal contradictions, leaves timing/output choices open, or delegates behavior to vendor silicon, the adopted rulings and boundaries are cataloged in [Standards Rulings and Known Limits](standards-and-limits.md).

---

## 1. Device Topology, Address Geometry, and Array Storage

### 1.1 Hierarchy and Resource Ownership (§3.1–3.2, Tables 1, 3, 5, 6, Figure 2)

| Level | Scope & Hardware Resources | Modeled Ownership Rules |
|---|---|---|
| **Device (Stack)** | Up to 16 channels (`a = 0 .. p = 15`), shared power state, `RESET_n`, IEEE 1500 `WSP` bus, `DA` port, `CATTRIP`, `TEMP[1:0]`, `WOSC` | Channels run independent `CK` clocks with zero invented cross-channel AC timing; cross-channel coupling occurs solely through shared device facts |
| **Channel** | Differential `CK_t`/`CK_c`, row bus `R[9:0]`, column bus `C[7:0]`, `APAR`/`ARFU`, `AERR`, mode registers `MR0–15`, low-power state | Both pseudo-channels share one R/C command bus and mode-register set; `MRS`, `PDE`/`PDX`, and `SRE`/`SRX` check preconditions across both PCs |
| **Pseudo-Channel (`PC` / `DWORD`)** | `PC0` ↔ `DWORD0` (`DQ[31:0]`), `PC1` ↔ `DWORD1` (`DQ[63:32]`); independent `WDQS_t/c`, `RDQS_t/c`, `DBI[3:0]`, `ECC[1:0]`/`SEV[1:0]`, `DPAR`, `DERR`, `RD[1:0]` | `PC0` and `PC1` data bursts, strobes, and turnaround intervals operate independently and may overlap freely |
| **Stack ID (`SID`) & Bank Group** | 0, 1, or 2 `SID` bits (`1..4` logical dies); 16 banks (`BA[3:0]`) per `(PC, SID)` partitioned into 4 bank groups of 4 banks (Table 5) | Timing operators distinguish same-bank, same-group (`_L`), different-group (`_S`), and cross-`SID` (`tCCDR`, per-SID refresh barriers) |
| **Row, Column & Burst** | `RA[12:0]`–`RA[14:0]`; `CA[4:0]` selects 1 of 32 burst columns; fixed `BL8` × 32-bit DQ = 32 B per burst (1 KiB page per PC) | `BankKey { pc, sid, bank }` identifies a bank; beat indices `0..7` are temporal `UI` positions (`1 UI = tCK / 4`), not extra column address bits |

### 1.2 Embedded Table 4 Density Catalog

`spec-data/jesd238b01/act.json` embeds all 16 Table 4 density codes (`0000` through `1111`, 2 Gb to 32 Gb per channel across 4H/8H/12H/16H stacks) and all 30 Figure 17 / Table 30 `ACT` pin-slot mappings (`R0..R9 × {rise1, fall1, rise2}`). Address validation rejects out-of-range fields as well as Table 4 forbidden encodings (`RA[14:13] == 0b11` on 6 Gb/12 Gb/18 Gb/24 Gb 24-Gb-die configurations, and `SID == 3` on 12-high stacks).

### 1.3 Sparse BL8 and Metadata Storage

`SparseMemory` allocates storage lazily on write, keyed by `(channel, pc, sid, bank, row, column)`. Each BL8 burst holds 8 `Beat`s; each `Beat` stores `value: u32`, `known_mask: u32`, and 2-bit user `Metadata` (`value: u8`, `known_mask: u8`). Unwritten locations read back with `known_mask = 0` (`Logic::X` on pins), never implicit zeros. Functional resets (`RESET_n` or `HBM_RESET`), entering ECC Engine Test Mode, non-self-refresh `DWORD` loopback, and Table 133 Group 3 destructive wrapper instructions invalidate array certainty with typed `UnknownCause` provenance.

---

## 2. Command Bus, Multi-Edge Assembly, and Core Timing

### 2.1 Multi-Edge Command Assembly and Timing Reference Points (§6.3.2–6.3.3, Tables 30–32, Figure 18)

`R[9:0]` and `C[7:0]` decode concurrently without a channel-wide busy flag:

| Command | Bus & Slot Span | Protocol Timing Reference |
|---|---|---|
| `ACT` | `R` bus: 3 edges (`rise1`, `fall1`, `rise2`) | Bank activates at `actual_activation = rise2`. Per Figure 18 note 4, `tXP`/`tXS` check against `rise1`, whereas `tRCDRD`/`tRCDWR`/`tRAS`/`tRC`/`tRRDL`/`tRRDS`/`tFAW`/`tRFC`/`tMOD` reference `rise2` |
| `READ` / `WRITE` / `RDA` / `WRA` | `C` bus: 2 edges (`rise`, `fall`) | Decodes at `fall`, but `RL`/`WL` and all column intervals (`tCCDL`/`tCCDS`/`tCCDR`, `tRTW`, `tWTRL`/`tWTRS`, `tRTP`) remain anchored to `start_rise` |
| `PREpb` / `PREab` | `R` bus: 1 edge (`rise` or `fall`) | Anchored to that sampling edge; checked against the full Table 32 row-command adjacency matrix (`ACT` paired on `rise2`, no same-PC `PRE` on the falling edge after `PREab`, no `PRE` on any PC immediately after `PDX`/`SRX`) |
| `REFab` / `REFpb` / `RFMab` / `RFMpb` | `R` bus: 1 rising edge | Anchored to that rising edge (`RNOP` required on `fall` where mandated by Table 32) |
| `MRS` | `C` bus: 2 edges (`rise`, `fall`) with `RNOP` on `R` | Anchored to `start_rise`; requires all banks idle across both PCs at `start_rise` |
| `PDE` / `SRE` | `R` bus: 2 edges (`rise`, `fall`) with `CNOP` on `C` | Preconditions evaluated at `rise` (`PowerEntryCheck`); power state transitions at `fall` |
| `PDX` / `SRX` | `R` bus: 1 rising edge (`RNOP` with `R0 = H` + `CNOP`) | Anchored to that rising edge |

### 2.2 Precharge, Write Recovery, and Auto-Precharge (§6.3.2.3–6.3.2.4, §6.3.3.3.3, Table 33)

- **Explicit `PREpb` / `PREab`**: Permitted to idle, active, or already-precharging banks. Issuing `PRE` to a precharging bank updates its completion deadline to the newer `PRE + tRP` without shortening any concurrent auto-precharge barrier (`max(explicit_pre + tRP, ap_done)` per Table 33 note 8).
- **Write recovery reference**: For a `WRITE` starting at rising edge `T` with clock period `C` and write latency `WL`, the logical data burst spans `[T + WL·C, T + (WL + 2)·C)` (8 beats spaced by `C / 4`). Write recovery begins at `E = T + (WL + 2)·C`—not at the 8th beat sample `T + (WL + 1.75)·C` (Figure 44).
- **Falling-edge explicit `PRE` rounding**: Explicit `PRE` on a `CK` falling edge checks `0.5 × ceil(2 · tXX / C) × C` (i.e., the first valid half-cycle edge at or after the analog `tWR`/`tRTP` bound, §6.3.2.4).
- **Auto-Precharge (`RDA` / `WRA`)**: Internal `AP` always begins on a `CK` rising edge using programmed mode-register cycle counts (`MR3.WR`, `MR4.RAS`, `MR5.RTP`, distinct from AC `tWR`/`tRAS`/`tRTP`):
  - `RDA` `AP` start: `max(A + MR4.RAS · C, T + MR5.RTP · C)`
  - `WRA` `AP` start: `max(A + MR4.RAS · C, T + (WL + 2 + MR3.WR) · C)`
  - Bank becomes `Idle` at `AP_start + tRP`.
- **`WRITE → RDA` composition (Table 33)**: Accepting `RDA` requires both the explicit Table 33 interval (`WL + 2 + max(ceil(tWR / C) - tRTP, tWTR)`) and `AP_start >= prior_WRITE.RowCloseReady`. The simulator never silently delays `AP` to mask an illegal early `RDA`.

---

## 3. Cold-Boot Initialization, Resets, and Mode Registers

### 3.1 Cold-Boot State Machine (§4.1, Table 7, Figures 6–7)

With `startup: Reset`, `Lifecycle` enforces the full JESD238B.01 §4.1 sequence:

1. `PowerStable`: Explicit digital declaration that Table 8 supply rails are stable while `RESET_n == LOW` and `WRST_n == LOW`. Prior to `PowerStable`, mission inputs are ignored (`Unpowered`) and `WSP` records raw pin levels without generating clock/reset events.
2. `ResetHeld`: Cold-boot `RESET_n` must stay `LOW` for `tINIT1 >= 200 µs` (`tPW_RESET >= 1 µs` on functional reset); `CK_t = LOW / CK_c = HIGH` must remain static for `tINIT2 >= 10 ns` immediately before `RESET_n` deassertion (any toggle revokes static evidence).
   - **Figure 7 disable branch**: Deasserting `RESET_n` while both `CK_t` and `CK_c` are `Hi-Z` (`Z`) is accepted as `ClockFloating` exclusively for channels destined for `CHANNEL_DISABLE`; subsequent `PDE`/`CNOP` or `CK` start on that release is rejected (`NeedsAction`) until re-initialized with static `CK`.
3. `PrechargedPowerDown`: After `RESET_n` rises, `R`/`C` must hold `PDE`/`CNOP` for `tINIT7 >= 2 tCK` before `CK` starts; `CK` must run continuously for `tINIT4 >= 10 tCK` and total post-release elapsed time must reach `tINIT3 >= 4 ms` before `PDX` (`RNOP`/`CNOP` with both PCs' `WDQS` static `LOW`/`HIGH`).
4. `AwaitMrs → Ready`: At least `tINIT5 = 200 ns` must elapse after initial `PDX` before CA `MRS`. Physical initialization completes once all supported mode registers (`MR0–9`, `11`, `14`, `15`) are explicitly programmed—either individually via CA `MRS` or atomically via `MODE_REGISTER_DUMP_SET` (`10h`)—and the final `tMOD` or `tUPDMRS` elapses. (`startup: Preinitialized` skips cold boot using profile-supplied initial values.)

### 3.2 Functional Reset (`RESET_n` and `HBM_RESET`, §4.3, §13.5.3, Tables 111–112)

Internal mission reset is the logical OR of external `RESET_n == LOW` and IEEE 1500 `HBM_RESET` (`05h`, 1-bit latched WDR requiring `tRES >= 1 µs`). Asserting internal reset:
- Preempts same-timestamp completions and READ outputs (`Region::AsyncReset`), cancels all pending column plans, receivers, strobes, and scheduled mission events without revival, and invalidates array certainty;
- Schedules `RDQS`, `DERR`, and `AERR` to return from `X` to default `LOW` at `tINIT6 = 100 ns`;
- Preserves IEEE 1500 `WSP` shift/update state unless `WRST_n` is asserted (`RESET_n` does not implicitly reset `WSP`);
- Requires full §4.3 re-initialization after the last active reset source clears.

### 3.3 Mode Registers (`MR0–15`, Tables 10–27)

- **Supported registers**: `MR0` (DBI, TCSR bit storage, RPAR/WPAR, CAPAR, TM rejected), `MR1` (WL, driver nominal, PL), `MR2` (RL), `MR3` (WR), `MR4` (RAS), `MR5` (RTP), `MR6` (driver strength), `MR7` (DWORD loopback modes, `OP7` force `CATTRIP`), `MR8` (`OP0` DA lockout on channels `a`/`e`, `OP1` DCM, `OP2` ECS log auto-reset, `OP3` WDQS-CK training, `OP[5:4]` ARFM level), `MR9` (`OP0` MD, `OP1` SEVR, `OP[3:2]` ECC Engine Test Mode, `OP[6:4]` Auto ECS modes, `OP7` self-clearing ECS error log reset), `MR11` (per-PC DCA codes), `MR13` (all RFU: CA `MRS` accepts `0x00` as no-op and rejects non-zero as `ReservedEncoding`; `10h` WDR treats `MR13` as Don't Care and dumps `X`), `MR14`/`MR15` (64-step CA/DQ `VREF` codes stored digitally; RFU bits must be `0`).
- **Vendor registers**: `MR10` and `MR12` are rejected on CA `MRS` and accept only `0`/`X` padding on `10h` WDR updates.
- **Speed-bin applicability**: When `clock_epochs.latency_ranges` is declared, `RL`, `WL`, `PL`, and `tCCDR` are checked against the active `tCK` both on `MRS` writes (checking only the register being written so multi-MR transitions can step sequentially) and on column accesses. `mr_support` optionally restricts `MR3.WR`, `MR4.RAS`, and `MR5.RTP` to contiguous vendor-supported sub-ranges.

---

## 4. Physical Data Path, Strobe Trains, and Turnaround

### 4.1 CA Input Window (§8, Table 92)

Profile `ca_input` declares per-period `tIS` (`setup`), `tIH` (`hold`), and `tCIPW` (`pulse_width`), subject to `tIS + max(tIH, tCIPW - tIS) < tCK / 2`. Every sampled `R[9:0]`, `C[7:0]`, `APAR`, and `ARFU` bit confirms at `edge + max(tIH, tCIPW - tIS)`:
- A transition inside `(edge - tIS, edge + tIH)` records a setup/hold fault and resolves the sampled bit to `X`.
- A sampled level shorter than `tCIPW` records a `PulseWidth` fault; in mission mode, narrow known pulses between sampling edges are also reported as input violations (in low-power modes only `R0` remains monitored).

### 4.2 WRITE Unmatched Path and Table 39 De-Skew (§6.3.3.3, Table 39, Table 92, Figure 86)

Profile `write_input` is mandatory for pin-level `WRITE` data:
- `wdqs2dq_i` specifies nominal internal `tWDQS2DQ_I` (`150..=900 ps`), and `lane_offsets` specifies signed per-lane latch offsets within each `DWORD` (`DQ0..31`, `DBI0..3`, `ECC0..1`, `DPAR`) such that spread within each of the 6 Table 39 de-skew groups is `<= tDQ2DQtra_I (10 ps)`, spread across the entire `DWORD` is `<= tDQ2DQter_I (40 ps)`, and every lane's total latch delay remains inside `150..=900 ps`.
- For beat `k` with `WDQS` edge at `E_k`, lane `l` latches at `L = E_k + tWDQS2DQ_I + offset(l)` (which may fall after subsequent `WDQS` edges when `tWDQS2DQ_I > 1 UI`, tracked by beat identity).
- `tDIVW = 0.30 UI` splits symmetrically around `L` (`setup = ceil(tDIVW / 2)`, `hold = tDIVW - setup`), and `tDIPW = 0.55 UI` enforces minimum pulse width; the beat confirms at `max_l(L + max(hold, tDIPW - setup))`. A lane aperture fault marks only that lane (or byte for `DBI`) unknown while failing the beat obligation and propagating failure to `DataEnd`, write recovery, and dependent `AP`.
- `WRITE` requires a continuous `16 + 4·PL` `WDQS` edge train (2-pulse preamble, 8 data edges, `4·PL` parity edges, 2-pulse postamble).

### 4.3 READ Output Windows and Table 38 De-Skew (§6.3.3.2, Table 38, Tables 92–93, Figure 31)

- **Strobe train and offsets**: Controller drives `20 + 4·PL` `WDQS` edges starting at `T + (RL - 2)·tCK + tDQSS` (`|tDQSS| <= min(200 ps, 0.2 tCK)`). Device returns `16 + 4·PL` `RDQS` edges delayed by `tWDQS2DQ_O` (`0.5..=2.5 ns`, `max - min <= 1.5 ns`). Missing `WDQS` edges fail at their deadlines without fabricating output beats.
- **Pre-drive and release**: Odd bytes pre-drive at the 4th `WDQS` edge `+ tWDQS2DQ_O`, even bytes and `DPAR` pre-drive at the 6th `WDQS` edge `+ tWDQS2DQ_O`, and outputs release to `Hi-Z` at the 16th `WDQS` edge `+ tWDQS2DQ_O` (shifted by `PL·tCK` for `DPAR`).
- **Per-lane valid window**: Under nominal `WDQS` (`1 UI` half-periods), `tQH(min) = ceil(0.84 UI)` and `tQW(min) = ceil(0.77 UI)`. With per-lane Table 38 offset `δ` (`<= 10 ps` intra-group, `<= 30 ps` across `DWORD` including `RDQS` at `0`), lane `l` drives valid data over `[RDQS_edge + δ, RDQS_edge + max(tQH(min), δ + tQW(min)))` and `Logic::X` between beats.

### 4.4 Seamless `BurstTrain` and Occupancy-Derived Turnaround (Table 93 note 18)

- Back-to-back same-direction transfers on the same PC merge into a shared `BurstTrain` without double-counting shared preamble/postamble `WDQS` edges.
- Each column command claims directional physical occupancy on its PC: `READ` claims device drive `[tLZ(min), tHZ(max))` (`4th_edge + tWDQS2DQ_O(min) - tQH(min)` through `16th_edge + tWDQS2DQ_O(max) + 20 ps`), and `WRITE` claims host drive over its receive aperture (`first_latch - setup` through `last_latch + hold`), plus `PL`-shifted `DPAR` spans. Opposite-direction overlap on the same PC is rejected alongside the profile's `System tRTW` lower bound; raising `RL` or lowering `WL` via `MRS` dynamically tightens turnaround. On pins, a `WRITE` strobe train may legally begin during a prior `READ`'s `tWDQS2DQ_O` output tail once all `WDQS` edges owed to the `READ` have completed.

---

## 5. Refresh, RFM/ARFM, and Thermal Coupling

### 5.1 `REFab`, `REFpb`, and Table 34 Mixed Rounds (§6.3.2.5–6.3.2.6, Figures 26–27)

- **`REFab`**: Requires all banks idle in the target PC; blocks that PC for `tRFCab` while leaving the other PC unrestricted and allowing `PDE`.
- **`REFpb`**: Requires the target bank idle; enforces `tRFCpb` to same-bank `ACT`, `tRREFD = max(3 tCK, 8 ns)` (both the `>= 8 ns` time term and 3 actual `CK` edges) to other-bank `ACT`/`REFpb`, and `tRRD` from prior `ACT`.
- **Per-`(PC, SID)` 16-bank round**: Each bank in an `SID` may receive `REFpb` at most once per round in any order; after the 16th bank, a per-`(PC, SID)` `tRFCpb` round barrier blocks the next round's `REFpb`/`RFM` on that `SID` while allowing other `SID`s after `tRREFD`. Mixing `REFab` and `REFpb` follows Table 34: `REFab` clears the partial bank set on its PC and increments each `SID`'s relative refresh counter; `SRE` clears the bank set and marks the counter unknown across self-refresh.

### 5.2 Refresh Debt Accounting and Maximum Open Durations (Table 93, Table 44)

- **Long-term refresh debt (`refresh_accounting`)**: Tracks per-bank cumulative required vs. delivered refreshes from epoch 0, enforcing `<= 8` postponed `tREFI` intervals, `<= 9 × tREFI` maximum service gap, and `<= 9` refreshes within any `tREFI` window. Self-refresh freezes debt phase and shifts deadlines by the paused duration without forgiving prior debt.
- **`tRAS(max)` and `tPD(max)`**: Autonomous `9 × effective_tREFI` upper-bound timers from `ACT` (`rise2`) to precharge start (per bank) and from `PDE` to `PDX` (per channel), reporting `ExternalObligationFailed` (`DurationLimitExceeded`) if exceeded.
- **Thermal coupling (`TEMP[1:0]` and `CATTRIP`, §6.6)**: External thermal evidence sets Table 44 refresh bands (`00` = `1×`, `01` = `0.5×`, `11` = `0.25×` `tREFI`, phase-conserving across band changes). `CATTRIP` outputs the logical OR of a sticky over-temperature sensor latch (cleared only by power-off) and every channel's `MR7 OP7` force bit, held at its pre-reset value during functional reset until `tINIT3` expires.

### 5.3 Refresh Management (`RFM` / `ARFM`, §6.3.2.7–6.3.2.8, Tables 35–37)

Each bank maintains a Rolling Accumulated `ACT` (`RAA`) counter incremented by `ACT`, decremented by `RAADEC` on `REF` and by `RAAIMT` on `RFMab`/`RFMpb` (clamped at `0`), and blocked from further `ACT` upon reaching `RAAMMT`. `RFM` counts toward `tFAW` (`RFMpb`) and obeys the `REFpb` round barrier, but neither services periodic refresh debt nor advances the refresh counter. `MR8 OP[5:4]` selects Default/A/B/C `ARFM` thresholds from `DEVICE_ID` (requiring all banks at `RAA == 0` to switch levels); self-refresh lasting `>= tRAASRF` clears `RAA`. In `Stack`/`PinStack`, mismatched `ARFM` levels across channels emit a non-blocking `DeviceCoupling` diagnostic when `ACT` or `RFM` executes.

---

## 6. Low-Power Modes and Clock Epochs

### 6.1 Power-Down and Self-Refresh (§6.3.4, Tables 40–41, 93, Figures 48, 56)

- **`PDE` / `PDX`**: Requires no active `READ`/`WRITE` data or parity bursts (`tRDPDE`, `tWRPDE`, `tWRAPDE`), while permitting ongoing `ACT`, `PRE`, `AP`, and `REF` bank recovery. Enforces `PDE`/`CNOP` hold over `tCPDED = max(10 tCK, time_term)`, minimum stay `tPD = max(tCPDED + 6 tCK, stay_term)`, and exit recovery `tXP = max(10 tCK, exit_term)`.
- **`SRE` / `SRX`**: Requires all banks precharged across both PCs, `tRDSRE`, and `tMOD`. Enforces `tCKSR = max(tCPDED + 6 tCK, stay_term)`, `tXS = max(10 tCK, tRFCab + 10 ns)` for non-`MRS` commands, `tXSMRS = max(10 tCK, 15 ns)` for `MRS` without frequency change, and `tXSMRSF` after a frequency change (`Indeterminate` if undeclared).

### 6.2 Clock Stop, Arbitrary-Phase Restart, and Frequency Change (§6.3.4.2, §6.5)

- **Clock stop**: Permitted only in low-power states after `tCKPDE` / `tCKSRE = ceil(tCPDED / entry_tCK) + 1` complete `CK` cycles from the entry rising edge. Power-down requires stopping with `CK_t = LOW / CK_c = HIGH`; self-refresh treats `CK` as Don't Care.
- **Restart and frequency change**: `CK` may restart at any phase, or change period in self-refresh to any period declared in `clock_epochs.periods_fs`. `PDX`/`SRX` requires `tCKPDX`/`tCKSRX = 5` consecutive valid cycles of the new epoch beforehand, and resets both PCs' `WDQS` `/2` alignment dividers to `divider_initial`. Any frequency change outside self-refresh aborts with `ClockFaultKind::FrequencyChange`.
- **Cross-epoch bindings**: Accepted operations retain their `Issued` `ModeSnapshot`. Across clock stops and frequency changes, `Unit::Fs` intervals track physical elapsed time while `Unit::CkCycles` intervals (`tPPD`, `tCCDL`, `tCCDS`, `tCCDR`) count actual same-phase `CK` edges (`ClockEdges`). If a legal PD clock stop truncates an unstarted `MR4.RAS`-dominated `AP`, bank availability remains `Indeterminate` until `restart + MR4.RAS × new_tCK + tRP`.

---

## 7. DBI, Parity, Metadata, On-Die ECC, and Auto ECS

### 7.1 DBI and User Metadata (§6.2, §6.9.2, Tables 21, 43)

- **Write DBI (`MR0 OP1`) / Read DBIac (`MR0 OP0`)**: Per-byte inversion when `> 4` bits (or `== 4` with prior `DBI == 1` on Read DBIac) toggle relative to the previous UI. Read DBIac state resets to `LOW` on both PCs upon `RESET_n`/`HBM_RESET`, `MRS`, and `SRX`, and per-PC on `WRITE → READ` turnaround.
- **User Metadata (`MR9 OP0 MD`)**: Carries 2 bits/UI on `ECC[1:0]` per PC without DBI inversion; participates in `DPAR` iff `MD == 1`. Writing with `MD == 0` invalidates stored metadata certainty; disabling `MD` on read preserves stored metadata.

### 7.2 Data Parity and CA Parity (§6.4.1–6.4.2, Tables 42–43, Figures 57–65)

- **Data parity (`DPAR`, `MR0 OP4 RPAR` / `OP5 WPAR`, `MR1 OP[7:5] PL = 0..4`)**: Even parity per `DWORD` per UI across `DQ[31:0]`, `DBI[3:0]` (when enabled), and `ECC[1:0]` (when `MD == 1`). `DPAR` uses separate obligations delayed by `PL·tCK` so `PL > 0` extends `tRDPDE`/`tRDMRS`/`tWRMRS` without delaying `PRE`/`AP` write recovery. Write mismatches emit `DataParity` diagnostics without blocking array writes and assert `DERR` for `1 tCK` per 4-UI group (merging adjacent error groups) after `tPARDQ = report_delay_cycles × write_tCK + report_delay`.
- **CA parity (`CAPAR`, `MR0 OP6`)**: Even parity computed independently on each `CK` rising and falling edge across `R[9:0] + C[7:0] + ARFU + APAR`. Errors never block command execution (`DiagnosticKind::CaParity`); when enabled, any cycle error drives `AERR` `HIGH` for `1 tCK` after `tPARAC = report_delay_cycles × cycle_tCK + report_delay` (adjacent cycles stay `HIGH`). Transitions follow Figure 57 (`enable_next_cycle_disable_at_tMOD`), and clearing `MR0 OP6` (via `MRS` or `10h` WDR) is forbidden within `tPARAC` of a prior access command. Per Tables 30/31 note 2, `APAR` and `ARFU` must carry valid logic levels (`0`/`1`) on every active mission CA edge even when `CAPAR` is disabled or unconfigured;Low-power entry suspends `AERR` after the entry cycle while still requiring valid parity across `tCPDED`.

### 7.3 On-Die ECC, Engine Test Mode, and Auto ECS (§6.9.4–6.9.6, §13.5.19, Tables 55–62, 129)

- **On-Die ECC READ (`on_die_ecc`, `MR9 OP1 SEVR`)**: Consumes external `ecc_reads` (`NE`, `CEs`, `CEm`, `UE` with optional corrected/vendor payload, arriving at or before the first READ UI). `SEV[1:0]` drives `LOW` on UI 0..3 and Table 59 codes on UI 4..7 (`CEs` gated by `ERRCNT > ERRTH` per Table 60). `SEV` bypasses DBI and `DPAR`.
- **ECC Engine Test Mode (`ecc_engine_test`, `MR9 OP[3:2]`, Figure 77)**: Requires `SEVR = 1`, invalidates array certainty on entry, pauses refresh accounting without granting credit, and restricts mission traffic to paired same-address `WRITE → READ` without `ACT` or `AP`. Zero-bit and single-bit errors on fully known `CW0` (all-0) / `CW1` (all-1) vectors deterministically derive `NE`/`CEs` (`CEs`/`CEm` return clean `CW0`/`CW1` ignoring `ERRTH`); multi-bit symbol classification and `UE` return data require vendor outcomes or remain unknown.
- **Auto ECS (`ecs`, `MR9 OP[6:4]`, `18h ECS_ERROR_LOG`)**: Consumes `ecs_cycles` bound to committed `REFab` or `SRE` `BackgroundFact`s within `tECSC` (`REFpb`/`RFM` cannot host ECS). `CEs` writes back (`CEm` writes back iff `ECSCEM == 1`); per-`(PC, SID)` `current`/`previous` `ERRCNT` windows roll over every `tECS`; the per-`(PC, SID)` error log updates by strict Table 57 priority (`UE > CEm > CEs > NE`, latest tie-breaks) and reads out LSB-first via 216-bit WDR `18h` (`MR8 OP2` clears valid captured entries without mutating the shifted copy; `MR9 OP7` clears logs and unlocks mode changes without zeroing `ERRCNT`). Fixed `tECS` scan checkpoints assess logical Table 4 address coverage and `tECSint` average `REFab` supply (`ceil(external_refab_time / tECSint)`).

---

## 8. Link Training and Clock Quality

### 8.1 WDQS-to-CK Alignment Training (§6.1.1, Table 28, Figures 8, 11)

Enabled via `MR8 OP3` (`tMOD` entry/exit), restricting commands to `REFab`/`REFpb`/`RFMab`/`RFMpb`, `RNOP`/`CNOP`, and the exiting `MRS`. Rising `WDQS` edges toggle a per-PC `/2` divider initialized to `wdqs_alignment.divider_initial` (and reset to `divider_initial` on every `PDX`/`SRX`); rising `CK` edges sample the divider and drive `DERR` after `tWDQS2PD` (exact `WDQS`/`CK` coincidence outputs `X`). Exiting `MRS` checks at its **first rising edge** that each PC observed `>= 8` and an even number of `WDQS` pulses and holds `WDQS` static `LOW`.

### 8.2 Duty Cycle Monitor and Adjuster (`DCM` / `DCA`, §6.11, Tables 23, 64–65)

Requires `tCK <= duty_cycle.max_ck_period` (`fCKDCA >= 1200 MHz` on device profiles; slower clocks permit only `MR11 = 0` and forbid `DCM`). `MR11` programs independent 4-bit signed `DCA` steps per PC (`0000 = 0`, `0001..0111 = -1..-7`, `1001..1111 = +1..+7`, `1000` reserved), validated against Table 64 step (`2..=5 ps`) and endpoint (`15..=35 ps`) bounds. Enabling `MR8 OP1` (via `MRS` or `10h` WDR) starts a `tDCMM` measurement window requiring continuous even-pulse `WDQS` on both PCs, latching `< 50% -> LOW` / `>= 50% -> HIGH` onto `DERR` from the profile's `clock_tree` delays and `DCA` curve (`X` if tree/curve is undeclared).

---

## 9. IEEE 1500 Wrapper Serial Port (WSP), Test, Repair, and DA

### 9.1 Physical WSP Timing, Channel Selection, and Table 133 Classes (§13.2–13.4, Tables 106–108, 133–134)

- **Physical port**: Samples `WRCK`, `WRST_n`, `WSI`, `SelectWIR`, `CaptureWR`, `ShiftWR`, and `UpdateWR` against profile `wsp` bounds (`tCKTP >= 20 ns`, high/low pulses `>= 0.45 tCKTP`, `tWRSTL >= 100 ns`, `tWINIT1 = 3` actual `WRCK` rising edges after `WRST_n` release, `tSWRST`, `tSR`/`tHR`, `tSF`/`tHF`, `tOVWSO`). `CaptureWR`/`ShiftWR` act on `WRCK` rising edges; `UpdateWR` acts on falling edges; `SelectWIR` may toggle only while all three controls are inactive; `WSO` shifts LSB-first from the head of the shift stage.
- **13-bit WIR (`WIR[7:0]` opcode, `WIR[12:8]` channel select)**: Supports single-channel `00h..0Fh` (`a..p`), 8-channel groups `1Ch`/`1Dh` (`SELF_REP`/`SELF_REP_RESULTS` only), and broadcast `1Fh` where permitted by Table 108; RFU opcodes (`03h`, `04h`, `0Ch`, `1Ch..3Fh`) update to `BYPASS` per Table 108 note 1. Prior to `tINIT3` after reset release, only `BYPASS` (and `HBM_RESET` while `HBM_RESET` itself is latched) is accepted; earlier instructions return `Unsupported`.
- **Table 133 destructive classes**: Group 1 instructions read status non-destructively; Group 2 (`SOFT_LANE_REPAIR`, `SOFT_REPAIR`, `MODE_REGISTER_DUMP_SET`) preserve array data under documented constraints; Group 3 (`EXTEST_RX`/`TX`, `MBIST`, `HARD_REPAIR`, `CHANNEL_ID`, `HARD_LANE_REPAIR`, `CHANNEL_DISABLE`, `SELF_REP`) cancel pending mission work, drive mission outputs undefined (`X`), invalidate array certainty (where applicable), and require functional reset before mission commands resume. `HARD_LANE_REPAIR`, `HARD_REPAIR`, and `SELF_REP` additionally impose Table 133 note 4 stack-wide normal-operation lockout until external `RESET_n`.

### 9.2 WSP Instructions and DA Port Summary

| Instruction (Opcode) | WDR & Modeled Behavior |
|---|---|
| `BYPASS` (`00h`) | 1-bit WBY pass-through; default upon `WRST_n` and RFU opcode updates |
| `EXTEST_RX` / `EXTEST_TX` (`01h` / `02h`) | 122-bit physical-bump WBR (Table 110 order, bypassing lane-repair muxes; channels `n`/`o` map `TEMP[1:0]` / `CATTRIP` on top bits); entry window is post-`tINIT3` before first `CK` edge; `CK`/`WDQS` act as scan data. `RX` floats device drivers and samples bumps at `CaptureWR` with optional `(tSEXT, tHEXT)` aperture (`X` if undeclared). `TX` requires all host WBR drivers `Hi-Z` from `UpdateWIR` throughout `TX` (contention is a host error) and queues shift outputs across `tOVEXT` (all bumps `X` while any shift is settling) |
| `HBM_RESET` (`05h`) | 1-bit R/W latch ORed with `RESET_n`; enforces `tRES >= 1 µs` |
| `MBIST` (`06h`) | Instruction shell: WDR hookup, Group 3 destructive cancellation/invalidation, terminated only by `WRST_n`; vendor engine/bits read `X` |
| `SOFT_REPAIR` / `HARD_REPAIR` / `HS_REP_CAP` (`07h` / `08h` / `19h`) | Single-channel 26-bit repair WDR (`START`, `ROW`, `BANK`, `SID`, `PC`, `UNDO`, `LOCK`) and Gray-coded 2-bit/bank `HS_REP_CAP` (`00`=0, `01`=1, `11`=`>=2`), requiring prior `19h` `CaptureWR` since reset and bank/stack idle on load. Soft repairs remap `PPR_RA` row groups (`HBM_RESET` clears unlocked; `RESET_n`/power-off clears all). Hard repairs burn fuses at `tHREP`, survive power-off, and require external `RESET_n`. Asynchronous `WRST_n` during `tSREP`/`tHREP` resets the port, reports `RepairInterrupted`, and marks the row group / bank fuse state unknown (resolvable for cut hard fuses via vendor `FuseOutcome`) |
| `DWORD_MISR` / `AWORD_MISR` / `AWORD_MISR_CONFIG` / `READ_LFSR_COMPARE_STICKY` (`09h` / `0Ah` / `0Dh` / `11h`) | Figure 68 Galois LFSR/MISR: 38-bit `AWORD` (`x^38+x^6+x^5+x+1`) and 8×40-bit `DWORD` (`x^40+x^38+x^21+x^19+1`), plus 99-bit sticky register, operating on post-lane-repair logical signals (`tSMISR`/`tCMISR` enforced). `AWORD` runs in precharged PD/SR with `CK` stopped + `R0 = LOW` at enable/disable `UpdateWR`, keeping `CA parity` active when `MR0 OP6 = 1`. `DWORD` (`MR7 OP0 = 1`) keeps buffers active in PD/SR, exempts `READ` from `tCCDR` (Table 93 note 17), samples/drives raw `DQ`/`DBI`/`ECC`/`SEV` without DBI coding, checks write parity in Register/MISR/Compare modes, and copies logical `DQ2` (`DQ34` on `PC1`) onto `DPAR` (`PL = 0`) on LFSR/Register reads |
| `CHANNEL_ID` (`0Bh`) | 1-bit WDR driving bidirectional `DWORD` bumps (`DQ`, `DBI`, `RD[3:0]`, `ECC`/`SEV`, `DPAR`) `HIGH` at `tOVCHN` and returning to default at `tOZCHN` while keeping `RDQS`/`DERR` default |
| `DEVICE_ID` (`0Eh`) | Read-only Table 120 WDR; `CHANNEL_AVAILABLE[23:8]` reflects stack topology |
| `TEMPERATURE` / `CHANNEL_TEMPERATURE` (`0Fh` / `15h`) | Non-destructive 9-bit global and 36-bit per-SID (`4 × 9`-bit) sensor readouts (`VALID=0, TEMP=0` on unsupported SIDs) |
| `MODE_REGISTER_DUMP_SET` (`10h`) | 128-bit WDR (`bit 8n + b = MRn OPb`); `CaptureWR` enforces `tMRSS = tMOD` from prior CA `MRS`; `UpdateWR` atomically commits supported MRs (rejecting partial/unsupported modes and updates straddling an in-flight CA command decode) and enforces `tUPDMRS` before mission commands |
| `SOFT_LANE_REPAIR` / `HARD_LANE_REPAIR` (`12h` / `13h`) | Single-channel 40-bit WDR during post-`tINIT3` initialization; chain-shifts `AWORD_RA` (`R1,R2,R3,R0,R4..R9 -> RA`), `AWORD_CA` (`C0..C7,APAR,ARFU -> RA`), and each byte (`ECC/SEV,DQ×8,DBI -> RD`); `RD0`/`RD2` pre-drive 1 `RDQS` pulse early with even bytes and `RD1`/`RD3` 2 pulses early with odd bytes (§6.7.2). Soft updates shadow at `tSLREP`; hard writes one fuse per `UpdateWR` at `tHLREP` (loaded into shadow on `RESET_n`, retained across power-off). `WRST_n` during `tSLREP`/`tHLREP` leaves `routing_unknown` / persistent `hard_unknown` (resolvable via vendor `FuseOutcome`) |
| `CHANNEL_DISABLE` (`14h`) | 1-bit WDR valid post-`tINIT3` before first `CK` edge (`1Fh` requires `all_channels` capability and only `BYPASS`/`DEVICE_ID`/`1Fh` since reset). Turns buffers `Hi-Z` at `UpdateWR + tCHDIS` (or `UpdateWR` if undeclared), holds `WSO = LOW`, ignores `EXTEST`/`CHANNEL_ID`, and re-enables only when both `RESET_n` and `WRST_n` are simultaneously `LOW` |
| `WOSC_RUN` / `WOSC_COUNT` (`16h` / `17h`) | Global 1-bit start/stop and 25-bit (`VALID` + 24-bit `COUNT`) oscillator counter; invalidated by `2^24` overflow, `RESET_n`, or `HBM_RESET` while running; unaffected by `WRST_n` |
| `ECS_ERROR_LOG` (`18h`) | 216-bit read-only Table 129 WDR with optional `MR8 OP2` auto-clear on capture |
| `SELF_REP` / `SELF_REP_RESULTS` (`1Ah` / `1Bh`) | 8-channel (`1Ch`/`1Dh`) self-repair shell (`SR_PROGRESS` `00` -> `X` -> `11` at Table 67 maxima; `01b` cancelable with `tSELF_CANCEL`). Under shared repair resources, optional vendor `SelfRepairOutcome` evidence is validated against all 6 rows of Table 68 (`SHARED_OVERRIDE` reserve-1 vs. exhaust rules) to update `HS_REP_CAP` and `SELF_REP_RESULTS` (`00`/`01`/`10`/`11`) |
| **Direct Access (`DA` Port, §13.1)** | `MR8 OP0` programmable on channels `a`/`e` locks out `DA` until power-off. In `PinStack`, `DA0 = HIGH` (when unlocked and past `tINIT1`; `Z` pulls down `LOW`, `X` rejected) ignores IEEE 1500 inputs, drives `WSO = X` on available channels (`LOW` on unavailable) and `TEMP`/`CATTRIP = X`, rejects non-`Z` `DA[39:1]` as vendor-specific `Unsupported`, and locks all channels until post-exit `RESET_n == LOW` |
