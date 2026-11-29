English | [简体中文](zh-CN/standards-and-limits.md)

# Standards Rulings and Known Limits

Where **JEDEC JESD238B.01** contains internal discrepancies across clauses, tables, and figures—or leaves digital realization details open to silicon implementation—`hbm3-protocol` adopts explicit, test-anchored contracts rather than silent heuristics. None of the rulings below claim to be official JEDEC errata; when adapting the simulator to a specific commercial HBM3 or HBM3E device, vendor datasheet rules take precedence and should be recorded per [Profiles and Device Adaptation](profiles-and-adaptation.md).

---

## 1. JESD238B.01 Internal Contradictions and Adopted Rulings

| Topic | Standard Discrepancy | Adopted Model Ruling | Alternative Datasheet Reading |
|---|---|---|---|
| **`MRS` Preconditions & `tMOD`** | §5 states a broad `tMOD` prohibition, whereas §6.3.3.4 (noted in Annex A) specifies all-banks-idle, `tRDMRS`, `tWRMRS`, `MRS → MRS` `tMRD`, and `RNOP`/`CNOP` exemption | Enforce §6.3.3.4; `RNOP`/`CNOP` are exempt from `tMOD`, and `10h` WDR updates use independent `tUPDMRS` | — |
| **Early `WRST_n` Release & `tINIT3` Subset** | §4.1 step 4 allows releasing `WRST_n` during `tINIT3` to run an unnamed instruction "subset" and mentions undefined `tWINIT2`; Table 7 labels `tINIT3` as `WRST_n` LOW time, and §4.4 / §13.2 only authorize instructions after `tINIT3` | Allow `WRST_n` HIGH before `tINIT3` using Table 134 `tWINIT1 = 3 tCKTP`; accept only `BYPASS` (plus `HBM_RESET` while latched) before `tINIT3`, returning `Unsupported` for other early instructions | Admit Table 133 Group 1 read-only instructions during `tINIT3` if specified by vendor boot flow |
| **Functional Reset vs. Wrapper Reset** | §4 implies resetting the test port alongside `RESET_n`, whereas Figure 5 and §13.5.3 keep `WSP` active across `RESET_n` | Keep `RESET_n` and `WRST_n` independent during powered operation (both must be `LOW` only at initial `PowerStable`) | — |
| **`CATTRIP` Retention & `MR7 OP7`** | Table 7 sets `CATTRIP = LOW` at power-up while §4.3 / Figure 5 keep it sticky across functional reset; §6.6.2 says `MR7 OP7 = 0` drives `LOW` while Table 18 makes it sensor-dependent | Clear sensor `CATTRIP` only on power-off; hold pre-reset `CATTRIP` through `tINIT3` on functional reset; `MR7 OP7 = 1` forces `HIGH` and `0` removes the force without clearing a tripped sensor | — |
| **Auto-Precharge `RTP` Register** | §6.3.2.3.1 prose cites `MR6` for `RTP`, contradicting Tables 10, 16, and 17 (`MR5 = RTP`, `MR6 = driver strength`) | Use `MR5` for `RTP` and `MR6` for driver strength | — |
| **Dual `PREpb` Encoding vs. `tPPD`** | Table 32 permits back-to-back half-cycle `PREpb` encodings, while §6.3.2.3 and Table 93 require `tPPD = 2 nCK` within a PC | Intersect encoding with timing: same-PC second `PRE` within `< 2 nCK` is blocked by `tPPD`; opposite-PC `PRE` on the adjacent half-cycle is allowed | — |
| **`REFab` Scope vs. Figure 23 Note 1** | Figure 23 note 1 states "only NOP commands are allowed" during `REFab`, whereas Table 3, §6.3.2.5, and §6.3.4.1 permit opposite-PC commands and `PDE` | Scope `tRFCab` command blocking to the target PC and continue allowing channel `PDE` | — |
| **Post-Round `REFpb` Barrier Scope** | §6.3.2.6–6.3.2.7 omit an `SID` qualifier on the post-round `tRFCpb` prohibition, while Table 35 notes 3/4 say "within an SID" | Apply the end-of-round `tRFCpb` barrier per `(PC, SID)` and enforce `tRREFD` across different `SID`s | Global per-PC barrier across all `SID`s (confirm against silicon datasheet) |
| **`ACT` Reference Edges** | §6.3.2.2 names the 2nd rising edge as activation, while Figure 18 note 4 anchors `tXP`/`tXS` to the 1st rising edge and `tRFC`/`tMOD` to the 2nd | Check `tXP`/`tXS` at `rise1` and `tRCD`/`tRAS`/`tRC`/`tRRD`/`tFAW`/`tRFC`/`tMOD` at `rise2` | — |
| **Falling-Edge `PRE` Rounding & `tRTP`** | §6.3.2.4 gives `0.5 × ceil(2 · tXX / tCK)` (with an inconsistent `T2` prose example), whereas Table 93 note 32's sentence fragment implies `ceil(tXX / tCK) + 0.5 tCK`; Figure 37 note 6 mentions undefined `tRTPL`/`tRTPS` | Use §6.3.2.4's `0.5 × ceil(2 · tXX / tCK)` formula and Table 93's single quantized `tRTP` (`CkCycles`) | — |
| **Post-Frequency-Change `MRS`** | §6.5 says `MRS` "may be required" if parameters change; §6.3.4.2 prose introducing Table 41 says `MRS` is required after frequency change | Follow §6.5 conditionally: require `MRS` (gated by `tXSMRSF`) only when current `RL`/`WL`/`PL` or `AP` cycle fields violate the new period's `latency_ranges` or AC bounds | Unconditionally require `MRS` after every frequency change |
| **`SRE` Entry Preconditions** | §6.3.4.2 uses "or" between idle/read/MRS delays, whereas Figure 56 requires all three to finish before `SRE` | Require all banks precharged (`tRP`), `tRDSRE`, and `tMOD` simultaneously | — |
| **De-Skew Group Tables & `Figure 31 tLZ`** | Figure 86 note 6 cites Table 38 for write skew, whereas §6.3.3.3.4 defines Table 39 for write and Table 38 for read; Figure 31 draws `tLZ` from early `WDQS` preamble, mismatching Table 92's formula | Use Table 38 for READ and Table 39 for WRITE; anchor odd/even byte pre-drive to the 4th/6th `WDQS` edges (`RD0`/`RD2` 1 `RDQS` pulse early, `RD1`/`RD3` 2 pulses early per §6.7.2) | — |
| **Metadata Enable Bit & ECC Test `UE`/`MD`** | Table 43 note 1 writes `MR0 OP3` for `MD` instead of `MR9 OP0` (Table 21 / §6.4.2); §6.9.6 step 3A echoes write data on `UE` while Table 62 says unspecified; Figure 77 note 12 inverts `MD` | Use `MR9 OP0` (`MR0 OP3` is RFU); treat `UE` test data as unknown unless vendor outcome provides it; include metadata in test vectors iff `MD == 1` | — |
| **`tCCDR` Range Wording** | Table 93 note 17 states `"a range of tCCDS + 1 to 2nCK is supported"` (contradicting `tCCDS >= 2` if read literally as `..=2`) | Interpret as `tCCDS + 1 ..= tCCDS + 2 nCK` (e.g., `3..=4 nCK` when `tCCDS = 2`) | — |
| **WSP Instructions (`HBM_RESET`, `CHANNEL_ID`, `MR7 OP1`, `EXTEST`, `WOSC`, `MR8 OP0`)** | Table 134 note 8 mentions WDR-less `HBM_RESET` vs. Table 111 1-bit WDR; Table 108 says `CHANNEL_ID` "All TX" vs. Table 118 bidirectional `DWORD`; Table 18 vs. Table 19 on `MR7 OP1` during `WRITE`; Figure 6 "may" vs. Table 133 mandatory reset after `EXTEST`; Table 128 note 2 `[23:0]` vs. `[24:1]` on `WOSC_COUNT`; Table 20 "a and e" vs. §13.1.1 "a or e" on `MR8 OP0` | Implement Table 111 1-bit latched `HBM_RESET`; Table 118 bidirectional `DWORD` `CHANNEL_ID`; Table 19 (`OP1 = 1` ignores `WRITE`); mandatory reset after `EXTEST`; clear full 24-bit `COUNT` + `VALID = 0` on `WOSC` start; setting `MR8 OP0` on either `a` or `e` creates the stack-wide `DA` lockout | Vendor datasheet may specify stricter/mirrored `MR8 OP0`, optional post-`EXTEST` reset, or Table 18 `MR7 OP1` write handling |

---

## 2. Same-Timestamp Arbitration and Explicit Digital Policies

### 2.1 Same-Timestamp Cross-Domain Arbitration

| Interaction | Deterministic Model Rule |
|---|---|
| `RESET_n` vs. same-time completions / READ outputs | `Region::AsyncReset` runs first: same-time milestones and READ beats are suppressed and pending work cancels |
| `RESET_n` across `WRITE` `WDQS` edge and latch | Beats already latched before reset commit up to reset (`hold` truncated); beats whose `WDQS` edge arrived before reset but whose `tWDQS2DQ_I` latch had not yet fired commit unknown bits (`DataUncertainty`); later beats cancel |
| Mission outputs/audits vs. same-time `WSP` destructive update | Mission-first (`Region::Commit`/`Audit` before `Region::Wrapper`): same-time outputs deliver and same-time overdue obligations fail; cancellation applies strictly after `at` |
| `RESET_n` and `HBM_RESET` simultaneous handover | `ReleaseReset` runs in `Region::Release` after `Region::Wrapper`: merged reset stays continuously active with zero false release pulses |
| `WRST_n` vs. `WRCK` `UpdateWR` | Exact same timestamp: `WRST_n == LOW` gates off `WRCK` sampling (no destructive load). `WRST_n` arriving inside a prior `UpdateWR`'s hold window (`U < F`): destructive effect stands while `WIR` resets to `BYPASS` and late `WSO` cancels |
| Late-confirmed wrapper cancellation vs. physical strobe fault | Compared by physical event timestamps (`U < F` supersedes tail fault; `U >= F` retains fault) |

### 2.2 Digital Realizations and Model Policies

- **Conservative READ valid window**: Outside `[RDQS_edge + δ, RDQS_edge + max(tQH(min), δ + tQW(min)))`, data pins drive `Logic::X` rather than retaining stale levels, forcing host sampling logic to stay inside the guaranteed Table 92 eye.
- **Occupancy-derived turnaround**: Column operations declare `[tLZ(min), tHZ(max))` device drive and `[first_latch - setup, last_latch + hold)` host receive spans (taking `tWDQS2DQ_I(min) = 0` in the static Table 93 note 18 profile check because a single nominal `wdqs2dq_i` does not establish the silicon minimum).
- **`WRST_n` cutting active repairs**: Because `WRST_n` is an asynchronous reset (Table 106), asserting it during `tSLREP`, `tHLREP`, `tSREP`, `tHREP`, or `SELF_REP` cannot be rejected: the port resets, `ExternalObligationFailed` (`RepairInterrupted`) is reported, soft state becomes unknown until chip reset, and hard fuse / bank capacity state stays persistently unknown across resets and power-off unless resolved by explicit vendor `FuseOutcome` evidence.
- **Refresh accounting and temperature transitions**: Changing Table 44 `TEMP` bands conserves accumulated integer debt and fractional `tREFI` phase, scaling only the subsequent accrual rate; mixed `REFab`/`REFpb` debt accounting credits each accepted refresh per target bank from initialization epoch `0`.
- **`MODE_REGISTER_DUMP_SET` (`10h`) straddling CA decode**: An `UpdateWR` falling strictly between the first rising edge and final decode edge of a non-NOP CA command evaluates to `Indeterminate` and commits no registers.
- **Repair, `EXTEST`, `CHANNEL_DISABLE`, and `DA` windows**: Lane repairs are accepted post-`tINIT3` prior to `Ready` (`HBM_RESET` reloads shadow without satisfying hard repair's external `RESET_n` requirement); `EXTEST` and `CHANNEL_DISABLE` require post-`tINIT3` before the first `CK` edge (`EXTEST` drives all WBR bumps `X` while any `tOVEXT` shift is settling, and bypasses lane-repair muxes); `DA` selection drives available channels' `WSO = X` (`LOW` on unavailable channels) and locks normal operation until a post-exit `RESET_n == LOW`.

---

## 3. Vendor-Private Boundaries (External Evidence Only)

The simulator never fabricates proprietary silicon internals. The following behaviors remain `Logic::X`, `Indeterminate`, or `Unsupported` unless supplied through configuration or runtime evidence:
- **On-Die ECC & Auto ECS**: Proprietary H-matrices, symbol boundaries, codeword address scrambling, and internal scrub order are not synthesized; `ecc_reads` and `ecs_cycles` supply per-access and per-scrub engine outcomes.
- **MBIST & Direct Access**: `MBIST` (`06h`) engine algorithms, run duration, and WDR bits remain `X`; driving `DA[39:1]` non-`Z` while `DA0 = HIGH` returns `Unsupported`.
- **Self-Repair & Interrupted Fuses**: Without vendor `SelfRepairOutcome` (supported for shared repair resources per Table 68) or `FuseOutcome`, `SELF_REP_RESULTS` and interrupted fuse states remain `X` / unknown.
- **Thermal Physics & Vendor MRs**: Junction temperature physics, `TEMP` trip/hysteresis curves, `TCSR` (`MR0 OP2`) internal self-refresh oscillators, `TE` extra-refresh triggers (Table 71 note 2), and non-zero `MR10`/`MR12` encodings are not modeled.

---

## 4. Current Implementation Limits and Open Items

1. **`ProfileKind::Device` sign-off gate**: `Config::validate` currently rejects `kind: Device` until datasheet parameters and rulings are audited for a specific target part (see [Profiles and Device Adaptation](profiles-and-adaptation.md)).
2. **Deferred digital protocol items**:
   - `mrs.mrd` (`tMRD`) and `mrs.mode_delay` (`tMOD`) are currently declared in `Fs` rather than `CkCycles`.
   - Loopback during initialization (post-`tINIT3` before `Ready`): `DWORD` initialization loopback is reachable in JESD238B.01 §6.8.2 but not yet wired into the initialization decoder (`Unsupported`); `AWORD` initialization loopback remains `Unsupported` due to the standard's `tINIT3` vs. `tINIT4` conflict (§6.8.2).
   - `refresh_accounting.epoch_fs` currently supports `0` (`Preinitialized` baseline) only.
   - Redundant `PDE` commands after `tCPDED` produce a hold receipt in command mode while pin mode's disabled buffers ignore them (neither changes protocol state).
3. **Physical digital-abstraction limits**:
   - Post-lane-repair Table 38 / Table 39 de-skew group re-certification is not modeled (JESD238B.01 defines both tables assuming no repaired lanes).
   - `DCA` (`MR11`) steps feed `DCM` duty-cycle measurement, but do not shift mission `READ`/`WRITE` sampling/output windows.
   - Non-ideal `CK`/`WDQS` duty-cycle distortion, `RDQS` pulse-width distortion, Note 34's `400 ps` per-device `tWDQS2DQ_I` span, and `_VOLT`/`_TEMP` drift are outside the nominal digital timing model.
4. **Engineering & CLI backlog**:
   - Candidate-group rollback clones `Simulator` per event group (`step_group`), dominating runtime on multi-millisecond pin differential suites.
   - Active column `OperationPlan`s are retired and compacted in bounded space, whereas `background`, `ecs_scans`, and `ecs_effects` vectors grow linearly with `REF` count (`Simulator::retention()` exposes exact counts; folding old background records into a rolling refresh baseline will bound them).
   - `hbm3 run-pin-stack` traces observations, `WSO`, thermal outputs, diagnostics, and channel faults, without emitting per-channel `ReadPinSnapshot` records or VCD files.
   - Read-only `evaluate()`, `inspect()`, and diagnostic queries are exposed via the Rust library API; standalone CLI `hbm3 inspect` / `explain` / `check` subcommands are not implemented.
