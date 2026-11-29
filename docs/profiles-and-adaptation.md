English | [简体中文](zh-CN/profiles-and-adaptation.md)

# Profiles and Device Adaptation

Every simulation in `hbm3-protocol` is parameterized by an `hbm3-profile-0.1` JSON configuration file. This document specifies the parameter provenance rules, clock and geometry representability constraints, the complete profile field dictionary, and the engineering checklist for adapting the simulator to a commercial HBM3 or HBM3E datasheet.

---

## 1. Parameter Provenance Principles

1. **No silent defaults**: Every timing and capability parameter is represented as `Parameter { value: u64, unit: Unit, evidence: Evidence }`, where `Unit` is `Fs`, `CkCycles`, or `Encoding`, and `Evidence` carries `{ kind: EvidenceKind, document: String, locator: String }` with non-empty `document` and `locator` strings (`deny_unknown_fields` enforced throughout).
2. **Evidence classes (`EvidenceKind`)**:
   - `Jedec`: Bound specified directly by JESD238B.01 with a concrete numerical value (for example, `tPPD >= 2 tCK`, `tCCDS >= 2 tCK`, `tRREFD >= 8 ns`).
   - `Vendor`: Device-specific value from a silicon datasheet or design specification (most Table 93 core AC timings, speed-bin `RL`/`WL`/`PL` ranges, Table 134 IEEE 1500 port timings, `ECS` parameters, repair resource counts).
   - `System`: Controller/channel budget value derived from system interconnect turnaround (`tRTW`, `tDQSS`).
   - `Synthetic`: Artificial value for mechanism testing. **Forbidden** when `kind == Device`.
3. **Three distinct notions of readiness**: *Feature implemented in model code*, *datasheet parameters audited into a profile*, and *validated against a specific device specification* are tracked and reported separately. Passing synthetic tests never implies silicon compliance.

---

## 2. Clock Period and Address Geometry Representability

### 2.1 Integer-Femtosecond Quarter-Period Rule

Because BL8 data transfers advance by `1 UI = tCK / 4`, `ck_period_fs` (and every entry in `clock_epochs.periods_fs`) must be a positive multiple of `4 fs` and `<= 20,000,000 fs` (`20 ns`, JESD238B.01 Table 92 `tCK(max)`):

| Pin Data Rate (`4 / tCK`) | `CK` Frequency | Exact `tCK` | Direct `ck_period_fs` Representation |
|---|---|---|---|
| 4.8 Gb/s | 1.2 GHz | `833,333.33... fs` | Requires rational clock adapter or documented quantized profile |
| 6.4 Gb/s | 1.6 GHz | `625,000 fs` | Exact (`625000`, multiple of 4) |
| 8.0 Gb/s | 2.0 GHz | `500,000 fs` | Exact (`500000`, multiple of 4) |
| 9.6 Gb/s | 2.4 GHz | `416,666.66... fs` | Requires rational clock adapter or documented quantized profile |

For non-integer-fs periods (such as 1.2 GHz or 2.4 GHz), either wire [`clock::RationalClock`](../crates/hbm3-model/src/clock.rs) (numerator/denominator accumulator with zero cumulative drift) into the profile path, or quantize `ck_period_fs` to a `4 fs` multiple and record the quantization bound explicitly in `evidence` after verifying it does not distort target controller margins.

### 2.2 Table 4 Address Geometry (`density_code`)

`density_code` selects one of the 16 JESD238B.01 Table 4 organizations (`bank_bits = 4` for all codes; `sid_bits > 0` requires `timings.CcdReadSid`):

| `density_code` | Channel Density | Stack Organization | `row_bits` | `sid_bits` | Forbidden Addresses |
|---|---|---|---|---|---|
| `"0000"` | 2 Gb | 4 Gb 4H / base | 13 | 0 | — |
| `"0100"` | 4 Gb | 8 Gb 4H / base | 14 | 0 | — |
| `"1000"` | 6 Gb | 12 Gb 4H (24 Gb die) | 15 | 0 | `RA[14:13] == 0b11` |
| `"1100"` | 8 Gb | 16 Gb 4H / base | 15 | 0 | — |
| `"0001"` | 4 Gb | 8 Gb 8H | 13 | 1 | — |
| `"0010"` | 6 Gb | 8 Gb 12H | 13 | 2 | `SID == 3` |
| `"0011"` | 8 Gb | 8 Gb 16H | 13 | 2 | — |
| `"0101"` | 8 Gb | 16 Gb 8H | 14 | 1 | — |
| `"0110"` | 12 Gb | 16 Gb 12H | 14 | 2 | `SID == 3` |
| `"0111"` | 16 Gb | 16 Gb 16H | 14 | 2 | — |
| `"1001"` | 12 Gb | 24 Gb 8H | 15 | 1 | `RA[14:13] == 0b11` |
| `"1010"` | 18 Gb | 24 Gb 12H | 15 | 2 | `RA[14:13] == 0b11`, `SID == 3` |
| `"1011"` | 24 Gb | 24 Gb 16H | 15 | 2 | `RA[14:13] == 0b11` |
| `"1101"` | 16 Gb | 32 Gb 8H | 15 | 1 | — |
| `"1110"` | 24 Gb | 32 Gb 12H | 15 | 2 | `SID == 3` |
| `"1111"` | 32 Gb | 32 Gb 16H | 15 | 2 | — |

---

## 3. Feature Flags and Dependency Graph

`features` accepts any deduplicated subset of the 14 canonical feature names (`config::Feature`):
`auto_precharge`, `refresh`, `rfm`, `mrs`, `self_refresh`, `power_down`, `write_dbi`, `read_dbi`, `mbist`, `ca_parity`, `data_parity`, `metadata`, `on_die_ecc`, `ecc_engine_test`.

- **1-to-1 section pairing**: `auto_precharge`, `refresh`, `rfm`, `mrs`, `self_refresh`, `power_down`, `ca_parity`, and `data_parity` must appear in `features` **if and only if** their matching config section is `Some`.
- **Feature prerequisites**:
  - `startup: Reset`, `metadata`, `data_parity`, `on_die_ecc`, `mbist`, `wdqs_alignment`, and `duty_cycle` require `mrs`.
  - `ecc_engine_test` requires `on_die_ecc`.
  - `self_refresh` and `refresh_accounting` require `refresh`.
  - `ecs` requires `mrs`, `refresh`, `on_die_ecc`, and `mbist` (`ECSSRF` in `ecs.initial_modes` also requires `self_refresh`).
  - `mode_register_port` requires `mrs` and `mbist`.
  - `wsp`, `channel_id`, `lane_repair`, `row_repair`, `loopback`, `extest`, `channel_disable`, `wosc`, and `direct_access` require `mbist`. In pin sessions (`run-pins`, `step-pins`, `PinStack`), `mbist` is accepted only when `wsp` is also configured.
  - `rfm` requires `device_identity` with `rfm` capabilities populated (and `refresh` whenever `rfm` or `arfm` is supported).

---

## 4. `hbm3-profile-0.1` Field Reference

### 4.1 Top-Level, Core Timings, and Physical Aperture Sections

| Field | Unit / Type | JEDEC Symbol & Validation Contract |
|---|---|---|
| `schema` / `standard` / `source_sha256` | `String` | Fixed `"hbm3-profile-0.1"`, `"JESD238B.01"`, and `act::SOURCE_HASH` |
| `kind` | `ProfileKind` | `"Synthetic"` or `"Device"` (see Section 5 on the current `Device` gate) |
| `density_code` | `String` | One of the 16 Table 4 codes |
| `ck_period_fs` / `ck_origin_fs` | `u64` (`fs`) | Initial `tCK` (`> 0`, multiple of `4`, `<= 20 ns`) and rising-edge phase origin (default `0`) |
| `read_latency` / `write_latency` | `CkCycles` | Initial `RL` (`4..=90`, `MR2`) and `WL` (`4..=19`, `MR1`); `Vendor` on `Device` |
| `input_mode` | `InputMode` | `"Command"` (used by both command and pin sessions) |
| `startup` | `Startup` | `"Preinitialized"` or `"Reset"` |
| `violation_policy` / `transfer_failure_policy` | Enum | `"StrictStop"` / `"RejectAndContinue"`, `"Stop"` / `"InvalidateBeatAndContinue"` (pin sessions require `StrictStop` + `Stop`) |
| `timings.{Rc, Ras, RcdRead, RcdWrite, RrdLong, RrdShort, Faw, Rp, Wr}` | `Fs` | `tRC`, `tRAS`, `tRCDRD`, `tRCDWR`, `tRRDL`, `tRRDS`, `tFAW`, `tRP`, `tWR` (`Vendor` on `Device`) |
| `timings.{Rtp, WtrLong, WtrShort}` | `CkCycles` | Quantized `tRTP`, `tWTRL`, `tWTRS` (`Vendor` on `Device`) |
| `timings.{Ppd, CcdLong, CcdShort}` | `CkCycles` | `tPPD >= 2`, `tCCDL >= max(4, ceil(2.5 ns / tCK))`, `tCCDS >= 2` (`Jedec` or `Vendor`) |
| `timings.CcdReadSid` | `CkCycles` | `tCCDR` in `tCCDS + 1 ..= tCCDS + 2` (Table 93 note 17; required when `sid_bits > 0`) |
| `timings.Rtw` | `Fs` | Controller turnaround `tRTW` (`System` evidence; verified against Table 93 note 18 when `pin_timing` is present) |
| `ca_input.{setup, hold, pulse_width, periods[]}` | `Fs` | Table 92 `tIS`, `tIH`, `tCIPW` at `ck_period_fs` and optional `clock_epochs` periods (`tIS + max(tIH, tCIPW - tIS) < tCK / 2`); required for pin sessions |
| `write_input.{wdqs2dq_i, lane_offsets, offsets_evidence}` | `Fs` / signed `i64` | Table 92 `tWDQS2DQ_I` (`150..=900 ps`) and Table 39 per-lane latch offsets (`<= 10 ps` intra-group, `<= 40 ps` DWORD); required for pin `WRITE` data |
| `pin_timing.{dqss_fs, dqss_evidence, read_output, read_output_min, read_output_max, read_lane_offsets, read_offsets_evidence}` | signed `i64` / `Fs` | `|tDQSS| <= min(200 ps, 0.2 tCK)`, `tWDQS2DQ_O` in `0.5..=2.5 ns` (`max - min <= 1.5 ns`), and Table 38 per-lane offsets (`<= 10 ps` intra-group, `<= 30 ps` DWORD incl. `RDQS`, valid window closing before next beat) |

### 4.2 Feature and Subsystem Sections

| Section & Fields | JEDEC Parameters & Constraints |
|---|---|
| `auto_precharge.{wr_cycles, ras_cycles, rtp_cycles}` | Plain `u64` initial `MR3.WR` (`4..=63`), `MR4.RAS` (`4..=63`), `MR5.RTP` (`2..=15`); `cycles × tCK >= AC_bound` |
| `mr_support.{wr, ras, rtp}` | Optional `[min, max]` supported code ranges for `MR3`/`MR4`/`MR5` (Tables 14–16) |
| `clock_epochs.{periods_fs, evidence, latency_ranges[]}` | Allowed `tCK` set plus per-period `{ period_fs, read_latency: [min, max], write_latency: [min, max], parity_latency?: [min, max], ccdr?: u64, evidence }`; profile's own `RL`/`WL`/`PL` must fit its own entry |
| `refresh.{rfc_ab, rfc_pb, rrefd}` | `tRFCab`, `tRFCpb`, and `tRREFD` time term (`>= 8 ns`; model adds the `3 tCK` cycle rule) |
| `refresh_accounting.{interval, epoch_fs, temperature?}` | Base `tREFI` (`epoch_fs == 0`; divisible by 4 when `temperature { initial, evidence }` is present) |
| `rfm.{self_refresh_reset?}` | Vendor `tRAASRF` (`Fs`, required when `RFM`/`ARFM` + `self_refresh` are active) |
| `mrs.{mrd, mode_delay, read_to_mrs, write_to_mrs}` | `tMRD`, `tMOD` (also used as `tMRSS`), `tRDMRS`, `tWRMRS` (`Fs`) |
| `power_down.{command_disable, minimum_stay, exit_delay, read_tail_cycles}` | Time terms (`tCPDED, tXP >= 7.5 ns`) and `read_tail_cycles = ceil((tDQSS(max) + tWDQS2DQ_O(max)) / tCK)` |
| `self_refresh.{minimum_stay, exit_delay, exit_mrs_delay, read_to_entry, command_disable, exit_mrs_delay_after_frequency_change?}` | Time terms (`tCPDED >= 7.5 ns`, `tXS >= tRFCab + 10 ns`, `tXSMRS >= 15 ns`), `tRDSRE` (`CkCycles`), optional `tXSMRSF` (`Fs`) |
| `ca_parity.{report_delay, report_delay_cycles}` | `tPARAC` analog `Fs` part + mandatory `u64` `nCK` cycle count (Table 93 note 25; declare `0` explicitly when purely `Fs`) |
| `data_parity.{latency, latency_min, latency_max, read_tail_cycles, report_delay, report_delay_cycles}` | `PL` (`0..=4`, `CkCycles`), `read_tail_cycles`, and `tPARDQ` analog `Fs` + mandatory `u64` `nCK` count (Table 93 note 26) |
| `ecs.{initial_modes, completion_max, period, refresh_interval?, threshold}` | `MR9 OP[6:4]` mask (`<= 0x70`), `tECSC < tECS` (`Fs`), optional `tECSint` (`Fs`), `ERRTH` (`Encoding`) |
| `device_identity.*` | Table 120 `DEVICE_ID` fields (manufacturer ID `1`/`6`/`12`/`15`, manufacturing date, `rfm_levels[4]`, `ppr_ra <= 0x7fff`, `shared_rep_res`) |
| `wdqs_alignment.{detector_delay, divider_initial[2]}` | `tWDQS2PD` (`Fs`) and per-PC initial `/2` divider state (`0` or `1`) |
| `duty_cycle.{measurement_time, max_ck_period, clock_tree?[2]}` | `tDCMM` (`>= 1 µs` on `Device`), `fCKDCA` period cap (`<= 833,333 fs` on `Device`), optional per-PC rise/fall delays + 7-step `DCA` curves (`2..=5 ps`/step, `15..=35 ps` at `±7`) |
| `wsp.{period, reset_low, reset_setup, rising_setup, rising_hold, falling_setup, falling_hold, output_valid_max}` | Table 134 `tCKTP >= 20 ns`, `tWRSTL >= 100 ns`, `tSWRST`, `tSR`/`tHR`/`tSF`/`tHF` (`setup + hold < 0.45 × period`), `tOVWSO` |
| `mode_register_port.{update_delay}` / `channel_id.{drive_high_max, return_default_max}` | Independent `tUPDMRS` (`Fs`), `tOVCHN` / `tOZCHN` (`Fs`) |
| `extest.{output_valid, input_setup?, input_hold?}` | `tOVEXT` (`Fs`) and paired `(tSEXT, tHEXT)` (`tHEXT < tCKTP`) |
| `loopback.{capture_delay, config_delay, register_storage?}` | `tSMISR`, `tCMISR` (`Fs`), optional Table 19 note 2 `RegisterStorage` |
| `lane_repair.{soft_delay, hard_delay}` / `row_repair.{soft_delay, hard_delay, resources_per_bank?, self_repair?}` | `tSLREP`/`tHLREP`, `tSREP`/`tHREP`, per-bank fuse count, and `1Ch`/`1Dh` 8-channel partition + Table 67 `tSELF_*` maxima |
| `channel_disable.{all_channels?, buffer_disable?}` / `wosc.{period?}` / `direct_access.{evidence}` | Optional `1Fh` support & `tCHDIS` (`Fs`), vendor oscillator period (`Fs`), and `DA` shell provenance |

---

## 5. Adapting to a Commercial HBM3 / HBM3E Datasheet

Out of the box, `Config::validate` rejects `kind: Device` (`"device profile acceptance pending speed-bin/MR and strobe-offset validation; cannot claim validated device timing"`). Follow this sequence to onboard a real silicon specification:

1. **Compile a datasheet delta ledger**: Compare the vendor datasheet (HBM3 or HBM3E) section-by-section against JESD238B.01. For HBM3E, treat JESD238B.01 as the baseline plus explicit vendor-documented extensions (higher pin rates, extended `RL`/`WL` codes if above `90`/`19`, vendor `MR` bits); cite the vendor document and table for every delta.
2. **Verify clock and geometry representability**: Check `tCK` against the `4 fs` rule (Section 2.1) and map die density + stack height to `density_code` (Section 2.2).
3. **Populate a `Device` profile**: Start from the closest `profiles/synthetic-*.json`, set `"kind": "Device"`, replace every timing/window parameter with datasheet numbers (`EvidenceKind::Vendor`, `System` for `tRTW`/`tDQSS`, `Jedec` where standard-fixed), and populate `clock_epochs.latency_ranges`, `mr_support`, `ca_input`, `write_input`, and `pin_timing`. (For exploration before unlocking `Device`, you may trial vendor numbers under `"kind": "Synthetic"` with `locator` notes.)
4. **Resolve vendor-specific rulings**: Review the open datasheet-resolvable items in [Standards Rulings and Known Limits](standards-and-limits.md) (such as early `tINIT3` WSP instructions, `HBM_RESET` vs. `RESET_n` on hard/locked repairs, and post-repair skew guarantees) and align code + tests where the silicon specifies a tighter or looser contract.
5. **Audit hardcoded JEDEC constants and unlock `ProfileKind::Device`**:
   - Confirm whether the device tightens Table 7 initialization constants in `initialization_contract.rs` (`tINIT1..tINIT7`), `EXIT_STABLE_CYCLES` (`5`) in `clock_monitor.rs`, or `tCK` speed-bin bounds.
   - Remove the `ProfileKind::Device` gate at the end of `Config::validate` in [`crates/hbm3-model/src/config.rs`](../crates/hbm3-model/src/config.rs) and update `device_timing_validated` in [`crates/hbm3-cli/src/main.rs`](../crates/hbm3-cli/src/main.rs).
6. **Validate and run regression scenarios**: Execute `hbm3 validate-profile`, run applicable command-level and pin-level scenarios, and record parameter audit sign-off separately from feature tests.
