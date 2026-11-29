English | [简体中文](README.zh-CN.md)

# HBM3 Protocol Model

[![CI](https://github.com/ChunzhengLab/hbm3-protocol/actions/workflows/ci.yml/badge.svg)](https://github.com/ChunzhengLab/hbm3-protocol/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

A deterministic digital behavioral simulator for **JEDEC JESD238B.01 (HBM3)**, implemented in Rust. The model consumes timestamped command batches or four-state digital pin waveforms, maintains protocol state and sparse array storage, advances femtosecond discrete-event time, and produces data beats, causal event traces, VCD waveforms, and standards-referenced diagnostics. Its primary purpose is developing, debugging, and verifying HBM3 memory controller protocol logic.

The simulator is built around **compositional consequence derivation rather than static rule-table lookup**. Each operation compiles into an explicit plan declaring its state preconditions, bound mode-register snapshot, bus and interval claims, produced milestones, and future controller or device obligations. A shared ledger evaluates candidates against active plans and state provenance—catching unenumerated cross-operation hazards (for instance, a `WRITE` followed by an early same-bank `READ with Auto-Precharge` that satisfies `tWTR` yet schedules row close before write recovery completes) without serializing legal parallelism across pseudo-channels, bank groups, or the semi-independent row/column command buses.

## Key Properties

- **Simulation, not passive checking**: Advancing time without new host inputs still drives scheduled READ outputs, auto-precharge execution, precharge/refresh completions, hold-window confirmations, and autonomous deadline failures for missing controller inputs or refresh overruns.
- **Five-valued compositional decisions**: Read-only queries (`Simulator::evaluate`) and live command commits share a single evaluator returning `Allowed`, `BlockedUntil`, `Indeterminate`, `NeedsAction`, or `Unsupported`, accompanied by `RuleRef` standard citations, causal blockers, and conditional earliest-start lower bounds.
- **Mandatory parameter provenance**: Every profile parameter carries explicit source metadata (`Jedec`, `Vendor`, `System`, or `Synthetic` with document and locator strings). Missing parameters never fall back to silent defaults; unconfigured capabilities or uncertified speed-bin regimes evaluate to `Indeterminate` or `Unsupported`.
- **Four-state logic and separated trust**: Pins and storage distinguish `0`, `1`, `X`, and `Z`. Unwritten memory bits remain unknown (`known_mask = 0`) rather than zero-filled, while `DataEvidence` tracks protocol and physical faults independently of bit certainty.
- **Dual entry paths, one core**: Command-level scenarios submit logical commands and ideal beats directly to `Simulator`; pin-level scenarios drive differential `CK`, `R[9:0]`, `C[7:0]`, `WDQS`, `DQ/DBI/DPAR/ECC/SEV/RD`, and IEEE 1500 `WSP` bumps through setup/hold/pulse-width receivers into the same `Simulator`. Differential test suites verify projection equivalence across both paths.
- **Device consequences decoupled from host policy**: Report-only conditions mandated to execute by JESD238B.01 (such as CA parity errors driving `AERR`) preserve command execution while allowing the host to continue or pause for inspection (`ReportPolicy::Pause`).
- **Byte-exact replay and build-bound snapshots**: Identical configuration, input bytes, and build identity produce byte-identical JSONL traces. Single-channel and multi-channel sessions serialize in-flight obligations, partial pin samples, and output queues into SHA-256-framed snapshots verified against compiler and source digests.

## Protocol Coverage

| Domain | Modeled Behavior |
|---|---|
| **Topology & Array** | 16 Table 4 density profiles (2 Gb–32 Gb/channel, 1–4 SIDs, 16 banks/PC/SID), dual pseudo-channels (`PC0`/`PC1`), BL8 sparse storage (256-bit DQ + 16-bit user metadata) |
| **Command Bus & Timing** | Semi-independent `R[9:0]` / `C[7:0]` decoding, 3-edge `ACT` (`first_rise` vs `actual_activation`), dual-edge `PREpb`/`PREab` & Table 32 adjacency, `RD`/`WR`/`RDA`/`WRA`, Table 33 & Table 93 interval and recovery composition |
| **Lifecycle & Mode Registers** | Full §4.1 cold-boot sequence (`PowerStable` → `RESET_n`/`WRST_n` → static `CK` → `PDE`/`CNOP` → `PDX` → `MRS` → `Ready`), Table 7 bounds, Figure 7 floating-`CK` disable path, `RESET_n` OR `HBM_RESET` functional reset, `MR0–9`, `11`, `13–15`, per-period speed-bin latency validation |
| **Refresh, RFM & Thermal** | `REFab`/`REFpb`, per-`(PC, SID)` 16-bank round tracking & Table 34 mixed refresh counter, `tRAS(max)`/`tPD(max)`, bank-level refresh debt accounting, 4-level `RFM`/`ARFM` RAA counters & cross-channel agreement check, Table 44 `TEMP[1:0]` rate scaling & sticky `CATTRIP` |
| **Low Power & Clock Epochs** | Active/precharged power-down (`PDE`/`PDX`), self-refresh (`SRE`/`SRX`), `tCKPDE`/`tCKSRE` valid-edge counting, clock stop, arbitrary-phase restart (5 stable cycles), self-refresh frequency changes, cycle-counted vs elapsed-time cross-epoch intervals |
| **Data Path & Parity** | Write DBI & Read DBIac encoding/reset rules, data parity (`DPAR`, `PL = 0..4`, `n nCK + fs` `tPARDQ`, `DERR` window merging), CA parity (20-bit dual-edge, `AERR`, `tPARAC`, Figure 57 transitions, unconditional `APAR`/`ARFU` level monitoring), user metadata (`MR9 OP0`) |
| **On-Die ECC & Auto ECS** | Read severity encoding (`SEV[1:0]`, Table 59) & `ERRTH` filtering (Table 60) from external engine outcomes, §6.9.6 ECC Engine Test Mode (`CW0`/`CW1`), Auto ECS writeback, `ERRCNT` windows, Table 57 error log priority, `18h` WDR readout, logical scan coverage & `tECSint` supply checks |
| **Training & Clock Quality** | WDQS-to-CK phase alignment training (`/2` divider detector on `DERR`, `PDX`/`SRX` divider reset), Duty Cycle Monitor & Adjuster (`DCM`/`DCA`, `MR8 OP1`, `MR11` 7-step curves) |
| **IEEE 1500 (WSP), Test & Repair** | Physical WSP AC (`tCKTP`, `tWRSTL`, `tWINIT1`, setup/hold, `tOVWSO`), Table 108 channel selection & Table 133 destructive classes; `BYPASS`, `DEVICE_ID`, temperature WDRs, `MBIST` shell, `HBM_RESET`, `CHANNEL_ID` (incl. `RD[3:0]`), `MODE_REGISTER_DUMP_SET`, soft/hard lane & row repair (`HS_REP_CAP`, `SELF_REP`, `FuseOutcome`, `SelfRepairOutcome`), `DWORD`/`AWORD` Galois MISR/LFSR loopback, 122-bit `EXTEST_RX`/`TX`, `CHANNEL_DISABLE`, `WOSC`, `DA` lockout & selection shell |
| **Physical Pins & Multi-Channel** | Table 92 CA (`tIS`/`tIH`/`tCIPW`), WRITE (`tWDQS2DQ_I` latch, `tDIVW`/`tDIPW`, Table 39 groups), and READ (`tDQSS`, `tWDQS2DQ_O`, `tQH`/`tQW`, Table 38 groups) digital windows, occupancy-derived `READ → WRITE` turnaround, VCD export, `Stack` & `PinStack` device containers |

## Scope Boundaries and Non-Goals

- **Synthetic parameters only out of the box**: All profiles in `profiles/` use `kind: Synthetic` for mechanism verification and do not represent silicon sign-off for any commercial HBM3 device. `kind: Device` profiles are intentionally gated in `Config::validate` until populated and audited against a vendor datasheet (see [Profiles and Device Adaptation](docs/profiles-and-adaptation.md)).
- **Digital behavioral boundary**: The model verifies discrete-event protocol timing, digital sampling apertures, four-state bus contention, and skew-group bounds. It does not model analog voltage ramps, signal integrity, eye diagrams, jitter, PVT drift, or `IDD` current draw, and it is not synthesizable RTL.
- **Vendor-private internals remain explicit inputs**: Proprietary ECC H-matrices, codeword layouts, MBIST algorithms, `DA[39:1]` protocols, `MR10`/`MR12` fields, and `TCSR` internal oscillator curves are never fabricated. Where observable protocol state depends on vendor execution, outcomes are supplied as typed runtime evidence (`ecc_reads`, `ecs_cycles`, `FuseOutcome`, `SelfRepairOutcome`) or remain `X` / `Indeterminate`.

## Quickstart

Requires **Rust 1.100.0** (pinned in [`rust-toolchain.toml`](rust-toolchain.toml); pass `+stable` if multiple toolchains are installed, and `--offline` when using a pre-populated Cargo cache).

```sh
# Build, lint, check formatting, and run a targeted integration test
cargo build --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all --check
cargo test -p hbm3-model --test write_contracts

# Validate a configuration profile
cargo run -p hbm3-cli -- validate-profile profiles/synthetic.json

# Run a command-level ACT -> WRITE -> READ scenario
cargo run -p hbm3-cli -- run scenarios/basic-rw.jsonl \
  --profile profiles/synthetic.json --until-fs 60000000 > /tmp/basic.trace.jsonl

# Run a dual-PC pin-level scenario and export a 1 fs VCD waveform
cargo run -p hbm3-cli -- run-pins scenarios/pin-rw.jsonl \
  --profile profiles/synthetic.json --vcd /tmp/pin-rw.vcd > /tmp/pin-rw.trace.jsonl

# Run a multi-channel command-level stack scenario
cargo run -p hbm3-cli -- run-stack scenarios/stack-rw.jsonl > /tmp/stack.trace.jsonl

# Replay from input bytes and verify byte-for-byte equivalence against a reference trace
cargo run -p hbm3-cli -- replay scenarios/basic-rw.jsonl \
  --profile profiles/synthetic.json --until-fs 60000000 --expect /tmp/basic.trace.jsonl
```

> **Note on full test runs**: Running `cargo test --workspace` executes over 100 integration test binaries, including multi-millisecond cold-boot and differential pin suites, taking several minutes on a multi-core machine. Run individual `--test <name>` targets during iterative work.

A command-level scenario is newline-delimited JSON (`InputBatch` per timestamp, integer femtoseconds):

```json
{"at": 0, "commands": [{"id": "act", "command": {"Activate": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "row": 7}}}], "writes": []}
{"at": 12000000, "commands": [{"id": "write", "command": {"Write": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "column": 3}}}], "writes": []}
{"at": 16000000, "commands": [], "writes": [{"transfer": "write", "index": 0, "beat": {"value": 100, "known_mask": 4294967295}}]}
```

## Repository Layout

| Path | Contents |
|---|---|
| [`crates/hbm3-model/`](crates/hbm3-model) | Core simulation library: discrete-event kernel, `Simulator`, shared `Ledger`, protocol subsystems, `ActPinSession`, `WspPinSession`, `Stack`, `PinStack`, and integration tests |
| [`crates/hbm3-cli/`](crates/hbm3-cli) | `hbm3` CLI binary: batch runners, interactive steppers, checkpoint/resume, deterministic replay, profile validation, and provenance hashing |
| [`spec-data/jesd238b01/`](spec-data/jesd238b01) | Embedded Table 4 address geometry (16 density codes) and Figure 17 / Table 30 `ACT` pin-slot catalog |
| [`profiles/`](profiles) | Synthetic configuration profiles exercising core, low-power, parity, ECC/ECS, training, and WSP features |
| [`scenarios/`](scenarios) | Command-level, pin-level, WSP, and multi-channel JSONL scenarios plus deterministic waveform generator |
| [`scripts/`](scripts) | Build-identity audit and semantic mutation-testing harnesses |
| [`docs/`](docs) | English release documentation (`docs/*.md`), Chinese translations (`docs/zh-CN/*.md`), and regression fixtures (`docs/review-cases/`) |

## Documentation

| Document | Audience & Scope | 中文版 |
|---|---|---|
| [**Architecture and Internals**](docs/architecture.md) | Event kernel, `Simulator` transaction lifecycle, `OperationPlan` & `Ledger` composition, four-state trust, pin pipeline, multi-channel containers, snapshots, and module map | [架构设计与内部机制](docs/zh-CN/architecture.md) |
| [**Protocol Model Reference**](docs/protocol-reference.md) | Normative domain-by-domain behavior modeled from JESD238B.01: topology, timing, lifecycle, strobes, refresh/RFM/thermal, clock epochs, DBI/parity/ECC/ECS, training, and IEEE 1500 | [HBM3 协议建模参考手册](docs/zh-CN/protocol-reference.md) |
| [**CLI, Schemas, and Rust API**](docs/usage-and-api.md) | Build workflow, all 13 `hbm3` subcommands, JSONL input/trace/diagnostic schemas, Rust library usage, and the `profiles/` ↔ `scenarios/` catalog | [CLI、数据格式与 Rust API 指南](docs/zh-CN/usage-and-api.md) |
| [**Profiles and Device Adaptation**](docs/profiles-and-adaptation.md) | Parameter provenance rules, clock/geometry representability, complete `hbm3-profile-0.1` field reference, feature dependencies, and datasheet adaptation runbook | [Profile 配置参考与真实器件适配指南](docs/zh-CN/profiles-and-adaptation.md) |
| [**Standards Rulings and Known Limits**](docs/standards-and-limits.md) | JESD238B.01 internal ambiguity rulings, explicit digital model policies, vendor-evidence boundaries, and current implementation limits | [标准歧义裁决、模型契约与已知限制](docs/zh-CN/standards-and-limits.md) |

## License

Licensed under the **Apache License, Version 2.0** ([`LICENSE`](LICENSE) and [`NOTICE`](NOTICE)).

## Standards Reference Notice

This simulator models protocol behavior specified in **JEDEC JESD238B.01** (High Bandwidth Memory DRAM: HBM3) and **IEEE Std 1500**. Standard documents are copyrighted by their respective organizations and are not distributed with releases of this project; all documentation cites canonical section, table, and figure numbers for lookup in authorized copies of the standards.

The standards are available from their publishers: JESD238B.01 from the [JEDEC standards catalog](https://www.jedec.org/document_search?search_api_views_fulltext=JESD238), and IEEE Std 1500 from [IEEE SA](https://standards.ieee.org/ieee/1500/7704/).
