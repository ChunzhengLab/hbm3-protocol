English | [简体中文](zh-CN/usage-and-api.md)

# CLI, Schemas, and Rust API

This guide covers building and testing the workspace, running all 13 `hbm3` CLI subcommands, constructing input JSONL scenarios, interpreting output traces and diagnostics, driving `hbm3-model` from Rust, and pairing the shipped profiles and scenarios.

---

## 1. Environment, Build, and Test Workflow

- **Toolchain**: Rust **1.100.0** (pinned in [`rust-toolchain.toml`](../rust-toolchain.toml)). If `rustup` manages multiple toolchains locally, pass `+stable` to avoid redundant toolchain lookups; add `--offline` when building against a cached `Cargo.lock`.
- **Git blame**: Run `git config blame.ignoreRevsFile .git-blame-ignore-revs` once so `git blame` skips the workspace-wide `rustfmt` commit.

```sh
# Build workspace binaries (produces target/debug/hbm3)
cargo build --workspace

# Lint (forbids unsafe, production unwrap/println, and unchecked core arithmetic)
cargo clippy --workspace --all-targets -- -D warnings

# Verify formatting
cargo fmt --all --check

# Run a single integration test binary during iterative work (fast)
cargo test -p hbm3-model --test write_contracts
cargo test -p hbm3-cli --test cli_errors

# Run the entire workspace test suite (~100+ test binaries; takes several minutes)
cargo test --workspace
```

---

## 2. `hbm3` CLI Reference

| Subcommand | Synopsis | Output Schema / Behavior |
|---|---|---|
| `run` | `hbm3 run <scenario.jsonl> --profile <profile.json> [--until-fs <fs>]` | Single-channel command trace (`hbm3-command-0.5`). Defaults to `u64::MAX` unless `--until-fs` is required (`refresh_accounting` or `ecs`) |
| `run-pins` | `hbm3 run-pins <pins.jsonl> --profile <profile.json> [--vcd <out.vcd>]` | Single-channel pin trace (`hbm3-pin-trace-0.21`) plus optional `1 fs`-timescale VCD (refuses to overwrite an existing VCD file) |
| `run-wsp` | `hbm3 run-wsp <wsp.jsonl> --profile <profile.json>` | Physical IEEE 1500 `WSP` pins + logical mission batches (`hbm3-wsp-trace-0.2`) |
| `run-stack` | `hbm3 run-stack <stack.jsonl>` | Multi-channel command-level stack trace (`hbm3-stack-trace-0.1`): per-channel observations, `WSO`, `TEMP`/`CATTRIP`, stack facts, and diagnostics |
| `run-pin-stack` | `hbm3 run-pin-stack <stack.jsonl>` | Multi-channel pin-level stack trace (`hbm3-pin-stack-trace-0.1`): per-channel observations, `WSO`, `TEMP`/`CATTRIP`, diagnostics, and isolated channel faults |
| `step` | `hbm3 step <scenario.jsonl> --profile <profile.json>` | Interactive command-level stepper (`hbm3-step-0.1`); stdin accepts `next`/`n`, `status`/`s`, `save <new-path>`, `quit`/`q` |
| `step-pins` | `hbm3 step-pins <pins.jsonl> --profile <profile.json>` | Interactive pin-level stepper (`hbm3-pin-step-0.1`) stepping across external drives and internal wakeup deadlines |
| `resume` | `hbm3 resume <checkpoint>` | Restores a saved command (`hbm3-command-checkpoint-0.1`) or pin (`hbm3-pin-checkpoint-0.1`) checkpoint after verifying exact `build_identity` |
| `replay` | `hbm3 replay <inputs.jsonl> --profile <profile.json> [--expect <trace.jsonl>] [--until-fs <fs>]` | Auto-dispatches `run`, `run-pins`, or `run-wsp` from input header; with `--expect`, verifies provenance, standard hash, and byte-exact trace output (`hbm3-replay-result-0.1`) |
| `validate-profile` | `hbm3 validate-profile <profile.json>` | Validates a profile and prints its `kind`, `density_code`, `startup`, and validation summary |
| `act` | `hbm3 act <density-code> <rise1\|fall1\|rise2> <R0..R9>` | Queries the embedded Table 4 / Figure 17 `ACT` pin-slot catalog (e.g., `hbm3 act 0011 rise1 R5` → `"SID1"`) |
| `profiles` | `hbm3 profiles` | Pretty-prints all 16 embedded Table 4 address geometry definitions |
| `schedule` | `hbm3 schedule <synthetic.jsonl>` | Demonstrates raw `Kernel` `(at, delta, region, sequence)` ordering (`hbm3-scheduler-0.1`) without protocol checking |

**Exit codes and I/O guarantees**:
- `0`: Simulation or command succeeded.
- `1`: File I/O error, profile validation failure, or simulation stopped on violation/fault. Errors print to `stderr` naming `file:line: reason`.
- `2`: Invalid CLI flag or argument syntax.
- **Closed pipes**: All `stdout` writes go through fallible `BufWriter`s (`hbm3 run ... | head` exits cleanly without panicking on `EPIPE`), and `save` / `--vcd` never overwrite existing files.

---

## 3. Input JSONL Formats

All timestamps and durations in JSONL inputs are **unsigned integer femtoseconds (`fs`)**, strictly increasing line by line.

### 3.1 Command-Level Scenarios (`run`, `step`, `replay`)

Headerless JSONL; each line is one `InputBatch`:

```json
{"at": 0, "commands": [{"id": "act", "command": {"Activate": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "row": 7}}}], "writes": []}
{"at": 12000000, "commands": [{"id": "wr0", "command": {"Write": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "column": 3}}}], "writes": []}
{"at": 16000000, "commands": [], "writes": [{"transfer": "wr0", "index": 0, "beat": {"value": 305419896, "known_mask": 4294967295}}]}
```

- `commands`: Array of `{ "id": "<unique-nonempty-id>", "command": <Command> }`, sorted deterministically by `id` within the batch.
- `writes`: Array of `{ "transfer": "<write-id>", "index": 0..7, "beat": { "value": u32, "known_mask": u32, "metadata"?: { "value": u8, "known_mask": u8 } }, "raw"?: { "dbi"?: u8, "sev"?: u8 } }`. Beat `i` arrives at `T + WL × tCK + i × (tCK / 4)`.
- Optional per-batch arrays: `parities` (`{ "transfer", "index": 0..7, "value": Logic, "dbi"?: u8 }`), `ecc_reads` (vendor `ReadOutcome` per `READ`, at or before beat 0), and `ecs_cycles` (completed vendor `Auto ECS` cycles).

| `Command` Variant | JSON Serialization (Serde External Tag) |
|---|---|
| Row / Column Bank Ops | `{"Activate": {"bank": {"pc": 0, "sid": 0, "bank": 0}, "row": 7}}`, `{"Read": {"bank": {...}, "column": 3}}`, `{"Write": {...}}`, `{"ReadAuto": {...}}`, `{"WriteAuto": {...}}`, `{"Precharge": {"bank": {...}}}`, `{"RefreshBank": {"bank": {...}}}`, `{"RefreshManagementBank": {"bank": {...}}}` |
| PC-Wide Ops | `{"PrechargeAll": {"pc": 0}}`, `{"RefreshAll": {"pc": 0}}`, `{"RefreshManagementAll": {"pc": 0}}` |
| Mode Register Set | `{"ModeRegisterSet": {"address": 2, "value": 6}}` |
| Unit Commands | `"RowNop"`, `"ColumnNop"`, `"PowerDownEnter"`, `"PowerDownExit"`, `"SelfRefreshEnter"`, `"SelfRefreshHold"`, `"SelfRefreshExit"` |
| Lifecycle (`Initialize`) | `{"Initialize": {"action": {"PowerStable": {"reset_low": true, "wrst_low": true}}}}`, `"ClockStatic"`, `"ClockUnstable"`, `"ClockFloating"`, `"ReleaseReset"`, `"DrivePdeCnop"`, `"StartClock"`, `{"ExitPowerDown": {"wdqs_static": true}}`, `"Complete"`, `{"FunctionalReset": {"wrst_low": false}}` |
| Logical IEEE 1500 (`TestPort`) | `{"TestPort": {"event": {"Rising": {"select_wir": true, "capture": false, "shift": true, "input": "One"}}}}`, `{"Falling": {"select_wir": true, "update": true}}`, `"Reset"`, `"ReleaseReset"`, `{"Sensors": {"readings": {"global": {"celsius": 45, "valid": true}, "by_sid": [null, null, null, null]}}}` |
| Loopback Frame | `{"AwordLoopbackCycle": {"rise": [<19 Logic values>], "fall": [<19 Logic values>]}}` |

`Logic` serializes as `"Zero"`, `"One"`, `"X"`, or `"Z"`.

### 3.2 Single-Channel Pin Scenarios (`run-pins`, `step-pins`, `replay`)

Line 1 is the header; subsequent lines are timestamped pin-drive batches:

```json
{"schema": "hbm3-pin-input-0.1", "window_source": "synthetic Table 92 window", "until_fs": 41010000}
{"at": 0, "power_stable": false, "drives": [{"pin": "CK_t", "driver": "Controller", "value": "Zero"}, {"pin": "CK_c", "driver": "Controller", "value": "One"}]}
```

- `setup_fs` and `hold_fs` in the header are optional; CA `tIS`/`tIH`/`tCIPW` come from `profile.ca_input` (if provided in the header, they must match `profile.ca_input` exactly).
- `WRITE` `DQ`/`DBI`/`ECC`/`DPAR` transitions must center around `WDQS_edge + tWDQS2DQ_I + lane_offset` (`profile.write_input`), not around the raw `WDQS` edge.
- **Canonical pin names** (non-canonical forms such as `DQ05` or `DQ+5` are rejected):
  - Control & clocks: `CK_t`, `CK_c`, `RESET_n`, `WRST_n`, `R0`..`R9`, `C0`..`C7`, `ARFU`, `APAR`.
  - Data (`PC0` = lower half, `PC1` = upper half): `WDQS0_t`, `WDQS0_c`, `WDQS1_t`, `WDQS1_c`, `DQ0`..`DQ63`, `DBI0`..`DBI7`, `ECC0`..`ECC3`, `SEV0`..`SEV3`, `DPAR0`, `DPAR1`, `RD0`..`RD3`.
  - Physical IEEE 1500 (when `profile.wsp` is present): `WRCK`, `WSI`, `SelectWIR`, `CaptureWR`, `ShiftWR`, `UpdateWR`.
- Optional per-batch fields: `power_stable` (`bool`, required on `startup: Reset`), `ecc_reads`, `ecs_cycles`. See [`scenarios/generate_pin_rw.py`](../scenarios/generate_pin_rw.py) for programmatic waveform generation.

### 3.3 Hybrid WSP Scenarios (`run-wsp`)

Header `{"schema": "hbm3-wsp-input-0.1", "until_fs": <u64>}`, followed by `{"at": <u64>, "drives": [<WSP PinDrive>...], "mission"?: <InputBatch>}` where `mission.at == at`.

### 3.4 Multi-Channel Stack Scenarios (`run-stack` and `run-pin-stack`)

- **Command stack (`hbm3-stack-input-0.1`)**:
  - Line 1: `{"schema": "hbm3-stack-input-0.1", "channels": {"0": "../profiles/synthetic.json", "1": "../profiles/synthetic.json"}, "until_fs": 60000000}` (paths relative to the scenario file; channel indices `0..15` map to `a..p`).
  - Body lines (strictly increasing `at <= until_fs`): either a `StackBatch` (`{"at": T, "stack": [<StackEvent>...], "channels": {"0": <InputBatch>, ...}}` where `StackEvent` covers `PowerStable`, `PowerOff`, `ResetN`, `Port`, `CattripSensorTrip`, `RefreshBand`) or a runtime vendor repair outcome (`{"at": T, "channel": 0, "evidence": {"SelfRepair": ...} | {"Fuse": ...}}`).
- **Pin stack (`hbm3-pin-stack-input-0.1`)**:
  - Line 1: `{"schema": "hbm3-pin-stack-input-0.1", "channels": {"0": "..."}, "window_source": "...", "until_fs": N}`.
  - Body lines: `PinStackStep` (`at`, `shared` drives on `RESET_n`/WSP/`DA0..DA39`, per-channel `channels` drives where unavailable channels may only drive `"Z"`, `power_stable`, and optional `power_off`, `ecc_reads`, `ecs_cycles`, `repair_evidence`).

---

## 4. Output Trace and Diagnostic Schemas

Every trace stream emits:
1. **Line 1 (`type: "header"`)**: Schema identifier, `provenance` (`model_version`, `build_identity`, `standard`, `diagnostic_schema`, exact-byte `profile_sha256` and `input_sha256`, `act.json` digest), and per-domain scope flags (`not_checked` wherever a capability is unconfigured or unexercised by that input mode).
2. **Event records**:
   - Command trace (`hbm3-command-0.5`): raw `Observation` objects (`CommandAccepted`, `CommandCommitted`, `WriteBeatCommitted`, `ReadBeatProduced`, `AutoPrechargeStarted`, `WriteParityChecked`, `ReadParityProduced`, `DerrChanged`, `ReadSeverityProduced`, `ModeRegisterChanged`, `PowerStateChanged`, `InitializationStateChanged`, `FunctionalResetStarted`, `TestPortEvent`, `OperationCancelled`, `Diagnostic`, `Violation`, ...).
   - Pin trace (`hbm3-pin-trace-0.21`): tagged records (`observation` with both `observed_at` confirmation time and `event.at` protocol time, `pins` per-PC output snapshots showing Table 92 valid windows and inter-beat `X`, `ca_parity`, `ca_pins`, `wso`).
   - Stack traces (`hbm3-stack-trace-0.1` / `hbm3-pin-stack-trace-0.1`): channel-tagged `observation`, `wso`, `thermal` (`TEMP`/`CATTRIP`), `stack_fact`, `diagnostic`, and `fault` (isolated channel faults in `PinStack`).
   - *Note*: `OperationPlanned`, `FactConfirmed`, and `BackgroundStarted` expose internal ledger state for debugging; independent trace checkers should anchor on external input/output events rather than internal plan annotations.
3. **Final line (`type: "end"`)**: Reports `success`, requested/completed/confirmed horizons, `stopped` / `faulted` state, and any terminal error string.

---

## 5. Driving `hbm3-model` from Rust

Use the library crate directly for read-only legality queries (`evaluate`), `state_version` optimistic concurrency, interactive report pausing, dynamic clock epochs, or custom RTL testbench bridges:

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

    // Read-only compositional query + state fingerprint check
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
    assert_eq!(burst[0].known_mask, 0); // unwritten storage stays unknown
    Ok(())
}
```

Key entry points across session types:
- **Single-channel core (`device::Simulator`)**: `evaluate`, `evaluate_data_constraints`, `evaluate_timing_constraints`, `state_version`, `enqueue_batch`, `enqueue_if_version`, `step`, `run_until`, `inspect`, `read_memory`, `read_memory_evidence`, `start_clock_epoch`, `stop_clock`, `enqueue_refresh_band`, `declare_fuse_outcome`, `declare_self_repair_outcome`, `set_report_policy`, `resume_after_report`, `snapshot_bytes` / `from_snapshot_bytes`.
- **Single-channel pins (`act_pin_session::ActPinSession`)**: `with_data_strobes`, `advance`, `advance_with_power`, `next_completion`, `confirmed_until`, `drain_observations`, `drain_read_pins`, `drain_ca_outputs`, `drain_wso`, `boundary_outputs`, `snapshot_bytes` / `from_snapshot_bytes`.
- **Multi-channel (`stack::Stack` and `pin_stack::PinStack`)**: `Stack::new` / `enqueue` / `run_until`; `PinStack::new` / `advance(PinStackStep)`; `cattrip`, `temp`, `wso`, `arfm_agreement`, `faulted`, `declare_fuse_outcome`, `declare_self_repair_outcome`.

---

## 6. Shipped `profiles/` and `scenarios/` Pairing Matrix

Profiles enabling `refresh_accounting` or `ecs` require an explicit `--until-fs` horizon when run via `hbm3 run` or `hbm3 replay`.

| Profile (`profiles/`) | Paired Scenario(s) (`scenarios/`) | Runner & Horizon Notes |
|---|---|---|
| `synthetic.json` | `basic-rw.jsonl`, `pin-rw.jsonl`, `stack-rw.jsonl` | `run --until-fs 60000000`, `run-pins`, `run-stack` |
| `synthetic-pin-offsets.json` | `pin-offsets-rw.jsonl` | `run-pins` (`tDQSS = 150 ps`, `tWDQS2DQ_O = 2.3 ns`) |
| `synthetic-ap.json` | `read-ap.jsonl`, `preab-after-read-ap.jsonl` | `run --until-fs 150000000` |
| `synthetic-mrs.json` / `synthetic-init.json` | `mrs-latency.jsonl` / `initialize-read.jsonl` | `run` (`synthetic-init` uses `startup: Reset`) |
| `synthetic-refresh.json` / `synthetic-accounting.json` | `refresh-round.jsonl` / `refresh-debt.jsonl` | `run` (`refresh-debt`: `--until-fs 999000000`) |
| `synthetic-power-down.json` / `synthetic-self-refresh.json` | `power-down-read.jsonl` / `self-refresh-debt.jsonl` | `run --until-fs 36000000` / `--until-fs 2199000000` |
| `synthetic-pin-power.json` / `synthetic-clock-epoch.json` | `pin-power-rw.jsonl` / `clock_epoch` tests | `run-pins` (clock stop/restart; multi-period speed bins) |
| `synthetic-rfm.json` / `synthetic-arfm.json` | `rfm-rw.jsonl` / `arfm-rw.jsonl` | `run --until-fs 100000000` |
| `synthetic-dbi.json` / `synthetic-write-dbi.json` | `pin-dbi-rw.jsonl` / `pin-write-dbi.jsonl` | `run-pins` |
| `synthetic-ca-parity.json` | `pin-ca-parity-rw.jsonl` | `run-pins` |
| `synthetic-data-parity.json` / `synthetic-pin-data-parity.json` | `data-parity-rw.jsonl` / `pin-data-parity-rw.jsonl` | `run --until-fs 80000000` / `run-pins` |
| `synthetic-metadata.json` | `pin-metadata-rw.jsonl` | `run-pins` |
| `synthetic-ecc-read.json` / `synthetic-ecc-test.json` | `pin-ecc-read-rw.jsonl` / `pin-ecc-engine-test.jsonl` | `run-pins` |
| `synthetic-ecs.json` / `synthetic-ecs-coverage.json` | `ecs-rw-log.jsonl` / `ecs-supply-gap.jsonl` | `run --until-fs 1500000000` / `--until-fs 1000000000` |
| `synthetic-mode-register-port.json` | `mode-register-port-rw.jsonl` | `run --until-fs 80000000` |
| `synthetic-wdqs-alignment.json` / `synthetic-duty-cycle.json` | `pin-wdqs-alignment-rw.jsonl` / `pin-duty-cycle-rw.jsonl` | `run-pins` (`synthetic-duty-cycle` uses `tCK = 0.5 ns`) |
| `synthetic-device-id.json` / `synthetic-channel-id.json` | `device-id-rw.jsonl` / `channel-id-hbm-reset-rw.jsonl` | `run` |
| `synthetic-mbist.json` | `mbist.jsonl`, `mbist-hbm-reset-rw.jsonl`, `temperature-rw.jsonl` | `run` (logical `TestPort`) |
| `synthetic-wsp.json` | `wsp-mbist-reset-rw.jsonl` | `run-wsp` (`4002280000000 fs`) |
| `synthetic-joint-wsp.json` | `pin-wsp-mbist.jsonl` | `run-pins` (`550000000 fs`) |
| `synthetic-pin-initialization.json` | `pin-wsp-mbist-reset-rw.jsonl`, `pin-mbist-hbm-reset-rw.jsonl` | `run-pins` (4 ms physical `tINIT3` recovery) |
| `synthetic-pin-powerup.json` | `pin-powerup-rw.jsonl`, `pin-stack-fault.jsonl` | `run-pins` / `run-pin-stack` (`startup: Reset`) |
