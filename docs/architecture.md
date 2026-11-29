English | [简体中文](zh-CN/architecture.md)

# Architecture and Internals

This document explains how an external command or pin transition becomes a causal device consequence inside `hbm3-protocol`, how the shared constraint ledger derives cross-operation interactions without per-command special cases, and how the Rust workspace is organized.

For the normative HBM3 behavior modeled by each subsystem, see [Protocol Model Reference](protocol-reference.md). For CLI workflows, wire schemas, and Rust API examples, see [CLI, Schemas, and Rust API](usage-and-api.md).

---

## 1. Design Thesis: Simulation vs. Static Checking

Protocol verification tools for DRAM often take the form of **table-driven checkers**: given a decoded command stream, they look up the previous command on the same bank or channel and check `now - last >= delay`. A checker answers *"is this command legal right now?"*, maintains no array data, and does nothing when no new command arrives.

`hbm3-protocol` is a **discrete-event behavioral simulator**. It answers *"what happens to the device if this input arrives?"* That distinction governs every architectural boundary in the codebase:

1. **Time advances autonomously.** Even with zero new host inputs, advancing time emits scheduled READ beats and `RDQS` edges, fires internal auto-precharge (`AP`), finishes precharge and refresh windows, confirms setup/hold apertures, flips `ECS` error-counter windows, and fails overdue controller obligations (such as a missing `WDQS` edge or an exceeded `9 × tREFI` refresh deadline).
2. **Composite hazards emerge from shared facts rather than enumerated pairs.** In JESD238B.01 Table 33, a same-bank `WRITE → READ with Auto-Precharge (RDA)` requires `WL + 2 + max(ceil(tWR / tCK) - tRTP, tWTR)`. Checking `tWTR` alone accepts an early `RDA` whose scheduled `AP` later closes the row while write recovery is still active. Here, `WRITE` publishes a `RowCloseReady` restriction on `Capability::CloseRow`, and `RDA` attaches a `forecast` `CloseRow` requirement at its planned `AP` start; the ledger rejects the conflict at decode time without `WRITE`-specific branches inside `READ` or `PRE`.
3. **Legal parallelism is preserved by narrow scoping.** Row and column buses (`R[9:0]` and `C[7:0]`) are semi-independent, `PC0` and `PC1` own independent 32-bit `DWORD` data paths, and a bank is not a mutex: explicit `PRE` alongside an already scheduled `AP`, or `PDE` while bank-internal `ACT`/`PRE`/`REF` recovery is still running, remain legal wherever JESD238B.01 permits them.
4. **Errors have typed execution consequences.** A CA parity error on `R/C` pins drives `AERR` after `tPARAC` while **still executing** the decoded command (§6.4.1). An unknown bit (`X`/`Z`) on a `WRITE` beat commits unknown storage masks and emits a `DataUncertainty` report without aborting subsequent beats or `AP`. Diagnostic reporting, device state transitions, and host stopping policy are orthogonal.

---

## 2. System Overview

```mermaid
flowchart TD
    CLI["hbm3 CLI<br/>run / step / replay · run-pins / step-pins · run-wsp · run-stack / run-pin-stack"]
    CLI -->|InputBatch| Sim["Simulator<br/>(single-channel core, device.rs)"]
    CLI -->|PinDrive + power/ECC/ECS| Pin["ActPinSession<br/>(CA/DWORD + joint WSP, act_pin_session.rs)"]
    CLI -->|WSP PinDrive + InputBatch| Wsp["WspPinSession<br/>(physical WSP + logical mission, wsp.rs)"]
    CLI -->|StackBatch| Stack["Stack<br/>(multi-channel command container, stack.rs)"]
    CLI -->|PinStackStep| PinStack["PinStack<br/>(multi-channel pin container, pin_stack.rs)"]

    Pin -->|confirmed commands, beats, strobe & clock evidence| Sim
    Wsp -->|confirmed PortEvent + InputBatch| Sim
    Stack -->|per-channel Simulator + DeviceState| Sim
    PinStack -->|per-channel ActPinSession + DeviceState| Pin

    Sim --> Kernel["Kernel&lt;Event&gt;<br/>(time, delta, region, sequence — sim.rs)"]
    Sim --> Ledger["Ledger<br/>(plans, facts, obligations, resources, provenance — contracts.rs)"]
    Sim --> Eval["CommandDecision<br/>(shared query & commit evaluator — command_evaluation.rs)"]
    Sim --> Sub["Protocol Subsystems<br/>registers · lifecycle · refresh/RFM · memory/DBI/parity · ECC/ECS · training · IEEE 1500 · repair · loopback"]
```

Every execution mode converges on the single-channel `Simulator`:
- **Command-level** (`Simulator`, `Stack`) injects decoded `Command` envelopes and logical `WriteInput` / `WriteParityInput` beats directly.
- **Pin-level** (`ActPinSession`, `PinStack`) resolves four-state drivers on physical bumps, checks `tIS`/`tIH`/`tCIPW` and `tWDQS2DQ_I`/`tDIVW`/`tDIPW` sampling windows, assembles multi-edge `R`/`C` commands, tracks `WDQS`/`RDQS` strobe trains, and submits confirmed evidence into `Simulator`.
- **Hybrid WSP** (`WspPinSession`) samples physical IEEE 1500 `WRCK`/`WRST_n` pins alongside logical mission batches on the same `Simulator`.

---

## 3. Discrete-Event Kernel (`sim.rs`)

### 3.1 Time Representation

Simulation time uses integer femtoseconds (`SimTime(pub u64)`) paired with a distinct duration newtype (`SimDuration(pub u64)`). Floating-point time and wall-clock clocks are never used, and release builds retain integer overflow checks (`overflow-checks = true` in [`Cargo.toml`](../Cargo.toml)). Because BL8 data beats step at `1 UI = tCK / 4`, every configured `ck_period_fs` must be a positive multiple of `4 fs` and at most `20 ns` (JESD238B.01 Table 92 `tCK(max)`).

### 3.2 Event Keys and the Ten Execution Regions

All scheduled work—inside `Simulator`, `ClockMonitor`, `ActPinSession`, and `hbm3 schedule`—runs on `Kernel<T>`, ordered lexicographically by `EventKey { at, delta, region, sequence }`:

| Order | `Region` | Scheduled Work & Causal Role |
|---:|---|---|
| 0 | `AsyncReset` | Asynchronous `RESET_n` assertion and `PowerStable` declarations; preempts every device completion or output at the same timestamp |
| 1 | `Completion` | Internal milestones (`Milestone`), `PrechargeDone`, `RefreshDone`, `BackgroundDone`, `EcsPeriod` rollover, and `ChannelIdOutput` transitions |
| 2 | `Drive` | External pin driver updates arriving at timestamp `at` |
| 3 | `Resolve` | Four-state multi-driver bus resolution and differential pair crossover detection |
| 4 | `Sample` | Mission command batch admission, sampled `WRITE` data/parity beats, external `ecc_reads`/`ecs_cycles`, and `ClockEpoch` / `ClockStop` events |
| 5 | `Evaluate` | Command decoding (`Decode(Issued)`) on the final bus slot of a multi-edge command |
| 6 | `Commit` | Atomic state installation, `ObligationDue` beat fulfillment/audit, and `WriteBeatCommitted` / `ReadBeatProduced` emission |
| 7 | `Audit` | Post-output deadline audits (`RefreshAudit`, `DerrBoundary`, `EcsScanDue`) |
| 8 | `Wrapper` | IEEE 1500 `TestPort` events, sampled `WSP` operations, and `AwordLoopbackCycle` frames (mission-first ordering at equal timestamps) |
| 9 | `Release` | `RESET_n` deassertion (`ReleaseReset`) and `PDE`/`SRE` first-edge qualification (`PowerEntryCheck`), preventing zero-width reset glitches when `RESET_n` and `HBM_RESET` hand over at the same instant |

`sequence` provides deterministic tie-breaking only; same-timestamp protocol semantics never rely on insertion order. When handling an event at `(at, delta, r)` schedules a new event at `at` in region `r' <= r`, the kernel places it into `delta + 1` (`r' > r` stays in `delta`). Exceeding `DELTA_LIMIT = 1024` at one timestamp aborts with an internal zero-time loop error.

### 3.3 `open_through` vs. `seal`

`Simulator::run_until(t)` executes `open_through(t)` followed by `seal(t)`:
- `open_through(t)` drains all event groups with `at <= t` while leaving timestamp `t` open for zero-delay co-simulation reactions in higher deltas.
- `seal(t)` closes all timestamps `<= t` (rejecting any subsequent input at `<= t`), finalizes time-elapsed repairs (`tSLREP`/`tHLREP`/`tSREP`/`tHREP`), and runs bounded plan retirement and compaction.

---

## 4. Command Lifecycle Inside `Simulator` (`device.rs`, `transaction.rs`)

### 4.1 Parameter Binding (`Issued`)

When a command enters admission at its starting `CK` edge, `Simulator` captures an `Issued` snapshot of the active mode registers (`MR0`, `MR7`, `MR8`, `MR9`, `RL`, `WL`, `WR`, `RAS`, `RTP`, `PL`, `CAPAR`) and the current `ClockEpoch` (`tCK` and phase origin). Subsequent `MRS` or `MODE_REGISTER_DUMP_SET` updates bind new commands without retroactively mutating in-flight operations.

### 4.2 Admission vs. Execution (`enqueue_batch` → `accept_input`)

1. **`enqueue_batch`**: Validates feature flags, address bounds, monotonic timestamps, and unique command IDs; normalizes `ReadAuto`/`WriteAuto` into `Read`/`Write` with an `auto_precharge` flag; splits `Initialize`, `TestPort`, and `AwordLoopbackCycle` into their respective regions; and records an `InputObserved` `ControlFact`. `InputObserved` is an input receipt, not proof of acceptance or execution.
2. **`accept_input` (`Region::Sample`)**: Reserves row/column half-cycle bus slots atomically across the batch (`ACT` claims 3 row slots: `rise1`, `fall1`, `rise2`; `RD`, `WR`, `MRS`, `CNOP`, `PDE`, `SRE`, and `SelfRefreshHold` claim 2 slots; `PREpb`, `PREab`, `REF`, `RFM`, and `RNOP` claim 1 slot). `Decode(Issued)` is scheduled at the command's **final** slot in `Region::Evaluate`, while `PDE`/`SRE` also schedule `PowerEntryCheck` on their **first** edge so entry legality cannot borrow recovery that finishes half a cycle later.

### 4.3 Immutable Group Decode and Peer Compatibility (`commit_decodes`)

All `Decode(Issued)` events sharing `(at, delta, Region::Evaluate)` are evaluated as a single atomic group:

1. **`prepare_decode(&self)`**: Runs the shared `assess_command` evaluator against an **immutable** view of `Simulator`. No candidate sees partial mutations from an earlier sibling in the same group. Each allowed candidate produces a `PreparedCommand` containing proposed bank transitions, `OperationPlan`, scheduled events, register/lifecycle updates, and `BackgroundFact`s.
2. **`check_command_peers` (`transaction.rs`)**: Each candidate declares a `StateContract { requirements, effects }` with explicit timestamps (for example, `ACT` requires `Idle` at its second rising edge, `RD`/`WR` require `Active` at decode, `PRE` requires `NotRefreshing`). Two peers conflict if and only if one peer's effect falsifies another's requirement at or before its required timestamp, or two effects write incompatible states to the same subject at the same instant. Each candidate's data requirements are also checked against a temporary ledger containing its peers' proposed plans.
3. **`apply_prepared(&mut self)`**: Only after every candidate and peer check succeeds does `Simulator` install state transitions, commit `OperationPlan`s to `Ledger`, schedule `Milestone` and `ObligationDue` events, and emit `CommandCommitted`.

### 4.4 Rollback Isolation (`step_group`)

Before evaluating new command candidates at timestamp `t`, `step_group` independently validates and records incoming transfer evidence (`writes`, `parities`, `ecc_reads`, `ecs_cycles`) belonging to **previously accepted** operations. Only afterward does it take the candidate rollback snapshot. Consequently:
- A rejected new command at `t` rolls back the candidate group cleanly without erasing valid `WRITE` beats or `ECC` outcomes arriving at `t`.
- Properly formatted `WRITE` beats or `ECC` outcomes arriving at the exact slot of an operation cancelled by an earlier reset or destructive IEEE 1500 update are ignored with `InputIgnoredAfterCancellation`, whereas malformed or misaddressed inputs remain `InputError`s.

---

## 5. The Shared Ledger and Compositional Evaluation

### 5.1 Ledger Primitives (`contracts.rs`, `background_facts.rs`)

| Type | Role |
|---|---|
| `OperationPlan` | Authoritative compiled plan for one column transfer: `facts`, `resources`, `obligations`, `restrictions`, `requirements`, `scheduled_close` (`AP`), `mode_snapshot`, and physical edge bindings |
| `Fact` | Causal milestone (`DataStart`, `DataEnd`, `RowCloseReady`, `ReadSameGroupReady`, `ReadOtherGroupReady`, `PowerDownReady`, `SelfRefreshReady`, `ModeRegisterReady`, `AutoPrechargeStart`, `AutoPrechargeDone`, `ParityStart`, `ParityEnd`, `WriteParityDisableReady`) with `Status` |
| `Status` | Exactly four states: `Planned`, `Confirmed`, `Failed { reason }`, `Cancelled { at, reason }` |
| `Obligation` | Exact-timestamp commitment (`Controller` beat/parity input or `Device` beat/parity output) |
| `Restriction` | Producer rule: *"`Capability` in `Scope` is unavailable until `Fact` is confirmed"* (`CloseRow`, `ReadColumn`, `PowerDown`, `SelfRefresh`, `DisableWriteParity`, `ProgramModeRegister`) |
| `Requirement` | Consumer query: *"Candidate needs `Capability` in `Scope` at timestamp `t`"* (`forecast = true` for future scheduled effects such as `AP`) |
| `ResourceClaim` | Half-open `[start, end)` intervals per PC for logical `Dq`/`Dpar` bursts and physical `DqDevice`/`DqHost`/`DparDevice`/`DparHost` bus occupancy |
| `BackgroundFact` | Execution windows for `REFab`, `REFpb`, `SelfRefresh`, and `EccEngineTest`; refresh debt accounting and `Auto ECS` supply checks project directly from these facts rather than maintaining drifting shadow counters |
| `ControlFact` & `state_sources` | Provenance map (`StateSubject -> FactRef`) recording which accepted command, reset, or WDR update last wrote each bank, mode register, or power state |

Every timing bound carries a `RuleRef { rule, source, parameters }` linking each parameter back to `ParameterOrigin::{Standard, Profile, ModeRegister, Command}`.

### 5.2 Decision Statuses and Conditional Earliest Start (`decision.rs`)

`Ledger::evaluate` and `assess_command_with` aggregate blockers under a total precedence order:

```text
Unsupported > NeedsAction > Indeterminate > BlockedUntil > Allowed
```

- **`Allowed`**: All state, bus, timing, resource, and ledger constraints hold.
- **`BlockedUntil`**: Only solvable time delays remain; `conditional_earliest_start` gives the maximum lower bound across blocking rules.
- **`Indeterminate`**: Required evidence is missing—either prior controller `WRITE` data has not arrived yet, a speed-bin latency/timing parameter is undeclared for the active clock period, or an unconfirmed command is still queued ahead on a shared resource.
- **`NeedsAction`**: Waiting will never make the command legal (for example, the target bank is closed/open in the wrong state, a prior required beat failed, `RAA` reached `RAAMMT`, or a destructive IEEE 1500 instruction requires `RESET_n`). Failed bounds contribute **no** `conditional_earliest_start`.
- **`Unsupported`**: The command or mode combination lies outside the modeled scope or enabled profile features.

`conditional_earliest_start` is strictly a **conditional lower bound, not an execution guarantee**: future arrivals, clock-edge alignment, or bus slot occupancy may push actual execution later.

### 5.3 Shared Query and Commit Pipeline (`command_evaluation.rs`)

`Simulator::evaluate(at, candidate)` (read-only) and `prepare_decode` (live commit) execute the exact same 14-step `assess_command_with` pipeline without running a throwaway clone of the simulator:

1. Hard gates (Table 133 reset-required state, `CHANNEL_DISABLE`, Table 133 note 4 repair/DA device lock, active `CHANNEL_ID`).
2. Soft gates (post-repair idle requirement, `tOZCHN`, `MODE_REGISTER_DUMP_SET` `tUPDMRS`).
3. Initialization `Ready` check.
4. Bus checks (`CK` epoch grid alignment, R/C slot collisions, `MRS` `RNOP` row window, Table 32 falling-edge `PRE` adjacency).
5. Low-power state and transitions (`PDE`/`PDX`/`SRE`/`SRX`, `tXP`, `tXS`, `tXSMRS`/`tXSMRSF`, 5-cycle clock restart stability, `tPD`/`tCKSR`).
6. Typed command-interval operators (`Core`, `Mrs`, and `Refresh` families in `timing.rs` / `timing_bindings.rs`, including cycle-counted intervals across clock stops).
7. Mode-specific command-set gates (`WDQS` alignment training, `DCM`, `ECC` test mode, `DWORD`/`AWORD` loopback, speed-bin `RL`/`WL`/`PL` applicability).
8. Bank state predicates (projecting pending `PRE`, `REF`, and evidence-backed `AP` completions when called in read-only `forecast` mode).
9. Pending same-bank `AP` barrier checks.
10. Column `OperationPlan` compilation (`column_plan::compile`), `Ledger::evaluate` capability/resource intersection, and binding `checked_facts` onto `AP`'s causal dependencies.
11. Data-completion gates for `PDE`, `MRS`, and `SRE`.
12. Transactional control evaluation (`assess_control`: `RFM`/`RAA` accounting, `MRS` field validation, `REFpb` per-SID round barriers, refresh debt, `SRE`/`SRX`).
13. Queued-command uncertainty check (in `forecast` mode, unexecuted queued commands sharing the target scope downgrade the result to `Indeterminate`).
14. Enrichment of blockers with causal write-fault and physical-strobe fault references.

`Simulator::state_version()` hashes the complete legality view (excluding array payload values, which cannot alter command legality) with SHA-256; `Simulator::enqueue_if_version(batch, version)` rejects stale-view submissions atomically.

### 5.4 Worked Walkthrough: `WRITE → READ with Auto-Precharge`

Consider `tCK = 1 ns`, `WL = 4`, `tWR = 20 ns`, `tWTR = 4 nCK`, and `tRTP = MR5.RTP = 4 nCK` on an open bank (`docs/review-cases/write-rda-recovery.json`):

1. **`WRITE` at `100 ns`**: Compiles `DataStart = 104 ns`, `DataEnd (E) = 106 ns` (depending on 8 controller beat obligations), and `RowCloseReady = E + tWR = 126 ns` restricting `(Capability::CloseRow, Scope::Bank(b))`.
2. **Candidate `RDA` at `110 ns`**: Satisfies `tWTR` (`110 >= 106 + 4`), but compiles `AutoPrechargeStart = 114 ns` with a `forecast` `CloseRow` requirement at `114 ns` plus an explicit `Table33.WRITE_RDA` requirement. `Ledger::evaluate` intersects `114 ns` against `RowCloseReady = 126 ns`, returning `BlockedUntil` with `conditional_earliest_start = 110 + (126 - 114) = 122 ns`. In live execution, `110 ns` is rejected with zero residual plans or `AP` timers.
3. **Candidate `RDA` at `122 ns`**: Allowed; `AutoPrechargeStart = 126 ns` records `write:RowCloseReady` in `close.dependencies`.
4. **Autonomous execution at `126 ns`**: If all 8 `WRITE` beats arrived and confirmed `DataEnd`, `Milestone` confirms `RowCloseReady` and starts `AP` (`AutoPrechargeStarted`). If beat 7 was missing at `105.75 ns`, `ObligationDue` marked beat 7 `Failed`, propagating failure through `DataEnd → RowCloseReady → AutoPrechargeStart`; at `126 ns`, `Milestone` emits `FactEffectSuppressed` instead of closing a bank with uncompleted write recovery.

### 5.5 Bounded Retention (`retire_completed` and `compact`)

Long simulations cannot retain every `OperationPlan` indefinitely. During `seal(t)`, `Ledger::retire_completed` retires finished plans once past the timing retention horizon while keeping:
- Any plan still cited by an incomplete `AutoPrecharge` dependency (`plan_retirement` invariant), and
- One dominant producer per `(Capability, Scope)` frontier so future causal diagnostics still resolve their `FactRef`s.

Older terminal plans are folded into compact summaries (`Ledger::compact`), keeping active column-plan memory independent of stream length (inspectable via `Simulator::retention()`).

---

## 6. Four-State Logic, Data Trust, and Diagnostics

### 6.1 Bus Resolution and Sparse Storage (`pins.rs`, `memory.rs`, `data_trust.rs`)

- **Four-state logic**: `Logic::{Zero, One, X, Z}`. `PinBus::resolve` tracks individual `Driver`s (`Controller` vs. `Device`): multiple non-`Z` drivers constitute bus contention even when driving identical logic levels, and opposing levels resolve to `X`. `DifferentialReceiver` recognizes edges only on clean complementary crossovers (`(0,1) ↔ (1,0)`).
- **Sparse array storage**: `SparseMemory` allocates pages lazily on write by `(channel, pc, sid, bank, row, column)`. Each `Beat` stores `value: u32`, `known_mask: u32`, and `metadata: Metadata` (2 bits/UI with its own known mask). Unwritten addresses default to `known_mask = 0` (unknown), never zero-filled.
- **Value certainty vs. protocol trust**: `DataEvidence` separates bit-level `UnknownBits` causes (`Uninitialized`, `InputUnknown`, `Mbist`, `WrapperDestructive`, `EccEngineTest`, `TransferFailure`, `SamplingFault`, ...) from `WriteFault` / `PhysicalWriteFault` protocol violations. A beat whose strobe violated hold or arrived with extra edges carries explicit fault provenance even if bits were previously known.

### 6.2 Diagnostics and Host Policy (`response.rs`)

Diagnostics follow schema `hbm3-diagnostic-0.37` and enforce an invariant at creation (`record_diagnostic`): every `FactRef` in `causes` must resolve in the ledger and every `RuleRef` must carry source metadata, or the diagnostic must declare a typed `EvidenceLimit`.

| Condition | `DiagnosticKind` | `DeviceConsequence` | Host Action |
|---|---|---|---|
| Precondition, timing, or bus rejection | `CandidateRejected` | `CandidatesRejected` (no state committed) | `Stop` (`StrictStop`) or `Continue` (`RejectAndContinue`) |
| Malformed/unbound transfer input | `InputError` | `InputEvidenceRejected` | Per `ViolationPolicy` |
| Missing controller beat or strobe edge | `ExternalObligationFailed` | `ObligationFailed` / `PhysicalWriteFailed` | `Stop`, or mark beat unknown under `InvalidateBeatAndContinue` |
| Unknown (`X`/`Z`) bits in `WRITE` data | `DataUncertainty` | `DataCommitted` (transfer & `AP` proceed) | `Continue` or `Pause` (`ReportPolicy`) |
| Write data parity mismatch | `DataParity` | `ParityReported` (`DERR` scheduled, data written) | `Continue` or `Pause` |
| CA parity error or invalid `APAR` | `CaParity` | `CaParityReported` (command executes; `AERR` if enabled) | `Continue` or `Pause` |
| Insufficient `REFab` supply in `tECS` | `EcsSupply` | `EcsSupplyInsufficient` | `Continue` or `Pause` |
| Cross-channel `ARFM` disagreement / rollback | `DeviceCoupling` | Stack report or withdrawn step | Continues on `ARFM` report; stops on withdrawn broadcast |
| Broken simulator invariant | `InternalError` | `InternalFailure` | Unconditional `Stop` (never recoverable via `resume_after_report`) |

---

## 7. Physical Pin Pipeline (`act_pin_session.rs`, `wsp.rs`)

### 7.1 Four Distinct Notions of Time

Physical pin simulation keeps four timestamps strictly separate:
1. **Physical event time (`at`)**: When a `CK`, `WDQS`, or `WRCK` crossover occurs on the bump.
2. **Window confirmation time (`hold_until`)**: When setup, hold, and minimum pulse-width checks close (`s + max(tIH, tCIPW - tIS)` for CA; latest `lane_latch + max(hold, tDIPW - setup)` for `WRITE`).
3. **Cross-domain confirmation frontier (`confirmed_until`)**: How far the core `Simulator` can safely advance (`at - hold`, further clamped before any open physical write latch or pending `WSP` port edge that could affect the channel).
4. **Constraint-permitted time**: The protocol time derived by `Ledger` and `timing` rules.

In pin traces (`hbm3-pin-trace-0.21`), each observation carries both `observed_at` (when confirmation delivered it) and `event.at` (its protocol reference time).

### 7.2 Per-Timestamp Pipeline and Polling Independence

`ActPinSession` schedules its own `Kernel<PinWork>` through `Resolve → Sample → Evaluate → Commit → Audit` at each active timestamp and registers typed wakeup events (`WakeSource`) for every pending hold window, delayed `WRITE` lane latch, `READ` valid/invalid window boundary, `EXTEST`/`CHANNEL_ID`/`tCHDIS` output transition, `CK` edge deadline, and core event. Advancing directly from `0` to `100 ns` produces the exact same state, fault timestamps, and waveforms as polling every femtosecond.

Physical `WRITE` and `READ` `WDQS` edges are registered in `Ledger` (`declare_physical_edges`) and audited at their own deadlines (`assess_physical_edge`), preventing recovery or `AP` milestones from confirming merely because logical wall-clock time elapsed without strobes.

---

## 8. Multi-Channel Containers (`stack.rs`, `pin_stack.rs`)

JESD238B.01 §3 and Tables 93/134 note 1 specify that channels operate with independent `CK` domains and no cross-channel AC timing relationships, while sharing power, `RESET_n`, the IEEE 1500 port, `CATTRIP`, and `TEMP[1:0]`.

- **`Stack` (command-level)** and **`PinStack` (pin-level)** instantiate one `Simulator` / `ActPinSession` per available channel (`a = 0 .. p = 15`), set `DEVICE_ID.CHANNEL_AVAILABLE` from the populated channel map, and enforce floating (`Z`) pins on unavailable channels in `PinStack`.
- **Cross-channel coupling via `Scope::Device` facts**: Channels never read each other's banks or queues directly. Shared state (`RESET_n || HBM_RESET`, sticky sensor + `MR7 OP7` ORed `CATTRIP`, `TEMP` refresh-band multipliers, `ARFM` level agreement, `WOSC`, `DA` lockout/selection, and Table 133 note 4 hard/self-repair device locks) flows exclusively through `DeviceState` and `StackFact` records citing `Cause::ChannelFact { channel, fact }`.
- **Global time-step transactions**: Any step carrying a shared/broadcast input or triggering a device-wide lock violation is atomic: if one channel rejects it, all channels roll back to the pre-step snapshot and the failure is recorded as a `withdrawn` `StackDiagnostic` without polluting committed traces.
- **Narrow channel-local fault isolation (`PinStack`)**: When a channel fails solely from its own channel-local input or deadline—with no shared input still inside its hold window and no active device-level coupling (`DA`, repair lock, `ARFM`, `MR7` force bit, or `EXTEST` on thermal channels `n`/`o`)—only that channel enters `faulted` (`WSO = X`, subsequent local drives logged as unassessed) while healthy channels continue. A subsequent `power_off` step rebuilds all channels, retaining hard lane/row fuses and consumed fuse capacity while clearing soft state, `DA` lockout, `CATTRIP` sensor latches, and faults.

---

## 9. Snapshots, Build Identity, and Reproducibility

Every session container (`Simulator`, `ActPinSession`, `WspPinSession`, `Stack`, `PinStack`) supports deterministic binary serialization (`snapshot_bytes` / `from_snapshot_bytes`) framed by [`snapshot.rs`](../crates/hbm3-model/src/snapshot.rs):

```text
magic_bytes ‖ SHA-256(payload) ‖ bincode(compatibility_identity, state)
```

| Container | Magic Header |
|---|---|
| `Simulator` | `HBM3-SNAPSHOT-39\0` |
| `ActPinSession` | `HBM3-PINSTATE47\0` |
| `WspPinSession` | `HBM3-WSPSTATE37\0` |
| `Stack` | `HBM3-STACK-29\0` |
| `PinStack` | `HBM3-PINSTACK-35\0` |

[`crates/hbm3-cli/build.rs`](../crates/hbm3-cli/build.rs) computes `hbm3-build-identity-0.1` at compile time by length-prefix hashing all `.rs` and `.json` files in `Cargo.toml`, `Cargo.lock`, `rust-toolchain.toml`, `crates/*/src`, and `spec-data/`, alongside `rustc -vV` and target/optimization flags. `hbm3 resume` and `hbm3 replay --expect` verify this identity plus exact SHA-256 digests of the profile and input file bytes.

---

## 10. Codebase Map and Extension Rules

### 10.1 `crates/hbm3-model/src/`

`lib.rs` exposes public subsystem modules; several large `impl` blocks are split via `#[path]` submodules (for example, `device.rs` pulls in `command_evaluation`, `decision_sources`, `ecs_execution`, `initialization_evaluation`, `test_port_evaluation`, `mode_register_port`, `lane_repair_port`, `row_repair_port`, `loopback_port`, and `misc_port`; `contracts.rs` pulls in `background_facts.rs`; `lifecycle.rs` pulls in `initialization_contract.rs`).

| Subsystem | Source Files | Responsibility |
|---|---|---|
| **Kernel & Types** | `types.rs`, `sim.rs`, `clock.rs`, `snapshot.rs` | `SimTime`/`SimDuration`, 10-region `Kernel`, drift-free `RationalClock`, SHA-256 snapshot framing |
| **Configuration & Catalog** | `config.rs`, `act.rs`, `device_id.rs`, `registers.rs` | `hbm3-profile-0.1` validation, embedded `act.json` catalog, `DEVICE_ID` encoding, `MR0–15` semantics |
| **Core & Ledger** | `device.rs`, `transaction.rs`, `contracts.rs`, `background_facts.rs`, `column_plan.rs`, `timing.rs`, `timing_bindings.rs`, `command_evaluation.rs`, `control_evaluation.rs`, `decision.rs`, `decision_sources.rs` | Single-channel `Simulator`, peer `StateContract`s, `OperationPlan` compilation, `Ledger`, interval/rolling-window operators, `CommandDecision` |
| **Lifecycle & Clocks** | `lifecycle.rs`, `initialization_contract.rs`, `initialization_evaluation.rs`, `pin_initialization.rs`, `clock_edges.rs`, `clock_monitor.rs`, `pin_power.rs` | §4.1/§4.3 reset & cold-boot state machine, Table 7 bounds, `ClockEdges` cycle counting, `ClockMonitor` epoch/stop/restart tracking |
| **Data, Parity & ECC** | `memory.rs`, `data_trust.rs`, `dbi.rs`, `data_parity.rs`, `ca_parity.rs`, `ecc.rs`, `ecc_test.rs`, `ecs.rs`, `ecs_execution.rs`, `response.rs` | Sparse BL8+metadata storage, DBIac, `DPAR`/`DERR`, `CAPAR`/`AERR`, On-Die ECC `SEV`, ECC test mode, Auto ECS, typed `Diagnostic`s |
| **Refresh & Thermal** | `refresh.rs`, `duration_bounds.rs`, `rfm.rs`, `thermal.rs` | Per-SID rounds & Table 34 counter, refresh debt, `tRAS(max)`/`tPD(max)`, `RFM`/`ARFM` RAA, `TEMP` & `CATTRIP` |
| **Pin Layer & Training** | `pins.rs`, `sampling.rs`, `clocked.rs`, `act_assembler.rs`, `row_assembler.rs`, `column_assembler.rs`, `write_strobe.rs`, `read_strobe.rs`, `read_pins.rs`, `act_pin_session.rs`, `wdqs_alignment.rs`, `duty_cycle.rs` | Four-state bus, `tIS`/`tIH`/`tCIPW` & delayed `tWDQS2DQ_I` samplers, R/C assemblers, strobe receivers, Table 92 READ windows, alignment & `DCM`/`DCA` |
| **IEEE 1500 & Stack** | `ieee1500.rs`, `wsp.rs`, `test_port_evaluation.rs`, `mode_register_port.rs`, `lane_repair.rs`, `lane_repair_port.rs`, `row_repair.rs`, `row_repair_port.rs`, `loopback.rs`, `loopback_port.rs`, `boundary.rs`, `wosc.rs`, `misc_port.rs`, `stack.rs`, `pin_stack.rs` | Logical & physical `WSP`, `MBIST` shell, `10h` MR dump/set, lane/row/self repair, `AWORD`/`DWORD` MISR/LFSR, 122-bit `EXTEST`, `CHANNEL_DISABLE`, `WOSC`, `DA`, `Stack` & `PinStack` |

### 10.2 `crates/hbm3-cli/src/` and Test Suites

- **CLI modules**: `main.rs` (dispatch, `validate-profile`, `act`, `profiles`, `schedule`), `run.rs`, `pin_run.rs` (plus VCD writer), `wsp_run.rs`, `stack_run.rs`, `pin_stack_run.rs`, `step.rs`, `pin_step.rs`, `checkpoint.rs`, `replay.rs`, `provenance.rs`, `files.rs`.
- **Integration tests (`crates/hbm3-model/tests/` and `crates/hbm3-cli/tests/`)**: Organized into hand-calculated standard-anchor suites (`write_contracts`, `reset_defaults`, `ca_parity_independent`, `pin_adapter_properties`, `same_time_boundaries`, `same_time_rulings`), fixed-seed generative & shrinking suites (`generated_combinations`), command-vs-pin differential suites (`differential`, `differential_features`, `differential_init_stack`, `differential_rejections`), per-subsystem suites (`clock_epoch`, `frequency_change_latency`, `turnaround`, `lane_repair`, `row_repair`, `loopback`, `pin_loopback`, `extest`, `channel_disable_wosc_da`, `pin_boundary_disable`, `stack`, `pin_stack`, ...), and CLI integration tests (`cli_errors`, `checkpoint_cli`, `pin_checkpoint_cli`, `pin_cli`, `joint_pin_cli`, `pin_initialization_cli`, `stack_cli`, `pin_stack_cli`, `provenance_cli`, `replay_cli`, `step_cli`).

### 10.3 Seven Invariants for Extending the Model

1. **Parameters live in `Config`, never as magic constants**: Add sourced `Parameter` fields to `config.rs` and validate units, bounds, and `EvidenceKind` in `Config::validate`.
2. **Express interactions through plans and facts**: Producers emit `Fact`s, `Restriction`s, `ResourceClaim`s, or `BackgroundFact`s; consumers declare `Requirement`s or `timing_bindings.rs` rules. Never scan command history ad hoc inside a consumer.
3. **Keep unknown states explicit**: Where JESD238B.01 or a profile omits a parameter or vendor behavior, return `Indeterminate`, `Unsupported`, or `Logic::X` with a cited `RuleRef`.
4. **Preserve cancellation finality**: Route resets and Table 133 destructive updates through `cancel_pending` / `reset_mission_state` so cancelled timers, strobes, or queued outputs can never revive later.
5. **Keep protocol judgment in `Simulator`**: Pin-layer components resolve levels, apertures, and serial shifts into typed evidence; protocol legality and dependency propagation stay in the core.
6. **Bump snapshot magics on state layout changes**: Any field addition/change on a serializable session type requires incrementing its `HBM3-*` magic string and verifying `snapshot + restore == continuous run`.
7. **Test against independent standard formulas**: Derive expected boundaries directly from JESD238B.01 formulas (`±1 fs` / `±1 tCK`), never by querying `Simulator::evaluate` as the test oracle.
