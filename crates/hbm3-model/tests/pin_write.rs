use hbm3_model::{
    act::Catalog,
    act_pin_session::ActPinSession,
    config::Config,
    memory::BurstAddress,
    pins::*,
    types::{Address, SimDuration, SimTime},
};
use std::collections::BTreeMap;
const CK: u64 = 1_000_000;
// Table 92 WRITE input timing of the synthetic profiles, computed here from
// the standard: data UI = tCK/4 = 250 ps; tDIVW = 0.30 UI = 75 ps split
// 37.5/37.5 ps around the latch; tDIPW = 0.55 UI = 137.5 ps; tWDQS2DQ_I
// (declared) = 150 ps. A beat latches 150 ps after its WDQS edge and is
// confirmed max(hold, tDIPW - setup) = 100 ps after that.
const LATCH: u64 = 150_000;
const DATA_SETUP: u64 = 37_500;
const CONFIRM: u64 = LATCH + 100_000;
#[test]
fn pin_and_command_writes_confirm_the_same_logical_operation_facts() {
    use hbm3_model::device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput};
    use hbm3_model::memory::Beat;
    for seamless in [false, true] {
        let mut pins = session();
        for (at, drives) in events_mode(false, false, seamless) {
            pins.advance(SimTime(at), &drives).unwrap();
        }
        let c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        let mut core = Simulator::new(c.validate().unwrap());
        let mut batches = BTreeMap::<u64, InputBatch>::new();
        for lane in 0..2u8 {
            let bank = BankKey {
                pc: if seamless { 0 } else { lane },
                sid: 0,
                bank: if seamless { lane * 4 } else { 0 },
            };
            let start = if lane == 0 && seamless {
                12
            } else {
                13 + u64::from(lane)
            };
            for (at, id, command) in [
                (
                    (1 + u64::from(lane) * 2) * CK,
                    format!("act{lane}"),
                    Command::Activate { bank, row: 7 },
                ),
                (
                    start * CK,
                    format!("write{lane}"),
                    Command::Write { bank, column: 3 },
                ),
            ] {
                batches
                    .entry(at)
                    .or_insert(InputBatch {
                        ecc_reads: vec![],
                        ecs_cycles: vec![],
                        parities: vec![],
                        at: SimTime(at),
                        commands: vec![],
                        writes: vec![],
                    })
                    .commands
                    .push(CommandInput { id, command });
            }
            for index in 0..8u8 {
                let at = (start + 4) * CK + u64::from(index) * CK / 4;
                batches
                    .entry(at)
                    .or_insert(InputBatch {
                        ecc_reads: vec![],
                        ecs_cycles: vec![],
                        parities: vec![],
                        at: SimTime(at),
                        commands: vec![],
                        writes: vec![],
                    })
                    .writes
                    .push(WriteInput {
                        transfer: format!("write{lane}"),
                        index,
                        beat: Beat {
                            value: 100 + u32::from(lane) * 100 + u32::from(index),
                            known_mask: u32::MAX,
                            ..Default::default()
                        },
                        raw: None,
                    });
            }
        }
        for batch in batches.into_values() {
            core.enqueue_batch(batch).unwrap();
        }
        core.run_until(pins.confirmed_until().unwrap()).unwrap();
        let normalize = |mut plans: Vec<hbm3_model::contracts::OperationPlan>| {
            plans.sort_by_key(|p| p.address);
            for plan in &mut plans {
                plan.id.clear();
                for fact in plan.facts.values_mut() {
                    fact.dependencies.retain(|d| {
                        !matches!(d, hbm3_model::contracts::Dependency::PhysicalEdges { .. })
                    });
                }
            }
            plans
        };
        assert_eq!(
            normalize(core.inspect().operations),
            normalize(pins.inspect_core().operations)
        );
    }
}
#[test]
fn serialized_write_trains_preserve_seamless_fault_and_missing_strobe_behavior() {
    for (poison, missing, seamless) in [
        (false, false, true),
        (true, false, false),
        (false, true, false),
    ] {
        let mut original = session();
        let mut restored = session();
        for (at, drives) in events_mode(poison, missing, seamless) {
            let a = original.advance(SimTime(at), &drives);
            let b = restored.advance(SimTime(at), &drives);
            assert_eq!(a, b);
            let bytes = restored.snapshot_bytes("write-train-test").unwrap();
            restored = ActPinSession::from_snapshot_bytes(&bytes, "write-train-test").unwrap();
            assert_eq!(
                original.snapshot_bytes("write-train-test").unwrap(),
                restored.snapshot_bytes("write-train-test").unwrap()
            );
            if a.is_err() {
                break;
            }
        }
        assert_eq!(original.stopped(), missing);
        assert_eq!(original.drain_observations(), restored.drain_observations());
    }
}
fn session() -> ActPinSession {
    let c: Config = serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    ActPinSession::with_write_data(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic dual-PC write fixture".into(),
    )
    .unwrap()
}
fn drive(pin: String, bit: bool) -> PinDrive {
    PinDrive {
        pin,
        driver: Driver::Controller,
        value: if bit { Logic::One } else { Logic::Zero },
    }
}
fn address(pc: u8) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    }
}
fn events(poison: bool, omit_pc0: bool) -> BTreeMap<u64, Vec<PinDrive>> {
    events_mode(poison, omit_pc0, false)
}
fn events_mode(poison: bool, omit_pc0: bool, seamless: bool) -> BTreeMap<u64, Vec<PinDrive>> {
    let mut events = BTreeMap::<u64, Vec<PinDrive>>::new();
    events.insert(
        0,
        vec![
            drive("CK_t".into(), false),
            drive("CK_c".into(), true),
            drive("WDQS0_t".into(), false),
            drive("WDQS0_c".into(), true),
            drive("WDQS1_t".into(), false),
            drive("WDQS1_c".into(), true),
        ],
    );
    let catalog = Catalog::embedded().unwrap();
    let act0 = catalog
        .encode(
            "0000",
            Address {
                channel: 0,
                pc: 0,
                sid: 0,
                bank: 0,
                row: 7,
            },
        )
        .unwrap();
    let act1 = catalog
        .encode(
            "0000",
            Address {
                channel: 0,
                pc: if seamless { 0 } else { 1 },
                sid: 0,
                bank: if seamless { 4 } else { 0 },
                row: 7,
            },
        )
        .unwrap();
    for half in 2..=42u64 {
        let at = half * CK / 2;
        let row = match half {
            2..=4 => act0[(half - 2) as usize],
            6..=8 => act1[(half - 6) as usize],
            _ => [true; 10],
        };
        let col = if seamless {
            match half {
                24 | 28 => [true, false, false, false, false, false, false, false],
                25 => [false, false, false, true, true, false, false, false],
                29 => [false, true, false, true, true, false, false, false],
                _ => [true; 8],
            }
        } else {
            match half {
                26 => [true, false, false, false, false, false, false, false],
                28 => [true, false, false, false, true, false, false, false],
                27 | 29 => [false, false, false, true, true, false, false, false],
                _ => [true; 8],
            }
        };
        let update = events.entry(at - 20_000).or_default();
        update.extend(
            row.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("R{i}"), b)),
        );
        update.extend(
            col.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("C{i}"), b)),
        );
        events.entry(at).or_default().extend([
            drive("CK_t".into(), half % 2 == 0),
            drive("CK_c".into(), half % 2 != 0),
        ]);
        events.entry(at + 10_000).or_default();
    }
    for pc in 0..2u64 {
        for edge in 0..16u64 {
            let at = (if seamless { 15 + pc * 2 } else { 16 + pc }) * CK + edge * CK / 4;
            let wire_pc = if seamless { 0 } else { pc };
            if !(omit_pc0 && pc == 0) {
                events.entry(at).or_default().extend([
                    drive(format!("WDQS{wire_pc}_t"), edge % 2 == 0),
                    drive(format!("WDQS{wire_pc}_c"), edge % 2 != 0),
                ]);
            }
            events.entry(at + 10_000).or_default();
            if (4..12).contains(&edge) {
                let value = 100 + pc as u32 * 100 + (edge - 4) as u32;
                let updates = events.entry(at - 20_000).or_default();
                for lane in 0..32 {
                    let mut d = drive(
                        format!("DQ{}", wire_pc * 32 + lane),
                        value & (1 << lane) != 0,
                    );
                    if poison && pc == 0 && edge == 4 && lane == 3 {
                        d.value = Logic::X;
                    }
                    updates.push(d);
                }
            }
        }
    }
    if seamless {
        for updates in events.values_mut() {
            let mut unique = BTreeMap::new();
            for update in std::mem::take(updates) {
                if let Some(old) = unique.insert((update.pin.clone(), update.driver), update.value)
                {
                    assert_eq!(old, update.value);
                }
            }
            updates.extend(unique.into_iter().map(|((pin, driver), value)| PinDrive {
                pin,
                driver,
                value,
            }));
        }
    }
    events
}
#[test]
fn two_pc_overlapping_writes_stream_from_pins_into_memory() {
    let mut s = session();
    for (at, drives) in events(false, false) {
        s.advance(SimTime(at), &drives).unwrap();
    }
    for pc in 0..2 {
        for (i, beat) in s.read_memory(address(pc)).into_iter().enumerate() {
            assert_eq!(beat.value, 100 + u32::from(pc) * 100 + i as u32);
            assert_eq!(beat.known_mask, u32::MAX);
        }
    }
    let trace = s.drain_observations();
    assert!(
        !trace
            .iter()
            .any(|o| o.kind == "PinViolation" || o.kind == "WriteDataFault")
    );
}
#[test]
fn dq_fault_is_local_to_one_pc_lane_and_has_trace() {
    let mut s = session();
    for (at, drives) in events(true, false) {
        s.advance(SimTime(at), &drives).unwrap();
    }
    assert_eq!(s.read_memory(address(0))[0].known_mask, !(1u32 << 3));
    assert_eq!(s.read_memory(address(1))[0].known_mask, u32::MAX);
    let evidence = s.read_memory_evidence(address(0))[0].clone();
    assert_eq!(evidence.unknown.len(), 1);
    assert_eq!(evidence.unknown[0].mask, 1 << 3);
    let hbm3_model::data_trust::UnknownCause::Sampling(report) = &evidence.unknown[0].cause else {
        panic!("physical cause must reach the shared data path")
    };
    assert_eq!(report.pin, "DQ3");
    assert!(!report.faults.is_empty());
    assert!(report.finalized_at > report.sampled_at);
    let diagnostics = s.inspect_core().diagnostics;
    let reports: Vec<_> = diagnostics
        .iter()
        .filter(|d| d.kind == hbm3_model::response::DiagnosticKind::DataUncertainty)
        .collect();
    assert_eq!(reports.len(), 1);
    let hbm3_model::response::DeviceConsequence::DataCommitted { unknown, .. } =
        &reports[0].consequence
    else {
        panic!("confirmed pin data must retain its effect");
    };
    assert_eq!(
        (unknown.address.pc, unknown.index, unknown.mask),
        (0, 0, 1 << 3)
    );
    assert_eq!(
        reports[0].host_action,
        hbm3_model::response::HostAction::Continue
    );
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|o| o.kind == "WriteDataFault")
            .count(),
        1
    );
}
#[test]
fn missing_wdqs_fails_at_preamble_deadline_without_writing_data() {
    let mut s = session();
    let mut failure = None;
    for (at, drives) in events(false, true) {
        if let Err(e) = s.advance(SimTime(at), &drives) {
            failure = Some((at, e));
            break;
        }
    }
    let (at, error) = failure.unwrap();
    assert_eq!(at, 16 * CK);
    assert!(error.contains("missing WDQS"));
    assert!(s.stopped());
    assert_eq!(s.read_memory(address(0))[0].known_mask, 0);
}
#[test]
fn mixed_invalid_batch_can_be_corrected_at_same_timestamp() {
    let mut s = session();
    let mut events = events(false, false);
    let first = events.remove(&0).unwrap();
    s.advance(SimTime(0), &first).unwrap();
    let mut bad = vec![drive("DQ0".into(), true), drive("not_a_pin".into(), false)];
    assert!(s.advance(SimTime(1), &bad).is_err());
    assert!(!s.stopped());
    bad.pop();
    s.advance(SimTime(1), &bad).unwrap();
    for (at, drives) in events {
        s.advance(SimTime(at), &drives).unwrap();
    }
    assert_eq!(s.read_memory(address(0))[0].value, 100);
}

#[test]
fn same_pc_seamless_writes_share_wdqs_and_keep_transfer_addresses() {
    let mut s = session();
    for (at, drives) in events_mode(false, false, true) {
        s.advance(SimTime(at), &drives).unwrap();
    }
    for (bank, base) in [(0, 100), (4, 200)] {
        let a = BurstAddress { bank, ..address(0) };
        for (i, beat) in s.read_memory(a).into_iter().enumerate() {
            assert_eq!(beat.value, base + i as u32);
            assert_eq!(beat.known_mask, u32::MAX);
        }
    }
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "PinViolation")
    );
}

#[test]
fn full_pin_write_then_read_returns_known_data_on_both_dwords() {
    full_pin_read(false);
}
#[test]
fn full_pin_seamless_read_preserves_data_across_bank_boundary() {
    full_pin_read(true);
}
fn full_pin_read(seamless: bool) {
    let c: Config = serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    let mut s = full_pin_read_run(c, seamless);
    let snapshots = s.drain_read_pins();
    for pc in 0..2u8 {
        for beat in 0..8u64 {
            let at =
                SimTime((36 + u64::from(pc) * if seamless { 2 } else { 1 }) * CK + beat * CK / 4);
            let (_, snapshot) = snapshots
                .iter()
                .find(|(p, s)| *p == if seamless { 0 } else { pc } && s.at == at)
                .unwrap();
            let sampled = sample_dword(std::array::from_fn(|i| &snapshot.pins[&format!("DQ{i}")]));
            assert_eq!(sampled.known_mask, u32::MAX);
            assert_eq!(sampled.value, 100 + u32::from(pc) * 100 + beat as u32);
        }
    }
    if seamless {
        for (pc, snapshot) in &snapshots {
            if *pc == 0 && snapshot.at.0 >= 36 * CK && snapshot.at.0 < 40 * CK {
                assert!((0..32).all(|i| snapshot.pins[&format!("DQ{i}")].value != Logic::Z));
            }
        }
    }
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "DataBusContention")
    );
}
/// The pin WRITE of `events_mode` followed by READs of the same bursts
/// (PC0 at 30 ns, PC1 at 31 ns; seamless: both on PC0); returns the session
/// after the run.
fn full_pin_read_run(c: Config, seamless: bool) -> ActPinSession {
    let (mut s, input) = full_pin_read_input(c, seamless);
    for (at, drives) in input {
        s.advance(SimTime(at), &drives).unwrap();
    }
    s
}
/// The session and pin events of `full_pin_read_run`, not yet run.
fn full_pin_read_input(c: Config, seamless: bool) -> (ActPinSession, BTreeMap<u64, Vec<PinDrive>>) {
    let s = ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic full read/write pin fixture".into(),
    )
    .unwrap();
    let mut input = events_mode(false, false, seamless);
    input
        .entry(21 * CK + CK / 4)
        .or_default()
        .extend((0..64).map(|i| PinDrive {
            pin: format!("DQ{i}"),
            driver: Driver::Controller,
            value: Logic::Z,
        }));
    for half in 43..=82u64 {
        let at = half * CK / 2;
        let col = if seamless {
            match half {
                60 | 64 => [true, false, true, false, false, false, false, false],
                61 => [false, false, false, true, true, false, false, false],
                65 => [false, true, false, true, true, false, false, false],
                _ => [true; 8],
            }
        } else {
            match half {
                60 => [true, false, true, false, false, false, false, false],
                62 => [true, false, true, false, true, false, false, false],
                61 | 63 => [false, false, false, true, true, false, false, false],
                _ => [true; 8],
            }
        };
        let updates = input.entry(at - 20_000).or_default();
        updates.extend((0..10).map(|i| drive(format!("R{i}"), true)));
        updates.extend(
            col.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("C{i}"), b)),
        );
        input.entry(at).or_default().extend([
            drive("CK_t".into(), half % 2 == 0),
            drive("CK_c".into(), half % 2 != 0),
        ]);
        input.entry(at + 10_000).or_default();
    }
    for pc in 0..2u64 {
        for edge in 0..20u64 {
            let wire_pc = if seamless { 0 } else { pc };
            input
                .entry((34 + if seamless { pc * 2 } else { pc }) * CK + edge * CK / 4)
                .or_default()
                .extend([
                    drive(format!("WDQS{wire_pc}_t"), edge % 2 == 0),
                    drive(format!("WDQS{wire_pc}_c"), edge % 2 != 0),
                ]);
        }
    }
    for updates in input.values_mut() {
        let mut unique = BTreeMap::new();
        for d in std::mem::take(updates) {
            if let Some(old) = unique.insert((d.pin.clone(), d.driver), d.value) {
                assert_eq!(old, d.value);
            }
        }
        updates.extend(unique.into_iter().map(|((pin, driver), value)| PinDrive {
            pin,
            driver,
            value,
        }));
    }
    (s, input)
}

#[test]
fn write_ap_from_column_pins_preserves_data_and_finishes_recovery() {
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mut s = ActPinSession::with_write_data(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic WRA fixture".into(),
    )
    .unwrap();
    let mut input = events(false, false);
    for time in [13 * CK - 20_000, 14 * CK - 20_000] {
        input
            .get_mut(&time)
            .unwrap()
            .iter_mut()
            .find(|d| d.pin == "C3")
            .unwrap()
            .value = Logic::One;
    }
    for half in 43..=80u64 {
        let at = half * CK / 2;
        input.entry(at - 20_000).or_default().extend(
            (0..10)
                .map(|i| drive(format!("R{i}"), true))
                .chain((0..8).map(|i| drive(format!("C{i}"), true))),
        );
        input.entry(at).or_default().extend([
            drive("CK_t".into(), half % 2 == 0),
            drive("CK_c".into(), half % 2 != 0),
        ]);
        input.entry(at + 10_000).or_default();
    }
    for (at, drives) in input {
        s.advance(SimTime(at), &drives).unwrap();
    }
    for pc in 0..2u8 {
        assert_eq!(
            s.bank(hbm3_model::device::BankKey {
                pc,
                sid: 0,
                bank: 0
            }),
            hbm3_model::device::BankState::Idle
        );
        assert_eq!(
            s.read_memory(address(pc))[0].value,
            100 + u32::from(pc) * 100
        );
    }
}

#[test]
fn wdqs_failures_reach_core_facts_without_erasing_confirmed_data_or_other_pc() {
    use hbm3_model::{
        contracts::{FactKey, Status},
        response::{DeviceConsequence, DiagnosticKind, HostAction},
        write_strobe::StrobeFaultKind,
    };
    // Figure 40: first WDQS edge at WRITE+WL-1, data on edges 4..11.
    // Include preamble, first/middle data and postamble, after DataEnd confirmed.
    for edge in [0u64, 4, 7, 14, 15] {
        let failed_at = 16 * CK + edge * CK / 4;
        let confirmed_count = edge.saturating_sub(4).min(8) as usize;
        let mut input = events(false, false);
        input
            .get_mut(&failed_at)
            .unwrap()
            .retain(|d| !d.pin.starts_with("WDQS0_"));
        let mut s = session();
        for (at, drives) in input {
            let result = s.advance(SimTime(at), &drives);
            if at == failed_at {
                assert!(result.unwrap_err().contains("missing WDQS"));
                break;
            }
            result.unwrap();
        }
        let state = s.inspect_core();
        assert!(state.stopped && s.stopped());
        assert_eq!(state.now, s.confirmed_until().unwrap());
        assert!(state.now < SimTime(failed_at));
        let own = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
        let other = state.operations.iter().find(|p| p.address.pc == 1).unwrap();
        let fault = &own.physical_failures[0];
        assert_eq!(fault.kind, StrobeFaultKind::MissingEdge);
        assert_eq!(fault.expected_at, Some(SimTime(failed_at)));
        assert_eq!(fault.detected_at, SimTime(failed_at));
        assert_eq!(fault.operations, vec![own.id.clone()]);
        assert!(fault.source.contains("Figures 40-42"));
        assert!(other.physical_failures.is_empty());
        assert!(
            s.read_memory_evidence(address(1))
                .iter()
                .all(|e| e.physical_failures.is_empty())
        );
        for index in 0..8 {
            let beat = s.read_memory(address(0))[index];
            if index < confirmed_count {
                assert_eq!(own.obligations[index].status, Status::Confirmed);
                assert_eq!(beat.value, 100 + index as u32);
                assert_eq!(beat.known_mask, u32::MAX);
            } else {
                assert!(matches!(
                    own.obligations[index].status,
                    Status::Failed { .. }
                ));
                assert_eq!(beat.known_mask, 0);
            }
            assert_eq!(
                s.read_memory_evidence(address(0))[index].physical_failures,
                vec![fault.clone()]
            );
        }
        if edge >= 14 {
            assert_eq!(own.fact(FactKey::DataEnd).status, Status::Confirmed);
        } else {
            assert!(matches!(
                own.fact(FactKey::DataEnd).status,
                Status::Failed { .. }
            ));
        }
        assert!(matches!(
            own.fact(FactKey::RowCloseReady).status,
            Status::Failed { .. }
        ));
        let d = state
            .diagnostics
            .iter()
            .find(|d| d.kind == DiagnosticKind::ExternalObligationFailed)
            .unwrap();
        assert_eq!(d.at, SimTime(failed_at));
        assert_eq!(d.host_action, HostAction::Stop);
        let DeviceConsequence::PhysicalWriteFailed {
            failed_obligations, ..
        } = &d.consequence
        else {
            panic!("wrong physical response")
        };
        assert_eq!(failed_obligations.len(), 8 - confirmed_count);
        let bytes = s.snapshot_bytes("physical-fault").unwrap();
        let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "physical-fault").unwrap();
        assert_eq!(bytes, restored.snapshot_bytes("physical-fault").unwrap());
        assert!(restored.advance(SimTime(failed_at + 1), &[]).is_err());
    }
}

#[test]
fn shared_train_fault_scope_excludes_an_earlier_completed_write() {
    use hbm3_model::contracts::Status;
    for failed_at in [17 * CK + CK / 2, 19 * CK + CK / 2] {
        let mut input = events_mode(false, false, true);
        input
            .get_mut(&failed_at)
            .unwrap()
            .retain(|d| !d.pin.starts_with("WDQS0_"));
        let mut s = session();
        for (at, drives) in input {
            let result = s.advance(SimTime(at), &drives);
            if at == failed_at {
                assert!(result.is_err());
                break;
            }
            result.unwrap();
        }
        let state = s.inspect_core();
        let first = state
            .operations
            .iter()
            .find(|p| p.address.bank == 0)
            .unwrap();
        let second = state
            .operations
            .iter()
            .find(|p| p.address.bank == 4)
            .unwrap();
        assert_eq!(second.physical_failures.len(), 1);
        if failed_at > 18 * CK + 3 * CK / 4 {
            assert!(first.physical_failures.is_empty());
            assert!(
                first
                    .obligations
                    .iter()
                    .all(|o| o.status == Status::Confirmed)
            );
            assert!(
                s.read_memory_evidence(address(0))
                    .iter()
                    .all(|e| e.physical_failures.is_empty())
            );
            assert_eq!(
                second.physical_failures[0].operations,
                vec![second.id.clone()]
            );
        } else {
            assert_eq!(first.physical_failures.len(), 1);
            assert_eq!(first.physical_failures[0], second.physical_failures[0]);
            assert_eq!(first.physical_failures[0].operations.len(), 2);
        }
    }
}

#[test]
fn dq_setup_and_hold_fail_the_obligation_at_discovery_and_preserve_unaffected_lanes() {
    use hbm3_model::{
        contracts::{FactKey, Status},
        data_trust::WriteFaultKind,
        response::{DeviceConsequence, DiagnosticKind},
        sampling::SampleFault,
    };
    for hold in [false, true] {
        let mut input = events(false, false);
        // Inside tDIVW around beat 0's latch (17 ns + 150 ps).
        let change_at = if hold {
            17 * CK + LATCH + 5_000
        } else {
            17 * CK + LATCH - 5_000
        };
        input
            .entry(change_at)
            .or_default()
            .push(drive("DQ0".into(), true));
        let mut s = session();
        for (at, drives) in input {
            let result = s.advance(SimTime(at), &drives);
            if at < 17 * CK + CONFIRM {
                result.unwrap();
                assert!(!s.stopped());
            } else {
                assert!(result.unwrap_err().contains("setup/hold"));
                break;
            }
        }
        let state = s.inspect_core();
        assert!(state.stopped && s.stopped());
        let plan = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
        assert!(matches!(plan.obligations[0].status, Status::Failed { .. }));
        let fault = plan.obligations[0].failure.as_ref().unwrap();
        assert_eq!(fault.kind, WriteFaultKind::Sampling);
        assert_eq!(fault.expected_at, SimTime(17 * CK));
        assert_eq!(fault.detected_at, SimTime(17 * CK + CONFIRM));
        assert_eq!(fault.sampling.len(), 1);
        assert!(fault.sampling[0].faults.iter().any(|f| if hold {
            matches!(f, SampleFault::Hold { .. })
        } else {
            matches!(f, SampleFault::Setup { .. })
        }));
        assert_eq!(s.read_memory(address(0))[0].known_mask, !1);
        assert_eq!(s.read_memory(address(0))[0].value, 100);
        assert!(matches!(
            plan.fact(FactKey::DataEnd).status,
            Status::Failed { .. }
        ));
        let diagnostic = state
            .diagnostics
            .iter()
            .find(|d| d.kind == DiagnosticKind::ExternalObligationFailed)
            .unwrap();
        assert_eq!(diagnostic.at, SimTime(17 * CK + CONFIRM));
        let DeviceConsequence::ObligationFailed {
            invalidated_data: Some(region),
            ..
        } = &diagnostic.consequence
        else {
            panic!("wrong sampling consequence")
        };
        assert_eq!(region.mask, 1);
        let bytes = s.snapshot_bytes("sample-fault").unwrap();
        let restored = ActPinSession::from_snapshot_bytes(&bytes, "sample-fault").unwrap();
        assert_eq!(bytes, restored.snapshot_bytes("sample-fault").unwrap());
    }
}

#[test]
fn write_ap_postamble_fault_keeps_confirmed_data_and_fails_future_close() {
    use hbm3_model::contracts::{FactKey, Status};
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mut s = ActPinSession::with_write_data(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic WRITE/AP physical fault".into(),
    )
    .unwrap();
    let mut input = events(false, false);
    // Table 31: C3 on the first rising edge requests WRITE with AP.
    for d in input.get_mut(&(13 * CK - 20_000)).unwrap() {
        if d.pin == "C3" {
            d.value = Logic::One;
        }
    }
    let failed_at = 19 * CK + CK / 2;
    input
        .get_mut(&failed_at)
        .unwrap()
        .retain(|d| !d.pin.starts_with("WDQS0_"));
    for (at, drives) in input {
        let result = s.advance(SimTime(at), &drives);
        if at == failed_at {
            assert!(result.is_err());
            break;
        }
        result.unwrap();
    }
    let state = s.inspect_core();
    let plan = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
    assert!(plan.scheduled_close.is_some());
    assert_eq!(plan.fact(FactKey::DataEnd).status, Status::Confirmed);
    assert!(matches!(
        plan.fact(FactKey::AutoPrechargeStart).status,
        Status::Failed { .. }
    ));
    assert!(matches!(
        plan.fact(FactKey::AutoPrechargeDone).status,
        Status::Failed { .. }
    ));
    assert!(
        s.read_memory(address(0))
            .iter()
            .all(|b| b.known_mask == u32::MAX)
    );
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "AutoPrechargeStarted")
    );
}

#[test]
fn hold_confirmation_in_the_failing_batch_is_preserved_on_both_pcs() {
    use hbm3_model::contracts::Status;
    let mut input = events(false, false);
    input.remove(&(18 * CK + 10_000));
    input.remove(&(18 * CK + CK / 4 - 20_000));
    let failed_at = 18 * CK + CK / 4;
    input
        .get_mut(&failed_at)
        .unwrap()
        .retain(|d| !d.pin.starts_with("WDQS0_"));
    let mut s = session();
    for (at, drives) in input {
        let result = s.advance(SimTime(at), &drives);
        if at == failed_at {
            assert!(result.is_err());
            break;
        }
        result.unwrap();
    }
    let state = s.inspect_core();
    let own = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
    let other = state.operations.iter().find(|p| p.address.pc == 1).unwrap();
    assert_eq!(own.obligations[4].status, Status::Confirmed);
    assert_eq!(other.obligations[0].status, Status::Confirmed);
    assert_eq!(s.read_memory(address(0))[4].value, 104);
    assert_eq!(s.read_memory(address(1))[0].value, 200);
    assert!(
        s.read_memory_evidence(address(1))[0]
            .physical_failures
            .is_empty()
    );
}

#[test]
fn invalid_differential_wdqs_keeps_its_physical_cause_in_core_response() {
    use hbm3_model::write_strobe::StrobeFaultKind;
    let mut input = events(false, false);
    for drive in input.get_mut(&(16 * CK)).unwrap() {
        if drive.pin == "WDQS0_c" {
            drive.value = Logic::One;
        }
    }
    let mut s = session();
    for (at, drives) in input {
        let result = s.advance(SimTime(at), &drives);
        if at == 16 * CK {
            assert!(result.unwrap_err().contains("differential WDQS"));
            break;
        }
        result.unwrap();
    }
    let state = s.inspect_core();
    let plan = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
    assert_eq!(
        plan.physical_failures[0].kind,
        StrobeFaultKind::InvalidDifferential
    );
    assert_eq!(plan.physical_failures[0].actual_edge, None);
    assert!(state.stopped);
}

/// A missing edge is audited at its own deadline by the session's kernel,
/// not when the host next polls: a host that skips the deadline and supplies
/// its next input later sees the same fault, time and core state as a host
/// that polls exactly at the deadline.
#[test]
fn late_host_poll_audits_missing_wdqs_at_its_own_deadline() {
    use hbm3_model::response::DeviceConsequence;
    let expected = 17 * CK + CK / 4;
    let late = expected + 10_000;
    let mut input = events(false, false);
    input.remove(&expected);
    let run = |poll_deadline: bool| {
        let mut s = session();
        for (at, drives) in &input {
            if poll_deadline && *at > expected && !s.stopped() {
                assert!(
                    s.advance(SimTime(expected), &[])
                        .unwrap_err()
                        .contains("missing WDQS")
                );
            }
            if s.stopped() {
                break;
            }
            let result = s.advance(SimTime(*at), drives);
            if *at == late {
                assert!(result.unwrap_err().contains("missing WDQS"));
                break;
            }
            result.unwrap();
        }
        s.inspect_core()
    };
    let state = run(false);
    let fault = &state
        .operations
        .iter()
        .find(|p| p.address.pc == 0)
        .unwrap()
        .physical_failures[0];
    assert_eq!(fault.expected_at, Some(SimTime(expected)));
    assert_eq!(fault.detected_at, SimTime(expected));
    assert!(state.now < SimTime(expected));
    assert!(
        state
            .diagnostics
            .iter()
            .any(|d| matches!(d.consequence, DeviceConsequence::PhysicalWriteFailed { .. }))
    );
    assert_eq!(
        serde_json::to_value(&state).unwrap(),
        serde_json::to_value(run(true)).unwrap()
    );
}

#[test]
fn physical_edge_ledger_tracks_pending_confirmed_and_shared_train_edges() {
    use hbm3_model::contracts::Status;
    for seamless in [false, true] {
        let mut s = session();
        let mut saw_pending = false;
        let mut saw_shared = false;
        for (at, drives) in events_mode(false, false, seamless) {
            s.advance(SimTime(at), &drives).unwrap();
            let state = s.inspect_core();
            for edge in &state.physical_edges {
                assert!(
                    edge.operations
                        .iter()
                        .all(|id| state.operations.iter().any(|p| &p.id == id))
                );
                match edge.status {
                    Status::Planned => {
                        saw_pending = true;
                        assert!(edge.confirmed_at.is_none());
                        assert!(edge.at.0 > at);
                    }
                    Status::Confirmed => {
                        assert_eq!(edge.confirmed_at, Some(edge.at));
                        assert!(edge.at.0 <= at);
                    }
                    _ => panic!("legal train has a non-success state"),
                }
                saw_shared |= edge.operations.len() > 1;
            }
        }
        let state = s.inspect_core();
        assert!(saw_pending);
        assert_eq!(saw_shared, seamless);
        // Independent PCs each own 16 edges. Adjacent BL8 members share
        // eight pre/postamble edges; the physical train has only 24 edges.
        assert_eq!(state.physical_edges.len(), if seamless { 24 } else { 32 });
        assert!(
            state
                .physical_edges
                .iter()
                .all(|e| e.status == Status::Confirmed)
        );
        let bytes = s.snapshot_bytes("physical-edge-ledger").unwrap();
        let restored = ActPinSession::from_snapshot_bytes(&bytes, "physical-edge-ledger").unwrap();
        assert_eq!(state.physical_edges, restored.inspect_core().physical_edges);
    }
}

#[test]
fn physical_edge_failure_preserves_confirmed_edges_and_exposes_unfulfilled_tail() {
    use hbm3_model::contracts::Status;
    let mut s = session();
    let mut input = events(false, false);
    // PC0 final postamble edge is required at 19.75 ns.
    input
        .get_mut(&(19 * CK + 3 * CK / 4))
        .unwrap()
        .retain(|d| !d.pin.starts_with("WDQS0_"));
    let mut failed = false;
    for (at, drives) in input {
        if s.advance(SimTime(at), &drives).is_err() {
            failed = true;
            break;
        }
    }
    assert!(failed);
    let edges = s.inspect_core().physical_edges;
    assert_eq!(
        edges
            .iter()
            .filter(|e| e.pc == 0 && e.status == Status::Confirmed)
            .count(),
        15
    );
    assert_eq!(
        edges
            .iter()
            .filter(|e| e.pc == 0 && matches!(e.status, Status::Failed { .. }))
            .count(),
        1
    );
    assert!(
        edges
            .iter()
            .filter(|e| e.pc == 1)
            .all(|e| !matches!(e.status, Status::Failed { .. }))
    );
}

#[test]
fn physical_write_samples_bind_hold_confirmation_to_the_same_beat_obligation() {
    use hbm3_model::contracts::{PhysicalSampleState, Status};
    let mut s = session();
    let mut saw_holding = false;
    for (at, drives) in events(false, false) {
        s.advance(SimTime(at), &drives).unwrap();
        let state = s.inspect_core();
        for sample in &state.physical_samples {
            let plan = state
                .operations
                .iter()
                .find(|p| p.id == sample.window.operation)
                .unwrap();
            let beat = &plan.obligations[sample.window.index as usize];
            assert_eq!(sample.window.at, beat.at);
            assert_eq!(sample.window.setup_fs, DATA_SETUP);
            assert_eq!(sample.window.hold_until.0, sample.window.at.0 + CONFIRM);
            match &sample.state {
                PhysicalSampleState::Holding => {
                    saw_holding = true;
                    assert_eq!(beat.status, Status::Planned);
                    assert!(sample.window.at.0 <= at);
                    assert!(at < sample.window.hold_until.0);
                    // Host wakeup comes no later than this beat's own latch
                    // while it is pending, then its declared common hold
                    // deadline (another holding beat's latch or hold, or a CA
                    // sample's confirmation, may come first).
                    let own = if at < sample.window.at.0 + LATCH {
                        SimTime(sample.window.at.0 + LATCH)
                    } else {
                        sample.window.hold_until
                    };
                    let earliest = state
                        .physical_samples
                        .iter()
                        .filter(|o| matches!(o.state, PhysicalSampleState::Holding))
                        .map(|o| {
                            if at < o.window.at.0 + LATCH {
                                SimTime(o.window.at.0 + LATCH)
                            } else {
                                o.window.hold_until
                            }
                        })
                        .min()
                        .unwrap();
                    assert!(earliest <= own);
                    assert!(
                        s.next_completion().is_some_and(|t| t <= earliest),
                        "at {at}"
                    );
                }
                PhysicalSampleState::WaitingForEdge => {
                    assert!(at < sample.window.at.0);
                    assert_eq!(beat.status, Status::Planned);
                }
                PhysicalSampleState::Complete(status) => {
                    assert_eq!(*status, beat.status);
                    assert_eq!(*status, Status::Confirmed);
                    assert!(at >= sample.window.hold_until.0);
                }
            }
        }
    }
    assert!(saw_holding);
    let state = s.inspect_core();
    assert_eq!(state.physical_samples.len(), 16);
    assert!(
        state
            .physical_samples
            .iter()
            .all(|s| s.state == PhysicalSampleState::Complete(Status::Confirmed))
    );
}

#[test]
fn common_physical_deadline_wakes_without_further_controller_input() {
    let mut s = session();
    for (at, drives) in events(false, false)
        .into_iter()
        .take_while(|(at, _)| *at <= 16_010_000)
    {
        s.advance(SimTime(at), &drives).unwrap();
    }
    // After preamble edge 0 and its sampler hold close, edge 1 is due
    // before the next CK edge. No controller drive is scheduled for it;
    // edge 0's delayed latch wakes first.
    let deadline = SimTime(16_250_000);
    while let Some(t) = s.next_completion().filter(|t| *t < deadline) {
        s.advance(t, &[]).unwrap();
    }
    assert_eq!(s.next_completion(), Some(deadline));
    assert!(s.advance(deadline, &[]).is_err());
    let state = s.inspect_core();
    let failure = &state
        .operations
        .iter()
        .find(|p| p.address.pc == 0)
        .unwrap()
        .physical_failures[0];
    assert_eq!(failure.expected_at, Some(deadline));
    assert_eq!(failure.detected_at, deadline);
    assert!(
        state
            .operations
            .iter()
            .find(|p| p.address.pc == 1)
            .unwrap()
            .physical_failures
            .is_empty()
    );
}
fn strobe_session() -> ActPinSession {
    let c: Config = serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic strobe permission fixture".into(),
    )
    .unwrap()
}
fn set_column(events: &mut BTreeMap<u64, Vec<PinDrive>>, half: u64, bits: [bool; 8]) {
    let updates = events.entry(half * CK / 2 - 20_000).or_default();
    updates.retain(|d| !d.pin.starts_with('C') || d.pin.starts_with("CK"));
    updates.extend(
        bits.into_iter()
            .enumerate()
            .map(|(i, b)| drive(format!("C{i}"), b)),
    );
}
fn first_error(s: &mut ActPinSession, events: &BTreeMap<u64, Vec<PinDrive>>) -> String {
    for (at, drives) in events {
        if let Err(error) = s.advance(SimTime(*at), drives) {
            return error;
        }
    }
    panic!("expected the strobe permission to reject the command")
}
// JESD238B.01 6.1/6.3.3: a READ needs the host WDQS train of its PC. While the
// common ledger still owes PC0 WRITE strobe edges, a PC0 READ is rejected by
// that shared fact, not by the life of a pin receiver.
#[test]
fn read_during_owed_write_strobes_is_rejected_from_common_facts() {
    let mut events = events(false, false);
    set_column(
        &mut events,
        30,
        [true, false, true, false, false, false, false, false],
    );
    set_column(
        &mut events,
        31,
        [false, false, false, true, true, false, false, false],
    );
    let mut s = strobe_session();
    let error = first_error(&mut s, &events);
    assert!(error.contains("overlapping READ strobe train"), "{error}");
    assert!(
        s.inspect_core()
            .physical_edges
            .iter()
            .any(|e| e.pc == 0 && e.status == hbm3_model::contracts::Status::Planned)
    );
}
// MRS may not reconfigure strobe or latency state while either PC still owes
// WRITE strobe edges; the decision reads the common physical obligations.
#[test]
fn mrs_during_owed_write_strobes_is_rejected_from_common_facts() {
    let mut events = events(false, false);
    set_column(&mut events, 30, [false; 8]);
    set_column(&mut events, 31, [false; 8]);
    let mut s = strobe_session();
    let error = first_error(&mut s, &events);
    assert!(
        error.contains("MRS requires completed strobe trains"),
        "{error}"
    );
}

/// A4 (SPEC §13.1): every required WDQS edge of a WRITE train (Figures 31/40:
/// preamble 0-3, data 4-11, postamble 12-15) is an obligation of its own.
/// Deleting any one fails at that edge's deadline with no later controller
/// input (CK continues); before the deadline the edge is pending; no beat
/// from the missing edge onward reaches the array.
#[test]
fn deleting_any_write_wdqs_edge_fails_at_its_own_deadline() {
    use hbm3_model::contracts::Status;
    use hbm3_model::write_strobe::{StrobeDirection, StrobeFaultKind};
    let all = events(false, false);
    for pc in 0..2u8 {
        for edge in 0..16u64 {
            let due = (16 + u64::from(pc)) * CK + edge * CK / 4;
            let mut input = all.clone();
            input
                .get_mut(&due)
                .unwrap()
                .retain(|d| !d.pin.starts_with(&format!("WDQS{pc}_")));
            let mut s = session();
            for (at, drives) in input.range(..due) {
                while let Some(t) = s.next_completion().filter(|t| t.0 < *at) {
                    s.advance(t, &[]).unwrap();
                }
                s.advance(SimTime(*at), drives).unwrap();
            }
            // Delayed latches of earlier edges wake on their own first.
            while let Some(t) = s.next_completion().filter(|t| t.0 < due) {
                s.advance(t, &[]).unwrap();
            }
            let state = s.inspect_core();
            let pending = state
                .physical_edges
                .iter()
                .find(|e| e.pc == pc && e.at == SimTime(due))
                .unwrap();
            assert_eq!(pending.status, Status::Planned, "pc{pc} edge {edge}");
            assert!(!s.stopped());
            assert!(
                state
                    .operations
                    .iter()
                    .all(|p| p.physical_failures.is_empty())
            );
            // The deadline wakes the host by itself.
            assert_eq!(
                s.next_completion(),
                Some(SimTime(due)),
                "pc{pc} edge {edge}"
            );
            // CK keeps running; only the WDQS edge never arrives.
            assert!(
                s.advance(SimTime(due), &input[&due]).is_err(),
                "pc{pc} edge {edge}"
            );
            assert!(s.stopped());
            let state = s.inspect_core();
            let failures: Vec<_> = state
                .operations
                .iter()
                .flat_map(|p| p.physical_failures.iter().map(move |f| (p.address.pc, f)))
                .collect();
            assert_eq!(failures.len(), 1, "pc{pc} edge {edge}: {failures:?}");
            let (owner, fault) = failures[0];
            assert_eq!(owner, pc);
            assert_eq!(fault.direction, StrobeDirection::Write);
            assert_eq!(fault.kind, StrobeFaultKind::MissingEdge);
            assert_eq!(fault.expected_at, Some(SimTime(due)));
            assert_eq!(fault.detected_at, SimTime(due));
            assert!(state.physical_edges.iter().any(|e| e.pc == pc
                && e.at == SimTime(due)
                && matches!(e.status, Status::Failed { .. })));
            // SPEC §10: beats confirmed before the missing edge keep their
            // values; no beat from the missing edge onward is written.
            let confirmed = edge.saturating_sub(4).min(8) as usize;
            for (i, beat) in s.read_memory(address(pc)).iter().enumerate() {
                if i < confirmed {
                    assert_eq!(beat.known_mask, u32::MAX, "pc{pc} edge {edge} beat {i}");
                    assert_eq!(beat.value, 100 + u32::from(pc) * 100 + i as u32);
                } else {
                    assert_eq!(beat.known_mask, 0, "pc{pc} edge {edge} beat {i}");
                }
            }
        }
    }
}

/// A4 cancellation: RESET_n asserted before a deleted edge's deadline cancels
/// the pending edges and both WRITE plans at the reset time; the missing edge
/// never surfaces as a fault afterwards, and edges confirmed earlier stay so.
#[test]
fn reset_before_a_deleted_wdqs_edge_leaves_no_ghost_fault() {
    use hbm3_model::contracts::Status;
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    let init: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-pin-initialization.json"
    ))
    .unwrap();
    // Functional reset needs the MRS parameters of re-initialization.
    c.mrs = init.mrs;
    c.features.push("mrs".into());
    let x = |pin: &str| PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value: Logic::X,
    };
    for pc in 0..2u8 {
        for edge in 0..16u64 {
            let due = (16 + u64::from(pc)) * CK + edge * CK / 4;
            let reset = due - CK / 8;
            let mut input = events(false, false);
            input
                .get_mut(&due)
                .unwrap()
                .retain(|d| !d.pin.starts_with(&format!("WDQS{pc}_")));
            input
                .get_mut(&0)
                .unwrap()
                .push(drive("RESET_n".into(), true));
            let mut s = ActPinSession::with_write_data(
                c.clone().validate().unwrap(),
                SimDuration(10_000),
                SimDuration(10_000),
                "synthetic reset-cancel fixture".into(),
            )
            .unwrap();
            for (at, drives) in input.range(..reset) {
                s.advance(SimTime(*at), drives).unwrap();
            }
            let before = s.inspect_core().physical_edges;
            // Asynchronous reset; the mission clock is no longer valid.
            s.advance(
                SimTime(reset),
                &[drive("RESET_n".into(), false), x("CK_t"), x("CK_c")],
            )
            .unwrap();
            // The controller keeps toggling the rest of the old train.
            for (at, drives) in input.range(reset + 1..) {
                let strobes: Vec<_> = drives
                    .iter()
                    .filter(|d| d.pin.starts_with("WDQS") || d.pin.starts_with("DQ"))
                    .cloned()
                    .collect();
                s.advance(SimTime(*at), &strobes)
                    .unwrap_or_else(|e| panic!("pc{pc} edge {edge}: ghost failure {e}"));
            }
            let state = s.inspect_core();
            assert!(!s.stopped());
            for plan in &state.operations {
                assert!(plan.physical_failures.is_empty(), "pc{pc} edge {edge}");
                assert_eq!(
                    plan.cancellation.as_ref().map(|c| c.0),
                    Some(SimTime(reset))
                );
            }
            for e in &state.physical_edges {
                match &e.status {
                    Status::Confirmed => assert!(e.at.0 < reset),
                    Status::Cancelled { at, .. } => {
                        assert_eq!(*at, SimTime(reset));
                        assert!(e.at.0 >= reset);
                    }
                    other => panic!("pc{pc} edge {edge}: {other:?} at {}", e.at.0),
                }
                if let Some(old) = before.iter().find(|b| b.pc == e.pc && b.at == e.at)
                    && old.status == Status::Confirmed
                {
                    assert_eq!(e.status, Status::Confirmed);
                }
            }
            assert!(state.diagnostics.iter().all(|d| !matches!(
                d.consequence,
                hbm3_model::response::DeviceConsequence::PhysicalWriteFailed { .. }
            )));
        }
    }
}

mod write_input {
    //! Table 92 WRITE input timing on the unmatched path (section 6.3.3.3,
    //! REF:3848–3862; Table 92 REF:10300–10344): each beat is latched
    //! tWDQS2DQ_I after its WDQS edge, tDIVW (0.30 UI) centred on the latch,
    //! tDIPW (0.55 UI) the narrowest data level. UI = tCK/4 = 250 ps.
    use super::*;
    const UI: u64 = CK / 4;
    const HALF_DIVW: u64 = 37_500; // ceil(0.30 x 250 ps) / 2
    const DIPW: u64 = 137_500; // 0.55 x 250 ps
    fn session_with(latch: u64) -> ActPinSession {
        session_with_offsets(latch, &[])
    }
    fn session_with_offsets(latch: u64, offsets: &[(&str, i64)]) -> ActPinSession {
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        let input = c.write_input.as_mut().unwrap();
        input.wdqs2dq_i.value = latch;
        input.lane_offsets = offsets.iter().map(|(l, o)| (l.to_string(), *o)).collect();
        ActPinSession::with_write_data(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic".into(),
        )
        .unwrap()
    }
    /// Move every DQ drive by `shift` (the controller trains DQ to the latch).
    fn shifted(shift: u64) -> BTreeMap<u64, Vec<PinDrive>> {
        let mut out = BTreeMap::<u64, Vec<PinDrive>>::new();
        for (at, drives) in events(false, false) {
            for d in drives {
                let t = if d.pin.starts_with("DQ") {
                    at + shift
                } else {
                    at
                };
                out.entry(t).or_default().push(d);
            }
        }
        out
    }
    fn run(s: &mut ActPinSession, events: BTreeMap<u64, Vec<PinDrive>>) -> Result<(), String> {
        let end = *events.keys().last().unwrap();
        for (at, drives) in events {
            s.advance(SimTime(at), &drives)?;
        }
        while let Some(t) = s.next_completion().filter(|t| t.0 <= end) {
            s.advance(t, &[])?;
        }
        Ok(())
    }
    #[test]
    fn twdqs2dq_i_is_checked_against_table_92() {
        for (value, ok) in [
            (149_999, false),
            (150_000, true),
            (900_000, true),
            (900_001, false),
        ] {
            let mut c: Config =
                serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
            c.write_input.as_mut().unwrap().wdqs2dq_i.value = value;
            assert_eq!(c.validate().is_ok(), ok, "{value}");
        }
        // WRITE data pins need it.
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        c.write_input = None;
        let err = ActPinSession::with_write_data(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic".into(),
        )
        .err()
        .unwrap();
        assert!(err.contains("write_input"), "{err}");
    }
    #[test]
    fn the_latch_delay_binds_each_beat_even_beyond_a_ui() {
        // tWDQS2DQ_I = 900 ps (Table 92 maximum) spans 3.6 UI. DQ trained to
        // the latch (each level from 125 ps before it, i.e. the edge-aligned
        // drive 20 ps before the edge moved by 900 - 105 ps) writes the
        // intended beats on both PCs.
        let mut s = session_with(900_000);
        run(&mut s, shifted(900_000 - 105_000)).unwrap();
        for pc in 0..2 {
            for (i, beat) in s.read_memory(address(pc)).into_iter().enumerate() {
                assert_eq!(
                    (beat.value, beat.known_mask),
                    (100 * (pc as u32 + 1) + i as u32, u32::MAX)
                );
            }
        }
        // The edge-aligned waveform instead latches the level driven
        // floor((900 + 20) / 250) = 3 beats later, within its window.
        let mut s = session_with(900_000);
        run(&mut s, events(false, false)).unwrap();
        let beats = s.read_memory(address(0));
        assert_eq!((beats[0].value, beats[0].known_mask), (103, u32::MAX));
        assert_eq!(beats[4].value, 107);
    }
    /// Beat 0 of PC0: WDQS edge 17 ns, latch 150 ps later. DQ2 is 1 in beats
    /// 0–3 (values 100–103), so it is changed here alone.
    fn dq2(changes: &[(u64, bool)]) -> BTreeMap<u64, Vec<PinDrive>> {
        let mut e = events(false, false);
        for &(at, high) in changes {
            e.entry(at).or_default().push(drive("DQ2".into(), high));
        }
        e
    }
    fn beat0(changes: &[(u64, bool)]) -> (Result<(), String>, BurstAddress, ActPinSession) {
        beat0_offsets(changes, &[])
    }
    fn beat0_offsets(
        changes: &[(u64, bool)],
        offsets: &[(&str, i64)],
    ) -> (Result<(), String>, BurstAddress, ActPinSession) {
        let mut s = session_with_offsets(150_000, offsets);
        let result = run(&mut s, dq2(changes));
        (result, address(0), s)
    }
    #[test]
    fn tdivw_is_centred_on_the_latch_inclusive_at_both_ends() {
        let latch = 17 * CK + 150_000;
        let lead = 17 * CK - 20_000 + 1; // after beat 0's own drive
        for (rise, ok) in [(latch - HALF_DIVW, true), (latch - HALF_DIVW + 1, false)] {
            let (result, a, s) = beat0(&[(lead, false), (rise, true)]);
            assert_eq!(result.is_ok(), ok, "setup {rise}: {result:?}");
            let beat = s.read_memory(a)[0];
            assert_eq!(beat.known_mask & 4 != 0, ok);
        }
        for (fall, ok) in [(latch + HALF_DIVW, true), (latch + HALF_DIVW - 1, false)] {
            let (result, a, s) = beat0(&[(fall, false)]);
            assert_eq!(result.is_ok(), ok, "hold {fall}: {result:?}");
            let beat = s.read_memory(a)[0];
            assert_eq!((beat.known_mask & 4 != 0, beat.value & 4 != 0), (ok, ok));
        }
        let _ = UI;
    }
    #[test]
    fn a_level_meeting_tdivw_must_still_last_tdipw() {
        use hbm3_model::sampling::SampleFault;
        let latch = 17 * CK + 150_000;
        let lead = 17 * CK - 20_000 + 1;
        let rise = latch - HALF_DIVW;
        for (fall, ok) in [
            (rise + DIPW, true),
            (rise + DIPW - 1, false),
            (latch + HALF_DIVW, false),
        ] {
            let (result, a, s) = beat0(&[(lead, false), (rise, true), (fall, false)]);
            assert_eq!(result.is_ok(), ok, "width {}: {result:?}", fall - rise);
            if !ok {
                let state = s.inspect_core();
                let plan = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
                let fault = plan.obligations[0].failure.as_ref().unwrap();
                assert!(fault.sampling.iter().any(|r| {
                    r.pin == "DQ2"
                        && r.faults
                            .iter()
                            .any(|f| matches!(f, SampleFault::PulseWidth { .. }))
                }));
                assert_eq!(s.read_memory(a)[0].known_mask, !4);
            }
        }
    }
    fn validates(offsets: &[(&str, i64)]) -> Result<(), String> {
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        c.write_input.as_mut().unwrap().lane_offsets =
            offsets.iter().map(|(l, o)| (l.to_string(), *o)).collect();
        c.validate().map(|_| ())
    }
    #[test]
    fn lane_offsets_are_limited_per_table_39_group_and_across_the_dword() {
        // Table 92 tDQ2DQtra_I within a Table 39 group (T0: DQ0..2, DQ8..10,
        // ECC0/1), inclusive at 10 ps.
        assert!(validates(&[("DQ0", 10_000)]).is_ok());
        assert!(validates(&[("ECC1", 10_000), ("DQ8", 5_000)]).is_ok());
        let err = validates(&[("DQ0", 10_001)]).unwrap_err();
        assert!(err.contains("tDQ2DQtra_I"), "{err}");
        // Each group within 10 ps of itself, 40 ps apart across the DWORD
        // (tDQ2DQter_I): group T3 moved as a whole.
        let t3 = ["DQ16", "DQ17", "DQ18", "DQ24", "DQ25", "DQ26"];
        let whole = |o: i64| t3.iter().map(|l| (*l, o)).collect::<Vec<_>>();
        assert!(validates(&whole(40_000)).is_ok());
        let err = validates(&whole(40_001)).unwrap_err();
        assert!(err.contains("tDQ2DQter_I"), "{err}");
        // Two groups each within limits but 40 ps + 1 fs apart.
        let mut two = whole(20_001);
        two.extend(["DQ3", "DQ4", "DQ11", "DQ12", "RD0", "DPAR"].map(|l| (l, -20_000)));
        assert!(validates(&two).is_err());
        // A lane's own delay stays a tWDQS2DQ_I (synthetic D = 150 ps).
        let all = |o: i64| {
            hbm3_model::config::WRITE_DESKEW_GROUPS
                .iter()
                .flat_map(|g| g.iter().map(move |l| (*l, o)))
                .collect::<Vec<_>>()
        };
        assert!(validates(&all(0)).is_ok());
        let err = validates(&all(-1)).unwrap_err();
        assert!(err.contains("tWDQS2DQ_I"), "{err}");
        // Only Table 39 pins carry offsets (DWORD-local names).
        assert!(validates(&[("DQ32", 0)]).is_err());
        assert!(validates(&[("DPAR0", 0)]).is_err());
    }
    #[test]
    fn a_legal_lane_offset_moves_only_that_lanes_window() {
        // The same DQ2 fall at the hold boundary of the nominal latch: legal
        // with no offset, a hold failure once DQ2 latches 10 ps later
        // (tDQ2DQtra_I, inclusive), and legal again at the moved boundary.
        let latch = 17 * CK + 150_000;
        let fall = latch + HALF_DIVW;
        let (result, a, s) = beat0_offsets(&[(fall, false)], &[]);
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(s.read_memory(a)[0].known_mask, u32::MAX);
        let (result, a, s) = beat0_offsets(&[(fall, false)], &[("DQ2", 10_000)]);
        assert!(result.is_err());
        let state = s.inspect_core();
        let plan = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
        let fault = plan.obligations[0].failure.as_ref().unwrap();
        assert!(fault.sampling.iter().all(|r| r.pin == "DQ2"), "{fault:?}");
        // Only DQ2 of beat 0 is unknown.
        assert_eq!(s.read_memory(a)[0].known_mask, !4);
        // At the moved boundary the fall is legal again.
        let (result, a, s) = beat0_offsets(&[(fall + 10_000, false)], &[("DQ2", 10_000)]);
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(s.read_memory(a)[0].known_mask, u32::MAX);
    }
    #[test]
    fn a_width_failure_on_the_last_wra_beat_blocks_data_end_and_auto_precharge() {
        // PC0 WRITE with AP (Table 31 C3). DQ2 is 0 in beats 6 and 7; a high
        // level that meets tDIVW around beat 7's latch but is 1 fs short of
        // tDIPW fails beat 7 alone. Its evidence is required by DataEnd,
        // which the AP close depends on: neither may complete, nor may AP
        // start, while the earlier beats and PC1's write stay confirmed.
        use hbm3_model::{
            contracts::{FactKey, Status},
            sampling::SampleFault,
        };
        let c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
        let mut s = ActPinSession::with_write_data(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic WRA tDIPW fault".into(),
        )
        .unwrap();
        let mut e = events(false, false);
        for d in e.get_mut(&(13 * CK - 20_000)).unwrap() {
            if d.pin == "C3" {
                d.value = Logic::One;
            }
        }
        let latch = 17 * CK + 7 * UI + 150_000;
        let rise = latch - HALF_DIVW;
        e.entry(rise).or_default().push(drive("DQ2".into(), true));
        e.entry(rise + DIPW - 1)
            .or_default()
            .push(drive("DQ2".into(), false));
        assert!(run(&mut s, e).is_err());
        let state = s.inspect_core();
        let plan = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
        assert!(plan.scheduled_close.is_some());
        for (i, beat) in plan.obligations.iter().enumerate() {
            assert_eq!(
                matches!(beat.status, Status::Failed { .. }),
                i == 7,
                "beat {i}"
            );
        }
        let fault = plan.obligations[7].failure.as_ref().unwrap();
        assert!(fault.sampling.iter().all(|r| {
            r.pin == "DQ2"
                && r.faults
                    .iter()
                    .all(|f| matches!(f, SampleFault::PulseWidth { .. }))
        }));
        for key in [
            FactKey::DataEnd,
            FactKey::AutoPrechargeStart,
            FactKey::AutoPrechargeDone,
        ] {
            assert!(
                matches!(plan.fact(key).status, Status::Failed { .. }),
                "{key:?}"
            );
        }
        let beats = s.read_memory(address(0));
        assert!(beats[..7].iter().all(|b| b.known_mask == u32::MAX));
        assert_eq!(beats[7].known_mask, !4);
        assert!(
            !s.drain_observations()
                .iter()
                .any(|o| o.kind == "AutoPrechargeStarted")
        );
        let other = state.operations.iter().find(|p| p.address.pc == 1).unwrap();
        assert!(
            other
                .obligations
                .iter()
                .all(|b| !matches!(b.status, Status::Failed { .. }))
        );
    }
    #[test]
    fn snapshots_between_edge_latch_and_confirmation_resume_like_the_continuous_run() {
        // PC0 beat 7: WDQS edge 18.75 ns, latch 150 ps later, confirmation
        // 100 ps after that; PC1's burst overlaps. Before the confirmation
        // the core holds the beat (and DataEnd) open, however far the host
        // has advanced; a snapshot at either intermediate instant resumes to
        // the same state as the uninterrupted run.
        use hbm3_model::contracts::{FactKey, Status};
        let edge = 17 * CK + 7 * UI;
        let e = events(false, false);
        // Events in (from, to] (from None: from the start), then `to`.
        let step = |s: &mut ActPinSession, from: Option<u64>, to: u64| {
            let first = from.map_or(0, |f| f + 1);
            for (at, d) in e.range(first..=to) {
                while let Some(t) = s.next_completion().filter(|t| t.0 < *at) {
                    s.advance(t, &[]).unwrap();
                }
                s.advance(SimTime(*at), d).unwrap();
            }
            if !e.contains_key(&to) {
                while let Some(t) = s.next_completion().filter(|t| t.0 < to) {
                    s.advance(t, &[]).unwrap();
                }
                s.advance(SimTime(to), &[]).unwrap();
            }
        };
        let end = *e.keys().last().unwrap();
        for cut in [edge + 1, edge + LATCH + 1] {
            let mut continuous = session_with(150_000);
            let mut split = session_with(150_000);
            step(&mut continuous, None, cut);
            step(&mut split, None, cut);
            let state = split.inspect_core();
            let plan = state.operations.iter().find(|p| p.address.pc == 0).unwrap();
            assert_eq!(plan.obligations[7].status, Status::Planned, "cut {cut}");
            assert_eq!(plan.fact(FactKey::DataEnd).status, Status::Planned);
            assert_eq!(split.read_memory(address(0))[7].known_mask, 0);
            let bytes = split.snapshot_bytes("latch").unwrap();
            let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "latch").unwrap();
            step(&mut continuous, Some(cut), end);
            step(&mut restored, Some(cut), end);
            assert_eq!(
                restored.snapshot_bytes("end").unwrap(),
                continuous.snapshot_bytes("end").unwrap(),
                "cut {cut}"
            );
            for pc in 0..2 {
                for (i, beat) in restored.read_memory(address(pc)).into_iter().enumerate() {
                    assert_eq!(
                        (beat.value, beat.known_mask),
                        (100 * (pc as u32 + 1) + i as u32, u32::MAX)
                    );
                }
            }
        }
    }
}

mod read_window {
    //! Table 92 READ output windows on the pins (Figure 31; Table 38
    //! offsets): a lane carries beat k from its latest valid transition
    //! (RDQS edge + offset) until the earliest permitted invalid transition,
    //! max(tQH(min), offset + tQW(min)) after the edge, and is X between
    //! beats (the guaranteed window, not a claim that a device drives X).
    //! UI 250 ps: tQH(min) = 0.84 UI = 210 ps, tQW(min) = 192.5 ps.
    use super::*;
    use hbm3_model::pins::ResolvedPin;
    const QH: u64 = 210_000;
    fn pins(
        snapshots: &[(u8, hbm3_model::read_pins::ReadPinSnapshot)],
        pc: u8,
        at: u64,
    ) -> BTreeMap<String, ResolvedPin> {
        snapshots
            .iter()
            .find(|(p, s)| *p == pc && s.at == SimTime(at))
            .unwrap_or_else(|| panic!("no PC{pc} snapshot at {at}"))
            .1
            .pins
            .clone()
    }
    fn bit(pins: &BTreeMap<String, ResolvedPin>, lane: usize) -> Logic {
        pins[&format!("DQ{lane}")].value
    }
    #[test]
    fn each_beat_is_valid_from_its_rdqs_edge_until_tqh_and_unknown_between_beats() {
        let c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        let mut s = full_pin_read_run(c, false);
        let snapshots = s.drain_read_pins();
        for pc in 0..2u8 {
            for beat in 0..8u64 {
                let edge = (36 + u64::from(pc)) * CK + beat * CK / 4;
                let value = 100 + u32::from(pc) * 100 + beat as u32;
                let valid = pins(&snapshots, pc, edge);
                let sampled = sample_dword(std::array::from_fn(|i| &valid[&format!("DQ{i}")]));
                assert_eq!((sampled.value, sampled.known_mask), (value, u32::MAX));
                // Every snapshot inside the window (the other PC's events
                // also produce them) holds the beat; at tQH every data lane
                // leaves it, DBI (read DBI off) stays released.
                for (_, inside) in snapshots
                    .iter()
                    .filter(|(p, s)| *p == pc && s.at.0 > edge && s.at.0 < edge + QH)
                {
                    let held =
                        sample_dword(std::array::from_fn(|i| &inside.pins[&format!("DQ{i}")]));
                    assert_eq!((held.value, held.known_mask), (value, u32::MAX));
                }
                let invalid = pins(&snapshots, pc, edge + QH);
                assert!(
                    (0..32).all(|i| bit(&invalid, i) == Logic::X),
                    "PC{pc} beat {beat}"
                );
                assert_eq!(invalid["DBI0"].value, Logic::Z);
            }
            // After the last beat the lanes stay X until the release.
            let last = (36 + u64::from(pc)) * CK + 7 * CK / 4;
            assert_eq!(bit(&pins(&snapshots, pc, last + CK / 4), 0), Logic::Z);
        }
    }
    #[test]
    fn declared_lane_offsets_move_only_their_lanes_windows() {
        // Group T0 (DQ0..2, DQ8..10, ECC0/1) 20 ps after RDQS, DQ16 (T3)
        // 10 ps before it; tWDQS2DQ_O 500 ps, tDQSS 0. Beat 1 of PC0 = 101:
        // DQ0 = 1, DQ3 = 0, DQ5 = 1, DQ16 = 0.
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        let fs = |value: u64| hbm3_model::config::Parameter {
            value,
            unit: hbm3_model::config::Unit::Fs,
            evidence: hbm3_model::config::Evidence {
                kind: hbm3_model::config::EvidenceKind::Synthetic,
                document: "mechanism-test".into(),
                locator: "read lane offset fixture".into(),
            },
        };
        let mut offsets: BTreeMap<String, i64> = hbm3_model::config::READ_DESKEW_GROUPS[0]
            .iter()
            .map(|l| (l.to_string(), 20_000))
            .collect();
        offsets.insert("DQ16".into(), -10_000);
        c.pin_timing = Some(hbm3_model::config::PinTimingConfig {
            dqss_fs: 0,
            dqss_evidence: fs(0).evidence,
            read_output: fs(500_000),
            read_output_min: fs(500_000),
            read_output_max: fs(500_000),
            read_lane_offsets: offsets,
            read_offsets_evidence: Some(fs(0).evidence),
        });
        if let Some(pd) = c.power_down.as_mut() {
            pd.read_tail_cycles.value = 1;
        }
        let mut s = full_pin_read_run(c, false);
        let snapshots = s.drain_read_pins();
        let edge = 36 * CK + CK / 4 + 500_000;
        // DQ16 already carries beat 1 10 ps early; T0 and the rest are
        // still between beats.
        let early = pins(&snapshots, 0, edge - 10_000);
        assert_eq!(
            (bit(&early, 16), bit(&early, 0), bit(&early, 3)),
            (Logic::Zero, Logic::X, Logic::X)
        );
        let on = pins(&snapshots, 0, edge);
        assert_eq!(
            (bit(&on, 0), bit(&on, 3), bit(&on, 5)),
            (Logic::X, Logic::Zero, Logic::One)
        );
        let late = pins(&snapshots, 0, edge + 20_000);
        assert_eq!(bit(&late, 0), Logic::One);
        let sampled = sample_dword(std::array::from_fn(|i| &late[&format!("DQ{i}")]));
        assert_eq!((sampled.value, sampled.known_mask), (101, u32::MAX));
        // Invalid from max(tQH, offset + tQW): 210 ps for the nominal lanes
        // and DQ16, 20 + 192.5 ps for T0, which outlives tQH.
        let qh = pins(&snapshots, 0, edge + QH);
        assert_eq!(
            (bit(&qh, 3), bit(&qh, 16), bit(&qh, 0)),
            (Logic::X, Logic::X, Logic::One)
        );
        let t0 = pins(&snapshots, 0, edge + 212_500);
        assert_eq!(bit(&t0, 0), Logic::X);
    }
    /// Events in (from, to] with the session's own wakeups in between.
    fn step(s: &mut ActPinSession, e: &BTreeMap<u64, Vec<PinDrive>>, from: Option<u64>, to: u64) {
        let first = from.map_or(0, |f| f + 1);
        for (at, d) in e.range(first..=to) {
            while let Some(t) = s.next_completion().filter(|t| t.0 < *at) {
                s.advance(t, &[]).unwrap();
            }
            s.advance(SimTime(*at), d).unwrap();
        }
        if !e.contains_key(&to) {
            while let Some(t) = s.next_completion().filter(|t| t.0 < to) {
                s.advance(t, &[]).unwrap();
            }
            s.advance(SimTime(to), &[]).unwrap();
        }
    }
    #[test]
    fn a_snapshot_between_beats_resumes_like_the_continuous_run() {
        // PC0 beat 0 leaves its window at 36.21 ns, beat 1 enters at 36.25.
        let c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        let cut = 36 * CK + QH + 10_000;
        let (mut continuous, e) = full_pin_read_input(c.clone(), false);
        let (mut split, _) = full_pin_read_input(c, false);
        let end = *e.keys().last().unwrap();
        step(&mut continuous, &e, None, cut);
        step(&mut split, &e, None, cut);
        let between = split.drain_read_pins();
        let (_, last) = between.iter().rev().find(|(pc, _)| *pc == 0).unwrap();
        assert!((0..32).all(|i| last.pins[&format!("DQ{i}")].value == Logic::X));
        continuous.drain_read_pins();
        let bytes = split.snapshot_bytes("x-window").unwrap();
        let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "x-window").unwrap();
        step(&mut continuous, &e, Some(cut), end);
        step(&mut restored, &e, Some(cut), end);
        let after: Vec<_> = restored.drain_read_pins();
        assert_eq!(
            format!("{after:?}"),
            format!("{:?}", continuous.drain_read_pins())
        );
        // Beat 1 still arrives in its window after the restore.
        let beat1 = pins(&after, 0, 36 * CK + CK / 4);
        let sampled = sample_dword(std::array::from_fn(|i| &beat1[&format!("DQ{i}")]));
        assert_eq!((sampled.value, sampled.known_mask), (101, u32::MAX));
        assert_eq!(
            restored.snapshot_bytes("end").unwrap(),
            continuous.snapshot_bytes("end").unwrap()
        );
    }
    #[test]
    fn reset_inside_a_read_window_revives_no_cached_beat() {
        // RESET_n 100 ps into PC0 beat 2's window (36.5 ns): neither the
        // cached beat nor any later window event drives a value again,
        // continuously or after a restore at the reset.
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        let init: Config = serde_json::from_str(include_str!(
            "../../../profiles/synthetic-pin-initialization.json"
        ))
        .unwrap();
        c.mrs = init.mrs;
        c.features.push("mrs".into());
        let (s, mut e) = full_pin_read_input(c, false);
        e.get_mut(&0).unwrap().push(drive("RESET_n".into(), true));
        let reset = 36 * CK + 2 * CK / 4 + 100_000;
        for restore in [false, true] {
            let mut s = s.clone();
            step(&mut s, &e, None, reset - 1);
            let x = |pin: &str| PinDrive {
                pin: pin.into(),
                driver: Driver::Controller,
                value: Logic::X,
            };
            s.advance(
                SimTime(reset),
                &[drive("RESET_n".into(), false), x("CK_t"), x("CK_c")],
            )
            .unwrap();
            if restore {
                let bytes = s.snapshot_bytes("reset").unwrap();
                s = ActPinSession::from_snapshot_bytes(&bytes, "reset").unwrap();
            }
            let strobes: BTreeMap<u64, Vec<PinDrive>> = e
                .range(reset + 1..)
                .map(|(at, d)| {
                    (
                        *at,
                        d.iter()
                            .filter(|d| d.pin.starts_with("WDQS"))
                            .cloned()
                            .collect(),
                    )
                })
                .collect();
            let end = *strobes.keys().last().unwrap() + 4 * CK;
            step(&mut s, &strobes, Some(reset), end);
            // Reset leaves the DWORD outputs undefined (X, SPEC section 6);
            // no known beat value is driven again.
            let mut checked = 0;
            for (pc, snapshot) in s.drain_read_pins() {
                if snapshot.at.0 >= reset {
                    checked += 1;
                    for i in 0..32 {
                        let device = snapshot.pins[&format!("DQ{i}")]
                            .drivers
                            .get(&Driver::Device);
                        assert!(
                            device.is_none_or(|v| *v == Logic::X),
                            "restore {restore}: PC{pc} DQ{i} {device:?} at {}",
                            snapshot.at.0
                        );
                    }
                }
            }
            assert!(checked > 0);
        }
    }
}
