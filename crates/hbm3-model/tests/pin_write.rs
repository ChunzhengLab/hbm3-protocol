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
                        },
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
    let mut s = ActPinSession::with_data_strobes(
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
    for (at, drives) in input {
        s.advance(SimTime(at), &drives).unwrap();
    }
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
