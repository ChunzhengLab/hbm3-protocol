//! §6.11.1/6.11.2, Tables 23/64/65/93, explicit nominal clock tree.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Unit},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    duty_cycle::Measurement,
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const CK: u64 = 500_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-duty-cycle.json")).unwrap()
}
fn drive(pin: impl Into<String>, value: bool) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value: if value { Logic::One } else { Logic::Zero },
    }
}
fn mrs(address: u8, value: u8) -> [[bool; 8]; 2] {
    [
        [
            false,
            false,
            false,
            address & 16 != 0,
            value & 32 != 0,
            value & 64 != 0,
            value & 128 != 0,
            address & 1 != 0,
        ],
        [
            address & 2 != 0,
            address & 4 != 0,
            address & 8 != 0,
            value & 1 != 0,
            value & 2 != 0,
            value & 4 != 0,
            value & 8 != 0,
            value & 16 != 0,
        ],
    ]
}
fn waveform(two: bool) -> Events {
    let mut e = Events::new();
    e.insert(
        0,
        vec![
            drive("CK_t", false),
            drive("CK_c", true),
            drive("WDQS0_t", false),
            drive("WDQS0_c", true),
            drive("WDQS1_t", false),
            drive("WDQS1_c", true),
        ],
    );
    let programming = if two {
        vec![
            (1, 11, 0),
            (12, 8, 2),
            (25, 8, 0),
            (36, 11, 0x7f),
            (47, 8, 2),
            (60, 8, 0),
        ]
    } else {
        vec![(1, 11, 0), (12, 8, 2), (25, 8, 0)]
    };
    let end = if two { 72 } else { 37 };
    for half in 2..=2 * end {
        let at = half * CK / 2;
        let col = programming
            .iter()
            .find_map(|(start, address, value)| {
                ((2 * start..=2 * start + 1).contains(&half))
                    .then(|| mrs(*address, *value)[(half - 2 * start) as usize])
            })
            .unwrap_or([true; 8]);
        e.entry(at - 20_000).or_default().extend(
            (0..10).map(|i| drive(format!("R{i}"), true)).chain(
                col.into_iter()
                    .enumerate()
                    .map(|(i, v)| drive(format!("C{i}"), v)),
            ),
        );
        e.entry(at)
            .or_default()
            .extend([drive("CK_t", half % 2 == 0), drive("CK_c", half % 2 != 0)]);
        e.entry(at + 10_000).or_default();
    }
    // Both streams are already running before the enabling MRS; the pulse
    // train may stop after the measurement completes, while DERR stays latched.
    for (start, end) in if two {
        vec![(11, 24), (46, 59)]
    } else {
        vec![(11, 24)]
    } {
        for pc in 0..2 {
            let high = if pc == 0 { 110_000 } else { 125_000 };
            for pulse in 0..2 * (end - start) {
                let rise = start * CK + CK / 4 + pulse * CK / 2;
                e.entry(rise).or_default().extend([
                    drive(format!("WDQS{pc}_t"), true),
                    drive(format!("WDQS{pc}_c"), false),
                ]);
                e.entry(rise + high).or_default().extend([
                    drive(format!("WDQS{pc}_t"), false),
                    drive(format!("WDQS{pc}_c"), true),
                ]);
            }
        }
    }
    e
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic duty-cycle windows".into(),
    )
    .unwrap()
}
fn advance(s: &mut ActPinSession, events: &Events) -> Result<(), String> {
    for (at, drives) in events {
        while s.next_completion().is_some_and(|deadline| deadline.0 < *at) {
            let next = s.next_completion().unwrap();
            s.advance(next, &[])?;
        }
        s.advance(SimTime(*at), drives)?;
    }
    Ok(())
}
fn measurements(s: &mut ActPinSession) -> Vec<Measurement> {
    s.drain_observations()
        .into_iter()
        .filter(|o| o.kind == "DcmMeasurement")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect()
}
#[test]
fn measure_adjust_remeasure_latches_both_pcs_and_restores_derr_at_tmod() {
    let mut s = session(config());
    advance(&mut s, &waveform(true)).unwrap();
    let m = measurements(&mut s);
    assert_eq!(m.len(), 4);
    for (index, expected) in [
        (0, [Logic::Zero, Logic::One]),
        (1, [Logic::One, Logic::Zero]),
    ] {
        for pc in 0..2 {
            let r = &m[index * 2 + pc];
            assert_eq!(r.at, SimTime([24, 59][index] * CK));
            assert_eq!(r.pc, pc as u8);
            assert_eq!(r.pulses, 24);
            assert_eq!(r.result, expected[pc]);
        }
    }
    assert_eq!(m[2].dca_code, 15);
    assert_eq!(m[2].internal_offset_fs, Some(21000));
    assert_eq!(m[3].dca_code, 7);
    assert_eq!(m[3].internal_offset_fs, Some(-22000));
    let pins = s.drain_read_pins();
    for pc in 0..2 {
        let before = pins
            .iter()
            .find(|(p, b)| *p == pc && b.at == SimTime(23 * CK))
            .unwrap();
        assert_eq!(before.1.pins["DERR"].value, Logic::X);
        let result = pins
            .iter()
            .find(|(p, b)| *p == pc && b.at == SimTime(24 * CK))
            .unwrap();
        assert_eq!(
            result.1.pins["DERR"].value,
            [Logic::Zero, Logic::One][pc as usize]
        );
        let held = pins
            .iter()
            .find(|(p, b)| *p == pc && b.at == SimTime(25 * CK))
            .unwrap();
        assert_eq!(
            held.1.pins["DERR"].value,
            [Logic::Zero, Logic::One][pc as usize]
        );
        let default = pins
            .iter()
            .find(|(p, b)| *p == pc && b.at == SimTime(35 * CK))
            .unwrap();
        assert_eq!(default.1.pins["DERR"].value, Logic::Zero);
    }
    assert_eq!(s.mode_register(11).unwrap(), Some(0x7f));
    assert!(!s.duty_cycle().unwrap().enabled);
}
#[test]
fn absent_internal_tree_or_dca_curve_is_unknown_not_raw_input_duty() {
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().clock_tree = None;
    let mut s = session(c);
    advance(&mut s, &waveform(false)).unwrap();
    assert!(measurements(&mut s).iter().all(|m| m.result == Logic::X));
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().clock_tree.as_mut().unwrap()[1].dca = None;
    let mut s = session(c);
    advance(&mut s, &waveform(true)).unwrap();
    let m = measurements(&mut s);
    assert_eq!(m[1].result, Logic::One);
    assert_eq!(m[2].result, Logic::One);
    assert_eq!(m[3].result, Logic::X);
}
#[test]
fn measurement_pulses_are_continuous_even_and_required_from_first_mrs_edge() {
    let mut missing = waveform(false);
    // Removing two pulses preserves even parity, isolating continuity itself.
    for rise in [15 * CK + CK / 4, 15 * CK + 3 * CK / 4] {
        missing.remove(&rise);
        missing.remove(&(rise + 110_000));
    }
    let mut s = session(config());
    assert!(
        advance(&mut s, &missing)
            .unwrap_err()
            .contains("discontinuous WDQS")
    );
    let mut stopped = waveform(false);
    stopped
        .retain(|at, _| !(*at > 20 * CK && *at % (CK / 2) != 0 && *at > 11 * CK && *at < 24 * CK));
    let mut s = session(config());
    assert!(advance(&mut s, &stopped).is_err());
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().measurement_time.value = 11 * CK + CK / 2;
    let mut s = session(c);
    assert!(
        advance(&mut s, &waveform(false))
            .unwrap_err()
            .contains("even number")
    );
    let mut late = waveform(false);
    for (_, drives) in late.range_mut(1..12 * CK) {
        drives.retain(|d| !d.pin.starts_with("WDQS"));
    }
    let mut s = session(config());
    assert!(
        advance(&mut s, &late)
            .unwrap_err()
            .contains("continuous WDQS from enabling MRS")
    );
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
}
#[test]
fn partial_mrs_and_pending_measurement_survive_binary_snapshot() {
    let events = waveform(true);
    for cut in [12 * CK + 100_000, 18 * CK, 59 * CK + 10_000] {
        let mut a = session(config());
        let head: Events = events
            .range(..=cut)
            .map(|(at, d)| (*at, d.clone()))
            .collect();
        advance(&mut a, &head).unwrap();
        a.drain_observations();
        a.drain_read_pins();
        let mut b =
            ActPinSession::from_snapshot_bytes(&a.snapshot_bytes("duty").unwrap(), "duty").unwrap();
        let tail: Events = events
            .range(cut + 1..)
            .map(|(at, d)| (*at, d.clone()))
            .collect();
        for s in [&mut a, &mut b] {
            advance(s, &tail).unwrap();
        }
        assert_eq!(
            serde_json::to_value(a.drain_observations()).unwrap(),
            serde_json::to_value(b.drain_observations()).unwrap()
        );
        assert_eq!(
            serde_json::to_value(a.drain_read_pins()).unwrap(),
            serde_json::to_value(b.drain_read_pins()).unwrap()
        );
    }
}
/// Enqueues `command` at `at` fs and runs the simulator (`issue` elsewhere only enqueues).
fn issue_and_run(s: &mut Simulator, at: u64, command: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("m{at}"),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })
    .unwrap();
    s.run_until(SimTime(at + CK)).unwrap();
}
#[test]
fn code_sign_reserved_encodings_frequency_and_command_set_match_sources() {
    let mut s = Simulator::new(config().validate().unwrap());
    for value in [8, 0x80, 0x88] {
        let q = s
            .evaluate(
                SimTime(0),
                &CommandInput {
                    id: "q".into(),
                    command: Command::ModeRegisterSet { address: 11, value },
                },
            )
            .unwrap();
        assert!(
            q.decision
                .blockers
                .iter()
                .any(|b| b.detail.contains("reserved"))
        );
    }
    issue_and_run(
        &mut s,
        0,
        Command::ModeRegisterSet {
            address: 8,
            value: 2,
        },
    );
    let bank = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    for command in [
        Command::Read { bank, column: 0 },
        Command::ReadAuto { bank, column: 0 },
        Command::WriteAuto { bank, column: 0 },
        Command::Activate { bank, row: 0 },
        Command::ModeRegisterSet {
            address: 11,
            value: 9,
        },
        Command::ModeRegisterSet {
            address: 8,
            value: 2,
        },
    ] {
        let q = s
            .evaluate(
                SimTime(12 * CK),
                &CommandInput {
                    id: "q".into(),
                    command,
                },
            )
            .unwrap();
        assert!(
            q.decision
                .blockers
                .iter()
                .any(|b| b.rule.rule == "DCM command set")
        );
    }
    for command in [
        Command::RowNop,
        Command::ColumnNop,
        Command::RefreshAll { pc: 0 },
        Command::ModeRegisterSet {
            address: 8,
            value: 0,
        },
    ] {
        let q = s
            .evaluate(
                SimTime(12 * CK),
                &CommandInput {
                    id: "q".into(),
                    command,
                },
            )
            .unwrap();
        assert_eq!(
            q.decision.status,
            hbm3_model::decision::DecisionStatus::Allowed
        );
    }
    let mut c = config();
    c.ck_period_fs = 1_000_000;
    let s = Simulator::new(c.validate().unwrap());
    for (address, value) in [(8, 2), (11, 1), (11, 0x90)] {
        let q = s
            .evaluate(
                SimTime(0),
                &CommandInput {
                    id: "q".into(),
                    command: Command::ModeRegisterSet { address, value },
                },
            )
            .unwrap();
        assert!(
            q.decision
                .blockers
                .iter()
                .any(|b| b.detail.contains("fCKDCA"))
        );
    }
    assert_eq!(
        s.evaluate(
            SimTime(0),
            &CommandInput {
                id: "q".into(),
                command: Command::ModeRegisterSet {
                    address: 11,
                    value: 0
                }
            }
        )
        .unwrap()
        .decision
        .status,
        hbm3_model::decision::DecisionStatus::Allowed
    );
}
#[test]
fn curve_parameters_are_sourced_nonlinear_and_bounded() {
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().clock_tree.as_mut().unwrap()[0]
        .dca
        .as_mut()
        .unwrap()
        .positive[0]
        .value = 6000;
    assert!(c.validate().is_err());
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().measurement_time.unit = Unit::Encoding;
    assert!(c.validate().is_err());
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().clock_tree.as_mut().unwrap()[1]
        .falling_delay
        .evidence
        .locator
        .clear();
    assert!(c.validate().is_err());
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().clock_tree.as_mut().unwrap()[1]
        .dca
        .as_mut()
        .unwrap()
        .negative[6]
        .value = 5000;
    assert!(c.validate().is_err());
}

#[test]
fn mode_handoffs_keep_the_current_derr_owner_and_retire_old_results() {
    let mut c = config();
    let alignment: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-wdqs-alignment.json"
    ))
    .unwrap();
    c.wdqs_alignment = alignment.wdqs_alignment;
    let mut events = waveform(true);
    for (start, value) in [(25, Some(8)), (36, None)] {
        for edge in 0..2 {
            let at = start * CK + edge * CK / 2 - 20_000;
            events
                .get_mut(&at)
                .unwrap()
                .retain(|d| !d.pin.starts_with('C'));
            let bits = value.map_or([true; 8], |v| mrs(8, v)[edge as usize]);
            events.get_mut(&at).unwrap().extend(
                bits.into_iter()
                    .enumerate()
                    .map(|(i, v)| drive(format!("C{i}"), v)),
            );
        }
    }
    for pc in 0..2 {
        for edge in 0..16 {
            let at =
                (36 * CK) as i64 + if pc == 0 { -50_000 } else { 50_000 } + (edge * CK / 4) as i64;
            events.entry(at as u64).or_default().extend([
                drive(format!("WDQS{pc}_t"), edge % 2 == 0),
                drive(format!("WDQS{pc}_c"), edge % 2 != 0),
            ]);
        }
    }
    let mut s = session(c);
    advance(&mut s, &events).unwrap();
    let output = s.drain_read_pins();
    for pc in 0..2 {
        // The old alignment release at57 cannot restore normal DERR while DCM owns it.
        let held = output
            .iter()
            .find(|(p, b)| *p == pc && b.at == SimTime(58 * CK))
            .unwrap();
        assert_eq!(held.1.pins["DERR"].value, Logic::X);
        let measured = output
            .iter()
            .find(|(p, b)| *p == pc && b.at == SimTime(59 * CK))
            .unwrap();
        assert_eq!(
            measured.1.pins["DERR"].value,
            [Logic::Zero, Logic::One][pc as usize]
        );
    }
    assert_eq!(measurements(&mut s).len(), 4);
}
#[test]
fn disable_before_completion_cancels_measurement_without_fabricating_a_result() {
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().measurement_time.value = 30 * CK;
    let mut s = session(c);
    advance(&mut s, &waveform(false)).unwrap();
    assert!(measurements(&mut s).is_empty());
    assert!(!s.duty_cycle().unwrap().enabled);
    assert!(!s.duty_cycle().unwrap().completed);
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
    assert!(
        s.drain_read_pins()
            .iter()
            .filter(|(_, b)| b.at.0 >= 35 * CK)
            .all(|(_, b)| b.pins["DERR"].value == Logic::Zero)
    );
}
#[test]
fn refresh_keeps_measurement_valid_during_its_own_recovery() {
    let mut events = waveform(false);
    for edge in 0..2 {
        let at = 25 * CK + edge * CK / 2 - 20_000;
        let drives = events.get_mut(&at).unwrap();
        drives.retain(|d| !d.pin.starts_with('C'));
        drives.extend((0..8).map(|i| drive(format!("C{i}"), true)));
    }
    let row = events.get_mut(&(23 * CK - 20_000)).unwrap();
    row.retain(|d| !d.pin.starts_with('R'));
    row.extend(
        [
            true, true, false, false, false, false, false, false, false, false,
        ]
        .into_iter()
        .enumerate()
        .map(|(i, v)| drive(format!("R{i}"), v)),
    );
    let mut s = session(config());
    advance(&mut s, &events).unwrap();
    let observations = s.drain_observations();
    assert!(observations.iter().any(|o| {
        o.command
            .as_ref()
            .is_some_and(|r| matches!(r.command, Command::RefreshAll { pc: 0 }))
    }));
    assert_eq!(
        observations
            .iter()
            .filter(|o| o.kind == "DcmMeasurement")
            .count(),
        2
    );
    assert!(s.duty_cycle().unwrap().enabled && s.duty_cycle().unwrap().completed);
    assert!(matches!(
        s.bank(BankKey {
            pc: 0,
            sid: 0,
            bank: 0
        }),
        hbm3_model::device::BankState::Refreshing { .. }
    ));
}
