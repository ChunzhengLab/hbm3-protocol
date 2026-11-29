//! §6.1.1 steps 1–7, Figures 8/11, Table 28; synthetic nominal clock tree.
use hbm3_model::{
    act::Catalog,
    act_pin_session::ActPinSession,
    config::{Config, Unit},
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    pins::{Driver, Logic, PinDrive},
    read_pins::{ReadPinAction, ReadPinBus},
    types::{Address, SimDuration, SimTime},
    wdqs_alignment::PhaseSample,
};
use std::collections::BTreeMap;
const CK: u64 = 1_000_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn config() -> Config {
    serde_json::from_str(include_str!(
        "../../../profiles/synthetic-wdqs-alignment.json"
    ))
    .unwrap()
}
fn drive(pin: &str, value: bool) -> PinDrive {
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
fn waveform(pulses: [u64; 2], shift: [i64; 2], exit: u64, mission: bool, refresh: bool) -> Events {
    let mut events = Events::new();
    events.insert(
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
    let act = Catalog::embedded()
        .unwrap()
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
    for half in 2..=if mission { 150 } else { 2 * (exit + 12) } {
        let at = half * CK / 2;
        let row = if mission && (64..=66).contains(&half) {
            act[(half - 64) as usize]
        } else if refresh && half == 36 {
            [
                true, true, false, false, false, false, false, false, false, false,
            ]
        } else {
            [true; 10]
        };
        let col = if half == 2 || half == 3 {
            mrs(8, 8)[(half - 2) as usize]
        } else if half == exit * 2 || half == exit * 2 + 1 {
            mrs(8, 0)[(half - exit * 2) as usize]
        } else if mission {
            match half {
                88 => [true, false, false, false, false, false, false, false], // WRITE at44
                89 => [false, false, false, true, true, false, false, false],  // column3
                130 => [true, false, true, false, false, false, false, false], // READ65
                131 => [false, false, false, true, true, false, false, false],
                _ => [true; 8],
            }
        } else {
            [true; 8]
        };
        let updates = events.entry(at - 20_000).or_default();
        updates.extend(
            row.into_iter()
                .enumerate()
                .map(|(i, v)| drive(&format!("R{i}"), v)),
        );
        updates.extend(
            col.into_iter()
                .enumerate()
                .map(|(i, v)| drive(&format!("C{i}"), v)),
        );
        events
            .entry(at)
            .or_default()
            .extend([drive("CK_t", half % 2 == 0), drive("CK_c", half % 2 != 0)]);
        events.entry(at + 10_000).or_default();
    }
    for pc in 0..2 {
        for edge in 0..2 * pulses[pc] {
            let at = (12 * CK) as i64 + shift[pc] + (edge * CK / 4) as i64;
            events.entry(at as u64).or_default().extend([
                drive(&format!("WDQS{pc}_t"), edge % 2 == 0),
                drive(&format!("WDQS{pc}_c"), edge % 2 != 0),
            ]);
        }
    }
    if mission {
        for (start, edges, write) in [(47 * CK, 16, true), (69 * CK, 20, false)] {
            for edge in 0..edges {
                let at = start + edge * CK / 4;
                events.entry(at).or_default().extend([
                    drive("WDQS0_t", edge % 2 == 0),
                    drive("WDQS0_c", edge % 2 != 0),
                ]);
                events.entry(at + 10_000).or_default();
                if write && (4..12).contains(&edge) {
                    let value = 100 + (edge - 4) as u32;
                    events.entry(at - 20_000).or_default().extend(
                        (0..32).map(|bit| drive(&format!("DQ{bit}"), value & (1 << bit) != 0)),
                    );
                }
            }
            if write {
                events
                    .entry(51 * CK)
                    .or_default()
                    .extend((0..32).map(|bit| PinDrive {
                        pin: format!("DQ{bit}"),
                        driver: Driver::Controller,
                        value: Logic::Z,
                    }));
            }
        }
    }
    events
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic alignment/CA windows".into(),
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
fn samples(s: &mut ActPinSession) -> Vec<PhaseSample> {
    s.drain_observations()
        .into_iter()
        .filter(|o| o.kind == "WdqsAlignmentSample")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect()
}
#[test]
fn phase_detector_drives_both_derrs_and_exit_needs_no_read_write_resynchronization() {
    let mut s = session(config());
    advance(
        &mut s,
        &waveform([8, 8], [-100_000, 100_000], 20, true, false),
    )
    .unwrap();
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
    assert!(!s.alignment().unwrap().enabled);
    let obs = s.drain_observations();
    let phase: Vec<PhaseSample> = obs
        .iter()
        .filter(|o| o.kind == "WdqsAlignmentSample")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect();
    for pc in 0..2 {
        let sample = phase
            .iter()
            .find(|p| p.pc == pc && p.sampled_at == SimTime(13 * CK))
            .unwrap();
        assert_eq!(sample.value, if pc == 0 { Logic::One } else { Logic::Zero });
        assert_eq!(sample.output_at, SimTime(13 * CK + 200_000));
        assert_eq!(sample.parameters.detector_delay.value, 200_000);
        let halted = phase
            .iter()
            .find(|p| p.pc == pc && p.sampled_at == SimTime(18 * CK))
            .unwrap();
        assert!(!halted.running);
        assert_eq!(halted.value, Logic::X);
    }
    let output = s.drain_read_pins();
    for pc in 0..2 {
        assert_eq!(
            output
                .iter()
                .find(|(p, b)| *p == pc && b.at == SimTime(13 * CK + 200_000))
                .unwrap()
                .1
                .pins["DERR"]
                .value,
            if pc == 0 { Logic::One } else { Logic::Zero }
        );
        assert_eq!(
            output
                .iter()
                .find(|(p, b)| *p == pc && b.at == SimTime(30 * CK))
                .unwrap()
                .1
                .pins["DERR"]
                .value,
            Logic::Zero
        );
    }
    let read: Vec<_> = obs
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(read.len(), 8);
    for (i, o) in read.iter().enumerate() {
        let b = o.beat.unwrap();
        assert_eq!(b.value, 100 + i as u32);
        assert_eq!(b.known_mask, u32::MAX);
    }
}
#[test]
fn exact_aligned_transition_is_unknown_and_vendor_initial_polarity_is_explicit() {
    for initial in [0, 1] {
        let mut c = config();
        c.wdqs_alignment.as_mut().unwrap().divider_initial[1].value = initial;
        let mut s = session(c);
        advance(&mut s, &waveform([8, 8], [0, 100_000], 20, false, false)).unwrap();
        let records = samples(&mut s);
        assert_eq!(
            records
                .iter()
                .find(|p| p.pc == 0 && p.sampled_at == SimTime(13 * CK))
                .unwrap()
                .value,
            Logic::X
        );
        assert_eq!(
            records
                .iter()
                .find(|p| p.pc == 1 && p.sampled_at == SimTime(13 * CK))
                .unwrap()
                .value,
            if initial == 0 {
                Logic::Zero
            } else {
                Logic::One
            }
        );
    }
}
#[test]
fn exit_checks_each_pc_minimum_even_count_and_static_low_at_first_mrs_edge() {
    for pulses in [[6, 8], [8, 9], [8, 0]] {
        let mut s = session(config());
        assert!(
            advance(
                &mut s,
                &waveform(pulses, [-100_000, 100_000], 20, false, false)
            )
            .is_err()
        );
        assert!(s.stopped());
        assert_eq!(s.mode_register(8).unwrap(), Some(8));
    }
    // A tenth pulse after the exit's first edge cannot retroactively repair nine.
    let mut events = waveform([8, 9], [-100_000, 100_000], 20, false, false);
    for (at, high) in [(20 * CK + 100_000, true), (20 * CK + 350_000, false)] {
        events
            .entry(at)
            .or_default()
            .extend([drive("WDQS1_t", high), drive("WDQS1_c", !high)]);
    }
    let mut s = session(config());
    let error = advance(&mut s, &events).unwrap_err();
    assert!(error.contains("even count"));
    assert_eq!(s.mode_register(8).unwrap(), Some(8));
}
#[test]
fn pulse_wait_invalid_pair_and_unstopped_exit_do_not_create_valid_measurements() {
    let mut early = waveform([8, 8], [-100_000, 100_000], 20, false, false);
    early
        .entry(10 * CK)
        .or_default()
        .extend([drive("WDQS0_t", true), drive("WDQS0_c", false)]);
    let mut s = session(config());
    assert!(advance(&mut s, &early).unwrap_err().contains("before tMOD"));
    let mut invalid = waveform([8, 8], [-100_000, 100_000], 20, false, false);
    invalid
        .entry(14 * CK + 10_000)
        .or_default()
        .extend([drive("WDQS0_t", true), drive("WDQS0_c", true)]);
    let mut s = session(config());
    assert!(
        advance(&mut s, &invalid)
            .unwrap_err()
            .contains("invalid differential WDQS")
    );
    let mut high = waveform([8, 8], [-100_000, 100_000], 20, false, false);
    // The ninth rising edge remains high across MRS; both minimum and stop matter.
    high.entry(19 * CK + 100_000)
        .or_default()
        .extend([drive("WDQS0_t", true), drive("WDQS0_c", false)]);
    let mut s = session(config());
    assert!(advance(&mut s, &high).unwrap_err().contains("stopped WDQS"));
    // Eight pulses are insufficient for exit if the eighth pulse never falls.
    let mut high_even = waveform([8, 8], [-100_000, 100_000], 20, false, false);
    high_even.remove(&(12 * CK - 100_000 + 15 * CK / 4));
    let mut s = session(config());
    assert!(
        advance(&mut s, &high_even)
            .unwrap_err()
            .contains("stopped WDQS")
    );
}
#[test]
fn pending_detector_result_partial_mrs_and_divider_phase_survive_binary_snapshot() {
    let events = waveform([8, 8], [-100_000, 100_000], 20, true, false);
    for cut in [CK + 100_000, 13 * CK + 100_000, 20 * CK + 100_000] {
        let mut a = session(config());
        let head: Events = events
            .range(..=cut)
            .map(|(at, d)| (*at, d.clone()))
            .collect();
        advance(&mut a, &head).unwrap();
        a.drain_observations();
        a.drain_read_pins();
        let mut b = ActPinSession::from_snapshot_bytes(
            &a.snapshot_bytes("alignment").unwrap(),
            "alignment",
        )
        .unwrap();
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
#[test]
fn refresh_remains_legal_in_training_and_keeps_its_own_recovery() {
    let mut s = session(config());
    advance(
        &mut s,
        &waveform([8, 8], [-100_000, 100_000], 60, false, true),
    )
    .unwrap();
    let obs = s.drain_observations();
    assert!(obs.iter().any(|o| {
        o.command
            .as_ref()
            .is_some_and(|r| matches!(r.command, Command::RefreshAll { pc: 0 }))
    }));
    assert!(obs.iter().any(|o| o.kind == "WdqsAlignmentSample"));
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
}
#[test]
fn phase_derr_mux_preserves_underlying_parity_and_discards_stale_phase_after_exit() {
    let mut bus = ReadPinBus::new().unwrap();
    bus.advance(SimTime(0), &[], &[ReadPinAction::AlignmentMode(true)])
        .unwrap();
    assert_eq!(
        bus.advance(
            SimTime(1),
            &[],
            &[
                ReadPinAction::Derr(Logic::One),
                ReadPinAction::AlignmentResult(Logic::Zero)
            ]
        )
        .unwrap()
        .pins["DERR"]
            .value,
        Logic::Zero
    );
    assert_eq!(
        bus.advance(
            SimTime(2),
            &[],
            &[
                ReadPinAction::AlignmentMode(false),
                ReadPinAction::AlignmentResult(Logic::Zero)
            ]
        )
        .unwrap()
        .pins["DERR"]
            .value,
        Logic::One
    );
}

#[test]
fn an_odd_pause_after_eight_pulses_can_resume_and_finish_even_without_reset() {
    let mut events = waveform([9, 9], [-100_000, 100_000], 20, false, false);
    for pc in 0..2 {
        for (at, high) in [(18 * CK + 100_000, true), (18 * CK + 350_000, false)] {
            events.entry(at).or_default().extend([
                drive(&format!("WDQS{pc}_t"), high),
                drive(&format!("WDQS{pc}_c"), !high),
            ]);
        }
    }
    let mut s = session(config());
    advance(&mut s, &events).unwrap();
    let phase = samples(&mut s);
    for pc in 0..2 {
        let p = phase
            .iter()
            .find(|p| p.pc == pc && p.sampled_at == SimTime(19 * CK))
            .unwrap();
        assert_eq!(p.pulses, 10);
        assert_eq!(p.value, Logic::Zero);
    }
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
}

#[test]
fn delayed_old_phase_results_cannot_reappear_after_mode_exit() {
    for delay in [9, 25] {
        let mut c = config();
        c.wdqs_alignment.as_mut().unwrap().detector_delay.value = delay * CK;
        let mut s = session(c);
        advance(
            &mut s,
            &waveform([8, 8], [-100_000, 100_000], 20, false, false),
        )
        .unwrap();
        assert!(samples(&mut s).is_empty());
        for (_, snapshot) in s
            .drain_read_pins()
            .into_iter()
            .filter(|(_, b)| b.at.0 >= 30 * CK)
        {
            assert_eq!(snapshot.pins["DERR"].value, Logic::Zero);
        }
    }
}
/// Enqueues `command` at `at` fs and runs the simulator (`issue` elsewhere only enqueues).
fn issue_and_run(s: &mut Simulator, at: u64, command: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("cmd{at}"),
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
fn logical_command_set_permits_refresh_and_rfm_but_rejects_mission_and_other_mrs() {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-rfm.json")).unwrap();
    c.wdqs_alignment = config().wdqs_alignment;
    c.auto_precharge = config().auto_precharge;
    c.features.push("auto_precharge".into());
    let power: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap();
    c.power_down = power.power_down;
    c.features.push("power_down".into());
    let mut s = Simulator::new(c.validate().unwrap());
    issue_and_run(
        &mut s,
        0,
        Command::ModeRegisterSet {
            address: 8,
            value: 8,
        },
    );
    let bank = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    for command in [
        Command::Activate { bank, row: 0 },
        Command::Read { bank, column: 0 },
        Command::ReadAuto { bank, column: 0 },
        Command::WriteAuto { bank, column: 0 },
        Command::PowerDownEnter,
        Command::ModeRegisterSet {
            address: 2,
            value: 12,
        },
        Command::ModeRegisterSet {
            address: 8,
            value: 8,
        },
    ] {
        let query = s
            .evaluate(
                SimTime(12 * CK),
                &CommandInput {
                    id: "q".into(),
                    command,
                },
            )
            .unwrap();
        assert!(
            query
                .decision
                .blockers
                .iter()
                .any(|b| b.rule.rule == "WDQS alignment command set")
        );
    }
    for command in [
        Command::RowNop,
        Command::ColumnNop,
        Command::RefreshAll { pc: 0 },
        Command::RefreshBank { bank },
        Command::RefreshManagementAll { pc: 0 },
        Command::RefreshManagementBank { bank },
        Command::ModeRegisterSet {
            address: 8,
            value: 0,
        },
    ] {
        let query = s
            .evaluate(
                SimTime(12 * CK),
                &CommandInput {
                    id: "q".into(),
                    command,
                },
            )
            .unwrap();
        assert_eq!(query.decision.status, DecisionStatus::Allowed);
    }
}
#[test]
fn alignment_requires_sourced_latency_and_divider_state_and_cannot_fake_dcm_support() {
    let mut c = config();
    c.wdqs_alignment.as_mut().unwrap().detector_delay.unit = Unit::Encoding;
    assert!(c.validate().is_err());
    let mut c = config();
    c.wdqs_alignment.as_mut().unwrap().divider_initial[1].value = 2;
    assert!(c.validate().is_err());
    let mut c = config();
    c.mrs = None;
    c.features.retain(|f| f != "mrs");
    assert!(c.validate().is_err());
    let s = Simulator::new(config().validate().unwrap());
    let query = s
        .evaluate(
            SimTime(0),
            &CommandInput {
                id: "dcm".into(),
                command: Command::ModeRegisterSet {
                    address: 8,
                    value: 2,
                },
            },
        )
        .unwrap();
    assert_eq!(query.decision.status, DecisionStatus::Unsupported);
}
