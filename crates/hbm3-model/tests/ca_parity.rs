//! Independent Table 42 sums, Figures 58–60 pulse envelopes and §6.3.3.4
//! mode transitions. The pin fixture additionally executes real ACT/WRITE/READ.
use hbm3_model::{
    act_pin_session::ActPinSession,
    ca_parity::{CaParity, CaParityOutput},
    clocked::SampleFrame,
    config::{Config, Parameter},
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    pins::{Edge, Logic, PinDrive},
    response::{DeviceConsequence, DiagnosticKind, HostAction},
    sampling::SampleReport,
    types::{SimDuration, SimTime},
};
const CK: u64 = 1_000_000;
const HOLD: u64 = 10_000;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ca-parity.json")).unwrap()
}
fn parameter(delay: u64) -> Parameter {
    let mut p = config().ca_parity.unwrap().report_delay;
    p.value = delay;
    p
}
fn frame(at: u64, edge: Edge, high: &[usize], unknown: Option<usize>) -> SampleFrame {
    SampleFrame {
        at: SimTime(at),
        confirmed_at: SimTime(at + HOLD),
        edge,
        lanes: (0..20)
            .map(|i| SampleReport {
                id: format!("{at}/{i}"),
                pin: if i < 10 {
                    format!("R{i}")
                } else if i < 18 {
                    format!("C{}", i - 10)
                } else if i == 18 {
                    "ARFU".into()
                } else {
                    "APAR".into()
                },
                sampled_at: SimTime(at),
                finalized_at: SimTime(at + HOLD),
                value: if unknown == Some(i) {
                    None
                } else {
                    Some(high.contains(&i))
                },
                rule: "CA fixture".into(),
                source: "independent Table 42 sum".into(),
                faults: vec![],
            })
            .collect(),
    }
}
fn cycle(
    ca: &mut CaParity,
    at: u64,
    rise: &[usize],
    fall: &[usize],
) -> Option<hbm3_model::ca_parity::CaParityReport> {
    assert!(
        ca.push(frame(at, Edge::Rising, rise, None))
            .unwrap()
            .is_none()
    );
    ca.push(frame(at + CK / 2, Edge::Falling, fall, None))
        .unwrap()
}

#[test]
fn all_twenty_inputs_and_both_edges_use_independent_even_sums() {
    for lane in 0..20 {
        for (rise, fall) in [(false, false), (false, true), (true, false), (true, true)] {
            let mut ca = CaParity::new(CK, parameter(2 * CK + CK / 8), true).unwrap();
            ca.drain_outputs();
            let high = [lane];
            let report = cycle(
                &mut ca,
                CK,
                if rise { &high } else { &[] },
                if fall { &high } else { &[] },
            );
            if !rise && !fall {
                assert!(report.is_none());
                continue;
            }
            let report = report.unwrap();
            assert_eq!(report.value, Logic::One);
            assert_eq!(report.output_from, Some(SimTime(3 * CK + CK / 8)));
            assert_eq!(report.output_until, Some(SimTime(4 * CK + CK / 8)));
            assert!(report.commands_execute);
            assert_eq!(
                report.host_action,
                hbm3_model::response::HostAction::Continue
            );
            assert_eq!(report.frames.len(), 2);
            ca.advance_outputs(SimTime(3 * CK + CK / 8 - 1)).unwrap();
            assert_eq!(ca.level(), Logic::Zero);
            ca.advance_outputs(SimTime(3 * CK + CK / 8)).unwrap();
            assert_eq!(ca.level(), Logic::One);
            ca.advance_outputs(SimTime(4 * CK + CK / 8 - 1)).unwrap();
            assert_eq!(ca.level(), Logic::One);
            ca.advance_outputs(SimTime(4 * CK + CK / 8)).unwrap();
            assert_eq!(ca.level(), Logic::Zero);
        }
        let mut ca = CaParity::new(CK, parameter(2 * CK), true).unwrap();
        assert!(cycle(&mut ca, CK, &[lane, (lane + 1) % 20], &[]).is_none());
    }
}

#[test]
fn consecutive_errors_merge_without_a_low_glitch_and_unknowns_do_not_hide_known_errors() {
    let mut ca = CaParity::new(CK, parameter(2 * CK), true).unwrap();
    ca.drain_outputs();
    cycle(&mut ca, CK, &[0], &[]).unwrap();
    ca.push(frame(2 * CK, Edge::Rising, &[], Some(18))).unwrap();
    let r = ca
        .push(frame(2 * CK + CK / 2, Edge::Falling, &[19], None))
        .unwrap()
        .unwrap();
    assert_eq!(r.value, Logic::One);
    ca.advance_outputs(SimTime(5 * CK)).unwrap();
    assert_eq!(
        ca.drain_outputs(),
        vec![
            CaParityOutput {
                at: SimTime(3 * CK),
                value: Logic::One,
                cycles: vec![SimTime(CK)]
            },
            CaParityOutput {
                at: SimTime(5 * CK),
                value: Logic::Zero,
                cycles: vec![SimTime(2 * CK)]
            },
        ]
    );
    ca.push(frame(6 * CK, Edge::Rising, &[], Some(19))).unwrap();
    let r = ca
        .push(frame(6 * CK + CK / 2, Edge::Falling, &[], None))
        .unwrap()
        .unwrap();
    assert_eq!(r.value, Logic::X);
    assert!(r.invalid_apar);
    ca.advance_outputs(SimTime(8 * CK)).unwrap();
    assert_eq!(ca.level(), Logic::X);
    // Reset cancels the pending pulses; AERR is undefined until the Table 7
    // tINIT6 maximum (100 ns) and LOW from then on.
    ca.reset(SimTime(8 * CK + 1));
    ca.advance_outputs(SimTime(8 * CK + 100_000_000)).unwrap();
    assert_eq!(ca.level(), Logic::X);
    ca.advance_outputs(SimTime(8 * CK + 1 + 100_000_000))
        .unwrap();
    assert_eq!(ca.level(), Logic::Zero);
    let late = (8 * CK + 1 + 100_000_000).div_ceil(CK) * CK;
    assert!(cycle(&mut ca, late, &[0], &[]).is_none());
}

#[test]
fn mrs_transitions_check_nops_through_tmod_and_disabled_apar_still_must_be_valid() {
    let mut ca = CaParity::new(CK, parameter(2 * CK), false).unwrap();
    ca.mode_change(SimTime(2 * CK), true, 10 * CK).unwrap();
    assert!(cycle(&mut ca, 2 * CK, &[0], &[]).is_none()); // Enabling MRS itself is not checked.
    assert!(cycle(&mut ca, 3 * CK, &[0], &[]).is_some()); // Next cycle is the chosen realization.
    ca.mode_change(SimTime(4 * CK), false, 10 * CK).unwrap();
    assert!(cycle(&mut ca, 13 * CK, &[], &[19]).is_some());
    assert!(cycle(&mut ca, 14 * CK, &[], &[19]).is_none());
    ca.push(frame(15 * CK, Edge::Rising, &[], Some(19)))
        .unwrap();
    let r = ca
        .push(frame(15 * CK + CK / 2, Edge::Falling, &[], None))
        .unwrap()
        .unwrap();
    assert!(!r.checked);
    assert!(r.invalid_apar);
    assert_eq!(r.value, Logic::Zero);
    assert_eq!(r.output_from, None);
}

#[test]
fn zero_delay_waits_for_falling_evidence_before_closing_output_time() {
    let mut ca = CaParity::new(CK, parameter(0), true).unwrap();
    ca.drain_outputs();
    ca.push(frame(CK, Edge::Rising, &[], None)).unwrap();
    assert_eq!(
        ca.output_frontier(SimTime(CK + CK / 4)),
        Some(SimTime(CK - 1))
    );
    ca.advance_outputs(SimTime(CK + CK / 4)).unwrap();
    assert_eq!(ca.level(), Logic::Zero);
    ca.push(frame(CK + CK / 2, Edge::Falling, &[19], None))
        .unwrap()
        .unwrap();
    ca.advance_outputs(SimTime(CK + CK / 2)).unwrap();
    assert_eq!(
        ca.drain_outputs(),
        vec![CaParityOutput {
            at: SimTime(CK),
            value: Logic::One,
            cycles: vec![SimTime(CK)]
        }]
    );
}

#[derive(serde::Deserialize)]
struct Batch {
    at: SimTime,
    drives: Vec<PinDrive>,
}
fn session(delay: u64) -> ActPinSession {
    let mut c = config();
    c.ca_parity.as_mut().unwrap().report_delay.value = delay;
    ActPinSession::with_data_strobes(
        {
            let mut c = c;
            let ca = c.ca_input.as_mut().unwrap();
            ca.setup.value = HOLD;
            ca.hold.value = HOLD;
            ca.pulse_width.value = ca.setup.value + ca.hold.value;
            c
        }
        .validate()
        .unwrap(),
        SimDuration(HOLD),
        SimDuration(HOLD),
        "synthetic CA parity input window; Table 42".into(),
    )
    .unwrap()
}
fn advance(s: &mut ActPinSession, b: &Batch) {
    while let Some(t) = s.next_completion().filter(|t| *t < b.at) {
        s.advance(t, &[]).unwrap();
    }
    s.advance(b.at, &b.drives).unwrap();
}

#[test]
fn pin_parity_errors_keep_real_commands_data_and_snapshot_outputs() {
    let batches: Vec<Batch> = include_str!("../../../scenarios/pin-ca-parity-rw.jsonl")
        .lines()
        .skip(1)
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    for (delay, cut) in [
        (0, CK + HOLD),
        (2 * CK + CK / 8, CK + HOLD),
        (2 * CK + CK / 8, 2 * CK),
    ] {
        let mut s = session(delay);
        let split = batches.iter().position(|b| b.at.0 >= cut).unwrap();
        for b in &batches[..split] {
            advance(&mut s, b);
        }
        if cut == 2 * CK {
            let pending = s.pending_ca_reports();
            assert_eq!(pending.len(), 1);
            assert_eq!(pending[0].cycle, SimTime(CK));
            assert_eq!(pending[0].frames.len(), 2);
            assert_eq!(pending[0].output_from, Some(SimTime(CK + delay)));
            s.drain_ca_reports(); // Future output must retain its own evidence.
        }
        let mut restored = ActPinSession::from_snapshot_bytes(
            &s.snapshot_bytes("ca-parity").unwrap(),
            "ca-parity",
        )
        .unwrap();
        for s in [&mut s, &mut restored] {
            for b in &batches[split..] {
                advance(s, b);
            }
            advance(
                s,
                &Batch {
                    at: SimTime(41 * CK + HOLD),
                    drives: vec![],
                },
            );
            let reports = s.drain_ca_reports();
            assert_eq!(
                reports.iter().map(|r| r.cycle.0).collect::<Vec<_>>(),
                if cut == 2 * CK {
                    vec![13 * CK, 14 * CK]
                } else {
                    vec![CK, 13 * CK, 14 * CK]
                }
            );
            assert!(
                reports
                    .iter()
                    .all(|r| r.checked && r.value == Logic::One && r.commands_execute)
            );
            let outputs = s.drain_ca_outputs();
            assert_eq!(
                outputs,
                vec![
                    CaParityOutput {
                        at: SimTime(0),
                        value: Logic::Zero,
                        cycles: vec![]
                    },
                    CaParityOutput {
                        at: SimTime(CK + delay),
                        value: Logic::One,
                        cycles: vec![SimTime(CK)]
                    },
                    CaParityOutput {
                        at: SimTime(2 * CK + delay),
                        value: Logic::Zero,
                        cycles: vec![SimTime(CK)]
                    },
                    CaParityOutput {
                        at: SimTime(13 * CK + delay),
                        value: Logic::One,
                        cycles: vec![SimTime(13 * CK)]
                    },
                    CaParityOutput {
                        at: SimTime(15 * CK + delay),
                        value: Logic::Zero,
                        cycles: vec![SimTime(14 * CK)]
                    },
                ]
            );
            assert!(!s.stopped());
            let trace = s.drain_observations();
            let reads: Vec<_> = trace
                .iter()
                .filter(|o| o.kind == "ReadBeatProduced")
                .collect();
            assert_eq!(reads.len(), 16);
            assert!(reads.iter().all(|o| o.beat.unwrap().known_mask == u32::MAX));
            assert_eq!(
                trace
                    .iter()
                    .filter(|o| o.kind == "CommandCommitted"
                        && o.command
                            .as_ref()
                            .is_some_and(|r| matches!(r.command, Command::Activate { .. })))
                    .count(),
                2
            );
            // Each report is a report-type core diagnostic; nothing else.
            let diagnostics = s.inspect_core().diagnostics;
            assert_eq!(
                diagnostics
                    .iter()
                    .map(|d| match &d.consequence {
                        DeviceConsequence::CaParityReported {
                            cycle,
                            value: Logic::One,
                            checked: true,
                            output: Some(_),
                            ..
                        } if d.kind == DiagnosticKind::CaParity
                            && d.host_action == HostAction::Continue =>
                            cycle.0,
                        other => panic!("unexpected diagnostic {other:?}"),
                    })
                    .collect::<Vec<_>>(),
                vec![CK, 13 * CK, 14 * CK]
            );
            s.drain_read_pins();
        }
        assert_eq!(
            s.snapshot_bytes("ca-parity").unwrap(),
            restored.snapshot_bytes("ca-parity").unwrap()
        );
    }
}

fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
    })
    .unwrap();
}
#[test]
fn actual_pin_mrs_drives_check_enable_and_disable_without_swallowing_mrs() {
    use hbm3_model::pins::Driver;
    use std::collections::BTreeMap;
    for reenable in [5, 15] {
        let mut events = BTreeMap::<u64, Vec<PinDrive>>::new();
        let drive = |pin: String, value: bool| PinDrive {
            pin,
            driver: Driver::Controller,
            value: if value { Logic::One } else { Logic::Zero },
        };
        events.insert(
            0,
            vec![drive("CK_t".into(), false), drive("CK_c".into(), true)],
        );
        for half in 2..=57 {
            let at = half * CK / 2;
            let column =
                if half == 2 || half == 3 || half == 2 * reenable || half == 2 * reenable + 1 {
                    let value = if half < 2 * reenable { 7 } else { 0x47 };
                    if half % 2 == 0 {
                        [
                            false,
                            false,
                            false,
                            false,
                            value & 32 != 0,
                            value & 64 != 0,
                            value & 128 != 0,
                            false,
                        ]
                    } else {
                        [
                            false,
                            false,
                            false,
                            value & 1 != 0,
                            value & 2 != 0,
                            value & 4 != 0,
                            value & 8 != 0,
                            value & 16 != 0,
                        ]
                    }
                } else {
                    [true; 8]
                };
            let setup = events.entry(at - 20_000).or_default();
            setup.extend((0..10).map(|i| drive(format!("R{i}"), true)));
            setup.extend(
                column
                    .into_iter()
                    .enumerate()
                    .map(|(i, v)| drive(format!("C{i}"), v)),
            );
            setup.push(drive("ARFU".into(), false));
            // Every sampled edge is deliberately odd, with otherwise legal commands.
            setup.push(drive(
                "APAR".into(),
                column.into_iter().filter(|v| *v).count().is_multiple_of(2),
            ));
            events.entry(at).or_default().extend([
                drive("CK_t".into(), half % 2 == 0),
                drive("CK_c".into(), half % 2 != 0),
            ]);
            events.entry(at + HOLD).or_default();
        }
        let mut s = session(2 * CK);
        for (at, drives) in events {
            advance(
                &mut s,
                &Batch {
                    at: SimTime(at),
                    drives,
                },
            );
        }
        let cycles: Vec<_> = s
            .drain_ca_reports()
            .iter()
            .map(|r| r.cycle.0 / CK)
            .collect();
        assert_eq!(
            cycles,
            if reenable == 5 {
                (1..29).collect::<Vec<_>>()
            } else {
                (1..11).chain(16..29).collect::<Vec<_>>()
            }
        );
        assert_eq!(s.mode_register(0).unwrap(), Some(0x47));
        assert_eq!(
            s.drain_observations()
                .iter()
                .filter(|o| o.kind == "ModeRegisterChanged")
                .count(),
            2
        );
        assert!(!s.stopped());
    }
}

#[test]
fn capar_disable_uses_shared_interval_assessment_and_preserves_failed_mrs_atomicity() {
    for start in [129 * CK, 130 * CK, 131 * CK] {
        let mut c = config();
        c.ca_parity.as_mut().unwrap().report_delay.value = 100 * CK;
        let mut s = Simulator::new(c.validate().unwrap());
        let bank = BankKey {
            pc: 0,
            sid: 0,
            bank: 0,
        };
        issue(&mut s, 0, "act", Command::Activate { bank, row: 7 });
        issue(&mut s, 30 * CK, "pre", Command::Precharge { bank });
        s.run_until(SimTime(41 * CK)).unwrap();
        let input = CommandInput {
            id: "disable".into(),
            command: Command::ModeRegisterSet {
                address: 0,
                value: 7,
            },
        };
        let result = s.evaluate(SimTime(start), &input).unwrap();
        assert_eq!(
            result.decision.status,
            if start < 130 * CK {
                DecisionStatus::BlockedUntil
            } else {
                DecisionStatus::Allowed
            }
        );
        if start < 130 * CK {
            assert!(
                result
                    .decision
                    .timing
                    .violations
                    .iter()
                    .any(|v| v.rule.contains("CAPAR") && v.reference_ids.contains(&"pre".into()))
            );
        }
        issue(&mut s, start, "disable", input.command);
        let actual = s.run_until(SimTime(start + CK));
        if start < 130 * CK {
            assert!(actual.unwrap_err().contains("CAPAR"));
            assert_eq!(s.mode_register(0).unwrap(), Some(0x47));
        } else {
            actual.unwrap();
            assert_eq!(s.mode_register(0).unwrap(), Some(7));
        }
    }
}

#[test]
fn parity_configuration_is_explicit_and_zero_delay_is_not_a_missing_parameter() {
    let mut c = config();
    c.ca_parity.as_mut().unwrap().report_delay.value = 0;
    assert!(c.clone().validate().is_ok());
    c.ca_parity = None;
    assert!(c.validate().unwrap_err().contains("explicit"));
    let mut c = config();
    c.ca_parity
        .as_mut()
        .unwrap()
        .report_delay
        .evidence
        .locator
        .clear();
    assert!(c.validate().unwrap_err().contains("concrete source"));
    let mut c = config();
    c.ca_parity.as_mut().unwrap().report_delay.unit = hbm3_model::config::Unit::CkCycles;
    assert!(c.validate().unwrap_err().contains("fs delay"));
}

/// Tables 30/31 note 2: APAR must be driven valid even with CA parity
/// disabled — also when the profile does not support CA parity at all. The
/// monitor reports an invalid APAR (commands still execute; no AERR exists
/// to drive), stays silent for valid APAR, and cannot be enabled.
#[test]
fn apar_validity_is_monitored_without_ca_parity_support() {
    let mut ca = CaParity::monitor(CK).unwrap();
    assert!(cycle(&mut ca, CK, &[0], &[]).is_none()); // Valid APAR, odd sum: unchecked.
    ca.push(frame(2 * CK, Edge::Rising, &[], Some(19))).unwrap();
    let r = ca
        .push(frame(2 * CK + CK / 2, Edge::Falling, &[], None))
        .unwrap()
        .unwrap();
    assert!(r.invalid_apar && !r.checked && r.commands_execute);
    assert_eq!(r.output_from, None);
    assert!(ca.drain_outputs().is_empty());
    assert!(ca.mode_change(SimTime(3 * CK), true, 10 * CK).is_err());
    // Pin level, profile without ca_parity: pin-rw.jsonl drives APAR LOW
    // with every CA drive and is clean; the same stimulus without APAR (and
    // ARFU) leaves them undriven and is reported. Either way the real
    // commands execute.
    let batches: Vec<Batch> = include_str!("../../../scenarios/pin-rw.jsonl")
        .lines()
        .skip(1)
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    let plain: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    for drive_apar in [false, true] {
        let mut s = ActPinSession::with_data_strobes(
            {
                let mut c = plain.clone();
                let ca = c.ca_input.as_mut().unwrap();
                ca.setup.value = HOLD;
                ca.hold.value = HOLD;
                ca.pulse_width.value = ca.setup.value + ca.hold.value;
                c
            }
            .validate()
            .unwrap(),
            SimDuration(HOLD),
            SimDuration(HOLD),
            "synthetic input window; Tables 30/31 note 2".into(),
        )
        .unwrap();
        for b in &batches {
            let mut b = Batch {
                at: b.at,
                drives: b.drives.clone(),
            };
            if !drive_apar {
                b.drives.retain(|d| d.pin != "APAR" && d.pin != "ARFU");
            }
            advance(&mut s, &b);
        }
        advance(
            &mut s,
            &Batch {
                at: SimTime(41 * CK + HOLD),
                drives: vec![],
            },
        );
        let reports = s.drain_ca_reports();
        if drive_apar {
            assert!(reports.is_empty(), "{reports:?}");
        } else {
            assert!(!reports.is_empty());
            assert!(reports.iter().all(|r| r.invalid_apar && !r.checked));
        }
        assert!(s.drain_ca_outputs().is_empty());
        let reads = s
            .drain_observations()
            .into_iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .count();
        assert_eq!(reads, 16, "commands execute either way");
    }
}

/// Table 93 note 25: tPARAC may be n nCK plus an analog delay, the nCK part
/// at the CK of the reported cycle: 2 nCK + 125 ps is 2.125 ns at tCK 1 ns
/// and 4.125 ns at tCK 2 ns; the AERR pulse is 1 nCK of the same CK.
#[test]
fn tparac_cycles_follow_the_tck_of_the_reported_cycle() {
    for ck in [CK, 2 * CK] {
        let mut ca = CaParity::new(ck, parameter(CK / 8), true)
            .unwrap()
            .with_report_cycles(2);
        ca.drain_outputs();
        assert!(
            ca.push(frame(ck, Edge::Rising, &[0], None))
                .unwrap()
                .is_none()
        );
        let report = ca
            .push(frame(ck + ck / 2, Edge::Falling, &[], None))
            .unwrap()
            .unwrap();
        assert_eq!(
            report.output_from,
            Some(SimTime(ck + 2 * ck + CK / 8)),
            "ck {ck}"
        );
        assert_eq!(
            report.output_until,
            Some(SimTime(ck + 3 * ck + CK / 8)),
            "ck {ck}"
        );
    }
}
