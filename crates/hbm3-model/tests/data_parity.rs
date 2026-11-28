//! Original §6.4.2/Table 43, MR1 Table 12 and Table 93; synthetic timings.
use hbm3_model::{
    config::{Config, Timing, TransferFailurePolicy},
    contracts::{FactKey, Status},
    data_parity::WriteParityInput,
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
    pins::Logic,
    response::{DeviceConsequence, DiagnosticKind, HostAction, ReportPolicy},
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn config(pl: u64) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json")).unwrap();
    c.data_parity.as_mut().unwrap().latency.value = pl;
    c
}
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
fn command(s: &mut Simulator, ck: u64, id: &str, op: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(ck * CK),
        commands: vec![input(id, op)],
        writes: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
    })
    .unwrap();
}
fn setup(pl: u64, dbi: bool) -> Simulator {
    setup_with(config(pl), dbi)
}
fn setup_with(mut c: Config, dbi: bool) -> Simulator {
    if dbi {
        c.features.extend(["write_dbi".into(), "read_dbi".into()]);
    }
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: if dbi { 0x37 } else { 0x34 },
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    s
}
fn supply(s: &mut Simulator, pl: u64, errors: &[u8], dbi: bool, omit: Option<u8>) {
    use std::collections::BTreeMap;
    let mut batches = BTreeMap::<u64, InputBatch>::new();
    for index in 0..8 {
        let at = 28 * CK + u64::from(index) * CK / 4;
        let data = batches.entry(at).or_insert_with(|| InputBatch {
            at: SimTime(at),
            commands: vec![],
            writes: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
        });
        data.writes.push(WriteInput {
            transfer: "w".into(),
            index,
            beat: Beat {
                value: 100 + u32::from(index),
                known_mask: u32::MAX,
                ..Default::default()
            },
            raw: None,
        });
        if omit == Some(index) {
            continue;
        }
        let at = at + pl * CK;
        let bits = [Logic::One, Logic::Zero, Logic::Zero, Logic::Zero];
        let mut odd = !(100 + u32::from(index)).count_ones().is_multiple_of(2);
        odd ^= dbi;
        odd ^= errors.contains(&index);
        batches
            .entry(at)
            .or_insert_with(|| InputBatch {
                at: SimTime(at),
                commands: vec![],
                writes: vec![],
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
            })
            .parities
            .push(WriteParityInput {
                transfer: "w".into(),
                index,
                value: if odd { Logic::One } else { Logic::Zero },
                dbi: dbi.then_some(bits),
            });
    }
    for batch in batches.into_values() {
        s.enqueue_batch(batch).unwrap();
    }
}
#[test]
fn all_pl_values_report_group_errors_without_blocking_write_or_read_ap() {
    for pl in 0..=4 {
        let mut s = setup(pl, false);
        supply(&mut s, pl, &[1, 6], false, None);
        command(
            &mut s,
            44,
            "r",
            Command::ReadAuto {
                bank: bank(),
                column: 3,
            },
        );
        let high = (28 + pl + 2) * CK;
        s.run_until(SimTime(high - 1)).unwrap();
        assert_eq!(s.inspect().derr[0], Logic::Zero);
        s.run_until(SimTime(high)).unwrap();
        assert_eq!(s.inspect().derr[0], Logic::One);
        s.run_until(SimTime(high + CK)).unwrap();
        assert_eq!(s.inspect().derr[0], Logic::One);
        s.run_until(SimTime(high + 2 * CK)).unwrap();
        assert_eq!(s.inspect().derr[0], Logic::Zero);
        s.run_until(SimTime(80 * CK)).unwrap();
        let obs = s.drain_observations();
        let reads: Vec<_> = obs
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(reads.len(), 8);
        for (i, o) in reads.iter().enumerate() {
            assert_eq!(
                o.beat.unwrap(),
                Beat {
                    value: 100 + i as u32,
                    known_mask: u32::MAX,
                    ..Default::default()
                }
            );
        }
        let parity: Vec<_> = obs
            .iter()
            .filter(|o| o.kind == "ReadParityProduced")
            .collect();
        assert_eq!(parity.len(), 8);
        for (i, o) in parity.iter().enumerate() {
            assert_eq!(o.at, SimTime((50 + pl) * CK + i as u64 * CK / 4));
            let (index, value, received, _): (u8, Logic, Option<Logic>, Option<[Logic; 4]>) =
                serde_json::from_str(&o.detail).unwrap();
            assert_eq!(index, i as u8);
            assert_eq!(
                value,
                if !(100 + i as u32).count_ones().is_multiple_of(2) {
                    Logic::One
                } else {
                    Logic::Zero
                }
            );
            assert_eq!(received, None);
        }
        assert_eq!(
            s.diagnostics()
                .iter()
                .filter(|d| d.kind == DiagnosticKind::DataParity)
                .count(),
            2
        );
        assert!(
            s.diagnostics()
                .iter()
                .all(|d| d.host_action == HostAction::Continue)
        );
        let state = s.inspect();
        let w = state.operations.iter().find(|p| p.id == "w").unwrap();
        assert_eq!(w.fact(FactKey::DataEnd).at, SimTime(30 * CK));
        assert_eq!(w.fact(FactKey::ParityEnd).at, SimTime((30 + pl) * CK));
        assert_eq!(w.fact(FactKey::RowCloseReady).at, SimTime(40 * CK));
        assert_eq!(w.fact(FactKey::PowerDownReady).at, SimTime((41 + pl) * CK));
        assert!(w.obligations.iter().all(|o| o.status == Status::Confirmed));
        assert!(
            obs.iter()
                .any(|o| o.kind == "AutoPrechargeStarted" && o.id == "r")
        );
    }
}
#[test]
fn dbi_sidebands_count_and_read_uses_wire_encoding_history() {
    let mut s = setup(4, true);
    supply(&mut s, 4, &[], true, None);
    command(
        &mut s,
        44,
        "r",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    s.run_until(SimTime(60 * CK)).unwrap();
    assert!(s.diagnostics().is_empty());
    let obs = s.drain_observations();
    let parity: Vec<_> = obs
        .iter()
        .filter(|o| o.kind == "ReadParityProduced")
        .collect();
    assert_eq!(parity.len(), 8);
    // Independent byte transition/inversion calculation from known zero history.
    let mut prior = 0u32;
    let mut prior_dbi = 0u8;
    for (index, o) in parity.iter().enumerate() {
        let data = 100 + index as u32;
        let mut encoded = data;
        let mut dbi = 0u8;
        for byte in 0..4 {
            let mask = 255u32 << (byte * 8);
            let changes = ((prior ^ data) & mask).count_ones();
            if changes > 4 || (changes == 4 && prior_dbi & (1 << byte) != 0) {
                encoded ^= mask;
                dbi |= 1 << byte;
            }
        }
        let expected = !(encoded.count_ones() + dbi.count_ones()).is_multiple_of(2);
        let (_, value, _, _): (u8, Logic, Option<Logic>, Option<[Logic; 4]>) =
            serde_json::from_str(&o.detail).unwrap();
        assert_eq!(value, if expected { Logic::One } else { Logic::Zero });
        prior = encoded;
        prior_dbi = dbi;
    }
}
#[test]
fn pending_parity_and_report_pause_survive_snapshot_without_losing_data() {
    let mut s = setup(4, false);
    supply(&mut s, 4, &[1], false, None);
    s.run_until(SimTime(31 * CK)).unwrap();
    let state = s.inspect();
    let w = state.operations.iter().find(|p| p.id == "w").unwrap();
    assert_eq!(w.fact(FactKey::DataEnd).status, Status::Confirmed);
    assert_eq!(w.fact(FactKey::ParityEnd).status, Status::Planned);
    assert_eq!(state.transfers, vec!["w"]);
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("parity").unwrap(), "parity").unwrap();
    s.set_report_policy(ReportPolicy::Pause);
    assert!(s.run_until(SimTime(40 * CK)).is_err());
    assert!(!s.stopped());
    assert!(s.inspect().paused_after_report.is_some());
    assert!(matches!(
        s.diagnostics().last().unwrap().consequence,
        DeviceConsequence::ParityReported { .. }
    ));
    s.resume_after_report().unwrap();
    s.set_report_policy(ReportPolicy::Continue);
    s.run_until(SimTime(40 * CK)).unwrap();
    restored.run_until(SimTime(40 * CK)).unwrap();
    assert_eq!(s.inspect().operations, restored.inspect().operations);
    assert_eq!(s.inspect().derr, restored.inspect().derr);
    assert_eq!(
        restored.inspect().operations[0].obligations[0].status,
        Status::Confirmed
    );
}
#[test]
fn missing_parity_quarantines_parity_consumers_but_preserves_array_data() {
    let mut c = config(4);
    c.transfer_failure_policy = TransferFailurePolicy::InvalidateBeatAndContinue;
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x34,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    supply(&mut s, 4, &[], false, Some(2));
    s.run_until(SimTime(46 * CK)).unwrap();
    let state = s.inspect();
    let w = &state.operations[0];
    assert!(matches!(w.obligations[10].status, Status::Failed { .. }));
    assert_eq!(w.fact(FactKey::DataEnd).status, Status::Confirmed);
    assert_eq!(w.fact(FactKey::RowCloseReady).status, Status::Confirmed);
    assert!(matches!(
        w.fact(FactKey::ParityEnd).status,
        Status::Failed { .. }
    ));
    assert!(s.diagnostics().iter().any(|d| matches!(
        d.consequence,
        DeviceConsequence::ObligationFailed {
            invalidated_data: None,
            ..
        }
    )));
    let pre = s
        .evaluate(
            SimTime(47 * CK),
            &input("pre", Command::Precharge { bank: bank() }),
        )
        .unwrap();
    assert_eq!(pre.decision.status, DecisionStatus::Allowed);
    let pde = s
        .evaluate(SimTime(46 * CK), &input("pd", Command::PowerDownEnter))
        .unwrap();
    assert_ne!(pde.decision.status, DecisionStatus::Allowed);
    command(
        &mut s,
        48,
        "r",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    s.run_until(SimTime(70 * CK)).unwrap();
    let obs = s.drain_observations();
    assert!(
        obs.iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .all(|o| o.beat.unwrap().known_mask == u32::MAX)
    );
}
#[test]
fn wpar_disable_bound_and_pl_encoding_are_independent_of_array_recovery() {
    let mut c = config(4);
    c.mrs.as_mut().unwrap().write_to_mrs.value = CK;
    c.data_parity.as_mut().unwrap().report_delay.value = 30 * CK;
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x34,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    supply(&mut s, 4, &[], false, None);
    command(&mut s, 40, "pre", Command::Precharge { bank: bank() });
    s.run_until(SimTime(62 * CK)).unwrap();
    let disable = input(
        "disable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x14,
        },
    );
    assert_ne!(
        s.evaluate(SimTime(63 * CK), &disable)
            .unwrap()
            .decision
            .status,
        DecisionStatus::Allowed
    );
    s.run_until(SimTime(64 * CK - 1)).unwrap();
    assert_eq!(
        s.evaluate(SimTime(64 * CK), &disable)
            .unwrap()
            .decision
            .status,
        DecisionStatus::Allowed
    );
    assert_eq!(s.mode_register(1).unwrap(), Some(132));
    let registers =
        hbm3_model::registers::ModeRegisters::preinitialized(&config(4).validate().unwrap());
    assert_eq!(registers.cycles(1).unwrap(), 4);
    assert_eq!(registers.parity_latency().unwrap(), 4);
    let valid = config(4).validate().unwrap();
    for pl in 0..=4 {
        assert!(
            registers
                .prepare_write(1, (pl << 5) | 4, &valid)
                .unwrap()
                .1
                .is_none()
        );
    }
    for pl in 5..=7 {
        assert!(
            registers
                .prepare_write(1, (pl << 5) | 4, &valid)
                .unwrap()
                .1
                .is_some()
        );
    }
    let mut narrowed = config(2);
    narrowed.data_parity.as_mut().unwrap().latency_min.value = 1;
    narrowed.data_parity.as_mut().unwrap().latency_max.value = 3;
    let narrowed = narrowed.validate().unwrap();
    assert!(
        registers
            .prepare_write(1, 4, &narrowed)
            .unwrap()
            .1
            .is_some()
    );
    assert!(registers.prepare_write(9, 1, &valid).unwrap().1.is_some());
    assert!(valid.raw().timings.contains_key(&Timing::Wr));
}

#[test]
fn unknown_parity_is_not_a_clean_result_and_small_report_delay_respects_causality() {
    let mut c = config(0);
    c.data_parity.as_mut().unwrap().report_delay.value = 0;
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x34,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    supply(&mut s, 0, &[], false, None);
    s.run_until(SimTime(28 * CK)).unwrap();
    // Future UI input has not arrived; reporting LOW would invent clean evidence.
    assert_eq!(s.inspect().derr[0], Logic::X);
    s.run_until(SimTime(28 * CK + 3 * CK / 4)).unwrap();
    assert_eq!(s.inspect().derr[0], Logic::Zero);
    s.run_until(SimTime(30 * CK)).unwrap();
    assert_eq!(s.inspect().derr, [Logic::Zero; 2]);
    assert!(!s.stopped());

    let mut s = setup(4, false);
    for index in 0..8 {
        let data = 100 + u32::from(index);
        let at = 28 * CK + u64::from(index) * CK / 4;
        s.enqueue_batch(InputBatch {
            at: SimTime(at),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: "w".into(),
                index,
                beat: Beat {
                    value: data,
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
        })
        .unwrap();
        s.enqueue_batch(InputBatch {
            at: SimTime(at + 4 * CK),
            commands: vec![],
            writes: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![WriteParityInput {
                transfer: "w".into(),
                index,
                value: if index == 0 {
                    Logic::X
                } else if !data.count_ones().is_multiple_of(2) {
                    Logic::One
                } else {
                    Logic::Zero
                },
                dbi: None,
            }],
        })
        .unwrap();
    }
    s.run_until(SimTime(34 * CK)).unwrap();
    assert_eq!(s.inspect().derr, [Logic::X, Logic::Zero]);
    assert!(!s.stopped());
    assert_eq!(s.diagnostics().len(), 1);
    assert!(matches!(
        s.diagnostics()[0].consequence,
        DeviceConsequence::ParityReported {
            received: Logic::X,
            ..
        }
    ));
    s.run_until(SimTime(35 * CK)).unwrap();
    assert_eq!(s.inspect().derr, [Logic::Zero; 2]);
}

#[test]
fn functional_reset_cancels_parity_future_and_clears_high_derr() {
    let mut s = setup(4, false);
    supply(&mut s, 4, &[1, 6], false, None);
    s.run_until(SimTime(34 * CK)).unwrap();
    assert_eq!(s.inspect().derr[0], Logic::One);
    command(
        &mut s,
        35,
        "reset",
        Command::Initialize {
            action: hbm3_model::lifecycle::InitAction::FunctionalReset { wrst_low: true },
        },
    );
    s.run_until(SimTime(40 * CK)).unwrap();
    let state = s.inspect();
    assert_eq!(state.derr, [Logic::Zero; 2]);
    let w = &state.operations[0];
    assert!(w.cancellation.is_some());
    assert_eq!(w.fact(FactKey::DataEnd).status, Status::Confirmed);
    assert_eq!(w.fact(FactKey::ParityEnd).status, Status::Confirmed);
    assert!(matches!(
        w.fact(FactKey::WriteParityDisableReady).status,
        Status::Cancelled { .. }
    ));
    assert!(
        s.drain_observations()
            .iter()
            .any(|o| o.kind == "DerrChanged" && o.detail.contains("reset"))
    );
}

#[test]
fn read_to_mrs_uses_latched_pl_and_declared_output_tail() {
    let mut c = config(4);
    let rp = c.timings.get_mut(&Timing::Rp).unwrap();
    rp.value = 2 * CK;
    rp.unit = hbm3_model::config::Unit::Fs;
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x34,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    supply(&mut s, 4, &[], false, None);
    command(
        &mut s,
        44,
        "r",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    command(&mut s, 48, "pre", Command::Precharge { bank: bank() });
    s.run_until(SimTime(56 * CK)).unwrap();
    let disable = input(
        "disable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x24,
        },
    );
    let early = s.evaluate(SimTime(57 * CK), &disable).unwrap();
    assert_ne!(early.decision.status, DecisionStatus::Allowed);
    assert!(
        early.decision.data.blockers.iter().any(
            |b| b.producer.fact == FactKey::ModeRegisterReady && b.required == SimTime(58 * CK)
        )
    );
    assert_eq!(
        s.evaluate(SimTime(58 * CK), &disable)
            .unwrap()
            .decision
            .status,
        DecisionStatus::Allowed
    );
    command(
        &mut s,
        58,
        "disable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x24,
        },
    );
    s.run_until(SimTime(59 * CK)).unwrap();
    assert_eq!(s.mode_register(0).unwrap(), Some(0x24));
}

#[test]
fn destructive_mbist_leaves_interface_unknown_until_functional_reset() {
    use hbm3_model::ieee1500::PortEvent;
    let mut c = config(4);
    c.features.push("mbist".into());
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x34,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    supply(&mut s, 4, &[1, 6], false, None);
    s.run_until(SimTime(34 * CK)).unwrap();
    assert_eq!(s.inspect().derr[0], Logic::One);
    let mut at = 34 * CK + 1;
    let mut events = vec![PortEvent::Rising {
        select_wir: true,
        capture: false,
        shift: false,
        input: Logic::Zero,
    }];
    for bit in 0..13 {
        events.push(PortEvent::Rising {
            select_wir: true,
            capture: false,
            shift: true,
            input: if 6 & (1 << bit) != 0 {
                Logic::One
            } else {
                Logic::Zero
            },
        });
    }
    events.push(PortEvent::Falling {
        select_wir: true,
        update: true,
    });
    for event in events {
        s.enqueue_batch(InputBatch {
            at: SimTime(at),
            commands: vec![input(&format!("port-{at}"), Command::TestPort { event })],
            writes: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
        })
        .unwrap();
        at += 1;
    }
    s.run_until(SimTime(at)).unwrap();
    assert_eq!(s.inspect().derr, [Logic::X; 2]);
    assert!(s.inspect().operations[0].cancellation.is_some());
    command(
        &mut s,
        35,
        "reset",
        Command::Initialize {
            action: hbm3_model::lifecycle::InitAction::FunctionalReset { wrst_low: true },
        },
    );
    s.run_until(SimTime(40 * CK)).unwrap();
    assert_eq!(s.inspect().derr, [Logic::Zero; 2]);
}
/// The burst of the SRX test: the first READ ends on a wire history under
/// which the same burst encodes differently than from the reset state.
const SRX_BURST: [u32; 8] = [0, 0, 0, 0, 0, 0, 0x0f, 0xff];
/// READ DBIac encoding of `data` from a history (`prior` wire data,
/// `prior_dbi` bits): parities and the final history; independent of the
/// model encoder (Table 29 rules).
fn read_parities(data: &[u32], mut prior: u32, mut prior_dbi: u8) -> (Vec<Logic>, u32, u8) {
    let parities = data
        .iter()
        .map(|&data| {
            let mut encoded = data;
            let mut dbi = 0u8;
            for byte in 0..4 {
                let mask = 255u32 << (byte * 8);
                let changes = ((prior ^ data) & mask).count_ones();
                if changes > 4 || (changes == 4 && prior_dbi & (1 << byte) != 0) {
                    encoded ^= mask;
                    dbi |= 1 << byte;
                }
            }
            prior = encoded;
            prior_dbi = dbi;
            if (encoded.count_ones() + dbi.count_ones()).is_multiple_of(2) {
                Logic::Zero
            } else {
                Logic::One
            }
        })
        .collect();
    (parities, prior, prior_dbi)
}
/// WRITE `id`'s `SRX_BURST` beats from `first` CK, with DBI and PL 4.
fn write_burst(s: &mut Simulator, id: &str, first: u64) {
    for (index, &value) in SRX_BURST.iter().enumerate() {
        let index = index as u8;
        let at = first * CK + u64::from(index) * CK / 4;
        let odd = !(value.count_ones() + 1).is_multiple_of(2);
        s.enqueue_batch(InputBatch {
            at: SimTime(at),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
                index,
                beat: Beat {
                    value,
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
        })
        .unwrap();
        s.enqueue_batch(InputBatch {
            at: SimTime(at + 4 * CK),
            commands: vec![],
            writes: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![WriteParityInput {
                transfer: id.into(),
                index,
                value: if odd { Logic::One } else { Logic::Zero },
                dbi: Some([Logic::One, Logic::Zero, Logic::Zero, Logic::Zero]),
            }],
        })
        .unwrap();
    }
}
fn read_parity_values(s: &mut Simulator) -> Vec<Logic> {
    s.drain_observations()
        .iter()
        .filter(|o| o.kind == "ReadParityProduced")
        .map(|o| {
            let (_, value, _, _): (u8, Logic, Option<Logic>, Option<[Logic; 4]>) =
                serde_json::from_str(&o.detail).unwrap();
            value
        })
        .collect()
}
#[test]
fn write_to_read_turnaround_resets_read_dbi_history_of_its_own_pc_only() {
    // Section 6.2.1.1 REF:1949–1953: a write-to-read turnaround resets the
    // DBIac state; the project scopes it per PC (each PC has its own data
    // bus). A WRITE on PC1 leaves PC0's READ history in place.
    let other = BankKey { pc: 1, ..bank() };
    let mut c = config(4);
    c.features.extend(["write_dbi".into(), "read_dbi".into()]);
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x37,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        14,
        "act1",
        Command::Activate {
            bank: other,
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    write_burst(&mut s, "w", 28);
    command(
        &mut s,
        44,
        "r1",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    command(
        &mut s,
        60,
        "w1",
        Command::Write {
            bank: other,
            column: 3,
        },
    );
    write_burst(&mut s, "w1", 64);
    command(
        &mut s,
        80,
        "r2",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    s.run_until(SimTime(100 * CK)).unwrap();
    assert!(s.diagnostics().is_empty(), "{:?}", s.diagnostics());
    let parity = read_parity_values(&mut s);
    assert_eq!(parity.len(), 16);
    let (fresh, prior, prior_dbi) = read_parities(&SRX_BURST, 0, 0);
    let (carried, _, _) = read_parities(&SRX_BURST, prior, prior_dbi);
    assert_ne!(carried, fresh);
    assert_eq!(parity[..8], fresh[..]);
    assert_eq!(parity[8..], carried[..]);
}
#[test]
fn self_refresh_exit_resets_read_dbi_history() {
    // Section 6.2.1.1 REF:1951: SRX resets the internal DBIac state to LOW;
    // without the reset the second READ would continue the first one's
    // history. Observed through the READ parity the core produces.
    let mut c = config(4);
    c.features
        .extend(["write_dbi".into(), "read_dbi".into(), "self_refresh".into()]);
    let power: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    c.self_refresh = power.self_refresh;
    if c.refresh.is_none() {
        c.refresh = power.refresh;
        c.features.push("refresh".into());
    }
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        0,
        "enable",
        Command::ModeRegisterSet {
            address: 0,
            value: 0x37,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    write_burst(&mut s, "w", 28);
    let read = |s: &mut Simulator, ck: u64, id: &str| {
        command(
            s,
            ck,
            id,
            Command::Read {
                bank: bank(),
                column: 3,
            },
        );
    };
    read(&mut s, 44, "r1");
    command(&mut s, 70, "pre", Command::Precharge { bank: bank() });
    command(&mut s, 100, "sre", Command::SelfRefreshEnter);
    command(&mut s, 200, "srx", Command::SelfRefreshExit);
    command(
        &mut s,
        400,
        "act2",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    read(&mut s, 420, "r2");
    s.run_until(SimTime(450 * CK)).unwrap();
    assert!(s.diagnostics().is_empty(), "{:?}", s.diagnostics());
    let parity = read_parity_values(&mut s);
    assert_eq!(parity.len(), 16);
    let (fresh, prior, prior_dbi) = read_parities(&SRX_BURST, 0, 0);
    assert_eq!(parity[..8], fresh[..]);
    let (carried, _, _) = read_parities(&SRX_BURST, prior, prior_dbi);
    assert_ne!(carried, fresh, "the history must matter for this burst");
    assert_eq!(parity[8..], fresh[..]);
}

/// Table 93 note 26: tPARDQ may be n nCK plus an analog delay. With 1 nCK +
/// 0.5 ns at tCK 1 ns, group 0's DERR rises 1.5 ns after ParityStart (28 ns
/// at PL 0), and the WPAR disable bound (end + PL + tPARDQ) and tWRMRS
/// (RU(tPARDQ/tCK) = 1 + 1 nCK) use the same composite delay.
#[test]
fn tpardq_cycles_and_analog_part_bind_derr_and_the_wpar_disable_bound() {
    let mut c = config(0);
    let p = c.data_parity.as_mut().unwrap();
    p.report_delay.value = 500_000;
    p.report_delay_cycles = 1;
    let mut s = setup_with(c, false);
    supply(&mut s, 0, &[1], false, None);
    let high = 28 * CK + 1_500_000;
    s.run_until(SimTime(high - 1)).unwrap();
    assert_eq!(s.inspect().derr[0], Logic::Zero);
    s.run_until(SimTime(high)).unwrap();
    assert_eq!(s.inspect().derr[0], Logic::One);
    s.run_until(SimTime(high + CK - 1)).unwrap();
    assert_eq!(s.inspect().derr[0], Logic::One);
    s.run_until(SimTime(high + CK)).unwrap();
    assert_eq!(s.inspect().derr[0], Logic::Zero);
    let state = s.inspect();
    let w = &state.operations[0];
    // DataEnd 30 ns (WL 4 + BL/4 after 24 ns), PL 0, tPARDQ 1.5 ns.
    assert_eq!(
        w.fact(FactKey::WriteParityDisableReady).at,
        SimTime(30 * CK + 1_500_000)
    );
}
