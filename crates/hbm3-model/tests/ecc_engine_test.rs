//! §6.9.6, Tables 61/62 and Figure 77: engine vectors do not access the core.
use hbm3_model::{
    config::{Config, TransferFailurePolicy, ViolationPolicy},
    contracts::{FactKey, ParameterOrigin, Status},
    data_trust::UnknownCause,
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ecc::{DataOrigin, ReadOutcome, Severity, SeverityOutput},
    ieee1500::PortEvent,
    memory::{Beat, BurstAddress, Metadata},
    pins::Logic,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ecc-read.json")).unwrap();
    c.features.push("ecc_engine_test".into());
    c
}
fn bank(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: 0,
    }
}
fn addr(pc: u8) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc,
        sid: 0,
        bank: 0,
        row: 0,
        column: 3,
    }
}
fn ci(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
fn command(s: &mut Simulator, ck: u64, id: &str, c: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(ck * CK),
        commands: vec![ci(id, c)],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })
    .unwrap();
}
fn enter(s: &mut Simulator, cw1: bool, md: bool) {
    command(
        s,
        0,
        "enter",
        Command::ModeRegisterSet {
            address: 9,
            value: 6 | if cw1 { 8 } else { 0 } | u8::from(md),
        },
    );
}
fn baseline(cw1: bool) -> [Beat; 8] {
    [Beat {
        value: if cw1 { u32::MAX } else { 0 },
        known_mask: u32::MAX,
        metadata: Some(Metadata {
            value: if cw1 { 3 } else { 0 },
            known_mask: 3,
        }),
    }; 8]
}
fn write(s: &mut Simulator, ck: u64, id: &str, pc: u8, vector: [Beat; 8], missing: Option<u8>) {
    command(
        s,
        ck,
        id,
        Command::Write {
            bank: bank(pc),
            column: 3,
        },
    );
    for index in 0..8 {
        if missing == Some(index) {
            continue;
        }
        s.enqueue_batch(InputBatch {
            at: SimTime((ck + 4) * CK + u64::from(index) * CK / 4),
            commands: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
                index,
                beat: vector[index as usize],
                raw: None,
            }],
        })
        .unwrap();
    }
}
fn read(s: &mut Simulator, ck: u64, id: &str, pc: u8) {
    command(
        s,
        ck,
        id,
        Command::Read {
            bank: bank(pc),
            column: 3,
        },
    );
}
fn supply(
    s: &mut Simulator,
    ck: u64,
    id: &str,
    severity: Severity,
    output: Option<[Beat; 8]>,
    filter: Option<bool>,
) {
    s.enqueue_batch(InputBatch {
        at: SimTime(ck * CK),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecs_cycles: vec![],
        ecc_reads: vec![ReadOutcome {
            transfer: id.into(),
            severity,
            output,
            ces_above_threshold: filter,
            source: "synthetic classified vendor symbol outcome; no guessed symbol boundary".into(),
        }],
    })
    .unwrap();
}
fn sev(s: &mut Simulator) -> Vec<SeverityOutput> {
    s.drain_observations()
        .iter()
        .filter(|o| o.kind == "ReadSeverityProduced")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect()
}
#[test]
fn cw0_cw1_and_dq_or_metadata_single_bit_vectors_follow_table62_without_act() {
    for cw1 in [false, true] {
        for md in [false, true] {
            for error in [0, 1, 2] {
                let mut s = Simulator::new(config().validate().unwrap());
                enter(&mut s, cw1, md);
                let mut vector = baseline(cw1);
                if error == 1 {
                    vector[2].value ^= 1 << 21;
                }
                if error == 2 {
                    vector[5].metadata.as_mut().unwrap().value ^= 2;
                }
                write(&mut s, 12, "w", 0, vector, None);
                read(&mut s, 26, "r", 0);
                s.run_until(SimTime(60 * CK)).unwrap();
                assert!(s.read_memory(addr(0)).iter().all(|b| b.known_mask == 0));
                assert!(s.inspect().banks.is_empty());
                let expected = if error == 1 || error == 2 && md {
                    Severity::Ces
                } else {
                    Severity::Ne
                };
                let observations = s.drain_observations();
                let reads: Vec<_> = observations
                    .iter()
                    .filter(|o| o.kind == "ReadBeatProduced")
                    .collect();
                assert_eq!(reads.len(), 8);
                for o in reads {
                    let mut b = baseline(cw1)[0];
                    if !md {
                        b.metadata = None;
                    }
                    assert_eq!(o.beat.unwrap(), b);
                    assert_eq!(
                        o.data_evidence
                            .as_ref()
                            .unwrap()
                            .ecc
                            .as_ref()
                            .unwrap()
                            .returned_data,
                        DataOrigin::TestBaseline
                    );
                }
                let sev: Vec<SeverityOutput> = observations
                    .iter()
                    .filter(|o| o.kind == "ReadSeverityProduced")
                    .map(|o| serde_json::from_str(&o.detail).unwrap())
                    .collect();
                assert_eq!(sev.len(), 8);
                for v in sev {
                    assert_eq!(v.outcome.severity, expected);
                    assert_eq!(
                        v.value,
                        if v.index >= 4 && expected == Severity::Ces {
                            [Logic::One, Logic::Zero]
                        } else {
                            [Logic::Zero; 2]
                        }
                    );
                }
                for p in s.inspect().operations {
                    assert!(p.scheduled_close.is_none());
                    assert!(!p.facts.contains_key(&FactKey::RowCloseReady));
                    let tm = p
                        .mode
                        .parameters
                        .iter()
                        .find(|p| p.name == "ECCTM")
                        .unwrap();
                    assert_eq!(tm.value, 1);
                    assert!(matches!(
                        &tm.origin,
                        ParameterOrigin::ModeRegister {
                            address: 9,
                            programming: Some(_),
                            ..
                        }
                    ));
                }
            }
        }
    }
}
#[test]
fn multibit_symbol_classification_is_vendor_evidence_and_ue_return_is_not_assumed() {
    for (severity, provided) in [
        (Severity::Cem, true),
        (Severity::Ue, true),
        (Severity::Unknown, false),
    ] {
        for cw1 in [false, true] {
            let mut s = Simulator::new(config().validate().unwrap());
            enter(&mut s, cw1, true);
            let mut vector = baseline(cw1);
            vector[1].value ^= 3;
            write(&mut s, 12, "w", 0, vector, None);
            read(&mut s, 26, "r", 0);
            if provided {
                supply(&mut s, 29, "r", severity, None, None);
            }
            s.run_until(SimTime(60 * CK)).unwrap();
            let obs = s.drain_observations();
            let reads: Vec<_> = obs
                .iter()
                .filter(|o| o.kind == "ReadBeatProduced")
                .collect();
            assert_eq!(reads.len(), 8);
            for o in reads {
                if severity == Severity::Cem {
                    assert_eq!(o.beat.unwrap(), baseline(cw1)[0]);
                } else {
                    assert_eq!(o.beat.unwrap().known_mask, 0);
                    assert!(matches!(
                        o.data_evidence.as_ref().unwrap().unknown[0].cause,
                        UnknownCause::OnDieEcc { .. }
                    ));
                }
            }
            let output: Vec<SeverityOutput> = obs
                .iter()
                .filter(|o| o.kind == "ReadSeverityProduced")
                .map(|o| serde_json::from_str(&o.detail).unwrap())
                .collect();
            for v in output {
                assert_eq!(
                    v.value,
                    if v.index < 4 {
                        [Logic::Zero; 2]
                    } else {
                        match severity {
                            Severity::Cem => [Logic::One; 2],
                            Severity::Ue => [Logic::Zero, Logic::One],
                            _ => [Logic::X; 2],
                        }
                    }
                );
            }
        }
    }
}

#[test]
fn ue_can_return_explicit_vendor_data_without_assuming_the_written_vector() {
    // R.1-20: Table 62 leaves UE data unspecified. Only supplied vendor
    // output can make those bits known; section 6.9.6 step 3A is not a
    // guaranteed echo of the injected error vector.
    let mut s = Simulator::new(config().validate().unwrap());
    enter(&mut s, false, true);
    let mut vector = baseline(false);
    vector[1].value = 3;
    write(&mut s, 12, "w", 0, vector, None);
    read(&mut s, 26, "r", 0);
    let mut returned = baseline(false);
    for (i, beat) in returned.iter_mut().enumerate() {
        beat.value = 0x100 + i as u32;
    }
    supply(&mut s, 29, "r", Severity::Ue, Some(returned), None);
    s.run_until(SimTime(60 * CK)).unwrap();
    let observations = s.drain_observations();
    let reads: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 8);
    for (observation, expected) in reads.into_iter().zip(returned) {
        assert_eq!(observation.beat, Some(expected));
    }
}
#[test]
fn engine_test_ignores_errth_but_rejects_inconsistent_vendor_outcomes() {
    let mut s = Simulator::new(config().validate().unwrap());
    enter(&mut s, false, true);
    let mut v = baseline(false);
    v[0].value = 1;
    write(&mut s, 12, "w", 0, v, None);
    read(&mut s, 26, "r", 0);
    supply(&mut s, 29, "r", Severity::Ces, None, Some(false));
    s.run_until(SimTime(60 * CK)).unwrap();
    assert!(
        sev(&mut s)
            .iter()
            .filter(|v| v.index >= 4)
            .all(|v| v.value == [Logic::One, Logic::Zero])
    );
    for bad in [0, 1] {
        let mut s = Simulator::new(config().validate().unwrap());
        enter(&mut s, false, true);
        write(&mut s, 12, "w", 0, v, None);
        read(&mut s, 26, "r", 0);
        supply(
            &mut s,
            29,
            "r",
            if bad == 0 {
                Severity::Ne
            } else {
                Severity::Ces
            },
            if bad == 1 { Some(baseline(true)) } else { None },
            None,
        );
        assert!(s.run_until(SimTime(60 * CK)).is_err());
        assert!(s.read_memory(addr(0)).iter().all(|b| b.known_mask == 0));
    }
}
#[test]
fn pairing_command_set_sevr_entry_and_same_address_are_composite_atomic_decisions() {
    let mut c = config();
    c.violation_policy = ViolationPolicy::RejectAndContinue;
    let mut s = Simulator::new(c.validate().unwrap());
    let before = s.state_version().unwrap();
    let d = s
        .evaluate(
            SimTime(0),
            &ci(
                "bad",
                Command::ModeRegisterSet {
                    address: 9,
                    value: 4,
                },
            ),
        )
        .unwrap();
    assert_eq!(d.decision.status, DecisionStatus::NeedsAction);
    assert_eq!(s.state_version().unwrap(), before);
    command(
        &mut s,
        0,
        "bad",
        Command::ModeRegisterSet {
            address: 9,
            value: 4,
        },
    );
    s.run_until(SimTime(CK)).unwrap();
    assert_eq!(s.mode_register(9).unwrap(), Some(0));
    assert!(s.inspect().ecc_test_pairs.iter().all(Option::is_none));
    command(
        &mut s,
        12,
        "enter",
        Command::ModeRegisterSet {
            address: 9,
            value: 7,
        },
    );
    s.run_until(SimTime(24 * CK)).unwrap();
    for c in [
        Command::Read {
            bank: bank(0),
            column: 3,
        },
        Command::Activate {
            bank: bank(0),
            row: 1,
        },
        Command::Precharge { bank: bank(0) },
        Command::ReadAuto {
            bank: bank(0),
            column: 3,
        },
        Command::ModeRegisterSet {
            address: 9,
            value: 15,
        },
    ] {
        let d = s.evaluate(SimTime(25 * CK), &ci("query", c)).unwrap();
        assert_eq!(d.decision.status, DecisionStatus::NeedsAction);
        assert!(
            d.decision
                .blockers
                .iter()
                .any(|b| b.rule.source.contains("6.9.6") || b.rule.source.contains("Figure 77"))
        );
    }
    write(&mut s, 28, "w", 0, baseline(false), None);
    s.run_until(SimTime(40 * CK)).unwrap();
    for c in [
        Command::Write {
            bank: bank(0),
            column: 3,
        },
        Command::Read {
            bank: bank(0),
            column: 4,
        },
        Command::Read {
            bank: bank(1),
            column: 3,
        },
    ] {
        assert_eq!(
            s.evaluate(SimTime(41 * CK), &ci("query", c))
                .unwrap()
                .decision
                .status,
            DecisionStatus::NeedsAction
        );
    }
    read(&mut s, 44, "r", 0);
    s.run_until(SimTime(60 * CK)).unwrap();
    assert_eq!(
        s.evaluate(
            SimTime(61 * CK),
            &ci(
                "query",
                Command::Read {
                    bank: bank(0),
                    column: 3
                }
            )
        )
        .unwrap()
        .decision
        .status,
        DecisionStatus::NeedsAction
    );
    command(
        &mut s,
        64,
        "exit",
        Command::ModeRegisterSet {
            address: 9,
            value: 0,
        },
    );
    s.run_until(SimTime(80 * CK)).unwrap();
    assert_eq!(s.mode_register(9).unwrap(), Some(0));
}
#[test]
fn pipelined_next_write_and_snapshot_do_not_replace_the_previous_reads_vector() {
    let mut c = config();
    // Synthetic adjacent DQ windows exercise command/data pipeline ordering;
    // this profile is not a device tRTW compliance assertion.
    c.timings
        .get_mut(&hbm3_model::config::Timing::Rtw)
        .unwrap()
        .value = 4 * CK;
    let mut s = Simulator::new(c.validate().unwrap());
    enter(&mut s, false, true);
    write(&mut s, 12, "w1", 0, baseline(false), None);
    read(&mut s, 26, "r1", 0);
    let mut v = baseline(false);
    v[7].value = 1;
    write(&mut s, 30, "w2", 0, v, None);
    read(&mut s, 44, "r2", 0);
    s.run_until(SimTime(31 * CK)).unwrap();
    let bytes = s.snapshot_bytes("ECC-test-paired-pending-read").unwrap();
    let mut restored =
        Simulator::from_snapshot_bytes(&bytes, "ECC-test-paired-pending-read").unwrap();
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(80 * CK)).unwrap();
    }
    let a = s.drain_observations();
    assert_eq!(a, restored.drain_observations());
    for o in a.iter().filter(|o| o.kind == "ReadSeverityProduced") {
        let v: SeverityOutput = serde_json::from_str(&o.detail).unwrap();
        assert_eq!(
            v.outcome.severity,
            if o.id == "r1" {
                Severity::Ne
            } else {
                Severity::Ces
            }
        );
    }
    assert!(s.read_memory(addr(0)).iter().all(|b| b.known_mask == 0));
}
#[test]
fn missing_vector_beat_fails_shared_obligations_without_writing_the_array() {
    let mut c = config();
    c.transfer_failure_policy = TransferFailurePolicy::InvalidateBeatAndContinue;
    let mut s = Simulator::new(c.validate().unwrap());
    enter(&mut s, false, true);
    write(&mut s, 12, "w", 0, baseline(false), Some(3));
    s.run_until(SimTime(24 * CK)).unwrap();
    let plan = s
        .inspect()
        .operations
        .into_iter()
        .find(|p| p.id == "w")
        .unwrap();
    assert!(matches!(plan.obligations[3].status, Status::Failed { .. }));
    assert!(s.read_memory(addr(0)).iter().all(|b| b.known_mask == 0));
    assert_eq!(
        s.evaluate(
            SimTime(25 * CK),
            &ci(
                "r",
                Command::Read {
                    bank: bank(0),
                    column: 3
                }
            )
        )
        .unwrap()
        .decision
        .status,
        DecisionStatus::NeedsAction
    );
}
#[test]
fn nonretention_period_preserves_existing_refresh_debt_and_resumes_audits_on_exit() {
    let mut c = config();
    let a: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    c.features.push("refresh".into());
    c.refresh = a.refresh;
    c.refresh_accounting = a.refresh_accounting;
    let mut s = Simulator::new(c.validate().unwrap());
    command(
        &mut s,
        200,
        "enter",
        Command::ModeRegisterSet {
            address: 9,
            value: 7,
        },
    );
    s.run_until(SimTime(201 * CK)).unwrap();
    let before = s.inspect().refresh_obligations;
    s.run_until(SimTime(10000 * CK)).unwrap();
    assert_eq!(s.inspect().refresh_obligations, before);
    command(
        &mut s,
        10001,
        "exit",
        Command::ModeRegisterSet {
            address: 9,
            value: 0,
        },
    );
    s.run_until(SimTime(10020 * CK)).unwrap();
    assert!(!s.inspect().refresh_obligations.is_empty());
    assert!(s.next_event_at().is_some_and(|t| t.0 > 10020 * CK));
}
#[test]
fn mbist_cancels_engine_vectors_and_test_feature_dependencies_are_explicit() {
    let mut c = config();
    c.features.push("mbist".into());
    let mut s = Simulator::new(c.validate().unwrap());
    enter(&mut s, false, true);
    write(&mut s, 12, "w", 0, baseline(false), None);
    s.run_until(SimTime(24 * CK)).unwrap();
    let mut events = vec![PortEvent::Rising {
        select_wir: true,
        capture: false,
        shift: false,
        input: Logic::Zero,
    }];
    events.extend((0..13).map(|i| PortEvent::Rising {
        select_wir: true,
        capture: false,
        shift: true,
        input: if 6 & (1 << i) != 0 {
            Logic::One
        } else {
            Logic::Zero
        },
    }));
    events.push(PortEvent::Falling {
        select_wir: true,
        update: true,
    });
    for (i, event) in events.into_iter().enumerate() {
        s.enqueue_batch(InputBatch {
            at: SimTime(30 * CK + i as u64),
            commands: vec![ci(&format!("mbist{i}"), Command::TestPort { event })],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    }
    s.run_until(SimTime(31 * CK)).unwrap();
    assert!(s.inspect().ecc_test_pairs.iter().all(Option::is_none));
    assert!(
        s.read_memory_evidence(addr(0))[0]
            .unknown
            .iter()
            .any(|u| matches!(u.cause, UnknownCause::Mbist { .. }))
    );
    let mut c = config();
    c.features.retain(|f| f != "on_die_ecc");
    assert!(c.validate().unwrap_err().contains("on_die_ecc"));
}

#[test]
fn entering_test_drops_array_retention_guarantee_and_exiting_restores_mission_writes() {
    let mut s = Simulator::new(config().validate().unwrap());
    command(
        &mut s,
        0,
        "md",
        Command::ModeRegisterSet {
            address: 9,
            value: 1,
        },
    );
    command(
        &mut s,
        12,
        "act",
        Command::Activate {
            bank: bank(0),
            row: 0,
        },
    );
    command(
        &mut s,
        24,
        "stored",
        Command::WriteAuto {
            bank: bank(0),
            column: 3,
        },
    );
    for index in 0..8 {
        s.enqueue_batch(InputBatch {
            at: SimTime(28 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            writes: vec![WriteInput {
                transfer: "stored".into(),
                index,
                beat: baseline(false)[index as usize],
                raw: None,
            }],
        })
        .unwrap();
    }
    s.run_until(SimTime(99 * CK)).unwrap();
    assert!(
        s.read_memory(addr(0))
            .iter()
            .all(|b| b.known_mask == u32::MAX)
    );
    command(
        &mut s,
        100,
        "enter",
        Command::ModeRegisterSet {
            address: 9,
            value: 7,
        },
    );
    write(&mut s, 112, "vector", 0, baseline(false), None);
    read(&mut s, 126, "test", 0);
    s.run_until(SimTime(150 * CK)).unwrap();
    assert!(s.read_memory(addr(0)).iter().all(|b| b.known_mask == 0));
    assert!(matches!(
        s.read_memory_evidence(addr(0))[0].unknown[0].cause,
        UnknownCause::EccEngineTest { .. }
    ));
    command(
        &mut s,
        164,
        "exit",
        Command::ModeRegisterSet {
            address: 9,
            value: 1,
        },
    );
    command(
        &mut s,
        176,
        "react",
        Command::Activate {
            bank: bank(0),
            row: 0,
        },
    );
    let mut data = baseline(false);
    for (i, b) in data.iter_mut().enumerate() {
        b.value = 200 + i as u32;
    }
    write(&mut s, 188, "restored", 0, data, None);
    read(&mut s, 208, "mission", 0);
    supply(&mut s, 213, "mission", Severity::Ne, None, None);
    s.run_until(SimTime(240 * CK)).unwrap();
    assert_eq!(s.read_memory(addr(0)), data);
    let reads: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced" && o.id == "mission")
        .collect();
    assert_eq!(reads.len(), 8);
    for (i, o) in reads.iter().enumerate() {
        assert_eq!(o.beat.unwrap(), data[i]);
    }
}
