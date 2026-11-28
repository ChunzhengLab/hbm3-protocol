//! Visible on-die ECC behavior: original §6.9.2/6.9.5, Tables 21/59/60.
use hbm3_model::{
    config::Config,
    contracts::ParameterOrigin,
    data_trust::UnknownCause,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ecc::{DataOrigin, ReadOutcome, Severity, SeverityOutput},
    memory::{Beat, BurstAddress, Metadata},
    pins::Logic,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json")).unwrap();
    c.features.extend(["metadata".into(), "on_die_ecc".into()]);
    c
}
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn address() -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    }
}
fn command(s: &mut Simulator, ck: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(ck * CK),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })
    .unwrap();
}
fn corrected() -> [Beat; 8] {
    std::array::from_fn(|i| Beat {
        value: 1000 + i as u32,
        known_mask: u32::MAX,
        metadata: Some(Metadata {
            value: 3 - (i as u8 % 4),
            known_mask: 3,
        }),
    })
}
fn setup(sevr: bool) -> Simulator {
    let mut s = Simulator::new(config().validate().unwrap());
    command(
        &mut s,
        0,
        "mr9",
        Command::ModeRegisterSet {
            address: 9,
            value: if sevr { 3 } else { 1 },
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
    for i in 0..8 {
        s.enqueue_batch(InputBatch {
            at: SimTime(28 * CK + u64::from(i) * CK / 4),
            commands: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            writes: vec![WriteInput {
                transfer: "w".into(),
                index: i,
                beat: Beat {
                    value: 100 + u32::from(i),
                    known_mask: u32::MAX,
                    metadata: Some(Metadata {
                        value: i % 4,
                        known_mask: 3,
                    }),
                },
                raw: None,
            }],
        })
        .unwrap();
    }
    command(
        &mut s,
        44,
        "r",
        Command::ReadAuto {
            bank: bank(),
            column: 3,
        },
    );
    s
}
fn outcome(severity: Severity, filter: Option<bool>, output: Option<[Beat; 8]>) -> ReadOutcome {
    ReadOutcome {
        transfer: "r".into(),
        severity,
        ces_above_threshold: filter,
        output,
        source: "synthetic vendor-engine result; no H-matrix assumed".into(),
    }
}
fn supply(s: &mut Simulator, at: u64, outcomes: Vec<ReadOutcome>) {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecc_reads: outcomes,
        ecs_cycles: vec![],
    })
    .unwrap();
}
fn outputs(s: &mut Simulator) -> (Vec<Beat>, Vec<SeverityOutput>) {
    let observations = s.drain_observations();
    (
        observations
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .map(|o| o.beat.unwrap())
            .collect(),
        observations
            .iter()
            .filter(|o| o.kind == "ReadSeverityProduced")
            .map(|o| serde_json::from_str(&o.detail).unwrap())
            .collect(),
    )
}
#[test]
fn corrected_read_returns_vendor_data_without_array_writeback_and_latches_snapshot() {
    let mut s = setup(true);
    supply(
        &mut s,
        49 * CK,
        vec![outcome(Severity::Cem, None, Some(corrected()))],
    );
    s.run_until(SimTime(49 * CK)).unwrap();
    let original = s.read_memory(address());
    let original_evidence = s.read_memory_evidence(address());
    let bytes = s.snapshot_bytes("ECC-before-read").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "ECC-before-read").unwrap();
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(50 * CK + CK / 2)).unwrap();
    }
    let bytes = restored.snapshot_bytes("ECC-mid-read").unwrap();
    restored = Simulator::from_snapshot_bytes(&bytes, "ECC-mid-read").unwrap();
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(80 * CK)).unwrap();
    }
    let observations = s.drain_observations();
    assert_eq!(observations, restored.drain_observations());
    assert_eq!(s.read_memory(address()), original);
    assert_eq!(s.read_memory_evidence(address()), original_evidence);
    let p = s
        .inspect()
        .operations
        .into_iter()
        .find(|p| p.id == "r")
        .unwrap();
    let sevr = p.mode.parameters.iter().find(|p| p.name == "SEVR").unwrap();
    assert_eq!(sevr.value, 1);
    assert!(matches!(
        &sevr.origin,
        ParameterOrigin::ModeRegister {
            address: 9,
            encoded: 3,
            programming: Some(_),
            ..
        }
    ));
    let beats: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .map(|o| o.beat.unwrap())
        .collect();
    assert_eq!(beats, corrected());
    let sev: Vec<SeverityOutput> = observations
        .iter()
        .filter(|o| o.kind == "ReadSeverityProduced")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect();
    assert_eq!(sev.len(), 8);
    for v in sev {
        assert_eq!(
            v.value,
            if v.index < 4 {
                [Logic::Zero; 2]
            } else {
                [Logic::One; 2]
            }
        );
    }
}
#[test]
fn all_severity_encodings_and_ces_threshold_filter_follow_table59_60() {
    for (severity, filter, last) in [
        (Severity::Ne, None, [Logic::Zero, Logic::Zero]),
        (Severity::Ces, Some(false), [Logic::Zero, Logic::Zero]),
        (Severity::Ces, Some(true), [Logic::One, Logic::Zero]),
        (Severity::Ces, None, [Logic::X, Logic::Zero]),
        (Severity::Cem, None, [Logic::One, Logic::One]),
        (Severity::Ue, None, [Logic::Zero, Logic::One]),
        (Severity::Unknown, None, [Logic::X, Logic::X]),
    ] {
        let mut s = setup(true);
        supply(
            &mut s,
            49 * CK,
            vec![outcome(
                severity,
                filter,
                if matches!(severity, Severity::Ces | Severity::Cem) {
                    Some(corrected())
                } else {
                    None
                },
            )],
        );
        s.run_until(SimTime(80 * CK)).unwrap();
        let (beats, sev) = outputs(&mut s);
        assert_eq!(beats.len(), 8);
        assert_eq!(sev.len(), 8);
        for v in sev {
            assert_eq!(
                v.value,
                if v.index < 4 { [Logic::Zero; 2] } else { last },
                "{severity:?} {filter:?}"
            );
        }
        if severity == Severity::Ne {
            assert_eq!(beats, s.read_memory(address()));
        }
    }
}
#[test]
fn disabling_sevr_or_metadata_does_not_disable_correction() {
    for md in [false, true] {
        let mut s = setup(false);
        if !md {
            // Initial MRS is still queued, so replace the fixture with an explicit
            // independent setup whose READ observes MD=0 after a known write.
            s = Simulator::new(config().validate().unwrap());
            command(
                &mut s,
                0,
                "mr9",
                Command::ModeRegisterSet {
                    address: 9,
                    value: 0,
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
                "r",
                Command::ReadAuto {
                    bank: bank(),
                    column: 3,
                },
            );
            supply(
                &mut s,
                29 * CK,
                vec![outcome(Severity::Cem, None, Some(corrected()))],
            );
        } else {
            supply(
                &mut s,
                49 * CK,
                vec![outcome(Severity::Cem, None, Some(corrected()))],
            );
        }
        s.run_until(SimTime(80 * CK)).unwrap();
        let (beats, sev) = outputs(&mut s);
        for (i, b) in beats.iter().enumerate() {
            assert_eq!(b.value, 1000 + i as u32);
            assert_eq!(b.known_mask, u32::MAX);
            assert_eq!(b.metadata, md.then_some(corrected()[i].metadata.unwrap()));
        }
        assert!(sev.iter().all(|v| !v.enabled && v.value == [Logic::Z; 2]));
    }
}
#[test]
fn absent_or_ue_unknown_output_carries_native_evidence_and_does_not_destroy_array() {
    for explicit in [false, true] {
        let mut s = setup(true);
        if explicit {
            supply(&mut s, 49 * CK, vec![outcome(Severity::Ue, None, None)]);
        }
        s.run_until(SimTime(80 * CK)).unwrap();
        assert!(
            s.read_memory(address())
                .iter()
                .all(|b| b.known_mask == u32::MAX)
        );
        let obs = s.drain_observations();
        let reads: Vec<_> = obs
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(reads.len(), 8);
        for o in reads {
            assert_eq!(o.beat.unwrap().known_mask, 0);
            assert_eq!(o.beat.unwrap().metadata, Some(Metadata::default()));
            let e = o.data_evidence.as_ref().unwrap();
            assert_eq!(e.ecc.as_ref().unwrap().returned_data, DataOrigin::Unknown);
            assert!(matches!(e.unknown[0].cause, UnknownCause::OnDieEcc { .. }));
            assert!(matches!(
                e.metadata_unknown[0].cause,
                UnknownCause::OnDieEcc { .. }
            ));
        }
    }
}
#[test]
fn ecc_evidence_rejects_wrong_owner_duplicates_and_late_input_atomically() {
    for kind in [0, 1, 2, 3] {
        let mut s = setup(true);
        let mut o = outcome(Severity::Ne, None, None);
        match kind {
            0 => o.transfer = "w".into(),
            1 => {}
            _ => {}
        }
        supply(
            &mut s,
            match kind {
                2 => 50 * CK + CK / 4,
                3 => 52 * CK,
                _ => 49 * CK,
            },
            if kind == 1 {
                vec![o.clone(), o]
            } else {
                vec![o]
            },
        );
        assert!(s.run_until(SimTime(80 * CK)).is_err());
        assert!(
            !s.drain_observations()
                .iter()
                .any(|o| o.kind == "EccReadOutcomeReceived")
        );
        assert!(
            s.read_memory(address())
                .iter()
                .all(|b| b.known_mask == u32::MAX)
        );
    }
}
#[test]
fn ecc_feature_and_vendor_evidence_validation_do_not_accept_unsupported_modes() {
    let mut c = config();
    c.features.retain(|f| f != "mrs");
    c.mrs = None;
    assert!(c.validate().unwrap_err().contains("MR9"));
    let c = config().validate().unwrap();
    let mut mr = hbm3_model::registers::ModeRegisters::preinitialized(&c);
    mr.write(9, 3, &c).unwrap();
    for v in [4, 8, 16, 32, 64, 128] {
        assert!(mr.write(9, v, &c).is_err());
    }
    let mut o = outcome(Severity::Ne, None, Some(corrected()));
    assert!(o.validate().is_err());
    o.output = None;
    o.source.clear();
    assert!(o.validate().is_err());
    let mut o = outcome(Severity::Cem, None, Some(corrected()));
    o.output.as_mut().unwrap()[0]
        .metadata
        .as_mut()
        .unwrap()
        .known_mask = 4;
    assert!(o.validate().is_err());
}
