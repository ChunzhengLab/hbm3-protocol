//! Table 21/43, §6.2.1/6.9.2: metadata is user data, not vendor check bits.
use hbm3_model::{
    config::Config,
    contracts::ParameterOrigin,
    data_trust::UnknownCause,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::PortEvent,
    memory::{Beat, BurstAddress, Metadata},
    pins::Logic,
    response::{DeviceConsequence, ReportPolicy},
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json")).unwrap();
    c.features.push("metadata".into());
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
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
    })
    .unwrap();
}
fn mrs(s: &mut Simulator, ck: u64, value: u8) {
    command(
        s,
        ck,
        &format!("md{ck}"),
        Command::ModeRegisterSet { address: 9, value },
    );
}
fn activate(s: &mut Simulator, ck: u64) {
    command(
        s,
        ck,
        &format!("act{ck}"),
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
}
fn write(s: &mut Simulator, ck: u64, id: &str, automatic: bool, unknown: Option<u8>) {
    command(
        s,
        ck,
        id,
        if automatic {
            Command::WriteAuto {
                bank: bank(),
                column: 3,
            }
        } else {
            Command::Write {
                bank: bank(),
                column: 3,
            }
        },
    );
    for index in 0..8 {
        s.enqueue_batch(InputBatch {
            at: SimTime((ck + 4) * CK + u64::from(index) * CK / 4),
            commands: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
                index,
                beat: Beat {
                    value: 100 + u32::from(index),
                    known_mask: u32::MAX,
                    metadata: Some(Metadata {
                        value: index % 4,
                        known_mask: if unknown == Some(index) { 0 } else { 3 },
                    }),
                },
                raw: None,
            }],
        })
        .unwrap();
    }
}
fn setup(unknown: Option<u8>) -> Simulator {
    let mut s = Simulator::new(config().validate().unwrap());
    mrs(&mut s, 0, 1);
    activate(&mut s, 12);
    write(&mut s, 24, "w", false, unknown);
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
#[test]
fn logical_metadata_roundtrip_uses_native_mr9_snapshot_and_read_does_not_rewrite_array() {
    let mut s = setup(None);
    s.run_until(SimTime(28 * CK + CK / 2)).unwrap();
    let bytes = s.snapshot_bytes("metadata-half-write").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "metadata-half-write").unwrap();
    s.run_until(SimTime(80 * CK)).unwrap();
    restored.run_until(SimTime(80 * CK)).unwrap();
    assert_eq!(s.inspect().operations, restored.inspect().operations);
    let observations = s.drain_observations();
    let reads: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 8);
    for (i, r) in reads.iter().enumerate() {
        assert_eq!(
            r.beat.unwrap().metadata,
            Some(Metadata {
                value: i as u8 % 4,
                known_mask: 3
            })
        );
        assert_eq!(r.beat.unwrap(), s.read_memory(address())[i]);
    }
    let state = s.inspect();
    let md = state.operations[0]
        .mode
        .parameters
        .iter()
        .find(|p| p.name == "MD")
        .unwrap();
    assert_eq!(md.value, 1);
    assert!(matches!(
        &md.origin,
        ParameterOrigin::ModeRegister {
            address: 9,
            encoded: 1,
            programming: Some(_),
            ..
        }
    ));
}
#[test]
fn writes_with_md_disabled_invalidate_metadata_guarantee_and_later_reads_are_unknown() {
    let mut s = Simulator::new(config().validate().unwrap());
    mrs(&mut s, 0, 1);
    activate(&mut s, 12);
    write(&mut s, 24, "known", true, None);
    mrs(&mut s, 52, 0);
    activate(&mut s, 64);
    write(&mut s, 76, "ignored", true, None);
    mrs(&mut s, 104, 1);
    activate(&mut s, 116);
    command(
        &mut s,
        128,
        "r",
        Command::ReadAuto {
            bank: bank(),
            column: 3,
        },
    );
    s.run_until(SimTime(160 * CK)).unwrap();
    assert!(
        s.read_memory(address())
            .iter()
            .all(|b| b.metadata.is_none() && b.known_mask == u32::MAX)
    );
    let reads: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 8);
    assert!(
        reads
            .iter()
            .all(|r| r.beat.unwrap().metadata == Some(Metadata::default()))
    );
    assert!(reads.iter().all(|r| {
        r.data_evidence
            .as_ref()
            .unwrap()
            .metadata_unknown
            .iter()
            .any(|u| u.mask == 3 && u.cause == UnknownCause::MetadataDisabled)
    }));
}
#[test]
fn disabling_metadata_read_interface_does_not_destroy_stored_bits() {
    let mut s = Simulator::new(config().validate().unwrap());
    mrs(&mut s, 0, 1);
    activate(&mut s, 12);
    write(&mut s, 24, "w", true, None);
    mrs(&mut s, 52, 0);
    activate(&mut s, 64);
    command(
        &mut s,
        76,
        "off",
        Command::ReadAuto {
            bank: bank(),
            column: 3,
        },
    );
    mrs(&mut s, 96, 1);
    activate(&mut s, 108);
    command(
        &mut s,
        120,
        "on",
        Command::ReadAuto {
            bank: bank(),
            column: 3,
        },
    );
    s.run_until(SimTime(150 * CK)).unwrap();
    let observations = s.drain_observations();
    let off: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced" && o.id == "off")
        .collect();
    let on: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced" && o.id == "on")
        .collect();
    assert_eq!(off.len(), 8);
    assert_eq!(on.len(), 8);
    assert!(off.iter().all(|o| o.beat.unwrap().metadata.is_none()));
    for (i, o) in on.iter().enumerate() {
        assert_eq!(
            o.beat.unwrap().metadata,
            Some(Metadata {
                value: i as u8 % 4,
                known_mask: 3
            })
        );
    }
}
#[test]
fn unknown_metadata_is_nonrejecting_and_pause_snapshot_preserves_known_dq() {
    let mut s = setup(Some(2));
    s.set_report_policy(ReportPolicy::Pause);
    assert!(
        s.run_until(SimTime(80 * CK))
            .unwrap_err()
            .contains("paused")
    );
    assert!(s.inspect().paused_after_report.is_some());
    assert_eq!(s.read_memory(address())[2].known_mask, u32::MAX);
    assert!(s.diagnostics().iter().any(|d| matches!(
        d.consequence,
        DeviceConsequence::MetadataCommitted {
            unknown_mask: 3,
            ..
        }
    )));
    let bytes = s.snapshot_bytes("unknown-metadata").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "unknown-metadata").unwrap();
    for core in [&mut s, &mut restored] {
        core.resume_after_report().unwrap();
        core.set_report_policy(ReportPolicy::Continue);
        core.run_until(SimTime(80 * CK)).unwrap();
    }
    assert_eq!(s.inspect().operations, restored.inspect().operations);
    assert!(
        s.read_memory(address())
            .iter()
            .all(|b| b.known_mask == u32::MAX)
    );
    assert!(
        s.read_memory_evidence(address())[2]
            .metadata_unknown
            .iter()
            .any(|u| matches!(u.cause, UnknownCause::InputUnknown { .. }))
    );
}
#[test]
fn mbist_destructive_scope_includes_metadata_and_preserves_cancellation_history() {
    let mut c = config();
    c.features.push("mbist".into());
    let mut s = Simulator::new(c.validate().unwrap());
    mrs(&mut s, 0, 1);
    activate(&mut s, 12);
    write(&mut s, 24, "w", true, None);
    s.run_until(SimTime(52 * CK)).unwrap();
    assert!(
        s.read_memory(address())
            .iter()
            .all(|b| b.metadata.is_some_and(|m| m.known_mask == 3))
    );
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
            at: SimTime(60 * CK + i as u64),
            commands: vec![CommandInput {
                id: format!("mbist{i}"),
                command: Command::TestPort { event },
            }],
            writes: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
        })
        .unwrap();
    }
    s.run_until(SimTime(61 * CK)).unwrap();
    assert!(
        s.read_memory(address())
            .iter()
            .all(|b| b.metadata.is_none() && b.known_mask == 0)
    );
    assert!(
        s.read_memory_evidence(address())[0]
            .unknown
            .iter()
            .any(|u| matches!(u.cause, UnknownCause::Mbist { .. }))
    );
    assert!(s.inspect().operations.iter().all(|p| {
        p.obligations
            .iter()
            .all(|o| o.status == hbm3_model::contracts::Status::Confirmed)
    }));
}
#[test]
fn metadata_configuration_and_two_bit_representation_fail_explicitly() {
    let mut c = config();
    c.mrs = None;
    c.features.retain(|f| f != "mrs");
    assert!(c.validate().unwrap_err().contains("MR9"));
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json")).unwrap();
    let c = c.validate().unwrap();
    let mut registers = hbm3_model::registers::ModeRegisters::preinitialized(&c);
    assert!(
        registers
            .write(9, 1, &c)
            .unwrap_err()
            .contains("unsupported")
    );
    let mut s = Simulator::new(config().validate().unwrap());
    mrs(&mut s, 0, 1);
    activate(&mut s, 12);
    command(
        &mut s,
        24,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    s.enqueue_batch(InputBatch {
        at: SimTime(28 * CK),
        commands: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        writes: vec![WriteInput {
            transfer: "w".into(),
            index: 0,
            beat: Beat {
                value: 0,
                known_mask: u32::MAX,
                metadata: Some(Metadata {
                    value: 4,
                    known_mask: 3,
                }),
            },
            raw: None,
        }],
    })
    .unwrap();
    assert!(
        s.run_until(SimTime(30 * CK))
            .unwrap_err()
            .contains("two bits")
    );
    assert_eq!(s.read_memory(address())[0].known_mask, 0);
}
