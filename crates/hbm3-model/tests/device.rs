use hbm3_model::{
    config::Config,
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::{Beat, BurstAddress},
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn sim() -> Simulator {
    Simulator::new(
        serde_json::from_str::<Config>(include_str!("../../../profiles/synthetic.json"))
            .unwrap()
            .validate()
            .unwrap(),
    )
}
fn bank(pc: u8, b: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: b,
    }
}
fn command(s: &mut Simulator, t: u64, id: &str, c: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(t),
        commands: vec![CommandInput {
            id: id.into(),
            command: c,
        }],
        writes: vec![],
    })
    .unwrap();
}
fn writes(s: &mut Simulator, t: u64, id: &str) {
    for i in 0..8 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(t + u64::from(i) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
                index: i,
                beat: Beat {
                    value: u32::from(i) + 100,
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
}
#[test]
fn full_write_read_precharge_and_snapshot() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    command(
        &mut s,
        12 * CK,
        "write",
        Command::Write {
            bank: bank(0, 0),
            column: 3,
        },
    );
    writes(&mut s, 16 * CK, "write");
    command(
        &mut s,
        30 * CK,
        "read",
        Command::Read {
            bank: bank(0, 0),
            column: 3,
        },
    );
    command(
        &mut s,
        40 * CK,
        "pre",
        Command::Precharge { bank: bank(0, 0) },
    );
    s.run_until(SimTime(15 * CK)).unwrap();
    let mut restored = s.snapshot();
    s.run_until(SimTime(50 * CK)).unwrap();
    restored.run_until(SimTime(50 * CK)).unwrap();
    let log = s.drain_observations();
    assert_eq!(log, restored.drain_observations());
    let beats: Vec<_> = log
        .iter()
        .filter(|e| e.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(beats.len(), 8);
    for (i, e) in beats.iter().enumerate() {
        assert_eq!(e.at.0, 36 * CK + i as u64 * CK / 4);
        assert_eq!(e.beat.unwrap().value, 100 + i as u32);
    }
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
    assert_eq!(
        s.read_memory(BurstAddress {
            channel: 0,
            pc: 1,
            sid: 0,
            bank: 0,
            row: 7,
            column: 3
        }),
        [Beat::default(); 8]
    );
}
#[test]
fn activation_not_early_and_timing_violation_before_commit() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    s.run_until(SimTime(CK / 2)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
    s.run_until(SimTime(CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 7 });
    command(
        &mut s,
        2 * CK,
        "read",
        Command::Read {
            bank: bank(0, 0),
            column: 0,
        },
    );
    assert!(
        s.run_until(SimTime(3 * CK))
            .unwrap_err()
            .contains("RcdRead")
    );
    assert!(s.stopped());
    assert!(
        !s.drain_observations()
            .iter()
            .any(|e| e.kind == "ReadBeatProduced")
    );
}
#[test]
fn missing_write_beat_stops_and_preserves_unwritten_unknown() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        12 * CK,
        "w",
        Command::Write {
            bank: bank(0, 0),
            column: 0,
        },
    );
    assert!(
        s.run_until(SimTime(20 * CK))
            .unwrap_err()
            .contains("missing BL8")
    );
    assert_eq!(
        s.read_memory(BurstAddress {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            row: 0,
            column: 0
        }),
        [Beat::default(); 8]
    );
}
#[test]
fn pseudochannels_can_overlap_read_data() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "a0",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        2 * CK,
        "a1",
        Command::Activate {
            bank: bank(1, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        14 * CK,
        "r0",
        Command::Read {
            bank: bank(0, 0),
            column: 0,
        },
    );
    command(
        &mut s,
        15 * CK,
        "r1",
        Command::Read {
            bank: bank(1, 0),
            column: 0,
        },
    );
    s.run_until(SimTime(24 * CK)).unwrap();
    let log = s.drain_observations();
    assert_eq!(
        log.iter().filter(|e| e.kind == "ReadBeatProduced").count(),
        16
    );
}
#[test]
fn repeated_precharge_replaces_completion() {
    let mut s = sim();
    command(&mut s, 0, "p0", Command::Precharge { bank: bank(0, 0) });
    command(
        &mut s,
        2 * CK,
        "p1",
        Command::Precharge { bank: bank(0, 0) },
    );
    s.run_until(SimTime(10 * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Precharging { until: 12 * CK }
    );
    s.run_until(SimTime(12 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
}
#[test]
fn bus_conflict_rejects_whole_input_batch() {
    let mut s = sim();
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(0),
        commands: vec![
            CommandInput {
                id: "a".into(),
                command: Command::Activate {
                    bank: bank(0, 0),
                    row: 0,
                },
            },
            CommandInput {
                id: "b".into(),
                command: Command::Activate {
                    bank: bank(1, 0),
                    row: 0,
                },
            },
        ],
        writes: vec![],
    })
    .unwrap();
    assert!(
        s.run_until(SimTime(2 * CK))
            .unwrap_err()
            .contains("slot conflict")
    );
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
    assert_eq!(s.bank(bank(1, 0)), BankState::Idle);
}
#[test]
fn simultaneous_row_column_conflict_is_atomic() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(30 * CK),
        commands: vec![
            CommandInput {
                id: "pre".into(),
                command: Command::Precharge { bank: bank(0, 0) },
            },
            CommandInput {
                id: "read".into(),
                command: Command::Read {
                    bank: bank(0, 0),
                    column: 0,
                },
            },
        ],
        writes: vec![],
    })
    .unwrap();
    assert!(s.run_until(SimTime(40 * CK)).is_err());
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 0 });
}
#[test]
fn act_padding_pre_other_bank_is_allowed() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        CK + CK / 2,
        "pre",
        Command::Precharge { bank: bank(0, 1) },
    );
    s.run_until(SimTime(12 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 0 });
    assert_eq!(s.bank(bank(0, 1)), BankState::Idle);
}
fn ap_sim() -> Simulator {
    let mut c =
        serde_json::from_str::<Config>(include_str!("../../../profiles/synthetic.json")).unwrap();
    c.features = vec!["auto_precharge".into()];
    c.auto_precharge = Some(hbm3_model::config::AutoPrechargeConfig {
        ras_cycles: 20,
        rtp_cycles: 4,
        wr_cycles: 10,
    });
    Simulator::new(c.validate().unwrap())
}
#[test]
fn read_ap_waits_for_ras_and_rp_but_data_completes() {
    let mut s = ap_sim();
    command(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        12 * CK,
        "r",
        Command::ReadAuto {
            bank: bank(0, 0),
            column: 0,
        },
    );
    s.run_until(SimTime(20 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 0 });
    s.run_until(SimTime(21 * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Precharging { until: 31 * CK }
    );
    s.run_until(SimTime(31 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
    command(
        &mut s,
        32 * CK,
        "a2",
        Command::Activate {
            bank: bank(0, 0),
            row: 1,
        },
    );
    s.run_until(SimTime(33 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 1 });
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|e| e.kind == "ReadBeatProduced")
            .count(),
        8
    );
}
#[test]
fn write_ap_uses_wl_plus_two_plus_wr() {
    let mut s = ap_sim();
    command(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        12 * CK,
        "w",
        Command::WriteAuto {
            bank: bank(0, 0),
            column: 0,
        },
    );
    writes(&mut s, 16 * CK, "w");
    s.run_until(SimTime(28 * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Precharging { until: 38 * CK }
    );
    s.run_until(SimTime(38 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
}
#[test]
fn precharge_all_checks_each_bank_and_is_pc_scoped() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "a0",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        2 * CK,
        "a1",
        Command::Activate {
            bank: bank(1, 0),
            row: 0,
        },
    );
    command(&mut s, 30 * CK, "p", Command::PrechargeAll { pc: 0 });
    s.run_until(SimTime(40 * CK)).unwrap();
    for b in 0..16 {
        assert_eq!(s.bank(bank(0, b)), BankState::Idle);
    }
    assert_eq!(s.bank(bank(1, 0)), BankState::Active { row: 0 });
}
#[test]
fn precharge_all_cannot_bypass_any_bank_timing() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(0, 7),
            row: 0,
        },
    );
    command(&mut s, 10 * CK, "p", Command::PrechargeAll { pc: 0 });
    assert!(s.run_until(SimTime(30 * CK)).unwrap_err().contains("Ras"));
    assert_eq!(s.bank(bank(0, 7)), BankState::Active { row: 0 });
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
}
#[test]
fn ap_rejects_new_same_bank_column_command() {
    let mut s = ap_sim();
    command(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        12 * CK,
        "r",
        Command::ReadAuto {
            bank: bank(0, 0),
            column: 0,
        },
    );
    command(
        &mut s,
        16 * CK,
        "r2",
        Command::Read {
            bank: bank(0, 0),
            column: 1,
        },
    );
    assert!(
        s.run_until(SimTime(20 * CK))
            .unwrap_err()
            .contains("auto precharge")
    );
}
#[test]
fn explicit_pre_can_overlap_ap_and_latest_completion_wins() {
    let mut s = ap_sim();
    command(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(
        &mut s,
        12 * CK,
        "r",
        Command::ReadAuto {
            bank: bank(0, 0),
            column: 0,
        },
    );
    command(
        &mut s,
        24 * CK,
        "p",
        Command::Precharge { bank: bank(0, 0) },
    );
    s.run_until(SimTime(31 * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Precharging { until: 34 * CK }
    );
    s.run_until(SimTime(34 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
}
#[test]
fn precharge_all_same_pc_act_padding_is_rejected() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    command(&mut s, CK + CK / 2, "p", Command::PrechargeAll { pc: 0 });
    assert!(
        s.run_until(SimTime(2 * CK))
            .unwrap_err()
            .contains("Table 32")
    );
}
#[test]
fn precharge_all_and_same_pc_column_batch_is_atomic() {
    let mut s = sim();
    command(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(30 * CK),
        commands: vec![
            CommandInput {
                id: "p".into(),
                command: Command::PrechargeAll { pc: 0 },
            },
            CommandInput {
                id: "r".into(),
                command: Command::Read {
                    bank: bank(0, 0),
                    column: 0,
                },
            },
        ],
        writes: vec![],
    })
    .unwrap();
    assert!(s.run_until(SimTime(31 * CK)).is_err());
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 0 });
}
