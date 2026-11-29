//! Real Simulator transaction tests. Expected permissions come from Table 33
//! note 4 / Figure 2; close restrictions from Table 33 and Figures 18/44.
use hbm3_model::{
    config::{Config, ViolationPolicy},
    contracts::Status,
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn b(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap()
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
fn active(c: Config) -> Simulator {
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: b(0, 0),
            row: 7,
        },
    );
    s
}

#[test]
fn same_decode_read_and_pre_use_peer_recovery_not_command_order() {
    for write in [false, true] {
        for reverse in [false, true] {
            let mut s = active(config());
            issue(
                &mut s,
                100 * CK,
                if reverse { "z_column" } else { "a_column" },
                if write {
                    Command::Write {
                        bank: b(0, 0),
                        column: 0,
                    }
                } else {
                    Command::Read {
                        bank: b(0, 0),
                        column: 0,
                    }
                },
            );
            // PRE samples exactly when the two-edge column command decodes.
            issue(
                &mut s,
                100 * CK + CK / 2,
                if reverse { "a_pre" } else { "z_pre" },
                Command::Precharge { bank: b(0, 0) },
            );
            let error = s.run_until(SimTime(101 * CK)).unwrap_err();
            assert!(
                error.contains("PRE recovery") && error.contains("Table 33"),
                "{error}"
            );
            assert!(!error.contains("simultaneous commands conflict on same bank"));
            assert_eq!(s.bank(b(0, 0)), BankState::Active { row: 7 });
            assert!(s.inspect().operations.is_empty());
            let trace = s.drain_observations();
            assert_eq!(
                trace
                    .iter()
                    .filter(|o| o.kind == "CommandCommitted")
                    .count(),
                1
            );
            assert!(!trace.iter().any(|o| o.kind == "OperationPlanned"));
        }
    }
}

#[test]
fn same_decode_independent_operations_commute_across_banks_and_pcs() {
    for target in [b(0, 4), b(1, 0)] {
        let mut projections = vec![];
        for reverse in [false, true] {
            let mut s = active(config());
            issue(
                &mut s,
                100 * CK,
                if reverse { "z" } else { "a" },
                Command::Read {
                    bank: b(0, 0),
                    column: 0,
                },
            );
            issue(
                &mut s,
                100 * CK + CK / 2,
                if reverse { "a" } else { "z" },
                Command::Precharge { bank: target },
            );
            s.run_until(SimTime(100 * CK)).unwrap();
            let mut restored = Simulator::from_snapshot_bytes(
                &s.snapshot_bytes("decode-group").unwrap(),
                "decode-group",
            )
            .unwrap();
            s.run_until(SimTime(140 * CK)).unwrap();
            while restored.next_event_at().is_some() {
                restored.step().unwrap();
                restored = Simulator::from_snapshot_bytes(
                    &restored.snapshot_bytes("decode-group").unwrap(),
                    "decode-group",
                )
                .unwrap();
            }
            restored.run_until(SimTime(140 * CK)).unwrap();
            assert_eq!(
                s.snapshot_bytes("decode-group").unwrap(),
                restored.snapshot_bytes("decode-group").unwrap()
            );
            let mut plan = s.inspect().operations.remove(0);
            plan.id.clear();
            let beats: Vec<_> = s
                .drain_observations()
                .into_iter()
                .filter(|o| o.kind == "ReadBeatProduced")
                .map(|o| (o.at, o.index, o.beat))
                .collect();
            assert_eq!(beats.len(), 8);
            projections.push((s.bank(b(0, 0)), s.bank(target), plan, beats));
        }
        assert_eq!(projections[0], projections[1]);
    }
}

#[test]
fn failed_peer_preparation_never_commits_an_earlier_prepared_column() {
    for reverse in [false, true] {
        let mut c = config();
        c.violation_policy = ViolationPolicy::RejectAndContinue;
        let mut s = active(c);
        issue(
            &mut s,
            98 * CK,
            "late_act",
            Command::Activate {
                bank: b(0, 4),
                row: 8,
            },
        );
        issue(
            &mut s,
            100 * CK,
            if reverse { "z" } else { "a" },
            Command::Read {
                bank: b(0, 0),
                column: 0,
            },
        );
        issue(
            &mut s,
            100 * CK + CK / 2,
            if reverse { "a" } else { "z" },
            Command::Precharge { bank: b(0, 4) },
        );
        issue(
            &mut s,
            102 * CK,
            "good_read",
            Command::Read {
                bank: b(0, 0),
                column: 0,
            },
        );
        s.run_until(SimTime(140 * CK)).unwrap();
        assert_eq!(s.inspect().operations.len(), 1);
        assert_eq!(s.inspect().operations[0].id, "good_read");
        assert_eq!(s.bank(b(0, 4)), BankState::Active { row: 8 });
        let trace = s.drain_observations();
        assert!(
            trace
                .iter()
                .any(|o| o.kind == "Violation" && o.detail.contains("Ras"))
        );
        assert_eq!(
            trace
                .iter()
                .filter(|o| o.kind == "ReadBeatProduced")
                .count(),
            8
        );
    }
}

#[test]
fn same_input_read_pre_conflict_is_atomic_before_their_different_decode_times() {
    for preab in [false, true] {
        for reverse in [false, true] {
            let mut s = active(config());
            let mut commands = vec![
                CommandInput {
                    id: if reverse { "z" } else { "a" }.into(),
                    command: Command::ReadAuto {
                        bank: b(0, 0),
                        column: 0,
                    },
                },
                CommandInput {
                    id: if reverse { "a" } else { "z" }.into(),
                    command: if preab {
                        Command::PrechargeAll { pc: 0 }
                    } else {
                        Command::Precharge { bank: b(0, 0) }
                    },
                },
            ];
            if reverse {
                commands.reverse();
            }
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(100 * CK),
                commands,
                writes: vec![],
            })
            .unwrap();
            let error = s.run_until(SimTime(101 * CK)).unwrap_err();
            assert!(error.contains("state prerequisite conflict"), "{error}");
            assert_eq!(s.bank(b(0, 0)), BankState::Active { row: 7 });
            assert!(s.inspect().operations.is_empty());
            assert_eq!(s.inspect().queued_events, 0);
        }
    }
}

#[test]
fn explicit_pre_at_implicit_ap_start_preserves_both_compatible_effects() {
    let mut s = active(config());
    issue(
        &mut s,
        100 * CK,
        "wra",
        Command::WriteAuto {
            bank: b(0, 0),
            column: 0,
        },
    );
    for index in 0..8 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(104 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: "wra".into(),
                index,
                beat: Beat {
                    value: u32::from(index),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
    // Synthetic WR=MR3.WR=10, so AP starts at 100+4+2+10=116.
    issue(
        &mut s,
        116 * CK,
        "pre",
        Command::Precharge { bank: b(0, 0) },
    );
    s.run_until(SimTime(116 * CK)).unwrap();
    assert_eq!(s.bank(b(0, 0)), BankState::Precharging { until: 126 * CK });
    s.run_until(SimTime(126 * CK)).unwrap();
    assert_eq!(s.bank(b(0, 0)), BankState::Idle);
    let trace = s.drain_observations();
    assert_eq!(
        trace
            .iter()
            .filter(|o| o.kind == "AutoPrechargeStarted")
            .count(),
        1
    );
    assert!(
        trace
            .iter()
            .any(|o| o.id == "pre" && o.kind == "CommandCommitted")
    );
}

#[test]
fn refresh_and_columns_retain_permitted_bank_and_pc_parallelism() {
    for target in [b(0, 4), b(1, 0)] {
        for reverse in [false, true] {
            let mut c = config();
            let refresh: Config =
                serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json"))
                    .unwrap();
            c.refresh = refresh.refresh;
            c.features.push("refresh".into());
            let mut s = active(c);
            let mut commands = vec![
                CommandInput {
                    id: "read".into(),
                    command: Command::Read {
                        bank: b(0, 0),
                        column: 0,
                    },
                },
                CommandInput {
                    id: "refresh".into(),
                    command: Command::RefreshBank { bank: target },
                },
            ];
            if reverse {
                commands.reverse();
            }
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(100 * CK),
                commands,
                writes: vec![],
            })
            .unwrap();
            s.run_until(SimTime(150 * CK)).unwrap();
            assert_eq!(
                s.drain_observations()
                    .iter()
                    .filter(|o| o.kind == "ReadBeatProduced")
                    .count(),
                8
            );
        }
    }
}

#[test]
fn state_requirements_use_activation_reference_not_first_encoding_edge() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        90 * CK + CK / 2,
        "pre",
        Command::Precharge { bank: b(0, 0) },
    );
    // At T=100 PRE is still recovering; at ACT's actual reference T=101 it is idle.
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(100 * CK),
        commands: vec![
            CommandInput {
                id: "act".into(),
                command: Command::Activate {
                    bank: b(0, 0),
                    row: 7,
                },
            },
            CommandInput {
                id: "cnop".into(),
                command: Command::ColumnNop,
            },
        ],
        writes: vec![],
    })
    .unwrap();
    s.run_until(SimTime(101 * CK)).unwrap();
    assert_eq!(s.bank(b(0, 0)), BankState::Active { row: 7 });
}

#[test]
fn rejected_new_commands_preserve_evidence_for_an_already_accepted_write() {
    // docs/architecture.md: data is evidence for an earlier accepted operation,
    // not a proposed effect of the unrelated new command. A host stop may
    // leave its deadline pending; it must not erase already received evidence.
    for policy in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        for input_conflict in [false, true] {
            for coincident in [0, 4] {
                let mut c = config();
                c.violation_policy = policy;
                let mut s = active(c);
                issue(
                    &mut s,
                    100 * CK,
                    "write",
                    Command::Write {
                        bank: b(0, 0),
                        column: 0,
                    },
                );
                let beats: Vec<_> = (0..8)
                    .map(|i| Beat {
                        value: 0x100 + i,
                        known_mask: u32::MAX,
                        ..Default::default()
                    })
                    .collect();
                for index in 0..8 {
                    let commands = if index != coincident {
                        vec![]
                    } else if input_conflict {
                        vec![
                            CommandInput {
                                id: "bad_a".into(),
                                command: Command::RowNop,
                            },
                            CommandInput {
                                id: "bad_b".into(),
                                command: Command::RowNop,
                            },
                        ]
                    } else {
                        vec![CommandInput {
                            id: "bad_pre".into(),
                            command: Command::Precharge { bank: b(0, 0) },
                        }]
                    };
                    s.enqueue_batch(InputBatch {
                        ecc_reads: vec![],
                        ecs_cycles: vec![],
                        parities: vec![],
                        at: SimTime(104 * CK + u64::from(index) * CK / 4),
                        commands,
                        writes: vec![WriteInput {
                            transfer: "write".into(),
                            index,
                            beat: beats[index as usize],
                            raw: None,
                        }],
                    })
                    .unwrap();
                }
                issue(
                    &mut s,
                    130 * CK,
                    "readback",
                    Command::Read {
                        bank: b(0, 0),
                        column: 0,
                    },
                );
                let boundary = 104 * CK + u64::from(coincident) * CK / 4;
                s.run_until(SimTime(boundary - 1)).unwrap();
                let mut restored = Simulator::from_snapshot_bytes(
                    &s.snapshot_bytes("data-isolation").unwrap(),
                    "data-isolation",
                )
                .unwrap();
                let result = s.run_until(SimTime(boundary));
                assert_eq!(result, restored.run_until(SimTime(boundary)));
                if policy == ViolationPolicy::StrictStop {
                    let error = result.unwrap_err();
                    assert!(
                        if input_conflict {
                            error.contains("command slot conflict")
                        } else {
                            error.contains("PRE recovery")
                        },
                        "{error}"
                    );
                    let plan = s.inspect().operations.remove(0);
                    let obligation = &plan.obligations[coincident as usize];
                    assert_eq!(obligation.supplied, Some(beats[coincident as usize]));
                    assert_eq!(obligation.status, Status::Planned);
                    assert!(
                        plan.obligations[..coincident as usize]
                            .iter()
                            .all(|o| o.status == Status::Confirmed)
                    );
                    assert_eq!(
                        &s.read_memory(plan.address)[..coincident as usize],
                        &beats[..coincident as usize]
                    );
                    assert!(s.stopped());
                } else {
                    result.unwrap();
                    s.run_until(SimTime(145 * CK)).unwrap();
                    restored.run_until(SimTime(145 * CK)).unwrap();
                    let plan = s
                        .inspect()
                        .operations
                        .into_iter()
                        .find(|p| p.id == "write")
                        .unwrap();
                    assert!(
                        plan.obligations
                            .iter()
                            .all(|o| o.status == Status::Confirmed)
                    );
                    assert_eq!(s.read_memory(plan.address).as_slice(), beats);
                    let mut trace_copy = s.clone();
                    let trace = trace_copy.drain_observations();
                    let readback: Vec<_> = trace
                        .iter()
                        .filter(|o| o.kind == "ReadBeatProduced")
                        .map(|o| o.beat.unwrap())
                        .collect();
                    assert_eq!(readback, beats);
                    assert!(!trace.iter().any(|o| o.kind == "ObligationFailed"));
                    assert_eq!(trace.iter().filter(|o| o.kind == "Violation").count(), 1);
                    assert!(
                        !trace
                            .iter()
                            .any(|o| o.id.starts_with("bad_") && o.kind == "CommandCommitted")
                    );
                }
                assert_eq!(
                    s.snapshot_bytes("data-isolation").unwrap(),
                    restored.snapshot_bytes("data-isolation").unwrap()
                );
            }
        }
    }
}

#[test]
fn invalid_data_evidence_is_prevalidated_without_selecting_a_partial_payload() {
    // The data-input transaction itself is still atomic. In particular moving
    // it outside candidate rollback must not let the first duplicate win.
    for unknown_transfer in [false, true] {
        for reverse in [false, true] {
            let mut s = active(config());
            issue(
                &mut s,
                100 * CK,
                "write",
                Command::Write {
                    bank: b(0, 0),
                    column: 0,
                },
            );
            let mut writes = vec![
                WriteInput {
                    transfer: "write".into(),
                    index: 0,
                    beat: Beat {
                        value: 1,
                        known_mask: u32::MAX,
                        ..Default::default()
                    },
                    raw: None,
                },
                WriteInput {
                    transfer: if unknown_transfer { "unknown" } else { "write" }.into(),
                    index: 0,
                    beat: Beat {
                        value: 2,
                        known_mask: u32::MAX,
                        ..Default::default()
                    },
                    raw: None,
                },
            ];
            if reverse {
                writes.reverse();
            }
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(104 * CK),
                commands: vec![CommandInput {
                    id: "pre_other_bank".into(),
                    command: Command::Precharge { bank: b(1, 0) },
                }],
                writes,
            })
            .unwrap();
            let error = s.run_until(SimTime(104 * CK)).unwrap_err();
            assert!(
                if unknown_transfer {
                    error.contains("no accepted WRITE")
                } else {
                    error.contains("duplicate write beat")
                },
                "{error}"
            );
            let plan = s.inspect().operations.remove(0);
            assert!(plan.obligations.iter().all(|o| o.supplied.is_none()));
            if unknown_transfer {
                assert!(plan.obligations.iter().all(|o| o.status == Status::Planned));
            } else {
                assert!(matches!(plan.obligations[0].status, Status::Failed { .. }));
                assert_eq!(
                    plan.obligations[0].failure.as_ref().unwrap().kind,
                    hbm3_model::data_trust::WriteFaultKind::Duplicate
                );
                assert!(
                    plan.obligations[1..]
                        .iter()
                        .all(|o| o.status == Status::Planned)
                );
            }
            assert_eq!(s.read_memory(plan.address), [Beat::default(); 8]);
            assert_eq!(s.bank(b(1, 0)), BankState::Idle);
            assert!(
                !s.drain_observations()
                    .iter()
                    .any(|o| o.kind == "WriteBeatCommitted"
                        || (o.id == "pre_other_bank" && o.kind == "CommandCommitted"))
            );
        }
    }
}
