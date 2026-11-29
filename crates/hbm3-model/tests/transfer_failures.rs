//! docs/architecture.md digital fault contract, exercised through real scheduling and
//! shared future effects. Synthetic times are independent of the plan compiler.
use hbm3_model::{
    config::{Config, Timing, TransferFailurePolicy, ViolationPolicy},
    contracts::{FactKey, Status},
    data_trust::{UnknownCause, WriteFaultKind},
    decision::{DecisionStatus, Evidence},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::{Beat, BurstAddress},
    response::{Cause, DiagnosticKind, HostAction},
    types::SimTime,
};
use std::collections::BTreeMap;
const CK: u64 = 1_000_000;
fn bank(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: 0,
    }
}
fn address(pc: u8, column: u8) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc,
        sid: 0,
        bank: 0,
        row: 7,
        column,
    }
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    c.timings.get_mut(&Timing::Wr).unwrap().value = 20 * CK;
    c.auto_precharge.as_mut().unwrap().wr_cycles = 20;
    c.timings.get_mut(&Timing::WtrLong).unwrap().value = 4;
    c.timings.get_mut(&Timing::WtrShort).unwrap().value = 4;
    c.transfer_failure_policy = TransferFailurePolicy::InvalidateBeatAndContinue;
    c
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
fn payload(id: &str, index: u8) -> WriteInput {
    WriteInput {
        transfer: id.into(),
        index,
        beat: Beat {
            value: 100 + u32::from(index),
            known_mask: u32::MAX,
            ..Default::default()
        },
        raw: None,
    }
}
fn data(s: &mut Simulator, id: &str, start: u64, omit: Option<u8>) {
    for index in 0..8 {
        if omit == Some(index) {
            continue;
        }
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(start + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![payload(id, index)],
        })
        .unwrap();
    }
}
fn active(c: Config) -> Simulator {
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act0",
        Command::Activate {
            bank: bank(0),
            row: 7,
        },
    );
    issue(
        &mut s,
        72 * CK,
        "act1",
        Command::Activate {
            bank: bank(1),
            row: 7,
        },
    );
    s
}
fn command(s: &Simulator, at: u64, command: Command) -> hbm3_model::decision::CommandDecision {
    s.evaluate(
        SimTime(at),
        &CommandInput {
            id: "query".into(),
            command,
        },
    )
    .unwrap()
    .decision
}

#[test]
fn every_missing_slot_preserves_confirmed_values_and_propagates_scoped_confidence() {
    for violation in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        for missing in 0..8 {
            let mut c = config();
            c.violation_policy = violation;
            let mut s = active(c);
            issue(
                &mut s,
                100 * CK,
                "write",
                Command::WriteAuto {
                    bank: bank(0),
                    column: 0,
                },
            );
            data(&mut s, "write", 104 * CK, Some(missing));
            issue(
                &mut s,
                130 * CK,
                "other_read",
                Command::ReadAuto {
                    bank: bank(1),
                    column: 0,
                },
            );
            s.run_until(SimTime(150 * CK)).unwrap();
            assert!(!s.stopped());
            let p = s
                .inspect()
                .operations
                .into_iter()
                .find(|p| p.id == "write")
                .unwrap();
            let root = p.obligations[missing as usize].failure.as_ref().unwrap();
            assert_eq!(root.kind, WriteFaultKind::Missing);
            assert_eq!(
                root.expected_at,
                SimTime(104 * CK + u64::from(missing) * CK / 4)
            );
            assert_eq!(root.expected_at, root.detected_at);
            let values = s.read_memory(address(0, 0));
            let evidence = s.read_memory_evidence(address(0, 0));
            for index in 0..8usize {
                if index == missing as usize {
                    assert!(matches!(p.obligations[index].status, Status::Failed { .. }));
                    assert_eq!(values[index], Beat::default());
                    assert!(
                        matches!(&evidence[index].unknown[0].cause, UnknownCause::TransferFailure(f) if f == root)
                    );
                } else {
                    assert_eq!(p.obligations[index].status, Status::Confirmed);
                    assert_eq!(values[index], payload("write", index as u8).beat);
                    assert!(evidence[index].unknown.is_empty());
                    if index < missing as usize {
                        assert!(evidence[index].protocol_failures.is_empty());
                    } else {
                        assert_eq!(evidence[index].protocol_failures, vec![root.clone()]);
                    }
                }
            }
            for fact in [
                FactKey::DataEnd,
                FactKey::RowCloseReady,
                FactKey::AutoPrechargeStart,
                FactKey::AutoPrechargeDone,
            ] {
                assert!(matches!(p.fact(fact).status, Status::Failed { .. }));
            }
            assert_eq!(s.bank(bank(0)), BankState::Active { row: 7 });
            assert_eq!(s.bank(bank(1)), BankState::Idle);
            let trace = s.drain_observations();
            assert!(
                !trace
                    .iter()
                    .any(|o| o.id == "write" && o.kind == "AutoPrechargeStarted")
            );
            assert_eq!(
                trace
                    .iter()
                    .filter(|o| o.id == "other_read" && o.kind == "ReadBeatProduced")
                    .count(),
                8
            );
            assert!(
                trace
                    .iter()
                    .filter(|o| o.id == "other_read" && o.kind == "ReadBeatProduced")
                    .all(|o| o
                        .data_evidence
                        .as_ref()
                        .unwrap()
                        .protocol_failures
                        .is_empty())
            );
            let d = command(
                &s,
                160 * CK,
                Command::ReadAuto {
                    bank: bank(0),
                    column: 0,
                },
            );
            assert_eq!(d.status, DecisionStatus::NeedsAction);
            assert!(
                d.data.blockers.iter().any(|b| b.failures.contains(root))
                    || d.blockers
                        .iter()
                        .any(|b| matches!(&b.evidence, Evidence::References(causes)
                    if causes.contains(&Cause::WriteFault(root.clone()))))
            );
            assert_eq!(s.diagnostics()[0].host_action, HostAction::Continue);
            assert_eq!(
                s.diagnostics()[0].kind,
                DiagnosticKind::ExternalObligationFailed
            );
        }
    }
}

#[test]
fn duplicate_slot_does_not_erase_independent_data_or_fail_again_at_its_audit() {
    for reverse in [false, true] {
        let mut c = config();
        c.violation_policy = ViolationPolicy::RejectAndContinue;
        let mut s = active(c);
        issue(
            &mut s,
            100 * CK,
            "write0",
            Command::Write {
                bank: bank(0),
                column: 0,
            },
        );
        issue(
            &mut s,
            101 * CK,
            "write1",
            Command::Write {
                bank: bank(1),
                column: 0,
            },
        );
        let mut batches: BTreeMap<u64, Vec<WriteInput>> = BTreeMap::new();
        for (id, first) in [("write0", 104 * CK), ("write1", 105 * CK)] {
            for index in 0..8 {
                batches
                    .entry(first + u64::from(index) * CK / 4)
                    .or_default()
                    .push(payload(id, index));
            }
        }
        batches.get_mut(&(105 * CK)).unwrap().push(WriteInput {
            beat: Beat {
                value: 999,
                known_mask: u32::MAX,
                ..Default::default()
            },
            ..payload("write0", 4)
        });
        for (at, mut writes) in batches {
            if reverse {
                writes.reverse();
            }
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(at),
                writes,
                commands: if at == 105 * CK {
                    vec![CommandInput {
                        id: "bad_pre".into(),
                        command: Command::Precharge { bank: bank(1) },
                    }]
                } else {
                    vec![]
                },
            })
            .unwrap();
        }
        s.run_until(SimTime(106 * CK)).unwrap();
        let bytes = s.snapshot_bytes("duplicate-fault").unwrap();
        let mut restored = Simulator::from_snapshot_bytes(&bytes, "duplicate-fault").unwrap();
        s.run_until(SimTime(160 * CK)).unwrap();
        while restored.next_event_at().is_some() {
            restored.step().unwrap();
        }
        restored.run_until(SimTime(160 * CK)).unwrap();
        assert_eq!(
            s.snapshot_bytes("duplicate-fault").unwrap(),
            restored.snapshot_bytes("duplicate-fault").unwrap()
        );
        assert_eq!(s.read_memory(address(0, 0))[4], Beat::default());
        for index in 0..8 {
            assert_eq!(
                s.read_memory(address(1, 0))[index],
                payload("write1", index as u8).beat
            );
        }
        assert!(
            s.read_memory_evidence(address(1, 0))
                .iter()
                .all(|e| e.protocol_failures.is_empty())
        );
        let failures: Vec<_> = s
            .diagnostics()
            .iter()
            .filter(|d| d.kind == DiagnosticKind::ExternalObligationFailed)
            .collect();
        assert_eq!(failures.len(), 1);
        assert!(failures[0].causes.iter().any(|c| matches!(c, Cause::WriteFault(f) if f.kind == WriteFaultKind::Duplicate && f.obligation.index == 4)));
        assert!(!s.inspect().operations.iter().any(|p| p.id == "bad_pre"));
    }
}

/// Waiting cannot meet a bound whose write data failed, so a blocked PRE
/// before that bound offers no earliest start (docs/architecture.md, conditional earliest start); the
/// same PRE after a clean WRITE does.
#[test]
fn a_failed_bound_offers_no_earliest_start_before_its_time() {
    for omit in [None, Some(3)] {
        let mut s = active(config());
        issue(
            &mut s,
            100 * CK,
            "write",
            Command::Write {
                bank: bank(0),
                column: 0,
            },
        );
        data(&mut s, "write", 104 * CK, omit);
        s.run_until(SimTime(110 * CK)).unwrap();
        // An open time, still before the tWR bound.
        let d = command(&s, 112 * CK, Command::Precharge { bank: bank(0) });
        if omit.is_none() {
            assert_eq!(d.status, DecisionStatus::BlockedUntil, "{d:#?}");
            assert!(d.conditional_earliest_start.is_some_and(|t| t.0 > 112 * CK));
        } else {
            assert_eq!(d.status, DecisionStatus::NeedsAction, "{d:#?}");
            assert_eq!(d.conditional_earliest_start, None, "{d:#?}");
            assert!(d.data.blockers.iter().all(|b| b.earliest_start.is_none()));
        }
    }
}

#[test]
fn early_invalid_evidence_cannot_be_repaired_by_late_payload_or_waiting() {
    let mut s = active(config());
    issue(
        &mut s,
        100 * CK,
        "write",
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    data(&mut s, "write", 104 * CK, None);
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(103 * CK + CK / 2),
        commands: vec![],
        writes: vec![payload("write", 4)],
    })
    .unwrap();
    s.run_until(SimTime(160 * CK)).unwrap();
    let p = s
        .inspect()
        .operations
        .into_iter()
        .find(|p| p.id == "write")
        .unwrap();
    let f = p.obligations[4].failure.as_ref().unwrap();
    assert_eq!(f.kind, WriteFaultKind::Mistimed);
    assert_eq!(f.detected_at, SimTime(103 * CK + CK / 2));
    assert_eq!(f.expected_at, SimTime(105 * CK));
    assert_eq!(s.read_memory(address(0, 0))[4], Beat::default());
    assert!(s.inspect().transfers.is_empty());
    assert_eq!(
        command(&s, 200 * CK, Command::Precharge { bank: bank(0) }).status,
        DecisionStatus::NeedsAction
    );
    assert_eq!(
        s.diagnostics()
            .iter()
            .filter(|d| d.kind == DiagnosticKind::ExternalObligationFailed)
            .count(),
        1
    );
}

#[test]
fn accepted_future_close_fails_through_prior_write_but_unrelated_beats_continue() {
    let mut s = active(config());
    issue(
        &mut s,
        100 * CK,
        "write",
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    for index in 0..7 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(104 * CK + u64::from(index) * CK / 4),
            commands: if index == 0 {
                vec![CommandInput {
                    id: "wra".into(),
                    command: Command::WriteAuto {
                        bank: bank(0),
                        column: 1,
                    },
                }]
            } else {
                vec![]
            },
            writes: vec![payload("write", index)],
        })
        .unwrap();
    }
    data(&mut s, "wra", 108 * CK, None);
    s.run_until(SimTime(104 * CK + CK / 2)).unwrap();
    let snapshot = s.snapshot_bytes("future-fault").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&snapshot, "future-fault").unwrap();
    s.run_until(SimTime(150 * CK)).unwrap();
    restored.run_until(SimTime(150 * CK)).unwrap();
    assert_eq!(
        s.snapshot_bytes("future-fault").unwrap(),
        restored.snapshot_bytes("future-fault").unwrap()
    );
    let plans = s.inspect().operations;
    let wra = plans.iter().find(|p| p.id == "wra").unwrap();
    assert_eq!(wra.fact(FactKey::DataEnd).status, Status::Confirmed);
    assert!(matches!(
        wra.fact(FactKey::AutoPrechargeStart).status,
        Status::Failed { .. }
    ));
    assert!(matches!(
        wra.fact(FactKey::AutoPrechargeDone).status,
        Status::Failed { .. }
    ));
    assert!(
        s.read_memory_evidence(address(0, 1))
            .iter()
            .all(|e| e.protocol_failures.is_empty())
    );
    assert_eq!(s.bank(bank(0)), BankState::Active { row: 7 });
    let d = command(
        &s,
        170 * CK,
        Command::Write {
            bank: bank(0),
            column: 2,
        },
    );
    assert_eq!(d.status, DecisionStatus::NeedsAction);
    assert!(d.blockers.iter().any(|b| matches!(&b.evidence, Evidence::References(causes) if causes.iter().any(|c| matches!(c, Cause::WriteFault(f) if f.obligation.operation == "write" && f.obligation.index == 7)))));
    let trace = s.drain_observations();
    assert!(
        !trace
            .iter()
            .any(|o| o.id == "wra" && o.kind == "AutoPrechargeStarted")
    );
    assert!(
        trace.iter().any(|o| o.id == "wra"
            && o.kind == "FactEffectSuppressed"
            && o.detail.contains("write"))
    );
}

#[test]
fn overwrite_repairs_value_evidence_without_rewriting_failed_protocol_history() {
    let mut s = active(config());
    issue(
        &mut s,
        100 * CK,
        "broken",
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    data(&mut s, "broken", 104 * CK, Some(3));
    issue(
        &mut s,
        150 * CK,
        "overwrite",
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    data(&mut s, "overwrite", 154 * CK, None);
    s.run_until(SimTime(190 * CK)).unwrap();
    assert!(
        s.read_memory_evidence(address(0, 0))
            .iter()
            .all(|e| e.unknown.is_empty() && e.protocol_failures.is_empty())
    );
    let p = s
        .inspect()
        .operations
        .into_iter()
        .find(|p| p.id == "broken")
        .unwrap();
    assert!(matches!(
        p.fact(FactKey::DataEnd).status,
        Status::Failed { .. }
    ));
    assert_eq!(
        command(
            &s,
            200 * CK,
            Command::Read {
                bank: bank(0),
                column: 0
            }
        )
        .status,
        DecisionStatus::NeedsAction
    );
}

#[test]
fn read_with_ap_carries_value_causes_at_the_bound_row_after_precharge() {
    let mut s = active(config());
    issue(
        &mut s,
        100 * CK,
        "write",
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    for index in 0..8 {
        let mut input = payload("write", index);
        if index == 3 {
            input.beat.known_mask = !0x84;
        }
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(104 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![input],
        })
        .unwrap();
    }
    issue(
        &mut s,
        122 * CK,
        "rda",
        Command::ReadAuto {
            bank: bank(0),
            column: 0,
        },
    );
    s.run_until(SimTime(127 * CK)).unwrap();
    let bytes = s.snapshot_bytes("read-evidence").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "read-evidence").unwrap();
    s.run_until(SimTime(150 * CK)).unwrap();
    restored.run_until(SimTime(150 * CK)).unwrap();
    assert_eq!(
        s.snapshot_bytes("read-evidence").unwrap(),
        restored.snapshot_bytes("read-evidence").unwrap()
    );
    let trace = s.drain_observations();
    assert_eq!(
        trace
            .iter()
            .find(|o| o.id == "rda" && o.kind == "AutoPrechargeStarted")
            .unwrap()
            .at,
        SimTime(126 * CK)
    );
    let read = trace
        .iter()
        .find(|o| o.id == "rda" && o.kind == "ReadBeatProduced" && o.index == Some(3))
        .unwrap();
    assert_eq!(read.beat.unwrap().known_mask, !0x84);
    let evidence = read.data_evidence.as_ref().unwrap();
    assert!(evidence.protocol_failures.is_empty());
    assert_eq!(evidence.unknown[0].mask, 0x84);
    assert!(
        matches!(&evidence.unknown[0].cause, UnknownCause::InputUnknown { obligation: Some(r) } if r.operation == "write" && r.index == 3)
    );
    assert_eq!(
        s.read_memory_evidence(address(0, 1))[0].unknown[0].cause,
        UnknownCause::Uninitialized
    );
}

#[test]
fn unbound_fault_stops_digital_continue_without_inventing_a_local_target() {
    let mut c = config();
    c.violation_policy = ViolationPolicy::RejectAndContinue;
    let mut s = active(c);
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(100 * CK),
        commands: vec![],
        writes: vec![payload("nonexistent", 0)],
    })
    .unwrap();
    assert!(
        s.run_until(SimTime(150 * CK))
            .unwrap_err()
            .contains("no accepted WRITE")
    );
    assert!(s.stopped());
    assert!(s.inspect().operations.is_empty());
    assert_eq!(
        s.read_memory_evidence(address(0, 0))[0].unknown[0].cause,
        UnknownCause::Uninitialized
    );
    assert_eq!(s.diagnostics()[0].host_action, HostAction::Stop);
}

#[test]
fn fatal_fault_is_sticky_when_a_batch_also_contains_nonfatal_terminal_evidence() {
    let mut c = config();
    c.transfer_failure_policy = TransferFailurePolicy::Stop;
    c.violation_policy = ViolationPolicy::RejectAndContinue;
    let mut s = active(c);
    issue(
        &mut s,
        99 * CK,
        "write1",
        Command::Write {
            bank: bank(1),
            column: 0,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "write0",
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    for index in 0..4 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(103 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![payload("write1", index)],
        })
        .unwrap();
    }
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(104 * CK),
        commands: vec![],
        writes: vec![
            payload("write0", 0),
            payload("write0", 0),
            payload("write1", 0),
        ],
    })
    .unwrap();
    assert!(s.run_until(SimTime(150 * CK)).is_err());
    assert!(s.stopped());
    assert!(
        s.diagnostics()
            .iter()
            .all(|d| d.host_action == HostAction::Stop)
    );
    let plans = s.inspect().operations;
    assert!(matches!(
        plans.iter().find(|p| p.id == "write0").unwrap().obligations[0].status,
        Status::Failed { .. }
    ));
    assert_eq!(
        plans.iter().find(|p| p.id == "write1").unwrap().obligations[0].status,
        Status::Confirmed
    );
    assert_eq!(s.read_memory(address(1, 0))[0], payload("write1", 0).beat);
}

#[test]
fn pde_consumes_failed_data_and_recovery_without_affecting_unrelated_pc_reads() {
    let mut c = config();
    let pd: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap();
    c.power_down = pd.power_down;
    c.features.push("power_down".into());
    c.violation_policy = ViolationPolicy::RejectAndContinue;
    let mut s = active(c);
    issue(
        &mut s,
        100 * CK,
        "write",
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    data(&mut s, "write", 104 * CK, Some(3));
    issue(&mut s, 150 * CK, "pde", Command::PowerDownEnter);
    issue(
        &mut s,
        160 * CK,
        "other_read",
        Command::Read {
            bank: bank(1),
            column: 0,
        },
    );
    s.run_until(SimTime(175 * CK)).unwrap();
    assert!(!s.inspect().power_down);
    let d = command(&s, 180 * CK, Command::PowerDownEnter);
    assert_eq!(d.status, DecisionStatus::NeedsAction);
    assert!(d.data.blockers.iter().any(|b| {
        b.producer.fact == FactKey::PowerDownReady
            && b.failures
                .iter()
                .any(|f| f.obligation.operation == "write" && f.obligation.index == 3)
    }));
    let rejection = s
        .diagnostics()
        .iter()
        .find(|d| d.kind == DiagnosticKind::CandidateRejected)
        .unwrap();
    assert!(
        rejection
            .causes
            .iter()
            .any(|c| matches!(c, Cause::WriteFault(f) if f.obligation.index == 3))
    );
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|o| o.id == "other_read" && o.kind == "ReadBeatProduced")
            .count(),
        8
    );
}
