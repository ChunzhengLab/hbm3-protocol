//! docs/architecture.md and A7's typed report interface. Unknown data is a logical
//! model report, not an implementation or conformance test of CA parity/AERR.
use hbm3_model::{
    config::{Config, ViolationPolicy},
    contracts::{FactKey, Status},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
    response::{
        Cause, DIAGNOSTIC_SCHEMA, DeviceConsequence, DiagnosticKind, HostAction, ReportPolicy,
    },
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: 0,
    }
}
fn config(policy: ViolationPolicy) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    c.violation_policy = policy;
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
fn setup(policy: ViolationPolicy, unknown: Option<u8>, missing: Option<u8>) -> Simulator {
    let mut s = Simulator::new(config(policy).validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(0),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "write",
        Command::WriteAuto {
            bank: bank(0),
            column: 0,
        },
    );
    for index in 0..8 {
        if Some(index) == missing {
            continue;
        }
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(104 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: "write".into(),
                index,
                beat: Beat {
                    value: 0x1234 + u32::from(index),
                    known_mask: if Some(index) == unknown {
                        !0x84
                    } else {
                        u32::MAX
                    },
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
    s
}

#[test]
fn report_executes_data_and_preserves_future_ap_independently_of_host_policy() {
    for violation_policy in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        let mut projections = vec![];
        for report_policy in [ReportPolicy::Continue, ReportPolicy::Pause] {
            let mut s = setup(violation_policy, Some(3), None);
            s.set_report_policy(report_policy);
            let boundary = 104 * CK + 3 * CK / 4;
            let result = s.run_until(SimTime(boundary));
            let d = &s.diagnostics()[0];
            assert_eq!(d.schema, DIAGNOSTIC_SCHEMA);
            assert_eq!(d.kind, DiagnosticKind::DataUncertainty);
            assert_eq!(d.at, SimTime(boundary));
            assert_eq!(
                d.host_action,
                if report_policy == ReportPolicy::Pause {
                    HostAction::Pause
                } else {
                    HostAction::Continue
                }
            );
            let DeviceConsequence::DataCommitted {
                obligation,
                unknown,
            } = &d.consequence
            else {
                panic!("report must retain the committed effect: {d:?}");
            };
            assert_eq!(
                (obligation.operation.as_str(), obligation.index),
                ("write", 3)
            );
            assert_eq!(
                (
                    unknown.address.pc,
                    unknown.address.row,
                    unknown.index,
                    unknown.mask
                ),
                (0, 7, 3, 0x84)
            );
            assert!(
                d.causes
                    .iter()
                    .any(|c| matches!(c, Cause::Obligation(r) if r == obligation))
            );
            assert!(d.rules.iter().any(|r| {
                r.source
                    .contains("separate value certainty, input evidence")
            }));
            assert!(!s.stopped());
            let plan = s.inspect().operations.remove(0);
            assert!(
                plan.obligations[..=3]
                    .iter()
                    .all(|o| o.status == Status::Confirmed)
            );
            assert!(
                plan.obligations[4..]
                    .iter()
                    .all(|o| o.status == Status::Planned)
            );
            assert_eq!(
                s.read_memory(plan.address)[3],
                Beat {
                    value: 0x1237 & !0x84,
                    known_mask: !0x84,
                    ..Default::default()
                }
            );
            assert_eq!(
                plan.fact(FactKey::AutoPrechargeStart).status,
                Status::Planned
            );
            assert!(s.inspect().queued_events > 0);
            if report_policy == ReportPolicy::Pause {
                assert!(result.unwrap_err().contains("paused"));
                assert_eq!(s.inspect().paused_after_report, Some(0));
                let paused = s.snapshot_bytes("report-pause").unwrap();
                assert!(
                    s.run_until(SimTime(140 * CK))
                        .unwrap_err()
                        .contains("paused")
                );
                assert!(s.step().unwrap_err().contains("paused"));
                assert_eq!(paused, s.snapshot_bytes("report-pause").unwrap());
                let mut restored = Simulator::from_snapshot_bytes(&paused, "report-pause").unwrap();
                s.resume_after_report().unwrap();
                restored.resume_after_report().unwrap();
                s.run_until(SimTime(140 * CK)).unwrap();
                while restored.next_event_at().is_some() {
                    restored.step().unwrap();
                }
                restored.run_until(SimTime(140 * CK)).unwrap();
                assert_eq!(
                    s.snapshot_bytes("report-pause").unwrap(),
                    restored.snapshot_bytes("report-pause").unwrap()
                );
            } else {
                result.unwrap();
                assert_eq!(s.inspect().paused_after_report, None);
                s.run_until(SimTime(140 * CK)).unwrap();
            }
            assert_eq!(s.bank(bank(0)), BankState::Idle);
            assert_eq!(
                s.inspect().operations[0]
                    .fact(FactKey::AutoPrechargeStart)
                    .at,
                SimTime(116 * CK)
            );
            assert!(
                s.inspect().operations[0]
                    .facts
                    .values()
                    .all(|f| f.status == Status::Confirmed)
            );
            let trace = s.drain_observations();
            assert!(
                !trace
                    .iter()
                    .any(|o| o.kind == "Violation" || o.kind == "ObligationFailed")
            );
            assert_eq!(
                trace
                    .iter()
                    .filter(|o| o.kind == "WriteBeatCommitted")
                    .count(),
                8
            );
            assert_eq!(
                trace
                    .iter()
                    .filter(|o| o.kind == "AutoPrechargeStarted")
                    .count(),
                1
            );
            let serialized = trace.iter().find(|o| o.kind == "Diagnostic").unwrap();
            assert_eq!(
                serde_json::from_str::<hbm3_model::response::Diagnostic>(&serialized.detail)
                    .unwrap(),
                s.diagnostics()[0]
            );
            projections.push(
                trace
                    .into_iter()
                    .filter(|o| o.kind != "Diagnostic")
                    .collect::<Vec<_>>(),
            );
        }
        assert_eq!(projections[0], projections[1]);
    }
}

#[test]
fn fully_known_write_has_no_report_or_host_pause() {
    let mut s = setup(ViolationPolicy::StrictStop, None, None);
    s.set_report_policy(ReportPolicy::Pause);
    s.run_until(SimTime(140 * CK)).unwrap();
    assert!(s.diagnostics().is_empty());
    assert_eq!(s.inspect().paused_after_report, None);
    assert!(s.resume_after_report().is_err());
    assert_eq!(s.bank(bank(0)), BankState::Idle);
}

#[test]
fn report_pause_retains_other_pc_evidence_and_same_time_deadline() {
    use std::collections::BTreeMap;
    let mut s = Simulator::new(config(ViolationPolicy::StrictStop).validate().unwrap());
    s.set_report_policy(ReportPolicy::Pause);
    let mut inputs = BTreeMap::<u64, Vec<WriteInput>>::new();
    for pc in 0..2 {
        issue(
            &mut s,
            (70 + u64::from(pc) * 2) * CK,
            &format!("act{pc}"),
            Command::Activate {
                bank: bank(pc),
                row: 7,
            },
        );
        issue(
            &mut s,
            (100 + u64::from(pc)) * CK,
            &format!("write{pc}"),
            Command::Write {
                bank: bank(pc),
                column: 0,
            },
        );
        for index in 0..8 {
            inputs
                .entry((104 + u64::from(pc)) * CK + u64::from(index) * CK / 4)
                .or_default()
                .push(WriteInput {
                    transfer: format!("write{pc}"),
                    index,
                    beat: Beat {
                        value: 0x1000 + u32::from(pc) * 0x100 + u32::from(index),
                        known_mask: if pc == 0 && index == 4 { !1 } else { u32::MAX },
                        ..Default::default()
                    },
                    raw: None,
                });
        }
    }
    for (at, writes) in inputs {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(at),
            commands: vec![],
            writes,
        })
        .unwrap();
    }
    assert!(
        s.run_until(SimTime(140 * CK))
            .unwrap_err()
            .contains("paused")
    );
    assert_eq!(s.inspect().now, SimTime(105 * CK));
    assert_eq!(s.next_event_at(), Some(SimTime(105 * CK)));
    let other = s
        .inspect()
        .operations
        .into_iter()
        .find(|p| p.id == "write1")
        .unwrap();
    assert_eq!(other.obligations[0].status, Status::Planned);
    assert_eq!(
        other.obligations[0].supplied,
        Some(Beat {
            value: 0x1100,
            known_mask: u32::MAX,
            ..Default::default()
        })
    );
    // Review finding: after a pause the session's time is past its closed
    // frontier. A batch between the two cannot be scheduled any more; it must
    // be refused before it leaves an input receipt behind.
    {
        let mut late = Simulator::from_snapshot_bytes(
            &s.snapshot_bytes("two-pc-report").unwrap(),
            "two-pc-report",
        )
        .unwrap();
        late.resume_after_report().unwrap();
        let before = late.snapshot_bytes("late").unwrap();
        let error = late
            .enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(105 * CK - 1),
                commands: vec![CommandInput {
                    id: "late".into(),
                    command: Command::Precharge { bank: bank(1) },
                }],
                writes: vec![],
            })
            .unwrap_err();
        assert!(error.contains("closed protocol frontier"), "{error}");
        assert_eq!(late.snapshot_bytes("late").unwrap(), before);
    }
    let mut restored = Simulator::from_snapshot_bytes(
        &s.snapshot_bytes("two-pc-report").unwrap(),
        "two-pc-report",
    )
    .unwrap();
    for model in [&mut s, &mut restored] {
        model.resume_after_report().unwrap();
        model.run_until(SimTime(140 * CK)).unwrap();
        for plan in model.inspect().operations {
            assert!(
                plan.obligations
                    .iter()
                    .all(|o| o.status == Status::Confirmed)
            );
            if plan.address.pc == 1 {
                assert!(
                    model
                        .read_memory(plan.address)
                        .iter()
                        .all(|b| b.known_mask == u32::MAX)
                );
            }
        }
    }
    assert_eq!(
        s.snapshot_bytes("two-pc-report").unwrap(),
        restored.snapshot_bytes("two-pc-report").unwrap()
    );
    assert_eq!(s.diagnostics().len(), 1);
}

#[test]
fn missing_input_is_a_failed_accepted_obligation_with_dependent_fact_evidence() {
    for policy in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        let mut s = setup(policy, None, Some(4));
        let error = s.run_until(SimTime(140 * CK)).unwrap_err();
        assert!(error.contains("missing BL8 beat 4"));
        let d = s.diagnostics().last().unwrap();
        assert_eq!(d.kind, DiagnosticKind::ExternalObligationFailed);
        assert_eq!(d.host_action, HostAction::Stop);
        assert!(d.evidence_complete);
        assert!(d.rules.iter().any(|r| r.source.contains("6.3.3.3")));
        let DeviceConsequence::ObligationFailed {
            obligation,
            dependent_facts,
            invalidated_data,
        } = &d.consequence
        else {
            panic!("{d:?}")
        };
        assert_eq!(
            (obligation.operation.as_str(), obligation.index),
            ("write", 4)
        );
        assert!(
            dependent_facts
                .iter()
                .any(|r| r.operation == "write" && r.fact == FactKey::AutoPrechargeStart)
        );
        let region = invalidated_data.as_ref().unwrap();
        assert_eq!((region.index, region.mask), (4, u32::MAX));
        assert_eq!(s.read_memory(region.address)[4], Beat::default());
        assert_eq!(s.read_memory(region.address)[3].known_mask, u32::MAX);
        assert!(s.resume_after_report().is_err());
        assert!(s.stopped());
    }
}

#[test]
fn rejected_candidate_records_its_ids_and_shared_recovery_evidence() {
    for policy in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        let mut s = setup(policy, None, None);
        issue(
            &mut s,
            107 * CK,
            "early_pre",
            Command::Precharge { bank: bank(0) },
        );
        let result = s.run_until(SimTime(140 * CK));
        assert_eq!(result.is_err(), policy == ViolationPolicy::StrictStop);
        let d = &s.diagnostics()[0];
        assert_eq!(d.kind, DiagnosticKind::CandidateRejected);
        assert_eq!(
            d.consequence,
            DeviceConsequence::CandidatesRejected {
                operations: vec!["early_pre".into()]
            }
        );
        assert!(d.evidence_complete);
        assert!(
            d.decision
                .as_ref()
                .unwrap()
                .data
                .blockers
                .iter()
                .any(|b| b.producer.operation == "write"
                    && b.producer.fact == FactKey::RowCloseReady)
        );
        assert!(d.message.contains("PRE recovery"));
        assert_eq!(
            d.host_action,
            if policy == ViolationPolicy::StrictStop {
                HostAction::Stop
            } else {
                HostAction::Continue
            }
        );
        assert!(
            s.inspect().operations[0]
                .obligations
                .iter()
                .all(|o| o.status == Status::Confirmed)
        );
    }
}

/// A8: every diagnostic is either complete (resolvable fact causes, sourced
/// rules) or names a typed limit; a limit never coexists with completeness.
fn explained(s: &Simulator) {
    let state = s.inspect();
    for d in s.diagnostics() {
        assert_eq!(d.evidence_complete, d.evidence_limit.is_none(), "{d:?}");
        if !d.evidence_complete {
            continue;
        }
        assert!(!d.causes.is_empty() && !d.rules.is_empty(), "{d:?}");
        assert!(d.rules.iter().all(|r| !r.source.is_empty()), "{d:?}");
        for cause in &d.causes {
            if let Cause::Fact(r) = cause {
                // A rejected candidate's request is published in its decision.
                let published = d
                    .decision
                    .as_ref()
                    .and_then(|x| x.request.as_ref())
                    .is_some_and(|f| &f.reference == r)
                    || state.control_facts.iter().any(|f| &f.reference == r)
                    || state
                        .operations
                        .iter()
                        .any(|p| p.id == r.operation && p.facts.contains_key(&r.fact));
                assert!(published, "unresolved cause {r:?} in {}", d.message);
            }
        }
    }
}
fn receipt(id: &str) -> Cause {
    Cause::Fact(hbm3_model::contracts::FactRef {
        operation: id.into(),
        fact: FactKey::InputObserved,
    })
}

#[test]
fn same_time_conflicts_carry_receipts_rules_and_proposed_peer_facts() {
    use hbm3_model::response::EvidenceLimit;
    // Two ACTs on one row-command edge: Tables 29/30 slot conflict.
    let mut s = Simulator::new(config(ViolationPolicy::StrictStop).validate().unwrap());
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(70 * CK),
        commands: vec![
            CommandInput {
                id: "act0".into(),
                command: Command::Activate {
                    bank: bank(0),
                    row: 1,
                },
            },
            CommandInput {
                id: "act1".into(),
                command: Command::Activate {
                    bank: bank(1),
                    row: 1,
                },
            },
        ],
        writes: vec![],
    })
    .unwrap();
    assert!(s.run_until(SimTime(80 * CK)).is_err());
    explained(&s);
    let d = s.diagnostics().last().unwrap();
    assert!(d.message.contains("shared R/C command slot conflict"));
    assert!(d.evidence_complete);
    assert!(d.causes.contains(&receipt("act0")) && d.causes.contains(&receipt("act1")));
    assert!(d.rules.iter().any(|r| r.source.contains("Tables 29,30")));

    // A same-decode READ and PRE: the PRE needs the READ's recovery fact,
    // which exists only in the READ's proposed plan.
    let mut s = Simulator::new(config(ViolationPolicy::StrictStop).validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(0),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "a_column",
        Command::Read {
            bank: bank(0),
            column: 0,
        },
    );
    issue(
        &mut s,
        100 * CK + CK / 2,
        "z_pre",
        Command::Precharge { bank: bank(0) },
    );
    assert!(s.run_until(SimTime(101 * CK)).is_err());
    explained(&s);
    let d = s.diagnostics().last().unwrap();
    assert!(d.evidence_complete, "{d:?}");
    assert!(d.causes.contains(&receipt("a_column")) && d.causes.contains(&receipt("z_pre")));
    assert!(d.causes.iter().any(|c| matches!(c,
        Cause::ProposedFact(r) if r.operation == "a_column")));

    // A WRITE beat for no accepted WRITE is rejected host evidence: typed
    // limit, never complete, the input item is the cause.
    let mut s = Simulator::new(config(ViolationPolicy::StrictStop).validate().unwrap());
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(90 * CK),
        commands: vec![],
        writes: vec![WriteInput {
            transfer: "ghost".into(),
            index: 0,
            beat: Beat::default(),
            raw: None,
        }],
    })
    .unwrap();
    assert!(s.run_until(SimTime(91 * CK)).is_err());
    explained(&s);
    let d = s.diagnostics().last().unwrap();
    assert_eq!(d.kind, DiagnosticKind::InputError);
    assert_eq!(d.evidence_limit, Some(EvidenceLimit::InputEvidence));
    assert!(!d.evidence_complete);
    assert!(d.rules.iter().any(|r| r.rule == "model.input-evidence"));
    assert!(
        d.causes
            .iter()
            .any(|c| matches!(c, Cause::InputBeat(r) if r.operation == "ghost"))
    );
}
