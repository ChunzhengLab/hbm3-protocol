//! Source anchors: Table 5 / Table 93, Figure 18 note 4, sections 6.3.2.6 and
//! 6.3.3.4. Synthetic parameter values, independently computed expectations.
use hbm3_model::{
    act::Catalog,
    config::{Config, Timing, ViolationPolicy},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator},
    response::{Cause, DIAGNOSTIC_SCHEMA, DeviceConsequence},
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank(pc: u8, sid: u8, bank: u8) -> BankKey {
    BankKey { pc, sid, bank }
}
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap()
}
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
fn issue(s: &mut Simulator, at: u64, command: CommandInput) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![command],
        writes: vec![],
    })
    .unwrap();
}
fn activate(s: &mut Simulator, at: u64, id: &str, bank: BankKey) {
    issue(s, at, input(id, Command::Activate { bank, row: 7 }));
}

#[test]
fn query_and_real_commit_share_structured_trcd_evidence_without_state_mutation() {
    let mut s = Simulator::new(config().validate().unwrap());
    activate(&mut s, 70 * CK, "act", bank(0, 0, 0));
    s.run_until(SimTime(71 * CK)).unwrap();
    let candidate = input(
        "read",
        Command::Read {
            bank: bank(0, 0, 0),
            column: 0,
        },
    );
    let before = s.snapshot_bytes("query").unwrap();
    for delta in [-1i64, 0, 1] {
        let at = (81 * CK) as i64 + delta;
        let q = s
            .evaluate_timing_constraints(SimTime(at as u64), &candidate)
            .unwrap();
        assert_eq!(q.assessment.violations.is_empty(), delta >= 0);
        assert_eq!(
            q.conditional_earliest_start,
            (delta < 0).then_some(SimTime(81 * CK))
        );
    }
    let query = s
        .evaluate_timing_constraints(SimTime(80 * CK), &candidate)
        .unwrap();
    assert_eq!(s.snapshot_bytes("query").unwrap(), before);
    assert_eq!(query.assessment.violations.len(), 1);
    let v = &query.assessment.violations[0];
    assert_eq!(
        (v.rule.as_str(), v.actual_fs, v.required_fs),
        ("RcdRead", 9 * CK, 10 * CK)
    );
    assert_eq!(v.references[0].at, SimTime(71 * CK));
    assert_eq!(v.references[0].id, "act");
    assert!(v.source.contains("Synthetic") && v.source.contains("Figure 18"));
    issue(&mut s, 80 * CK, candidate);
    assert!(s.run_until(SimTime(81 * CK)).is_err());
    let diagnostic = s.diagnostics().last().unwrap();
    assert_eq!(diagnostic.schema, DIAGNOSTIC_SCHEMA);
    assert_eq!(diagnostic.timing, query.assessment.violations);
    assert!(diagnostic.evidence_complete);
    assert!(diagnostic.causes.iter().any(
        |c| matches!(c, Cause::TimingReference(r) if r.id == "act" && r.at == SimTime(71 * CK))
    ));
    assert_eq!(
        diagnostic.consequence,
        DeviceConsequence::CandidatesRejected {
            operations: vec!["read".into()]
        }
    );
    assert!(s.inspect().operations.is_empty());
}

fn faw_scenario() -> Simulator {
    let mut c = config();
    c.violation_policy = ViolationPolicy::RejectAndContinue;
    let mut s = Simulator::new(c.validate().unwrap());
    activate(&mut s, 70 * CK, "old", bank(0, 0, 0));
    for (at, ba) in [(90, 4), (94, 8), (96, 1), (98, 12)] {
        activate(&mut s, at * CK, &format!("act{ba}"), bank(0, 0, ba));
    }
    issue(
        &mut s,
        92 * CK,
        input(
            "pre",
            Command::Precharge {
                bank: bank(0, 0, 0),
            },
        ),
    );
    s.run_until(SimTime(99 * CK)).unwrap();
    s
}
#[test]
fn all_interval_blockers_are_retained_and_act_earliest_uses_first_edge_coordinates() {
    let mut s = faw_scenario();
    let candidate = input(
        "candidate",
        Command::Activate {
            bank: bank(0, 0, 0),
            row: 8,
        },
    );
    let q = s
        .evaluate_timing_constraints(SimTime(100 * CK), &candidate)
        .unwrap();
    let rules: Vec<_> = q
        .assessment
        .violations
        .iter()
        .map(|v| v.rule.as_str())
        .collect();
    assert_eq!(rules, ["Rp", "tFAW"]);
    assert_eq!(q.conditional_earliest_start, Some(SimTime(106 * CK)));
    let faw = q
        .assessment
        .violations
        .iter()
        .find(|v| v.rule == "tFAW")
        .unwrap();
    assert_eq!(faw.earliest, SimTime(107 * CK));
    assert_eq!(faw.reference_ids, ["act4", "act8", "act1", "act12"]);
    issue(&mut s, 100 * CK, candidate.clone());
    s.run_until(SimTime(101 * CK)).unwrap();
    assert_eq!(
        s.diagnostics().last().unwrap().timing,
        q.assessment.violations
    );
    assert!(matches!(
        s.bank(bank(0, 0, 0)),
        BankState::Precharging { .. }
    ));
    let mut boundary = faw_scenario();
    assert!(
        boundary
            .evaluate_timing_constraints(SimTime(106 * CK), &candidate)
            .unwrap()
            .assessment
            .violations
            .is_empty()
    );
    issue(&mut boundary, 106 * CK, candidate);
    boundary.run_until(SimTime(107 * CK)).unwrap();
    assert_eq!(boundary.bank(bank(0, 0, 0)), BankState::Active { row: 8 });
}

#[test]
fn mrs_channel_scope_and_tmod_actual_activation_reference_are_shared() {
    let mut c = config();
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.mrs = mrs.mrs;
    c.features.push("mrs".into());
    c.mrs.as_mut().unwrap().mode_delay.value = 3 * CK;
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        100 * CK,
        input(
            "mrs",
            Command::ModeRegisterSet {
                address: 6,
                value: 0,
            },
        ),
    );
    s.run_until(SimTime(100 * CK + CK / 2)).unwrap();
    let candidate = input(
        "act",
        Command::Activate {
            bank: bank(1, 0, 0),
            row: 7,
        },
    );
    let early = s
        .evaluate_timing_constraints(SimTime(101 * CK), &candidate)
        .unwrap();
    assert_eq!(early.assessment.violations.len(), 1);
    assert!(early.assessment.violations[0].rule.contains("tMOD"));
    assert_eq!(early.conditional_earliest_start, Some(SimTime(102 * CK)));
    assert!(
        s.evaluate_timing_constraints(SimTime(102 * CK), &candidate)
            .unwrap()
            .assessment
            .violations
            .is_empty()
    );
    issue(&mut s, 102 * CK, candidate);
    s.run_until(SimTime(103 * CK)).unwrap();
    assert_eq!(s.bank(bank(1, 0, 0)), BankState::Active { row: 7 });
}

#[test]
fn refresh_bounds_keep_same_bank_different_bank_and_other_pc_distinct() {
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json")).unwrap();
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        100 * CK,
        input(
            "ref",
            Command::RefreshBank {
                bank: bank(0, 0, 0),
            },
        ),
    );
    s.run_until(SimTime(100 * CK)).unwrap();
    for (target, at, expected_rule, expected_start) in [
        (bank(0, 0, 0), 108, Some("tRFCpb"), Some(109)),
        // tRREFD 8 ns to the ACT's activation (second rising) edge.
        (bank(0, 0, 4), 102, Some("tRREFD"), Some(107)),
        (bank(1, 0, 0), 100, None, None),
    ] {
        let q = s
            .evaluate_timing_constraints(
                SimTime(at * CK),
                &input(
                    "act",
                    Command::Activate {
                        bank: target,
                        row: 7,
                    },
                ),
            )
            .unwrap();
        assert_eq!(
            q.assessment.violations.first().map(|v| v.rule.as_str()),
            expected_rule
        );
        assert_eq!(
            q.conditional_earliest_start,
            expected_start.map(|t| SimTime(t * CK))
        );
    }
    issue(
        &mut s,
        109 * CK,
        input(
            "act",
            Command::Activate {
                bank: bank(0, 0, 0),
                row: 7,
            },
        ),
    );
    s.run_until(SimTime(110 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0, 0)), BankState::Active { row: 7 });
}

#[test]
fn cross_sid_read_uses_vendor_ccdr_instead_of_ccds_or_ccdl() {
    let mut c = config();
    c.density_code = Catalog::embedded()
        .unwrap()
        .profiles
        .iter()
        .find(|p| p.sid_bits > 0)
        .unwrap()
        .density_code
        .clone();
    // Table 93 note 17: tCCDS + 2 nCK, the supported maximum.
    let mut ccdr = c.timings[&Timing::CcdShort].clone();
    ccdr.value = 4;
    c.timings.insert(Timing::CcdReadSid, ccdr);
    let mut s = Simulator::new(c.validate().unwrap());
    activate(&mut s, 70 * CK, "act0", bank(0, 0, 0));
    activate(&mut s, 72 * CK, "act1", bank(0, 1, 0));
    issue(
        &mut s,
        100 * CK,
        input(
            "read0",
            Command::Read {
                bank: bank(0, 0, 0),
                column: 0,
            },
        ),
    );
    s.run_until(SimTime(101 * CK)).unwrap();
    let candidate = input(
        "read1",
        Command::Read {
            bank: bank(0, 1, 0),
            column: 0,
        },
    );
    // 3 nCK after the first READ: tCCDS (2) would allow it, tCCDR (4) not.
    let q = s
        .evaluate_timing_constraints(SimTime(103 * CK), &candidate)
        .unwrap();
    assert_eq!(
        q.assessment.violations.len(),
        1,
        "{:?}",
        q.assessment.violations
    );
    assert_eq!(q.assessment.violations[0].rule, "CcdReadSid");
    assert_eq!(q.conditional_earliest_start, Some(SimTime(104 * CK)));
    assert!(
        s.evaluate_timing_constraints(SimTime(104 * CK), &candidate)
            .unwrap()
            .assessment
            .violations
            .is_empty()
    );
    issue(&mut s, 104 * CK, candidate);
    s.run_until(SimTime(130 * CK)).unwrap();
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .count(),
        16
    );
}

#[test]
fn interval_query_does_not_pretend_to_validate_state_or_invalid_addresses() {
    let mut s = Simulator::new(config().validate().unwrap());
    for command in [
        Command::RefreshBank {
            bank: bank(0, 0, 0),
        },
        Command::ModeRegisterSet {
            address: 6,
            value: 0,
        },
        Command::PowerDownEnter,
        Command::SelfRefreshEnter,
    ] {
        let candidate = input("unsupported", command);
        let query_error = s
            .evaluate_timing_constraints(SimTime(100 * CK), &candidate)
            .unwrap_err();
        assert!(query_error.contains("not enabled"));
        assert_eq!(
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(100 * CK),
                commands: vec![candidate],
                writes: vec![]
            })
            .unwrap_err(),
            query_error
        );
    }
    let read = input(
        "read",
        Command::Read {
            bank: bank(0, 0, 0),
            column: 0,
        },
    );
    assert!(
        s.evaluate_timing_constraints(SimTime(100 * CK), &read)
            .unwrap()
            .assessment
            .violations
            .is_empty()
    );
    assert!(
        s.evaluate_data_constraints(SimTime(100 * CK), &read)
            .unwrap_err()
            .contains("active bank")
    );
    let invalid = input(
        "bad",
        Command::ReadAuto {
            bank: bank(2, 0, 0),
            column: 0,
        },
    );
    assert!(
        s.evaluate_timing_constraints(SimTime(100 * CK), &invalid)
            .is_err()
    );
    assert!(
        s.evaluate_data_constraints(SimTime(100 * CK), &invalid)
            .is_err()
    );
    issue(&mut s, 100 * CK, read);
    assert!(
        s.run_until(SimTime(101 * CK))
            .unwrap_err()
            .contains("active bank")
    );
}

#[test]
fn shared_operator_uses_time_order_and_handles_future_peer_references_without_wrap() {
    use hbm3_model::{
        timing::{self, EventKind, Operator, Relation, Rule, Scope, TimingEvent},
        types::SimDuration,
    };
    let scope = Scope {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        dword_loopback: false,
    };
    let event = |id: &str, at, kind| TimingEvent {
        id: id.into(),
        at: SimTime(at),
        kind,
        scope,
    };
    let rule = Rule {
        parameters: vec![],
        id: "minimum".into(),
        source: "generic interval operator; synthetic".into(),
        operator: Operator::MinimumInterval {
            from: EventKind::Activate,
            to: EventKind::ReadStart,
            relation: Relation::SameBank,
            minimum: SimDuration(5),
        },
    };
    let old = event("old", 1, EventKind::Activate);
    let future = event("peer", 11, EventKind::Activate);
    let candidate = event("read", 10, EventKind::ReadStart);
    let a = timing::evaluate(
        std::slice::from_ref(&rule),
        &[old.clone(), future.clone()],
        &candidate,
    )
    .unwrap();
    let b = timing::evaluate(&[rule], &[future, old], &candidate).unwrap();
    assert_eq!(a, b);
    assert_eq!(a.violations[0].reference_ids, ["peer"]);
    assert_eq!(a.violations[0].references[0].at, SimTime(11));
    assert_eq!(a.violations[0].earliest, SimTime(16));
    assert_eq!(a.violations[0].candidate_at, SimTime(10));
}
