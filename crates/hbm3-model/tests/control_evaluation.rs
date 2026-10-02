//! Existing control commands share composite query and preparation. Expected
//! bounds are computed from the selected synthetic fixtures and source anchors.
use hbm3_model::{
    config::{Config, Startup, Timing},
    contracts::FactKey,
    decision::{DecisionStatus as S, Evidence},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    lifecycle::InitAction,
    refresh::AccountingFailure,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    let mut c: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-self-refresh.json"
    ))
    .unwrap();
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    let ap: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    c.mrs = mrs.mrs;
    c.auto_precharge = ap.auto_precharge;
    c.features.extend(["mrs".into(), "auto_precharge".into()]);
    c
}
fn bank(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![input(id, command)],
        writes: vec![],
    })
    .unwrap();
}
fn mrs(address: u8, value: u8) -> Command {
    Command::ModeRegisterSet { address, value }
}

#[test]
fn register_encoding_and_mrd_blockers_share_one_atomic_decision() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(&mut s, 100 * CK, "first", mrs(2, 8));
    s.run_until(SimTime(101 * CK)).unwrap();
    let before = s.snapshot_bytes("mrs-query").unwrap();
    let q = s
        .evaluate(SimTime(102 * CK), &input("bad", mrs(0, 1)))
        .unwrap();
    assert_eq!(q.decision.status, S::Unsupported);
    assert!(q.decision.blockers.iter().any(
        |b| matches!(&b.evidence, Evidence::ModeRegister(v) if v.address == 0 && v.value == 1)
    ));
    assert_eq!(
        q.decision.timing.violations[0].rule,
        "MRS timing violation (tMRD)"
    );
    assert_eq!(
        q.decision.conditional_earliest_start,
        Some(SimTime(104 * CK))
    );
    assert_eq!(s.snapshot_bytes("mrs-query").unwrap(), before);
    issue(&mut s, 102 * CK, "bad", mrs(0, 1));
    assert!(s.run_until(SimTime(103 * CK)).is_err());
    let actual = s.diagnostics().last().unwrap().decision.as_ref().unwrap();
    assert_eq!(actual.blockers, q.decision.blockers);
    assert_eq!(actual.timing, q.decision.timing);
    assert_eq!(s.mode_register(0).unwrap(), Some(4));
    assert_eq!(s.mode_register(2).unwrap(), Some(8));
}

#[test]
fn mrs_checks_idle_at_first_edge_and_projects_committed_ap_without_extra_pre() {
    let mut c = config();
    c.timings.get_mut(&Timing::Rp).unwrap().value = 10 * CK + CK / 4;
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "a",
        Command::Activate {
            bank: bank(1, 0),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "p",
        Command::Precharge { bank: bank(1, 0) },
    );
    s.run_until(SimTime(101 * CK)).unwrap();
    let q = s
        .evaluate(SimTime(110 * CK), &input("mr", mrs(2, 8)))
        .unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert_eq!(
        q.decision.conditional_earliest_start,
        Some(SimTime(110 * CK + CK / 4))
    );
    issue(&mut s, 110 * CK, "mr", mrs(2, 8));
    assert!(s.run_until(SimTime(111 * CK)).is_err());
    assert!(
        s.diagnostics()
            .last()
            .unwrap()
            .decision
            .as_ref()
            .unwrap()
            .states
            .iter()
            .any(|c| c.idle_after_reference == Some(SimTime(110 * CK + CK / 4)))
    );
    assert_eq!(s.mode_register(2).unwrap(), Some(6));

    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "rda",
        Command::ReadAuto {
            bank: bank(0, 0),
            column: 0,
        },
    );
    s.run_until(SimTime(101 * CK)).unwrap();
    // AP starts at104, finishes at114; tRDMRS=12 ends at112. Already
    // committed AP supplies the required close, so no extra PRE is needed.
    let early = s
        .evaluate(SimTime(102 * CK), &input("mr", mrs(2, 8)))
        .unwrap();
    assert_eq!(early.decision.status, S::BlockedUntil);
    assert_eq!(
        early.decision.conditional_earliest_start,
        Some(SimTime(114 * CK))
    );
    let q = s
        .evaluate(SimTime(114 * CK), &input("mr", mrs(2, 8)))
        .unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    issue(&mut s, 114 * CK, "mr", mrs(2, 8));
    s.run_until(SimTime(115 * CK)).unwrap();
    assert_eq!(s.mode_register(2).unwrap(), Some(8));
}

#[test]
fn mrs_allows_explicit_rnop_and_rejects_occupied_row_claims() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(&mut s, 100 * CK + CK / 2, "rnop", Command::RowNop);
    let q = s
        .evaluate(SimTime(100 * CK), &input("mr", mrs(2, 8)))
        .unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    issue(&mut s, 100 * CK, "mr", mrs(2, 8));
    s.run_until(SimTime(101 * CK)).unwrap();
    assert_eq!(s.mode_register(2).unwrap(), Some(8));
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        100 * CK,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 0,
        },
    );
    s.run_until(SimTime(100 * CK)).unwrap();
    let q = s
        .evaluate(SimTime(101 * CK), &input("mr", mrs(2, 8)))
        .unwrap();
    assert!(q.decision.blockers.iter().any(|b| matches!(&b.evidence, Evidence::CommandSlot { column: false, owner, .. } if owner == "a")));
    issue(&mut s, 101 * CK, "mr", mrs(2, 8));
    assert!(s.run_until(SimTime(102 * CK)).is_err());
    assert_eq!(s.mode_register(2).unwrap(), Some(6));
}

#[test]
fn refpb_round_requires_other_banks_then_waits_for_last_completion() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        100 * CK,
        "r0",
        Command::RefreshBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime(101 * CK)).unwrap();
    let before = s.snapshot_bytes("round").unwrap();
    let q = s
        .evaluate(
            SimTime(120 * CK),
            &input("again", Command::RefreshBank { bank: bank(0, 0) }),
        )
        .unwrap();
    assert_eq!(q.decision.status, S::NeedsAction);
    assert!(q.decision.blockers.iter().any(|b| matches!(&b.evidence, Evidence::RefreshRound(v) if v.mask == 1 && !v.waiting_for_completion)));
    assert_eq!(s.snapshot_bytes("round").unwrap(), before);
    let mut rejected = s.snapshot();
    issue(
        &mut rejected,
        120 * CK,
        "again",
        Command::RefreshBank { bank: bank(0, 0) },
    );
    assert!(rejected.run_until(SimTime(120 * CK)).is_err());
    assert_eq!(
        rejected
            .diagnostics()
            .last()
            .unwrap()
            .decision
            .as_ref()
            .unwrap()
            .blockers,
        q.decision.blockers
    );
    for n in 1..16 {
        issue(
            &mut s,
            (100 + 10 * u64::from(n)) * CK,
            &format!("r{n}"),
            Command::RefreshBank { bank: bank(0, n) },
        );
    }
    s.run_until(SimTime(250 * CK)).unwrap();
    let q = s
        .evaluate(
            SimTime(254 * CK),
            &input("next", Command::RefreshBank { bank: bank(0, 0) }),
        )
        .unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert_eq!(
        q.decision.conditional_earliest_start,
        Some(SimTime(260 * CK))
    );
    assert!(q.decision.blockers.iter().any(|b| matches!(&b.evidence, Evidence::RefreshRound(v) if v.mask == u16::MAX && v.waiting_for_completion)));
    assert_eq!(
        s.evaluate(
            SimTime(260 * CK),
            &input("next", Command::RefreshBank { bank: bank(0, 0) })
        )
        .unwrap()
        .decision
        .status,
        S::Allowed
    );
    issue(
        &mut s,
        260 * CK,
        "next",
        Command::RefreshBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime(270 * CK)).unwrap();
}

#[test]
fn refresh_rate_blocks_all_affected_banks_and_exact_window_release_is_legal() {
    let mut c = config();
    c.refresh_accounting.as_mut().unwrap().interval.value = 1000 * CK;
    let mut s = Simulator::new(c.validate().unwrap());
    for n in 0..9 {
        issue(
            &mut s,
            n * 50 * CK,
            &format!("r{n}"),
            Command::RefreshAll { pc: 0 },
        );
    }
    s.run_until(SimTime(440 * CK)).unwrap();
    let q = s
        .evaluate(
            SimTime(450 * CK),
            &input("dense", Command::RefreshAll { pc: 0 }),
        )
        .unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert_eq!(
        q.decision.conditional_earliest_start,
        Some(SimTime(1000 * CK))
    );
    let issues: Vec<_> = q
        .decision
        .blockers
        .iter()
        .filter_map(|b| {
            if let Evidence::RefreshAccounting(v) = &b.evidence {
                Some(v)
            } else {
                None
            }
        })
        .collect();
    assert_eq!(issues.len(), 16);
    assert!(
        issues.iter().all(|v| v.kind == AccountingFailure::DenseRate
            && v.recent.len() == 9
            && v.serviced == 9)
    );
    let mut legal = s.snapshot();
    issue(&mut s, 450 * CK, "dense", Command::RefreshAll { pc: 0 });
    assert!(s.run_until(SimTime(450 * CK)).is_err());
    assert_eq!(
        s.diagnostics()
            .last()
            .unwrap()
            .decision
            .as_ref()
            .unwrap()
            .blockers,
        q.decision.blockers
    );
    assert_eq!(
        legal
            .evaluate(
                SimTime(1000 * CK),
                &input("ok", Command::RefreshAll { pc: 0 })
            )
            .unwrap()
            .decision
            .status,
        S::Allowed
    );
    issue(&mut legal, 1000 * CK, "ok", Command::RefreshAll { pc: 0 });
    legal.run_until(SimTime(1040 * CK)).unwrap();
}

#[test]
fn candidate_refresh_services_deadline_before_audit_and_cannot_erase_earlier_debt() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(&mut s, 800 * CK, "pc1", Command::RefreshAll { pc: 1 });
    s.run_until(SimTime(850 * CK)).unwrap();
    let q = s
        .evaluate(
            SimTime(900 * CK),
            &input("pc0", Command::RefreshAll { pc: 0 }),
        )
        .unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    let late = s
        .evaluate(
            SimTime(901 * CK),
            &input("late", Command::RefreshAll { pc: 0 }),
        )
        .unwrap();
    assert_eq!(late.decision.status, S::NeedsAction);
    assert!(late.decision.blockers.iter().any(|b| matches!(&b.evidence, Evidence::RefreshAccounting(v) if v.kind == AccountingFailure::EarlierDebt)));
    issue(&mut s, 900 * CK, "pc0", Command::RefreshAll { pc: 0 });
    s.run_until(SimTime(999 * CK)).unwrap();
}

#[test]
fn self_refresh_consumes_read_plan_fact_and_preserves_exit_reference_times() {
    let mut s = Simulator::new(config().validate().unwrap());
    // Runtime MR2 changes RL; the plan must bind it even though the profile
    // read-to-entry minimum was validated with its initial RL=6.
    issue(&mut s, 0, "rl", mrs(2, 20));
    issue(
        &mut s,
        70 * CK,
        "a",
        Command::Activate {
            bank: bank(1, 0),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "read",
        Command::Read {
            bank: bank(1, 0),
            column: 0,
        },
    );
    issue(
        &mut s,
        104 * CK,
        "pre",
        Command::Precharge { bank: bank(1, 0) },
    );
    s.run_until(SimTime(114 * CK)).unwrap();
    let plan = &s.inspect().operations[0];
    assert_eq!(plan.fact(FactKey::SelfRefreshReady).at, SimTime(123 * CK));
    let q = s
        .evaluate(SimTime(115 * CK), &input("sre", Command::SelfRefreshEnter))
        .unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert_eq!(
        q.decision.conditional_earliest_start,
        Some(SimTime(123 * CK))
    );
    assert!(q.decision.data.blockers.iter().any(|b| b.producer.operation == "read" && b.producer.fact == FactKey::SelfRefreshReady));
    let mut rejected = s.snapshot();
    issue(&mut rejected, 115 * CK, "sre", Command::SelfRefreshEnter);
    // Decoded on its falling edge (Table 30); judged at its first edge.
    assert!(rejected.run_until(SimTime(115 * CK + CK / 2)).is_err());
    assert_eq!(
        rejected
            .diagnostics()
            .last()
            .unwrap()
            .decision
            .as_ref()
            .unwrap()
            .data,
        q.decision.data
    );
    assert_eq!(
        s.evaluate(SimTime(123 * CK), &input("sre", Command::SelfRefreshEnter))
            .unwrap()
            .decision
            .status,
        S::Allowed
    );
    issue(&mut s, 123 * CK, "sre", Command::SelfRefreshEnter);
    s.run_until(SimTime(123 * CK + CK / 2)).unwrap();
    assert!(s.inspect().self_refresh);
    s = Simulator::from_snapshot_bytes(&s.snapshot_bytes("sr").unwrap(), "sr").unwrap();
    let early = s
        .evaluate(SimTime(138 * CK), &input("srx", Command::SelfRefreshExit))
        .unwrap();
    assert_eq!(early.decision.status, S::BlockedUntil);
    assert_eq!(
        early.decision.conditional_earliest_start,
        Some(SimTime(139 * CK))
    );
    assert_eq!(
        s.evaluate(SimTime(139 * CK), &input("srx", Command::SelfRefreshExit))
            .unwrap()
            .decision
            .status,
        S::Allowed
    );
    issue(&mut s, 139 * CK, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(139 * CK)).unwrap();
    assert_eq!(
        s.evaluate(SimTime(154 * CK), &input("mr", mrs(2, 8)))
            .unwrap()
            .decision
            .status,
        S::Allowed
    );
    let act = input(
        "next",
        Command::Activate {
            bank: bank(1, 0),
            row: 8,
        },
    );
    assert_eq!(
        s.evaluate(SimTime(188 * CK), &act)
            .unwrap()
            .decision
            .conditional_earliest_start,
        Some(SimTime(189 * CK))
    );
    assert_eq!(
        s.evaluate(SimTime(189 * CK), &act).unwrap().decision.status,
        S::Allowed
    );
}

#[test]
fn initialization_mrs_wait_is_a_time_bound_not_a_request_to_repeat_initialization() {
    let mut c = config();
    c.startup = Startup::Reset;
    let mut s = Simulator::new(c.validate().unwrap());
    let release = 200_000_000_000;
    let exit = release + 4_000_000_000_000;
    for (at, action) in [
        (
            0,
            InitAction::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
        ),
        (CK, InitAction::ClockStatic),
        (release, InitAction::ReleaseReset),
        (release + CK, InitAction::DrivePdeCnop),
        (release + 3 * CK, InitAction::StartClock),
        (exit, InitAction::ExitPowerDown { wdqs_static: true }),
    ] {
        issue(
            &mut s,
            at,
            &format!("init{at}"),
            Command::Initialize { action },
        );
    }
    s.run_until(SimTime(exit)).unwrap();
    let q = s
        .evaluate(SimTime(exit + 199 * CK), &input("mr", mrs(2, 8)))
        .unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert_eq!(
        q.decision.conditional_earliest_start,
        Some(SimTime(exit + 200 * CK))
    );
    assert!(
        q.decision
            .blockers
            .iter()
            .any(|b| matches!(b.evidence, Evidence::Initialization(_)))
    );
    assert_eq!(
        s.evaluate(SimTime(exit + 199 * CK), &input("nop", Command::ColumnNop))
            .unwrap()
            .decision
            .status,
        S::Allowed
    );
    assert_eq!(
        s.evaluate(SimTime(exit + 200 * CK), &input("mr", mrs(2, 8)))
            .unwrap()
            .decision
            .status,
        S::Allowed
    );
    let mut rejected = s.snapshot();
    issue(&mut rejected, exit + 199 * CK, "mr", mrs(2, 8));
    assert!(rejected.run_until(SimTime(exit + 200 * CK)).is_err());
    assert_eq!(rejected.mode_register(2).unwrap(), None);
    issue(&mut s, exit + 200 * CK, "mr", mrs(2, 8));
    s.run_until(SimTime(exit + 201 * CK)).unwrap();
    assert_eq!(s.mode_register(2).unwrap(), Some(8));
}
