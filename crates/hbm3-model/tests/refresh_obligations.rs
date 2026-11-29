//! JESD238B.01 §6.3.2.5: postponed refreshes remain controller
//! obligations, including across self refresh. Fixed-epoch synthetic policy.
use hbm3_model::{
    config::{Config, Evidence, EvidenceKind, Parameter, SelfRefreshConfig, Unit},
    contracts::{ParameterOrigin, Responsibility, Status},
    decision::{DecisionStatus, Evidence as DecisionEvidence},
    device::{Command, CommandInput, InputBatch, Simulator},
    refresh::AccountingFailure,
    response::{Cause, DiagnosticKind, HostAction},
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    c.features.push("self_refresh".into());
    let p = |value| Parameter {
        value: value * CK,
        unit: Unit::Fs,
        evidence: Evidence {
            kind: EvidenceKind::Synthetic,
            document: "mechanism-test".into(),
            locator: "refresh suspension fixture".into(),
        },
    };
    c.self_refresh = Some(SelfRefreshConfig {
        minimum_stay: p(16),
        exit_delay: p(50),
        exit_mrs_delay: p(15),
        read_to_entry: p(10),
        command_disable: p(10),
        exit_mrs_delay_after_frequency_change: None,
    });
    c
}
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
/// Enqueues `command` at `at` CK cycles (not fs, unlike `issue` elsewhere).
fn issue_at_ck(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at * CK),
        commands: vec![input(id, command)],
        writes: vec![],
    })
    .unwrap();
}
#[test]
fn autonomous_audit_preserves_every_failed_bank_and_native_parameter_source() {
    let mut s = Simulator::new(config().validate().unwrap());
    s.run_until(SimTime(900 * CK - 1)).unwrap();
    let before = s.inspect().refresh_obligations;
    assert_eq!(before.len(), 32);
    for o in &before {
        assert_eq!(o.status, Status::Planned);
        assert_eq!(o.owner, Responsibility::Controller);
        assert_eq!(o.deadline, Some(SimTime(900 * CK)));
        assert_eq!(o.paused_at, None);
        let p = &o.evidence.parameters[0];
        assert_eq!(
            (p.name.as_str(), p.value, p.unit),
            ("tREFI", 100 * CK, Unit::Fs)
        );
        assert!(
            matches!(&p.origin, ParameterOrigin::Profile { field, evidence: Some(e) }
            if field == "refresh_accounting.interval" && e.kind == EvidenceKind::Synthetic)
        );
    }
    let bytes = s.snapshot_bytes("refresh-obligations").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "refresh-obligations").unwrap();
    for core in [&mut s, &mut restored] {
        assert!(
            core.run_until(SimTime(900 * CK))
                .unwrap_err()
                .contains("refresh obligation overdue")
        );
        let state = core.inspect();
        assert!(
            state
                .refresh_obligations
                .iter()
                .all(|o| matches!(o.status, Status::Failed { .. }))
        );
        let d = state.diagnostics.last().unwrap();
        assert_eq!(d.kind, DiagnosticKind::RefreshObligationFailed);
        assert_eq!(d.host_action, HostAction::Stop);
        assert!(d.evidence_complete);
        let failed: Vec<_> = d
            .causes
            .iter()
            .filter_map(|c| {
                if let Cause::RefreshAccounting(v) = c {
                    Some(v)
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(failed.len(), 32);
        for (v, prior) in failed.iter().zip(&before) {
            assert_eq!(v.bank, Some(prior.bank));
            assert_eq!(v.kind, AccountingFailure::EarlierDebt);
            assert_eq!(v.at, 900 * CK);
            assert_eq!((v.epoch, v.serviced, v.last), (0, 0, Some(0)));
        }
        assert!(d.rules.iter().any(|r| r == &before[0].evidence));
    }
    assert_eq!(
        s.snapshot_bytes("refresh-obligations").unwrap(),
        restored.snapshot_bytes("refresh-obligations").unwrap()
    );
}
#[test]
fn boundary_service_renews_only_its_targets_and_keeps_the_remaining_debt() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 899, "pc0", Command::RefreshAll { pc: 0 });
    issue_at_ck(&mut s, 900, "pc1", Command::RefreshAll { pc: 1 });
    s.run_until(SimTime(899 * CK)).unwrap();
    for o in s.inspect().refresh_obligations {
        assert_eq!(o.serviced, if o.bank.pc == 0 { 1 } else { 0 });
        assert_eq!(
            o.deadline,
            Some(SimTime(if o.bank.pc == 0 { 1000 * CK } else { 900 * CK }))
        );
    }
    s.run_until(SimTime(999 * CK)).unwrap();
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.serviced == 1 && o.status == Status::Planned)
    );
    assert!(s.run_until(SimTime(1000 * CK)).is_err());
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.serviced == 1 && matches!(o.status, Status::Failed { .. }))
    );
}
#[test]
fn self_refresh_suspends_debt_and_snapshot_resume_preserves_the_new_deadline() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 800, "sre", Command::SelfRefreshEnter);
    s.run_until(SimTime(2000 * CK - 1)).unwrap();
    let suspended = s.inspect().refresh_obligations;
    assert!(
        suspended
            .iter()
            .all(|o| o.paused_at == Some(SimTime(800 * CK))
                && o.serviced == 0
                && o.status == Status::Planned)
    );
    let bytes = s.snapshot_bytes("refresh-obligations").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "refresh-obligations").unwrap();
    for core in [&mut s, &mut restored] {
        issue_at_ck(core, 2000, "srx", Command::SelfRefreshExit);
        core.run_until(SimTime(2099 * CK)).unwrap();
        let resumed = core.inspect().refresh_obligations;
        assert!(resumed.iter().all(|o| o.paused_at.is_none()
            && o.serviced == 0
            && o.deadline == Some(SimTime(2100 * CK))
            && o.epoch == 1200 * CK));
        assert!(core.run_until(SimTime(2100 * CK)).is_err());
    }
    assert_eq!(
        s.snapshot_bytes("refresh-obligations").unwrap(),
        restored.snapshot_bytes("refresh-obligations").unwrap()
    );
}
#[test]
fn late_sre_query_and_actual_rejection_keep_identical_debt_evidence() {
    let mut s = Simulator::new(config().validate().unwrap());
    s.run_until(SimTime(899 * CK)).unwrap();
    let candidate = input("late-sre", Command::SelfRefreshEnter);
    let bytes = s.snapshot_bytes("refresh-obligations").unwrap();
    let query = s.evaluate(SimTime(900 * CK), &candidate).unwrap();
    assert_eq!(query.decision.status, DecisionStatus::NeedsAction);
    let debt: Vec<_> = query
        .decision
        .blockers
        .iter()
        .filter_map(|b| {
            if let DecisionEvidence::RefreshAccounting(v) = &b.evidence {
                Some(v.clone())
            } else {
                None
            }
        })
        .collect();
    assert_eq!(debt.len(), 32);
    assert_eq!(s.snapshot_bytes("refresh-obligations").unwrap(), bytes);
    // Table 30: the SRE decodes on its falling edge (900.5); the refresh
    // deadline at 900 is audited first, as on the pin path, which also
    // advances the core through the first edge before judging the entry.
    // The failure carries the same debt evidence as the query.
    issue_at_ck(&mut s, 900, "late-sre", Command::SelfRefreshEnter);
    assert!(s.run_until(SimTime(900 * CK + CK / 2)).is_err());
    let d = s.inspect().diagnostics.pop().unwrap();
    assert_eq!(d.kind, DiagnosticKind::RefreshObligationFailed);
    let actual: Vec<_> = d
        .causes
        .iter()
        .filter_map(|c| {
            if let Cause::RefreshAccounting(v) = c {
                Some(v.clone())
            } else {
                None
            }
        })
        .collect();
    assert_eq!(actual, debt);
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.paused_at.is_none() && o.serviced == 0)
    );
}
