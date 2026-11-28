//! Composite acceptance, using independent Table 33/93 and Figure 18 bounds.
//! Synthetic values exercise mechanisms; these are not device compliance tests.
use hbm3_model::{
    config::{Config, Timing},
    contracts::{EvaluationStatus, FactKey, PendingInput},
    decision::{DecisionStatus as S, Domain, Evidence},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
    response::Cause,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    c.timings.get_mut(&Timing::Wr).unwrap().value = 20 * CK;
    c.auto_precharge.as_mut().unwrap().wr_cycles = 20;
    let pd: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap();
    c.power_down = pd.power_down;
    c.features.push("power_down".into());
    c
}
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
fn batch(at: u64, candidate: CommandInput) -> InputBatch {
    InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![candidate],
        writes: vec![],
    }
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(batch(at, input(id, command))).unwrap();
}
fn active() -> Simulator {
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
    s.run_until(SimTime(71 * CK)).unwrap();
    s
}
fn write_setup(automatic: bool) -> Simulator {
    let mut s = active();
    issue(
        &mut s,
        100 * CK,
        "w",
        if automatic {
            Command::WriteAuto {
                bank: bank(0, 0),
                column: 0,
            }
        } else {
            Command::Write {
                bank: bank(0, 0),
                column: 0,
            }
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
                transfer: "w".into(),
                index,
                beat: Beat {
                    value: index.into(),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
    s.run_until(SimTime(101 * CK)).unwrap();
    s
}
#[test]
fn state_and_all_timing_blockers_share_the_actual_decision() {
    let mut s = active();
    let candidate = input(
        "again",
        Command::Activate {
            bank: bank(0, 0),
            row: 8,
        },
    );
    let before = s.snapshot_bytes("composite").unwrap();
    let query = s.evaluate(SimTime(72 * CK), &candidate).unwrap();
    assert_eq!(s.snapshot_bytes("composite").unwrap(), before);
    assert_eq!(query.decision.status, S::NeedsAction);
    assert!(
        query
            .decision
            .blockers
            .iter()
            .any(|b| matches!(b.evidence, Evidence::State(_)))
    );
    assert!(
        query
            .decision
            .timing
            .violations
            .iter()
            .any(|v| v.rule == "Rc")
    );
    assert_eq!(
        query.decision.conditional_earliest_start,
        Some(SimTime(100 * CK))
    );
    s.enqueue_if_version(batch(72 * CK, candidate), &query.state_version)
        .unwrap();
    assert!(s.run_until(SimTime(73 * CK)).is_err());
    let actual = s.diagnostics().last().unwrap().decision.as_ref().unwrap();
    assert_eq!(actual.states, query.decision.states);
    assert_eq!(actual.timing, query.decision.timing);
    assert_eq!(actual.blockers, query.decision.blockers);
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 7 });
}
#[test]
fn pre_reports_data_and_array_timing_without_early_return() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        100 * CK,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    issue(
        &mut s,
        111 * CK,
        "w",
        Command::Write {
            bank: bank(0, 0),
            column: 0,
        },
    );
    s.run_until(SimTime(112 * CK)).unwrap();
    let pre = input("pre", Command::Precharge { bank: bank(0, 0) });
    let query = s.evaluate(SimTime(114 * CK), &pre).unwrap();
    assert_eq!(query.decision.status, S::Indeterminate);
    assert_eq!(query.decision.data.status, EvaluationStatus::Indeterminate);
    let pending = &query.decision.data.blockers[0].pending_inputs;
    assert_eq!(pending.len(), 8);
    for (index, cause) in pending.iter().enumerate() {
        assert!(
            matches!(cause, PendingInput::Beat { obligation, at, evidence }
            if obligation.operation == "w" && obligation.index as usize == index
            && at.0 == 115 * CK + index as u64 * CK / 4
            && evidence.source.contains("6.3.3.3"))
        );
    }
    assert!(
        query
            .decision
            .timing
            .violations
            .iter()
            .any(|v| v.rule == "Ras")
    );
    assert_eq!(
        query.decision.conditional_earliest_start,
        Some(SimTime(137 * CK))
    );
    s.enqueue_batch(batch(114 * CK, pre)).unwrap();
    assert!(s.run_until(SimTime(114 * CK)).is_err());
    let d = s.diagnostics().last().unwrap();
    assert_eq!(d.decision.as_ref().unwrap().data, query.decision.data);
    assert_eq!(d.timing, query.decision.timing.violations);
    assert!(d.causes.iter().any(
        |c| matches!(c, Cause::Fact(f) if f.operation == "w" && f.fact == FactKey::RowCloseReady)
    ));
    for pending in pending {
        assert!(d.causes.contains(&Cause::PendingInput(pending.clone())));
    }
}

#[test]
fn pending_input_explanation_tracks_receipts_and_survives_snapshot() {
    let mut s = write_setup(false);
    let pre = input("pre", Command::Precharge { bank: bank(0, 0) });
    for received in 0..=8 {
        if received > 0 {
            s.run_until(SimTime(104 * CK + (received - 1) * CK / 4))
                .unwrap();
        }
        let before = s.snapshot_bytes("pending-inputs").unwrap();
        let query = s.evaluate(SimTime(126 * CK), &pre).unwrap();
        assert_eq!(s.snapshot_bytes("pending-inputs").unwrap(), before);
        let restored = Simulator::from_snapshot_bytes(&before, "pending-inputs").unwrap();
        assert_eq!(restored.evaluate(SimTime(126 * CK), &pre).unwrap(), query);
        let remaining: Vec<_> = query
            .decision
            .data
            .blockers
            .iter()
            .flat_map(|b| b.pending_inputs.iter())
            .filter_map(|cause| match cause {
                PendingInput::Beat { obligation, .. } => Some(obligation.index),
                _ => None,
            })
            .collect();
        assert_eq!(remaining, (received as u8..8).collect::<Vec<_>>());
        assert_eq!(
            query.decision.status,
            if received == 8 {
                S::Allowed
            } else {
                S::Indeterminate
            }
        );
    }
}
#[test]
fn activation_projects_precharge_completion_at_second_rising_edge() {
    let mut s = active();
    issue(
        &mut s,
        100 * CK,
        "p",
        Command::Precharge { bank: bank(0, 0) },
    );
    s.run_until(SimTime(100 * CK)).unwrap();
    let candidate = input(
        "next",
        Command::Activate {
            bank: bank(0, 0),
            row: 9,
        },
    );
    let early = s.evaluate(SimTime(108 * CK), &candidate).unwrap();
    assert_eq!(early.decision.status, S::BlockedUntil);
    assert_eq!(
        early.decision.conditional_earliest_start,
        Some(SimTime(109 * CK))
    );
    let exact = s.evaluate(SimTime(109 * CK), &candidate).unwrap();
    assert_eq!(exact.decision.status, S::Allowed);
    assert!(exact.decision.states[0].projected);
    assert_eq!(exact.decision.states[0].at, SimTime(110 * CK));
    s.enqueue_if_version(batch(109 * CK, candidate), &exact.state_version)
        .unwrap();
    s.run_until(SimTime(110 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 9 });
}
#[test]
fn future_read_ap_changes_state_without_executing_events_in_the_query() {
    let mut s = active();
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
    let before = s.snapshot_bytes("ap").unwrap();
    let read = s
        .evaluate(
            SimTime(115 * CK),
            &input(
                "read",
                Command::Read {
                    bank: bank(0, 0),
                    column: 1,
                },
            ),
        )
        .unwrap();
    assert_eq!(read.decision.status, S::NeedsAction);
    assert_eq!(read.decision.states[0].observed, BankState::Idle);
    let act = input(
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 8,
        },
    );
    let q = s.evaluate(SimTime(113 * CK), &act).unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    assert_eq!(s.snapshot_bytes("ap").unwrap(), before);
    s.enqueue_if_version(batch(113 * CK, act), &q.state_version)
        .unwrap();
    s.run_until(SimTime(114 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 8 });
}
#[test]
fn queued_write_beats_cannot_confirm_future_ap_or_pde() {
    let mut s = write_setup(true);
    let act = input(
        "next",
        Command::Activate {
            bank: bank(0, 0),
            row: 9,
        },
    );
    let q = s.evaluate(SimTime(135 * CK), &act).unwrap();
    assert_eq!(q.decision.status, S::Indeterminate);
    assert!(!q.decision.states[0].certain);
    let pde = input("pde", Command::PowerDownEnter);
    assert_eq!(
        s.evaluate(SimTime(137 * CK), &pde).unwrap().decision.status,
        S::Indeterminate
    );
    s.run_until(SimTime(107 * CK)).unwrap();
    let q = s.evaluate(SimTime(135 * CK), &act).unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    assert_eq!(
        s.evaluate(SimTime(137 * CK), &pde).unwrap().decision.status,
        S::Allowed
    );
    s.enqueue_if_version(batch(135 * CK, act), &q.state_version)
        .unwrap();
    s.run_until(SimTime(136 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 9 });
}
#[test]
fn pending_related_commands_are_unknown_but_independent_row_column_work_remains_allowed() {
    let mut s = active();
    issue(
        &mut s,
        100 * CK,
        "pending_read",
        Command::Read {
            bank: bank(0, 0),
            column: 0,
        },
    );
    let same = s
        .evaluate(
            SimTime(101 * CK),
            &input("pre", Command::Precharge { bank: bank(0, 0) }),
        )
        .unwrap();
    assert_eq!(same.decision.status, S::Indeterminate);
    let independent = input(
        "other",
        Command::Activate {
            bank: bank(1, 0),
            row: 3,
        },
    );
    let q = s.evaluate(SimTime(99 * CK), &independent).unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    s.enqueue_if_version(batch(99 * CK, independent), &q.state_version)
        .unwrap();
    s.run_until(SimTime(110 * CK)).unwrap();
    assert_eq!(s.bank(bank(1, 0)), BankState::Active { row: 3 });
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .count(),
        8
    );
}
#[test]
fn state_version_tracks_input_and_evidence_but_not_log_drain_and_survives_snapshot() {
    let mut s = write_setup(false);
    let q = s
        .evaluate(
            SimTime(130 * CK),
            &input("pre", Command::Precharge { bank: bank(0, 0) }),
        )
        .unwrap();
    s.drain_observations();
    assert_eq!(s.state_version().unwrap(), q.state_version);
    let copy = Simulator::from_snapshot_bytes(&s.snapshot_bytes("view").unwrap(), "view").unwrap();
    assert_eq!(copy.state_version().unwrap(), q.state_version);
    s.run_until(SimTime(107 * CK)).unwrap();
    let before = s.snapshot_bytes("stale").unwrap();
    assert!(
        s.enqueue_if_version(batch(130 * CK, q.candidate), &q.state_version)
            .unwrap_err()
            .contains("stale")
    );
    assert_eq!(s.snapshot_bytes("stale").unwrap(), before);
    let version = s.state_version().unwrap();
    issue(&mut s, 140 * CK, "nop", Command::RowNop);
    assert_ne!(s.state_version().unwrap(), version);
}
#[test]
fn command_bus_edges_and_power_exit_bounds_use_the_same_admission_rules() {
    let mut s = active();
    let pre = input("p", Command::Precharge { bank: bank(1, 0) });
    let edge = s.evaluate(SimTime(100 * CK + 1), &pre).unwrap();
    assert_eq!(edge.decision.status, S::BlockedUntil);
    assert_eq!(
        edge.decision.conditional_earliest_start,
        Some(SimTime(100 * CK + CK / 2))
    );
    s.enqueue_batch(batch(100 * CK + 1, pre)).unwrap();
    assert!(
        s.run_until(SimTime(101 * CK))
            .unwrap_err()
            .contains("invalid CK edge")
    );
    assert_eq!(
        s.diagnostics()
            .last()
            .unwrap()
            .decision
            .as_ref()
            .unwrap()
            .blockers,
        edge.decision.blockers
    );
    let mut s = active();
    issue(&mut s, 100 * CK, "pde", Command::PowerDownEnter);
    // PDE spans R/F (Table 30) and takes effect when its falling edge decodes.
    s.run_until(SimTime(100 * CK + CK / 2)).unwrap();
    let exit = input("pdx", Command::PowerDownExit);
    assert_eq!(
        s.evaluate(SimTime(115 * CK), &exit)
            .unwrap()
            .decision
            .conditional_earliest_start,
        Some(SimTime(116 * CK))
    );
    issue(&mut s, 116 * CK, "pdx", Command::PowerDownExit);
    s.run_until(SimTime(116 * CK)).unwrap();
    let candidate = input(
        "act",
        Command::Activate {
            bank: bank(1, 0),
            row: 0,
        },
    );
    let q = s.evaluate(SimTime(125 * CK), &candidate).unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert_eq!(
        q.decision.conditional_earliest_start,
        Some(SimTime(126 * CK))
    );
    assert_eq!(
        s.evaluate(SimTime(126 * CK), &candidate)
            .unwrap()
            .decision
            .status,
        S::Allowed
    );
}
#[test]
fn scope_is_explicit_and_missing_state_is_not_reported_as_allowed() {
    let s = Simulator::new(config().validate().unwrap());
    let read = s
        .evaluate(
            SimTime(100 * CK),
            &input(
                "r",
                Command::Read {
                    bank: bank(0, 0),
                    column: 0,
                },
            ),
        )
        .unwrap();
    assert_eq!(read.decision.status, S::NeedsAction);
    assert!(read.decision.timing.violations.is_empty());
    assert!(
        read.decision
            .coverage
            .evaluated_domains
            .contains(&Domain::BankState)
    );
    assert!(!read.decision.coverage.physical_sampling);
    assert!(!read.decision.coverage.simultaneous_peers);
    for command in [
        Command::RefreshAll { pc: 0 },
        Command::ModeRegisterSet {
            address: 6,
            value: 0,
        },
        Command::SelfRefreshEnter,
    ] {
        let q = s
            .evaluate(SimTime(100 * CK), &input("other", command))
            .unwrap();
        assert_eq!(q.decision.status, S::Unsupported);
        assert!(q.decision.coverage.unsupported_command);
    }
    let configured: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap();
    let enabled = Simulator::new(configured.validate().unwrap());
    let q = enabled
        .evaluate(
            SimTime(100 * CK),
            &input("ref", Command::RefreshBank { bank: bank(0, 0) }),
        )
        .unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    assert!(
        q.decision
            .coverage
            .evaluated_domains
            .contains(&Domain::RefreshRounds)
    );
    let q = enabled
        .evaluate(
            SimTime(100 * CK),
            &input(
                "init",
                Command::Initialize {
                    action: hbm3_model::lifecycle::InitAction::ClockStatic,
                },
            ),
        )
        .unwrap();
    // Initialization has migrated to the composite decision: a ready device
    // reports why the action is not applicable instead of "not migrated".
    assert_ne!(q.decision.status, S::Allowed);
    assert!(
        q.decision
            .coverage
            .evaluated_domains
            .contains(&Domain::Initialization)
    );
    assert!(!q.decision.blockers.is_empty());
    assert!(
        q.decision
            .blockers
            .iter()
            .all(|b| !b.rule.source.is_empty() && !b.detail.contains("not migrated"))
    );
}

#[test]
fn reserved_row_edges_and_table32_restrictions_are_visible_before_commit() {
    let mut s = active();
    issue(
        &mut s,
        100 * CK,
        "new_act",
        Command::Activate {
            bank: bank(1, 0),
            row: 1,
        },
    );
    s.run_until(SimTime(100 * CK)).unwrap();
    let q = s
        .evaluate(SimTime(100 * CK + CK / 2), &input("nop", Command::RowNop))
        .unwrap();
    // ACT has already reserved this edge. Its later decode cannot affect this
    // RNOP before 100.5 ns, so the known slot conflict is a time blocker.
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert!(q.decision.blockers.iter().any(|b| matches!(&b.evidence, Evidence::CommandSlot { owner, at, .. } if owner == "new_act" && *at == SimTime(100*CK+CK/2))));
    s.run_until(SimTime(101 * CK)).unwrap();
    let same = s
        .evaluate(
            SimTime(101 * CK + CK / 2),
            &input("same", Command::Precharge { bank: bank(1, 0) }),
        )
        .unwrap();
    assert!(
        same.decision
            .blockers
            .iter()
            .any(|b| b.rule.rule == "Table 32 PRE edge")
    );
    let other = input("other", Command::Precharge { bank: bank(1, 4) });
    let q = s.evaluate(SimTime(101 * CK + CK / 2), &other).unwrap();
    assert_eq!(q.decision.status, S::Allowed);
    s.enqueue_if_version(batch(101 * CK + CK / 2, other), &q.state_version)
        .unwrap();
    s.run_until(SimTime(102 * CK)).unwrap();
}
