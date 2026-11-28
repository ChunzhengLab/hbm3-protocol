//! Shared control decisions: accepted evidence, independent minima, and atomic
//! failures. Table 7 / Tables 108,111,112 are independent expectation anchors.
use hbm3_model::{
    config::{Config, Startup},
    contracts::{ControlEvent, FactKey},
    decision::{DecisionStatus as S, Evidence},
    device::{Command, CommandInput, InputBatch, Simulator},
    ieee1500::{Instruction, PortEvent},
    lifecycle::{InitAction, InitState},
    pins::Logic,
    response::Cause,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn core(startup: Startup) -> Simulator {
    let mut config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mbist.json")).unwrap();
    config.startup = startup;
    Simulator::new(config.validate().unwrap())
}
fn input(id: &str, action: InitAction) -> CommandInput {
    CommandInput {
        id: id.into(),
        command: Command::Initialize { action },
    }
}
fn port(id: &str, event: PortEvent) -> CommandInput {
    CommandInput {
        id: id.into(),
        command: Command::TestPort { event },
    }
}
fn commit(s: &mut Simulator, at: u64, candidate: CommandInput) -> Result<(), String> {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![candidate],
        writes: vec![],
        parities: vec![],
        ecs_cycles: vec![],
        ecc_reads: vec![],
    })
    .unwrap();
    s.run_until(SimTime(at))
}
fn references_resolve(s: &Simulator, decision: &hbm3_model::decision::CommandDecision) {
    let facts = s.inspect().control_facts;
    for blocker in &decision.blockers {
        assert!(!blocker.rule.source.is_empty());
        let Evidence::References(causes) = &blocker.evidence else {
            panic!("control blocker lacks causal references")
        };
        let references: Vec<_> = causes
            .iter()
            .filter_map(|c| {
                if let Cause::Fact(r) = c {
                    Some(r)
                } else {
                    None
                }
            })
            .collect();
        assert!(!references.is_empty());
        for reference in references {
            assert!(
                facts.iter().any(|f| &f.reference == reference),
                "unpublished cause {reference:?}"
            );
        }
    }
}
#[test]
fn reset_release_composes_pulse_and_static_minima_with_real_producers() {
    let mut s = core(Startup::Preinitialized);
    commit(
        &mut s,
        0,
        input("reset", InitAction::FunctionalReset { wrst_low: false }),
    )
    .unwrap();
    commit(&mut s, 499 * CK, input("static", InitAction::ClockStatic)).unwrap();
    let candidate = input("release", InitAction::ReleaseReset);
    let bytes = s.snapshot_bytes("control-query").unwrap();
    let query = s.evaluate(SimTime(500 * CK), &candidate).unwrap();
    assert_eq!(s.snapshot_bytes("control-query").unwrap(), bytes);
    assert_eq!(query.decision.status, S::BlockedUntil);
    assert_eq!(
        query.decision.conditional_earliest_start,
        Some(SimTime(1000 * CK))
    );
    assert!(query.decision.blockers.iter().any(
        |b| b.rule.rule == "tINIT2" && b.conditional_earliest_start == Some(SimTime(509 * CK))
    ));
    assert!(
        query
            .decision
            .blockers
            .iter()
            .any(|b| b.rule.rule == "tINIT1/tPW_RESET")
    );
    references_resolve(&s, &query.decision);
    assert!(
        query
            .decision
            .blockers
            .iter()
            .all(|b| !b.rule.parameters.is_empty())
    );
    commit(&mut s, 500 * CK, candidate).unwrap_err();
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    let inspect = s.inspect();
    let actual = inspect
        .diagnostics
        .last()
        .unwrap()
        .decision
        .as_ref()
        .unwrap();
    assert_eq!(actual.blockers, query.decision.blockers);
    // Receipt of the rejected request is evidence of the request only; no
    // execution or initialization fact may be published for it.
    assert!(
        !inspect
            .control_facts
            .iter()
            .any(|f| f.reference.operation == "release"
                && f.reference.fact != FactKey::InputObserved)
    );
}
#[test]
fn elapsed_time_cannot_create_missing_clock_evidence_and_restore_keeps_causes() {
    let mut s = core(Startup::Reset);
    commit(
        &mut s,
        0,
        input(
            "power",
            InitAction::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
        ),
    )
    .unwrap();
    let bytes = s.snapshot_bytes("missing-static").unwrap();
    let restored = Simulator::from_snapshot_bytes(&bytes, "missing-static").unwrap();
    let candidate = input("release", InitAction::ReleaseReset);
    let query = s.evaluate(SimTime(200_000 * CK), &candidate).unwrap();
    assert_eq!(query.decision.status, S::NeedsAction);
    assert_eq!(
        query,
        restored
            .evaluate(SimTime(200_000 * CK), &candidate)
            .unwrap()
    );
    references_resolve(&s, &query.decision);
    commit(&mut s, CK, input("static", InitAction::ClockStatic)).unwrap();
    let allowed = s.evaluate(SimTime(200_000 * CK), &candidate).unwrap();
    assert_eq!(allowed.decision.status, S::Allowed);
    assert!(!allowed.decision.coverage.physical_sampling);
    commit(&mut s, 200_000 * CK, candidate).unwrap();
    assert_eq!(s.initialization_state(), InitState::PrechargedPowerDown);
    let fact = s
        .inspect()
        .control_facts
        .into_iter()
        .find(|f| {
            f.reference.operation == "release" && matches!(f.event, ControlEvent::Initialization(_))
        })
        .unwrap();
    assert!(fact.constraints.iter().any(|r| r.rule == "tINIT2"));
    assert!(fact.dependencies.iter().any(|r| r.operation == "static"));
}
#[test]
fn initial_exit_collects_init3_and_actual_clock_minimum() {
    let mut s = core(Startup::Preinitialized);
    commit(
        &mut s,
        0,
        input("reset", InitAction::FunctionalReset { wrst_low: false }),
    )
    .unwrap();
    commit(&mut s, CK, input("static", InitAction::ClockStatic)).unwrap();
    commit(
        &mut s,
        1000 * CK,
        input("release", InitAction::ReleaseReset),
    )
    .unwrap();
    commit(&mut s, 1001 * CK, input("pde", InitAction::DrivePdeCnop)).unwrap();
    commit(&mut s, 1003 * CK, input("clock", InitAction::StartClock)).unwrap();
    let candidate = input("exit", InitAction::ExitPowerDown { wdqs_static: true });
    let q = s.evaluate(SimTime(1004 * CK), &candidate).unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    for rule in ["tINIT3", "tINIT4"] {
        assert!(q.decision.blockers.iter().any(|b| b.rule.rule == rule));
    }
    let clock = q
        .decision
        .blockers
        .iter()
        .find(|b| b.rule.rule == "tINIT4")
        .unwrap();
    assert_eq!(clock.conditional_earliest_start, Some(SimTime(1013 * CK)));
    assert!(
        clock
            .rule
            .parameters
            .iter()
            .any(|p| p.name == "CK" && p.value == CK)
    );
    references_resolve(&s, &q.decision);
    commit(&mut s, 1004 * CK, candidate).unwrap_err();
    assert_eq!(s.initialization_state(), InitState::PrechargedPowerDown);
}
fn load(s: &mut Simulator, opcode: u16) -> u64 {
    commit(
        s,
        0,
        port(
            "wir-idle",
            PortEvent::Rising {
                select_wir: true,
                capture: false,
                shift: false,
                input: Logic::Zero,
            },
        ),
    )
    .unwrap();
    for bit in 0..13 {
        commit(
            s,
            (bit + 1) * CK,
            port(
                &format!("wir-{bit}"),
                PortEvent::Rising {
                    select_wir: true,
                    capture: false,
                    shift: true,
                    input: if opcode & (1 << bit) != 0 {
                        Logic::One
                    } else {
                        Logic::Zero
                    },
                },
            ),
        )
        .unwrap();
    }
    14 * CK
}
#[test]
fn wrapper_query_matches_real_commit_unknown_is_not_allowed_and_rfu_is_bypass() {
    for (opcode, expected) in [(3, S::Allowed), (1, S::Unsupported)] {
        let mut s = core(Startup::Preinitialized);
        let at = load(&mut s, opcode);
        let candidate = port(
            "update",
            PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        );
        let before = s.snapshot_bytes("port-query").unwrap();
        let query = s.evaluate(SimTime(at), &candidate).unwrap();
        assert_eq!(query.decision.status, expected);
        assert_eq!(s.snapshot_bytes("port-query").unwrap(), before);
        references_resolve(&s, &query.decision);
        if expected == S::Allowed {
            commit(&mut s, at, candidate).unwrap();
            assert_eq!(s.inspect().test_port.instruction, Instruction::Bypass);
        } else {
            commit(&mut s, at, candidate).unwrap_err();
            assert_eq!(
                s.inspect()
                    .diagnostics
                    .last()
                    .unwrap()
                    .decision
                    .as_ref()
                    .unwrap()
                    .blockers,
                query.decision.blockers
            );
        }
    }
    let mut s = core(Startup::Preinitialized);
    load(&mut s, 5);
    for index in 0..6 {
        commit(
            &mut s,
            (14 + index) * CK,
            port(
                &format!("unknown-{index}"),
                PortEvent::Rising {
                    select_wir: true,
                    capture: false,
                    shift: true,
                    input: Logic::X,
                },
            ),
        )
        .unwrap();
    }
    let candidate = port(
        "update",
        PortEvent::Falling {
            select_wir: true,
            update: true,
        },
    );
    let q = s.evaluate(SimTime(20 * CK), &candidate).unwrap();
    assert_eq!(q.decision.status, S::Indeterminate);
    references_resolve(&s, &q.decision);
}
#[test]
fn failed_normalized_wrapper_clear_does_not_change_either_reset_source() {
    let mut s = core(Startup::Preinitialized);
    let at = load(&mut s, 5);
    commit(
        &mut s,
        at,
        port(
            "load-reset",
            PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        ),
    )
    .unwrap();
    commit(
        &mut s,
        at + CK,
        port(
            "wdr-select",
            PortEvent::Rising {
                select_wir: false,
                capture: false,
                shift: false,
                input: Logic::Zero,
            },
        ),
    )
    .unwrap();
    commit(
        &mut s,
        at + 2 * CK,
        port(
            "wdr-one",
            PortEvent::Rising {
                select_wir: false,
                capture: false,
                shift: true,
                input: Logic::One,
            },
        ),
    )
    .unwrap();
    let asserted = at + 3 * CK;
    commit(
        &mut s,
        asserted,
        port(
            "assert",
            PortEvent::Falling {
                select_wir: false,
                update: true,
            },
        ),
    )
    .unwrap();
    let before = s.inspect();
    let candidate = input(
        "bad-functional",
        InitAction::FunctionalReset { wrst_low: true },
    );
    let q = s.evaluate(SimTime(asserted + CK), &candidate).unwrap();
    assert_eq!(q.decision.status, S::BlockedUntil);
    assert!(q.decision.blockers.iter().any(|b| b.rule.rule == "tRES"));
    references_resolve(&s, &q.decision);
    commit(&mut s, asserted + CK, candidate).unwrap_err();
    assert_eq!(s.initialization_state(), before.initialization);
    assert_eq!(s.inspect().test_port, before.test_port);
    // Only the receipt of the rejected request is added; no effect is committed.
    let without_receipt = |facts: Vec<hbm3_model::contracts::ControlFact>| {
        facts
            .into_iter()
            .filter(|f| {
                !(f.reference.operation == "bad-functional"
                    && f.reference.fact == FactKey::InputObserved)
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(
        without_receipt(s.inspect().control_facts),
        before.control_facts
    );
    // Rejected external reset must not remain asserted in the saved lifecycle.
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("failed-reset").unwrap(), "failed-reset")
            .unwrap();
    assert_eq!(
        without_receipt(restored.inspect().control_facts),
        before.control_facts
    );
    assert_eq!(restored.initialization_state(), InitState::ResetHeld);
    assert!(restored.run_until(SimTime(asserted + 2000 * CK)).is_err()); // StrictStop is retained.
}
#[test]
fn queried_control_never_executes_queued_input_and_missing_parameters_do_not_pass() {
    let mut s = core(Startup::Reset);
    let pending = input(
        "power",
        InitAction::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
    );
    s.enqueue_batch(InputBatch {
        at: SimTime(0),
        commands: vec![pending],
        writes: vec![],
        parities: vec![],
        ecs_cycles: vec![],
        ecc_reads: vec![],
    })
    .unwrap();
    let q = s
        .evaluate(SimTime(CK), &input("static", InitAction::ClockStatic))
        .unwrap();
    assert!(
        q.decision
            .blockers
            .iter()
            .any(|b| b.status == S::Indeterminate)
    );
    assert_eq!(s.initialization_state(), InitState::Unpowered);
    // The queued input is only receipted; the query executed nothing.
    let facts = s.inspect().control_facts;
    assert!(
        !facts
            .iter()
            .any(|f| matches!(f.event, ControlEvent::Initialization(_)))
    );
    assert!(
        facts
            .iter()
            .filter(|f| f.reference.fact != FactKey::Configuration)
            .all(|f| f.reference.operation == "power" && f.reference.fact == FactKey::InputObserved)
    );
    let config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    let s = Simulator::new(config.validate().unwrap());
    let q = s
        .evaluate(
            SimTime(0),
            &input("reset", InitAction::FunctionalReset { wrst_low: false }),
        )
        .unwrap();
    assert_eq!(q.decision.status, S::Unsupported);
    assert!(
        !s.inspect()
            .control_facts
            .iter()
            .any(|f| matches!(f.event, ControlEvent::Initialization(_)))
    );
    assert_eq!(
        s.inspect().control_facts[0].reference.fact,
        FactKey::Configuration
    );
}
#[test]
fn table108_note1_every_rfu_opcode_updates_to_bypass() {
    // Table 108 (REF:12911–13180), by hand: opcodes 03h, 04h, 0Ch and
    // 1Ch–3Fh are RFU; note 1 sends an unsupported encoding to BYPASS. Codes
    // the simulator does not model (e.g. 01h) stay Unsupported instead.
    let rfu = [0x03u16, 0x04, 0x0c].into_iter().chain(0x1c..=0x3f);
    for opcode in rfu {
        let mut s = core(Startup::Preinitialized);
        let at = load(&mut s, opcode);
        commit(
            &mut s,
            at,
            port(
                "update",
                PortEvent::Falling {
                    select_wir: true,
                    update: true,
                },
            ),
        )
        .unwrap();
        assert_eq!(
            s.inspect().test_port.instruction,
            Instruction::Bypass,
            "{opcode:#x}"
        );
    }
}
