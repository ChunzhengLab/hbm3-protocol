//! Low-power regressions. Oracles are JESD238B.01 §6.3.4.1/2, Table 30,
//! and docs/standards-and-limits.md and docs/architecture.md, not Simulator::evaluate or the independent checker.
//! Parameters are synthetic; these tests do not certify device compliance.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup, ViolationPolicy},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Observation, Simulator},
    lifecycle::InitState,
    pins::{Driver, Logic, PinDrive},
    response::{Cause, DeviceConsequence, DiagnosticKind, HostAction},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const NS: u64 = 1_000_000;
const HALF: u64 = NS / 2;
const UI: u64 = NS / 4;
const BANK: BankKey = BankKey {
    pc: 0,
    sid: 0,
    bank: 0,
};

fn simulator(policy: ViolationPolicy) -> Simulator {
    let mut config: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-self-refresh.json"
    ))
    .unwrap();
    config.refresh_accounting = None;
    config.violation_policy = policy;
    Simulator::new(config.validate().unwrap())
}

fn enqueue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })
    .unwrap();
}

fn assert_one_sre_rejection(s: &Simulator, log: &[Observation], action: HostAction) {
    let rejected: Vec<_> = s
        .diagnostics()
        .iter()
        .filter(|d| {
            d.causes
                .iter()
                .any(|c| matches!(c, Cause::Command { operation, .. } if operation == "sre"))
        })
        .collect();
    assert_eq!(
        rejected.len(),
        1,
        "SRE must be rejected only once: {rejected:#?}"
    );
    let d = rejected[0];
    assert_eq!(d.at, SimTime(2 * NS));
    assert_eq!(d.kind, DiagnosticKind::CandidateRejected);
    assert_eq!(d.host_action, action);
    assert_eq!(
        d.consequence,
        DeviceConsequence::CandidatesRejected {
            operations: vec!["sre".into()]
        }
    );
    assert!(d.causes.contains(&Cause::Command {
        operation: "sre".into(),
        start: SimTime(2 * NS),
    }));
    assert!(
        !log.iter().any(|o| o.id == "sre"
            && matches!(o.kind.as_str(), "PowerStateChanged" | "CommandCommitted")),
        "a rejected SRE cannot revive at its second edge: {log:#?}"
    );
    // Check the legacy violation stream as well as structured diagnostics.
    let violations: Vec<_> = log.iter().filter(|o| o.kind == "Violation").collect();
    assert_eq!(violations.len(), 1, "duplicate rejection: {violations:#?}");
    assert_eq!(violations[0].at, SimTime(2 * NS));
    assert!(!s.inspect().self_refresh);
}

#[test]
fn r1_rejected_sre_releases_second_edge_slot_and_never_revives() {
    let mut s = simulator(ViolationPolicy::RejectAndContinue);
    // PRE on an idle bank is legal (docs/standards-and-limits.md; §6.3.2.3). Its tRP=10 ns
    // makes SRE@2 ns illegal: §6.3.4.2 requires precharge to be complete.
    enqueue(&mut s, 0, "pre-prefix", Command::Precharge { bank: BANK });
    enqueue(&mut s, 2 * NS, "sre", Command::SelfRefreshEnter);
    enqueue(
        &mut s,
        2 * NS + HALF,
        "pre",
        Command::Precharge { bank: BANK },
    );
    s.run_until(SimTime(3 * NS)).unwrap();
    let mut log = s.drain_observations();
    assert_one_sre_rejection(&s, &log, HostAction::Continue);
    // Table 30 allows falling-edge PREpb. Repeating PRE during precharge
    // is legal; 2.5 ns also satisfies this fixture's tPPD=2 ns.
    let pre: Vec<_> = log
        .iter()
        .filter(|o| o.id == "pre" && o.kind == "CommandCommitted")
        .collect();
    assert_eq!(
        pre.len(),
        1,
        "the rejected SRE must release its slot: {log:#?}"
    );
    assert_eq!(pre[0].at, SimTime(2 * NS + HALF));
    assert_eq!(s.diagnostics().len(), 1);
    assert_eq!(
        s.bank(BANK),
        BankState::Precharging {
            until: 12 * NS + HALF
        }
    );
    assert!(!s.stopped());
    // Pass both the old and replacement PRE completion, and SRE's former
    // tCPDED horizon: cancellation must not merely defer the duplicate.
    s.run_until(SimTime(13 * NS)).unwrap();
    log.extend(s.drain_observations());
    assert_one_sre_rejection(&s, &log, HostAction::Continue);
    assert_eq!(s.bank(BANK), BankState::Idle);
}

#[test]
fn r1_act_then_illegal_sre_is_rejected_once() {
    let mut s = simulator(ViolationPolicy::RejectAndContinue);
    // Unlike PDE (§6.3.4.1), SRE cannot enter with an active bank
    // (§6.3.4.2). ACT@0 completes decoding at 1 ns (Table 30).
    enqueue(&mut s, 0, "act", Command::Activate { bank: BANK, row: 7 });
    enqueue(&mut s, 2 * NS, "sre", Command::SelfRefreshEnter);
    s.run_until(SimTime(3 * NS)).unwrap();
    let mut log = s.drain_observations();
    assert!(
        log.iter()
            .any(|o| o.id == "act" && o.kind == "CommandCommitted")
    );
    assert_one_sre_rejection(&s, &log, HostAction::Continue);
    assert_eq!(s.bank(BANK), BankState::Active { row: 7 });
    s.run_until(SimTime(13 * NS)).unwrap();
    log.extend(s.drain_observations());
    assert_one_sre_rejection(&s, &log, HostAction::Continue);
    assert_eq!(s.diagnostics().len(), 1);
}

#[test]
fn r2_strict_first_edge_verdict_is_independent_of_prequeued_future_pre() {
    // Both the illegal and legal control prevent equality-by-rejecting-all.
    // Future PRE is input, not a fact at SRE's first edge (docs/standards-and-limits.md and docs/architecture.md).
    for precharging in [true, false] {
        let run = |prequeued: bool| {
            let mut s = simulator(ViolationPolicy::StrictStop);
            if precharging {
                enqueue(&mut s, 0, "pre-prefix", Command::Precharge { bank: BANK });
            }
            enqueue(&mut s, 2 * NS, "sre", Command::SelfRefreshEnter);
            if prequeued {
                enqueue(
                    &mut s,
                    2 * NS + HALF,
                    "pre",
                    Command::Precharge { bank: BANK },
                );
            }
            let result = s.run_until(SimTime(2 * NS));
            let log = s.drain_observations();
            (s, log, result)
        };
        let (a, al, ar) = run(false);
        let (b, bl, br) = run(true);
        assert_eq!(
            ar.is_err(),
            precharging,
            "standalone first-edge verdict: {ar:?}"
        );
        assert_eq!(
            ar, br,
            "future PRE changed SRE@2 ns, precharging={precharging}"
        );
        assert_eq!(a.diagnostics(), b.diagnostics());
        assert_eq!(a.inspect().now, SimTime(2 * NS));
        assert_eq!(b.inspect().now, SimTime(2 * NS));
        assert_eq!(a.bank(BANK), b.bank(BANK));
        assert_eq!(a.stopped(), precharging);
        assert_eq!(b.stopped(), precharging);
        if precharging {
            assert_one_sre_rejection(&a, &al, HostAction::Stop);
            assert_one_sre_rejection(&b, &bl, HostAction::Stop);
        } else {
            assert!(a.diagnostics().is_empty());
            assert!(!a.inspect().self_refresh && !b.inspect().self_refresh);
        }
        for log in [&al, &bl] {
            assert!(
                !log.iter().any(|o| {
                    matches!(o.id.as_str(), "sre" | "pre")
                        && matches!(o.kind.as_str(), "CommandCommitted" | "PowerStateChanged")
                }),
                "Table 30 second edge and PRE@2.5 ns have not happened: {log:#?}"
            );
        }
        // StrictStop deliberately leaves the future PRE unprocessed after
        // the illegal SRE. R1 checks its own 2.5 ns verdict under Continue.
    }
}

type Drives = BTreeMap<u64, Vec<PinDrive>>;
fn drive(events: &mut Drives, at: u64, pin: impl Into<String>, value: Logic) {
    events.entry(at).or_default().push(PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    });
}
fn level(bit: bool) -> Logic {
    if bit { Logic::One } else { Logic::Zero }
}

/// RESET_n at `reset` during a four-beat PC0 WRITE (beats from 18 ns); the
/// session runs to 21 ns, optionally through a snapshot taken at the reset.
fn reset_inside_write(reset: u64, restore_after_reset: bool) -> (Vec<Observation>, ActPinSession) {
    let mut config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    config.startup = Startup::Preinitialized;
    config.wsp = None;
    config.features.retain(|f| f != "mbist");
    let mut session = ActPinSession::with_data_strobes(
        config.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic reset-truncated WRITE hold".into(),
    )
    .unwrap();
    let mut events = Drives::new();
    for (pin, bit) in [
        ("RESET_n", true),
        ("WRST_n", false),
        ("CK_t", false),
        ("CK_c", true),
        ("WDQS0_t", false),
        ("WDQS0_c", true),
        ("WDQS1_t", false),
        ("WDQS1_c", true),
    ] {
        drive(&mut events, 0, pin, level(bit));
    }
    // Manual Tables 30/31 transcription: ACT PC0/bank0/row0 at 2 ns,
    // WRITE PC0/bank0/column0 at 14 ns. V bits are valid LOW.
    for half in 2..=37 {
        let at = half * HALF;
        let row: [bool; 10] = match half {
            4 => [
                false, true, true, false, false, false, false, false, false, false,
            ],
            5 | 6 => [
                true, true, false, false, false, false, false, false, false, false,
            ],
            _ => [
                true, true, true, true, false, false, false, false, false, false,
            ],
        };
        let column: [bool; 8] = match half {
            28 => [true, false, false, false, false, false, false, false],
            29 => [false; 8],
            _ => [true, true, true, false, false, false, false, false],
        };
        for (bit, value) in row.into_iter().enumerate() {
            drive(&mut events, at - 20_000, format!("R{bit}"), level(value));
        }
        for (bit, value) in column.into_iter().enumerate() {
            drive(&mut events, at - 20_000, format!("C{bit}"), level(value));
        }
        for pin in ["APAR", "ARFU"] {
            drive(&mut events, at - 20_000, pin, Logic::Zero);
        }
        drive(&mut events, at, "CK_t", level(half % 2 == 0));
        drive(&mut events, at, "CK_c", level(half % 2 != 0));
    }
    // §6.3.3.3: WL=4, WDQS preamble starts at 17 ns, data starts at
    // 18 ns with UI=0.25 ns. Exactly four real samples precede RESET_n.
    for edge in 0..8 {
        let at = 17 * NS + edge * UI;
        drive(&mut events, at, "WDQS0_t", level(edge % 2 == 0));
        drive(&mut events, at, "WDQS0_c", level(edge % 2 != 0));
    }
    for index in 0..4 {
        for bit in 0..32 {
            drive(
                &mut events,
                18 * NS + index * UI - 20_000,
                format!("DQ{bit}"),
                level((0x1234u32 + index as u32) >> bit & 1 != 0),
            );
        }
    }
    drive(&mut events, reset, "RESET_n", Logic::Zero);
    drive(&mut events, reset, "CK_t", Logic::X);
    drive(&mut events, reset, "CK_c", Logic::X);
    for bit in 0..64 {
        drive(&mut events, reset, format!("DQ{bit}"), Logic::Z);
    }
    let mut log = vec![];
    for (at, drives) in events {
        session.advance(SimTime(at), &drives).unwrap();
        log.extend(session.drain_observations());
        if restore_after_reset && at == reset {
            let bytes = session.snapshot_bytes("reset-write").unwrap();
            session = ActPinSession::from_snapshot_bytes(&bytes, "reset-write").unwrap();
        }
    }
    session.advance(SimTime(21 * NS), &[]).unwrap();
    log.extend(session.drain_observations());
    (log, session)
}

#[test]
fn r3_real_reset_inside_write_hold_confirms_prefix_and_cancels_suffix() {
    // The integration API cannot inject forged reset_at receipts:
    // Ledger and Simulator::enqueue_sampled_{writes,parities} are crate-private.
    // Use the authorized fallback: actual RESET_n, strictly after beat3's
    // sample and before its hold endpoint, through ActPinSession.
    // §4.3 permits asynchronous reset; docs/architecture.md retain the confirmed
    // prefix and cancel unfinished work. No command-path oracle is used.
    // Beat 3 latches tWDQS2DQ_I (synthetic 150 ps) after its WDQS edge and
    // is confirmed 100 ps later (Table 92 tDIPW - tDIVW/2).
    let sampled = 18 * NS + 3 * UI + 150_000;
    let reset = sampled + 1;
    assert!(sampled < reset && reset < sampled + 100_000);
    let (log, session) = reset_inside_write(reset, false);
    assert_eq!(session.inspect_core().initialization, InitState::ResetHeld);
    assert!(!session.stopped());
    assert!(session.inspect_core().diagnostics.is_empty());
    let writes: Vec<_> = log
        .iter()
        .filter(|o| o.kind == "WriteBeatCommitted")
        .collect();
    assert_eq!(
        writes.len(),
        4,
        "reset must retain exactly the real prefix: {log:#?}"
    );
    for (index, observation) in writes.iter().enumerate() {
        assert_eq!(observation.at, SimTime(18 * NS + index as u64 * UI));
        assert_eq!(observation.index, Some(index as u8));
        let beat = observation.beat.unwrap();
        assert_eq!(beat.known_mask, u32::MAX);
        assert_eq!(beat.value, 0x1234 + index as u32);
    }
    let resets: Vec<_> = log
        .iter()
        .filter(|o| o.kind == "FunctionalResetStarted")
        .collect();
    assert_eq!(resets.len(), 1);
    assert_eq!(resets[0].at, SimTime(reset));
    assert!(
        !log.iter()
            .any(|o| o.kind == "WriteBeatCommitted" && o.at.0 >= reset)
    );
}

#[test]
fn reset_between_a_wdqs_edge_and_its_latch_leaves_that_beat_unknown_without_revival() {
    // Section 6.3.3.3: beat 3 is latched tWDQS2DQ_I (synthetic 150 ps)
    // after its WDQS edge. RESET_n 1 fs after the edge, before the latch:
    // the edge arrived but no lane was latched, and the standard does not
    // say what an interrupted burst leaves in the array. Declared
    // conservative choice (docs/standards-and-limits.md): the three latched beats are
    // retained, beat 3 is written all-unknown with a DataUncertainty report
    // (not an obligation failure or a host error), the beats whose edges
    // never came are cancelled. Running past the old latch and
    // confirmation, or through a snapshot taken at the reset, adds nothing.
    use hbm3_model::response::DiagnosticKind as Kind;
    let edge = 18 * NS + 3 * UI;
    let reset = edge + 1;
    for restore in [false, true] {
        let (log, session) = reset_inside_write(reset, restore);
        let core = session.inspect_core();
        assert_eq!(core.initialization, InitState::ResetHeld);
        assert!(!session.stopped());
        let kinds: Vec<_> = core.diagnostics.iter().map(|d| (d.kind, d.at)).collect();
        // Attributed to the beat (its WDQS edge); the lane reports carry the
        // reset instant.
        assert_eq!(
            kinds,
            vec![(Kind::DataUncertainty, SimTime(edge))],
            "restore {restore}"
        );
        let writes: Vec<_> = log
            .iter()
            .filter(|o| o.kind == "WriteBeatCommitted")
            .collect();
        assert_eq!(writes.len(), 4, "restore {restore}: {log:#?}");
        for (index, observation) in writes.iter().enumerate() {
            assert_eq!(observation.index, Some(index as u8));
            assert_eq!(observation.at, SimTime(edge - (3 - index as u64) * UI));
            let beat = observation.beat.unwrap();
            if index < 3 {
                assert_eq!(
                    (beat.value, beat.known_mask),
                    (0x1234 + index as u32, u32::MAX)
                );
            } else {
                assert_eq!(beat.known_mask, 0);
            }
        }
        let resets = log
            .iter()
            .filter(|o| o.kind == "FunctionalResetStarted")
            .count();
        assert_eq!(resets, 1);
    }
}
