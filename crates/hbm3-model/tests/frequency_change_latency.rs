//! MR configuration after a self-refresh frequency change (design decision
//! #1). Section 6.5 says configuration parameters "may" need an MRS before
//! or after self refresh; the RL/WL codes a device supports at each tCK are
//! speed-bin data, not in JESD238B.01 (Tables 12/13 only bound the codes).
//! The profile declares them per period (`clock_epochs.latency_ranges`):
//! inside a declared range the configuration carries on without MRS; a
//! known misfit needs MRS (NeedsAction); an undeclared period is
//! Indeterminate. AP cycle fields must still cover tWR/tRAS at the new tCK
//! (Tables 14/15, 93). All values are synthetic.
use hbm3_model::{
    config::Config,
    decision::{CommandDecision, DecisionStatus},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    types::SimTime,
};
const NS: u64 = 1_000_000;
/// tCKSRE = RU(10 ns / 1 ns) + 1 = 11 cycles after SRE at 0.
const TCKSRE: u64 = 11 * NS;

fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-clock-epoch.json")).unwrap()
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
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn decide(s: &Simulator, at: u64, command: Command) -> CommandDecision {
    s.evaluate(
        SimTime(at),
        &CommandInput {
            id: "probe".into(),
            command,
        },
    )
    .unwrap()
    .decision
}
fn applicability(d: &CommandDecision) -> Option<DecisionStatus> {
    d.blockers
        .iter()
        .find(|b| b.rule.rule == "MR latency applicability")
        .map(|b| b.status)
}
/// SRE at 0, CK moves to `t` at tCKSRE, SRX after 5 new cycles, ACT after
/// tXS = MAX(10 tCK, 50 ns); returns the simulator and the first READ time
/// that satisfies tRCD (10 ns after the ACT's second rising edge).
/// The first edge of the epoch from `origin` with `t` at or after `x`.
fn align(origin: u64, t: u64, x: u64) -> u64 {
    origin + (x - origin).div_ceil(t) * t
}
fn change(c: Config, t: u64) -> (Simulator, u64) {
    let mut s = Simulator::new(c.validate().unwrap());
    issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
    s.start_clock_epoch(SimTime(TCKSRE), t).unwrap();
    let srx = TCKSRE + 5 * t;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    (s, srx)
}
fn after_change(c: Config, t: u64) -> (Simulator, u64) {
    let (mut s, srx) = change(c, t);
    let act = align(TCKSRE, t, srx + (10 * t).max(50 * NS));
    issue(
        &mut s,
        act,
        "act",
        Command::Activate {
            bank: bank(),
            row: 3,
        },
    );
    s.run_until(SimTime(act + 2 * t)).unwrap();
    (s, align(TCKSRE, t, act + t + 10 * NS))
}
fn read() -> Command {
    Command::Read {
        bank: bank(),
        column: 0,
    }
}

#[test]
fn declared_range_keeps_the_configuration_without_mrs() {
    // RL 6 / WL 4 lie in the declared 2 ns range (RL 4..=20, WL 4..=10).
    let (s, at) = after_change(config(), 2 * NS);
    let d = decide(&s, at, read());
    assert_eq!(applicability(&d), None, "{d:?}");
    assert_eq!(d.status, DecisionStatus::Allowed, "{d:?}");
}

#[test]
fn undeclared_period_is_indeterminate_not_rejected() {
    let mut c = config();
    c.clock_epochs.as_mut().unwrap().latency_ranges.clear();
    let (s, at) = after_change(c, 2 * NS);
    let d = decide(&s, at, read());
    assert_eq!(applicability(&d), Some(DecisionStatus::Indeterminate));
    // Executing it under StrictStop stops at the unknown, not at a timing
    // or state rule.
    let mut run = s.clone();
    issue(&mut run, at, "rd", read());
    // The READ decodes on its second edge.
    let error = run.run_until(SimTime(at + 2 * NS)).unwrap_err();
    assert!(error.contains("speed-bin"), "{error}");
    // The profile's own period needs no declaration (its latencies are the
    // configured ones).
    let mut base = Simulator::new(config().validate().unwrap());
    issue(
        &mut base,
        2 * NS,
        "act",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    base.run_until(SimTime(2 * NS)).unwrap();
    assert_eq!(applicability(&decide(&base, 13 * NS, read())), None);
}

#[test]
fn known_misfit_needs_mrs_and_mrs_restores_applicability() {
    let mut c = config();
    let ranges = &mut c.clock_epochs.as_mut().unwrap().latency_ranges;
    let r8 = ranges.iter_mut().find(|r| r.period_fs == 8 * NS).unwrap();
    // RL 6 is outside 7..=10 at 8 ns; WL 4 still fits.
    r8.read_latency = [7, 10];
    let t = 8 * NS;
    let (mut s, srx) = change(c, t);
    // After tXS (MAX(10 tCK, 50 ns) = 80 ns); the bank stays idle so MRS
    // needs no PRE, and the READ's own bank-state blocker is separate.
    let at = srx + 10 * t;
    let d = decide(&s, at, read());
    assert_eq!(applicability(&d), Some(DecisionStatus::NeedsAction), "{d:?}");
    let write = Command::Write {
        bank: bank(),
        column: 1,
    };
    assert_eq!(applicability(&decide(&s, at, write)), None);
    // MR2 = 7 (Table 13) after tXSMRSF; the READ then needs no more MRS.
    let mrs = at;
    issue(
        &mut s,
        mrs,
        "mrs",
        Command::ModeRegisterSet {
            address: 2,
            value: 7,
        },
    );
    let later = mrs + 8 * t;
    s.run_until(SimTime(later)).unwrap();
    assert_eq!(applicability(&decide(&s, later, read())), None);
}

/// An AP cycle field programmed for the slower profile tCK no longer covers
/// tWR at a faster one: MR3 WR = 5 x 2 ns = 10 ns = tWR, but 5 x 1 ns is
/// 5 ns after a change to 1 ns. MR4 RAS 10 x 1 ns stays below tRAS 20 ns
/// as well.
#[test]
fn auto_precharge_cycles_must_cover_twr_and_tras_at_the_new_tck() {
    let ap: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mut c = config();
    c.ck_period_fs = 2 * NS;
    c.features.push("auto_precharge".into());
    c.auto_precharge = ap.auto_precharge.clone();
    let auto = c.auto_precharge.as_mut().unwrap();
    auto.wr_cycles = 5;
    auto.ras_cycles = 10;
    for range in &mut c.clock_epochs.as_mut().unwrap().latency_ranges {
        range.period_fs = if range.period_fs == 2 * NS { NS } else { range.period_fs };
    }
    let mut s = Simulator::new(c.clone().validate().unwrap());
    // tCPDED = MAX(10 tCK, 10 ns) = 20 ns; tCKSRE = RU(20 / 2) + 1 = 11
    // cycles of 2 ns.
    issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
    let origin = 22 * NS;
    s.start_clock_epoch(SimTime(origin), NS).unwrap();
    // tCKSR = tCPDED + 6 entry tCK = 32 ns.
    let srx = origin + 10 * NS;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    let act = srx + 50 * NS;
    issue(
        &mut s,
        act,
        "act",
        Command::Activate {
            bank: bank(),
            row: 3,
        },
    );
    s.run_until(SimTime(act + 2 * NS)).unwrap();
    let at = act + NS + 10 * NS;
    let wra = decide(
        &s,
        at,
        Command::WriteAuto {
            bank: bank(),
            column: 0,
        },
    );
    let details: Vec<_> = wra
        .blockers
        .iter()
        .filter(|b| b.rule.rule == "MR latency applicability")
        .map(|b| (b.status, b.detail.clone()))
        .collect();
    assert!(
        details
            .iter()
            .any(|(s, d)| *s == DecisionStatus::NeedsAction && d.contains("MR3 WR")),
        "{details:?}"
    );
    assert!(details.iter().any(|(_, d)| d.contains("MR4 RAS")), "{details:?}");
    // A plain WRITE has no AP cycle field to check.
    assert_eq!(
        applicability(&decide(
            &s,
            at,
            Command::Write {
                bank: bank(),
                column: 0,
            }
        )),
        None
    );
}

#[test]
fn ranges_must_name_declared_periods_once_with_legal_codes() {
    for mutate in [
        |c: &mut Config| c.clock_epochs.as_mut().unwrap().latency_ranges[0].period_fs = 3 * NS,
        |c: &mut Config| {
            let r = c.clock_epochs.as_ref().unwrap().latency_ranges[0].clone();
            c.clock_epochs.as_mut().unwrap().latency_ranges.push(r);
        },
        |c: &mut Config| c.clock_epochs.as_mut().unwrap().latency_ranges[0].read_latency = [3, 9],
        |c: &mut Config| c.clock_epochs.as_mut().unwrap().latency_ranges[0].write_latency = [8, 7],
        |c: &mut Config| c.clock_epochs.as_mut().unwrap().latency_ranges[0].write_latency = [4, 20],
        |c: &mut Config| {
            c.clock_epochs.as_mut().unwrap().latency_ranges[0]
                .evidence
                .locator
                .clear()
        },
    ] {
        let mut c = config();
        mutate(&mut c);
        assert!(c.validate().is_err());
    }
    config().validate().unwrap();
}
