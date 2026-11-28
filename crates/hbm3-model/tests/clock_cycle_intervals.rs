//! Intervals that require valid CK cycles across clock epochs (design
//! decision #3; SPEC section 6 "时间经过与有效边沿"). Table 93 gives tPPD and
//! tCCD in nCK; JESD238B.01 sections 6.3.4.1/6.3.4.2/6.5 let CK stop, restart
//! at any phase and (in self refresh) change period. Expected times come from
//! explicitly enumerated CK edges below, never from the model's own answers;
//! all profile values are synthetic.
use hbm3_model::{
    clock_monitor::ClockFaultKind,
    config::Config,
    decision::{CommandDecision, DecisionStatus},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    response::DeviceConsequence,
    types::SimTime,
};
const NS: u64 = 1_000_000;

fn config(ppd: u64) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-clock-epoch.json")).unwrap();
    c.timings
        .get_mut(&hbm3_model::config::Timing::Ppd)
        .unwrap()
        .value = ppd;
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
fn bank(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn pre(pc: u8) -> Command {
    Command::Precharge { bank: bank(pc, 0) }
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
fn ppd_blocked(d: &CommandDecision) -> bool {
    d.timing.violations.iter().any(|v| v.rule == "Ppd")
}
fn clock_fault(s: &Simulator) -> Option<ClockFaultKind> {
    s.inspect()
        .diagnostics
        .iter()
        .find_map(|d| match &d.consequence {
            DeviceConsequence::ClockFailed { fault } => Some(fault.kind),
            _ => None,
        })
}
/// Independent oracle: the `n`-th edge strictly after `from` among the edges
/// CK actually carried, listed explicitly.
fn nth_after(edges: &[u64], from: u64, n: usize) -> u64 {
    let after: Vec<_> = edges.iter().copied().filter(|t| *t > from).collect();
    after[n - 1]
}
/// Rising (phase 0) or falling (phase = half period) edges of a run from
/// `origin` with `period`, up to (excluding) `end`.
fn run(origin: u64, period: u64, phase: u64, end: u64) -> Vec<u64> {
    (0..)
        .map(|k| origin + phase + k * period)
        .take_while(|t| *t < end)
        .collect()
}

/// Power-down: CK stops at 20 ns and restarts on a new phase at 30.25 ns.
/// tPPD = 40 nCK from the PRE at 2 ns counts 17 edges before the stop and
/// the rest on the restarted CK; the stopped 10 ns do not count, so 40 ns of
/// elapsed time is not enough. tRP (time) keeps physical time, and an ACT to
/// another bank is not held by the PRE-only interval.
#[test]
fn power_down_stop_pauses_cycle_intervals_while_time_intervals_elapse() {
    let mut s = Simulator::new(config(40).validate().unwrap());
    issue(&mut s, 2 * NS, "pre0", pre(0));
    issue(&mut s, 3 * NS, "pde", Command::PowerDownEnter);
    s.stop_clock(SimTime(20 * NS)).unwrap();
    let origin = 30 * NS + 250_000;
    s.start_clock_epoch(SimTime(origin), NS).unwrap();
    let pdx = origin + 6 * NS;
    issue(&mut s, pdx, "pdx", Command::PowerDownExit);
    s.run_until(SimTime(pdx)).unwrap();
    assert_eq!(clock_fault(&s), None);
    let edges: Vec<u64> = run(0, NS, 0, 20 * NS)
        .into_iter()
        .chain(run(origin, NS, 0, 200 * NS))
        .collect();
    let earliest = nth_after(&edges, 2 * NS, 40);
    assert_eq!(earliest, origin + 22 * NS);
    // Elapsed time already exceeds 40 tCK one edge earlier.
    let before = earliest - NS;
    assert!(before - 2 * NS > 40 * NS);
    let blocked = decide(&s, before, pre(0));
    assert!(ppd_blocked(&blocked));
    assert_eq!(blocked.status, DecisionStatus::BlockedUntil);
    assert_eq!(blocked.conditional_earliest_start, Some(SimTime(earliest)));
    assert!(!ppd_blocked(&decide(&s, earliest, pre(0))));
    // tPPD is per PC: the other PC's PRE is not held.
    assert!(!ppd_blocked(&decide(&s, before, pre(1))));
    // tXP = MAX(10 tCK, 10 ns) from PDX; an ACT to bank 1 needs only that.
    let act = decide(
        &s,
        pdx + 10 * NS,
        Command::Activate {
            bank: bank(0, 1),
            row: 1,
        },
    );
    assert_eq!(act.status, DecisionStatus::Allowed, "{act:?}");
    // Executing the PRE at the boundary is accepted; one edge earlier is not.
    let mut early = s.clone();
    issue(&mut early, before, "pre-early", pre(0));
    assert!(
        early
            .run_until(SimTime(before))
            .unwrap_err()
            .contains("Ppd")
    );
    issue(&mut s, earliest, "pre1", pre(0));
    s.run_until(SimTime(earliest)).unwrap();
}

/// Self refresh changes the period without stopping CK (section 6.3.4.2):
/// the 1 ns run ends at the new origin and the 2 ns run supplies the rest of
/// tPPD = 120 nCK. Counting at the candidate's 2 ns tCK would give 242 ns.
#[test]
fn self_refresh_frequency_change_without_stop_counts_both_runs() {
    let mut s = Simulator::new(config(120).validate().unwrap());
    issue(&mut s, 2 * NS, "pre0", pre(0));
    let sre = 13 * NS;
    issue(&mut s, sre, "sre", Command::SelfRefreshEnter);
    // tCKSRE = RU(10 ns / 1 ns) + 1 = 11 cycles.
    let origin = sre + 11 * NS;
    s.start_clock_epoch(SimTime(origin), 2 * NS).unwrap();
    let srx = origin + 5 * 2 * NS;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    let edges: Vec<u64> = run(0, NS, 0, origin)
        .into_iter()
        .chain(run(origin, 2 * NS, 0, 1000 * NS))
        .collect();
    let earliest = nth_after(&edges, 2 * NS, 120);
    assert_eq!(earliest, 220 * NS);
    assert_ne!(earliest, 2 * NS + 120 * 2 * NS);
    let blocked = decide(&s, earliest - 2 * NS, pre(0));
    assert!(ppd_blocked(&blocked));
    assert_eq!(blocked.conditional_earliest_start, Some(SimTime(earliest)));
    assert!(!ppd_blocked(&decide(&s, earliest, pre(0))));
}

/// A falling-edge PRE counts falling edges. CK stops in self refresh at the
/// falling edge 30.5 ns (Don't Care, Table 41) and restarts at 40 ns with
/// 2 ns: the falling phase is half of the new period.
#[test]
fn falling_reference_keeps_its_phase_across_a_period_change() {
    let mut s = Simulator::new(config(150).validate().unwrap());
    let reference = 2 * NS + NS / 2;
    issue(&mut s, reference, "pre0", pre(0));
    issue(&mut s, 13 * NS, "sre", Command::SelfRefreshEnter);
    s.stop_clock(SimTime(30 * NS + NS / 2)).unwrap();
    let origin = 40 * NS;
    s.start_clock_epoch(SimTime(origin), 2 * NS).unwrap();
    let srx = origin + 10 * NS;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    assert_eq!(clock_fault(&s), None);
    let edges: Vec<u64> = run(0, NS, NS / 2, 30 * NS + NS / 2)
        .into_iter()
        .chain(run(origin, 2 * NS, NS, 1000 * NS))
        .collect();
    let earliest = nth_after(&edges, reference, 150);
    assert_eq!(earliest, origin + NS + 122 * 2 * NS);
    let blocked = decide(&s, earliest - 2 * NS, pre(0));
    assert!(ppd_blocked(&blocked));
    assert_eq!(blocked.conditional_earliest_start, Some(SimTime(earliest)));
    assert!(!ppd_blocked(&decide(&s, earliest, pre(0))));
}

/// An accepted ACT keeps its own epoch: it activated at its second rising
/// edge in the 1 ns run (Figure 18 note 4), so tRC (time) after a slower
/// restart counts from 3 ns, not from 2 ns + 8 ns.
#[test]
fn accepted_act_keeps_its_activation_edge_across_a_period_change() {
    let mut c = config(2);
    c.timings
        .get_mut(&hbm3_model::config::Timing::Rc)
        .unwrap()
        .value = 300 * NS;
    let mut s = Simulator::new(c.validate().unwrap());
    let act = |row| Command::Activate {
        bank: bank(0, 0),
        row,
    };
    issue(&mut s, 2 * NS, "act0", act(1));
    issue(&mut s, 23 * NS, "pre0", pre(0));
    let sre = 33 * NS;
    issue(&mut s, sre, "sre", Command::SelfRefreshEnter);
    let t = 8 * NS;
    let origin = sre + 11 * NS;
    s.start_clock_epoch(SimTime(origin), t).unwrap();
    let srx = origin + 5 * t;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    // The candidate activates one new tCK after its start; tRC needs that
    // activation at or after 3 ns + 300 ns. First 8 ns grid start:
    let start = (0..)
        .map(|k| origin + k * t)
        .find(|start| start + t >= 3 * NS + 300 * NS)
        .unwrap();
    assert_eq!(start, 300 * NS);
    let d = decide(&s, start - t, act(2));
    assert!(d.timing.violations.iter().any(|v| v.rule == "Rc"), "{d:?}");
    // The conditional earliest start is the interval's lower bound (not
    // grid-aligned): activation 303 ns minus the new tCK. Binding the old
    // ACT to the new tCK would have given 2 + 8 + 300 - 8 = 302 ns.
    assert_eq!(
        d.conditional_earliest_start,
        Some(SimTime(3 * NS + 300 * NS - t))
    );
    let d = decide(&s, start, act(2));
    assert!(!d.timing.violations.iter().any(|v| v.rule == "Rc"));
}

/// The stop needs the low-power entry's tCKPDE first; power-down rests at
/// CK_t LOW, so its first missing edge is a rising one; no command can be
/// registered while CK is stopped.
#[test]
fn stop_rules_and_commands_while_stopped() {
    // tCKPDE = 11 cycles after PDE at 3 ns: CK may stop from 14 ns.
    for (end, legal) in [(13 * NS, false), (14 * NS, true), (14 * NS + NS / 2, false)] {
        let mut s = Simulator::new(config(2).validate().unwrap());
        issue(&mut s, 3 * NS, "pde", Command::PowerDownEnter);
        s.stop_clock(SimTime(end)).unwrap();
        let result = s.run_until(SimTime(16 * NS));
        assert_eq!(result.is_ok(), legal, "{end}: {result:?}");
        assert_eq!(
            clock_fault(&s),
            (!legal).then_some(ClockFaultKind::MissingEdge)
        );
    }
    // Not an edge of the current epoch at all: rejected as input.
    let mut s = Simulator::new(config(2).validate().unwrap());
    assert!(s.stop_clock(SimTime(14 * NS + 1)).is_err());
    issue(&mut s, 3 * NS, "pde", Command::PowerDownEnter);
    s.stop_clock(SimTime(14 * NS)).unwrap();
    s.run_until(SimTime(20 * NS)).unwrap();
    let d = decide(&s, 20 * NS, Command::PowerDownExit);
    assert_eq!(d.status, DecisionStatus::NeedsAction);
    assert!(d.blockers.iter().any(|b| b.rule.rule == "CK running"));
    // In self refresh CK may stop at either level (Table 41).
    let mut s = Simulator::new(config(2).validate().unwrap());
    issue(&mut s, 3 * NS, "sre", Command::SelfRefreshEnter);
    s.stop_clock(SimTime(14 * NS + NS / 2)).unwrap();
    s.run_until(SimTime(16 * NS)).unwrap();
    assert_eq!(clock_fault(&s), None);
}

/// Snapshots before the stop, during it, after the restart and after PDX
/// restore the CK runs: continuing gives the continuous result, including
/// the boundary rejection and acceptance of the PRE.
#[test]
fn snapshots_across_stop_and_restart_continue_identically() {
    let origin = 30 * NS + 250_000;
    let pdx = origin + 6 * NS;
    let earliest = origin + 22 * NS;
    let script = |s: &mut Simulator| {
        issue(s, 2 * NS, "pre0", pre(0));
        issue(s, 3 * NS, "pde", Command::PowerDownEnter);
        s.stop_clock(SimTime(20 * NS)).unwrap();
        s.start_clock_epoch(SimTime(origin), NS).unwrap();
        issue(s, pdx, "pdx", Command::PowerDownExit);
        issue(s, earliest, "pre1", pre(0));
    };
    // StrictStop: the PRE at the boundary must be accepted for this to pass.
    let mut continuous = Simulator::new(config(40).validate().unwrap());
    script(&mut continuous);
    continuous.run_until(SimTime(earliest + 10 * NS)).unwrap();
    for boundary in [10 * NS, 25 * NS, origin + NS, pdx, earliest - NS] {
        let mut s = Simulator::new(config(40).validate().unwrap());
        script(&mut s);
        s.run_until(SimTime(boundary)).unwrap();
        let bytes = s.snapshot_bytes("cycles").unwrap();
        let mut restored = Simulator::from_snapshot_bytes(&bytes, "cycles").unwrap();
        assert_eq!(restored.inspect().clock_runs, s.inspect().clock_runs);
        restored.run_until(SimTime(earliest + 10 * NS)).unwrap();
        assert_eq!(
            restored.snapshot_bytes("end").unwrap(),
            continuous.snapshot_bytes("end").unwrap(),
            "{boundary}"
        );
    }
}

/// Pin path: CK stops in power-down (last edge falling at 12.5 ns, first
/// missing rising edge 13 ns) and restarts on the same grid at 71 ns. The
/// monitor reports both; the core's runs equal those of the command-level
/// declaration of the same stop and restart.
#[test]
fn pin_stop_and_same_grid_restart_match_command_level_runs() {
    use hbm3_model::{
        act_pin_session::ActPinSession,
        clock_edges::Segment,
        pins::{Driver, Logic, PinDrive},
        types::SimDuration,
    };
    use std::collections::BTreeMap;
    const CK: u64 = NS;
    let profile: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    let drive = |pin: String, value| PinDrive {
        pin,
        driver: Driver::Controller,
        value,
    };
    let bit = |pin: &str, b: bool| drive(pin.into(), if b { Logic::One } else { Logic::Zero });
    // Same stimulus as pin_power.rs: PDE on the first rising edge, CK
    // stopped in [13, 71) ns, PDX at 76 ns.
    let (exit, stop) = (76u64, (13u64, 71u64));
    let mut e = BTreeMap::<u64, Vec<PinDrive>>::new();
    e.insert(
        0,
        vec![
            bit("CK_t", false),
            bit("CK_c", true),
            bit("WDQS0_t", false),
            bit("WDQS0_c", true),
            bit("WDQS1_t", false),
            bit("WDQS1_c", true),
        ],
    );
    for half in 2..=2 * (exit + 51) {
        let at = half * CK / 2;
        if at >= stop.0 * CK && at < stop.1 * CK {
            continue;
        }
        let row: Vec<Logic> = if half < 24 {
            let mut b = vec![Logic::One; 10];
            b[0] = Logic::Zero;
            b[2] = Logic::Zero;
            b
        } else if half < 2 * exit {
            (0..10)
                .map(|i| if i == 0 { Logic::Zero } else { Logic::X })
                .collect()
        } else {
            vec![Logic::One; 10]
        };
        let col = if (24..2 * exit).contains(&half) {
            Logic::X
        } else {
            Logic::One
        };
        let odd = row.iter().filter(|v| **v == Logic::One).count()
            + if col == Logic::One { 8 } else { 0 };
        let mut drives: Vec<_> = row
            .into_iter()
            .enumerate()
            .map(|(i, v)| drive(format!("R{i}"), v))
            .collect();
        drives.extend((0..8).map(|i| drive(format!("C{i}"), col)));
        drives.push(bit("ARFU", false));
        drives.push(bit("APAR", odd % 2 != 0));
        e.entry(at - 20_000).or_default().extend(drives);
        e.entry(at)
            .or_default()
            .extend([bit("CK_t", half % 2 == 0), bit("CK_c", half % 2 != 0)]);
    }
    let mut s = ActPinSession::with_data_strobes(
        profile.clone().validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic low-power fixture; sections 6.3.4.1/2".into(),
    )
    .unwrap();
    let through = 90 * CK;
    for (at, drives) in e.into_iter().filter(|(at, _)| *at <= through) {
        while let Some(next) = s.next_completion().filter(|n| n.0 < at) {
            s.advance(next, &[]).unwrap();
        }
        s.advance(SimTime(at), &drives).unwrap();
    }
    let expected = vec![
        Segment {
            origin: 0,
            period: CK,
            end: Some(stop.0 * CK),
        },
        Segment {
            origin: stop.1 * CK,
            period: CK,
            end: None,
        },
    ];
    assert_eq!(s.inspect_core().clock_runs, expected);
    assert!(!s.inspect_core().power_down);
    // Command level: the same PDE, stop and restart declared explicitly.
    let mut c = Simulator::new(profile.validate().unwrap());
    issue(&mut c, CK, "pde", Command::PowerDownEnter);
    c.stop_clock(SimTime(stop.0 * CK)).unwrap();
    c.start_clock_epoch(SimTime(stop.1 * CK), CK).unwrap();
    issue(&mut c, exit * CK, "pdx", Command::PowerDownExit);
    c.run_until(SimTime(through)).unwrap();
    assert_eq!(c.inspect().clock_runs, expected);
}

/// Table 93 notes 7/19 with design decision #6: a legal CK stop after PDE
/// (tCKPDE) can cut short the MR4 RAS count of an auto precharge that has
/// not started (RDA at 13 ns, RAS 63 from activation at 3 ns: start 66 ns;
/// CK stops at 34 ns). Whether the device counts on without CK is not
/// defined, so the bank is not certified idle until a full RAS count plus
/// tRP after CK restarts (50 + 63 + 10 ns = 123 ns): commands that rely on
/// it are Indeterminate before, not host errors; other banks are free.
#[test]
fn an_auto_precharge_cut_short_by_a_ck_stop_is_uncertified_until_a_full_count() {
    let ap: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mut c = config(2 * NS);
    c.features.push("auto_precharge".into());
    c.auto_precharge = ap.auto_precharge.clone();
    c.auto_precharge.as_mut().unwrap().ras_cycles = 63;
    let gate = |d: &CommandDecision| {
        d.blockers
            .iter()
            .find(|b| b.rule.rule == "auto precharge across a CK stop")
            .map(|b| b.status)
    };
    let build_with = |stop: bool, ras: u64| {
        let mut c = c.clone();
        c.auto_precharge.as_mut().unwrap().ras_cycles = ras;
        let mut s = Simulator::new(c.validate().unwrap());
        issue(
            &mut s,
            2 * NS,
            "act",
            Command::Activate {
                bank: bank(0, 0),
                row: 1,
            },
        );
        issue(
            &mut s,
            13 * NS,
            "rda",
            Command::ReadAuto {
                bank: bank(0, 0),
                column: 0,
            },
        );
        issue(&mut s, 23 * NS, "pde", Command::PowerDownEnter);
        if stop {
            s.stop_clock(SimTime(34 * NS)).unwrap();
            s.start_clock_epoch(SimTime(50 * NS), NS).unwrap();
        }
        let pdx = 56 * NS;
        issue(&mut s, pdx, "pdx", Command::PowerDownExit);
        s.run_until(SimTime(pdx)).unwrap();
        s
    };
    let build = |stop: bool| build_with(stop, 63);
    let act = |b: u8| Command::Activate {
        bank: bank(0, b),
        row: 2,
    };
    let s = build(true);
    assert_eq!(
        gate(&decide(&s, 100 * NS, act(0))),
        Some(DecisionStatus::Indeterminate)
    );
    assert_eq!(
        gate(&decide(&s, 122 * NS, act(0))),
        Some(DecisionStatus::Indeterminate)
    );
    assert_eq!(gate(&decide(&s, 123 * NS, act(0))), None);
    assert_eq!(gate(&decide(&s, 100 * NS, act(1))), None);
    assert_eq!(
        gate(&decide(&s, 100 * NS, Command::RefreshAll { pc: 0 })),
        Some(DecisionStatus::Indeterminate)
    );
    assert_eq!(
        gate(&decide(&s, 100 * NS, Command::RefreshAll { pc: 1 })),
        None
    );
    // Executing it stops as Indeterminate, not as a host violation.
    let mut run = s.clone();
    issue(&mut run, 100 * NS, "act2", act(0));
    let err = run.run_until(SimTime(102 * NS)).unwrap_err();
    assert!(err.contains("CK stop"), "{err}");
    // A snapshot keeps the window.
    let restored = Simulator::from_snapshot_bytes(&s.snapshot_bytes("ap").unwrap(), "ap").unwrap();
    assert_eq!(
        gate(&decide(&restored, 122 * NS, act(0))),
        Some(DecisionStatus::Indeterminate)
    );
    // Without the stop the AP completes as planned (66 + 10 ns).
    let free = build(false);
    assert_eq!(gate(&decide(&free, 100 * NS, act(0))), None);
    assert_eq!(
        decide(&free, 100 * NS, act(0)).status,
        DecisionStatus::Allowed
    );
    // A functional reset cancels the record with everything else.
    let mut reset = s.clone();
    issue(
        &mut reset,
        60 * NS,
        "reset",
        Command::Initialize {
            action: hbm3_model::lifecycle::InitAction::FunctionalReset { wrst_low: true },
        },
    );
    reset.run_until(SimTime(60 * NS)).unwrap();
    assert_eq!(gate(&decide(&reset, 100 * NS, act(0))), None);
    // An AP that started before the stop (RAS 28: start 31 ns) is not cut;
    // its tRP (time, done at 41 ns) runs on across the stop.
    let started = build_with(true, 28);
    assert_eq!(gate(&decide(&started, 60 * NS, act(0))), None);
}
