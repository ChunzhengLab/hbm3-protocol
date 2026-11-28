//! Clock epochs: CK stop, restart at any phase, self-refresh frequency change
//! (JESD238B.01 sections 6.3.4.1/6.3.4.2/6.5; Tables 40/41/93; Figures 48/56).
//! Expected values are derived from the standard's formulas with the
//! synthetic profile's declared numbers, not from the model's own answers.
use hbm3_model::{
    clock_monitor::ClockFaultKind,
    config::Config,
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    response::DeviceConsequence,
    types::SimTime,
};
const NS: u64 = 1_000_000;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-clock-epoch.json")).unwrap()
}
fn sim() -> Simulator {
    Simulator::new(config().validate().unwrap())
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
fn clock_fault(s: &Simulator) -> Option<ClockFaultKind> {
    s.inspect()
        .diagnostics
        .iter()
        .find_map(|d| match &d.consequence {
            DeviceConsequence::ClockFailed { fault } => Some(fault.kind),
            _ => None,
        })
}
/// tCKSRE = RU(tCPDED / tCK) + 1 = RU(10 ns / 1 ns) + 1 = 11 cycles after SRE
/// (profile tCPDED time term 10 ns, tCK 1 ns).
const TCKSRE: u64 = 11 * NS;

#[test]
fn frequency_change_only_in_self_refresh_after_tcksre() {
    // Normal operation: section 6.5 allows a change in self refresh only.
    let mut s = sim();
    s.start_clock_epoch(SimTime(20 * NS), 2 * NS).unwrap();
    assert!(s.run_until(SimTime(30 * NS)).is_err());
    assert_eq!(clock_fault(&s), Some(ClockFaultKind::FrequencyChange));
    // Self refresh, one cycle before tCKSRE: still a fault; at tCKSRE: legal.
    for (origin, legal) in [(TCKSRE - NS, false), (TCKSRE, true)] {
        let mut s = sim();
        issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
        s.start_clock_epoch(SimTime(origin), 2 * NS).unwrap();
        let result = s.run_until(SimTime(TCKSRE + 2 * NS));
        assert_eq!(result.is_ok(), legal, "{origin}: {result:?}");
        assert_eq!(
            clock_fault(&s),
            (!legal).then_some(ClockFaultKind::FrequencyChange)
        );
        assert_eq!(
            s.drain_observations()
                .iter()
                .any(|o| o.kind == "ClockEpochStarted"),
            legal
        );
    }
    // Power-down: CK may restart at a new phase, not at a new period.
    let mut s = sim();
    issue(&mut s, 0, "pde", Command::PowerDownEnter);
    s.start_clock_epoch(SimTime(TCKSRE), 2 * NS).unwrap();
    assert!(s.run_until(SimTime(TCKSRE + NS)).is_err());
    assert_eq!(clock_fault(&s), Some(ClockFaultKind::FrequencyChange));
    let mut s = sim();
    issue(&mut s, 0, "pde", Command::PowerDownEnter);
    let origin = TCKSRE + 250_000;
    s.start_clock_epoch(SimTime(origin), NS).unwrap();
    // tPD = MAX(10 tCK, 10 ns) + 6 tCK = 16 ns; PDX must sit on the new grid.
    issue(&mut s, 17 * NS, "off-grid", Command::PowerDownExit);
    assert!(
        s.run_until(SimTime(17 * NS))
            .unwrap_err()
            .contains("CK edge")
    );
    let mut s = sim();
    issue(&mut s, 0, "pde", Command::PowerDownEnter);
    s.start_clock_epoch(SimTime(origin), NS).unwrap();
    issue(&mut s, origin + 6 * NS, "pdx", Command::PowerDownExit);
    s.run_until(SimTime(origin + 7 * NS)).unwrap();
    assert!(!s.inspect().power_down);
    // An undeclared period is not accepted as input at all.
    let mut s = sim();
    issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
    assert!(s.start_clock_epoch(SimTime(TCKSRE), 3 * NS).is_err());
    s.run_until(SimTime(TCKSRE)).unwrap();
}

/// Entry-bound quantities keep the entry epoch's tCK; exit recovery and later
/// commands use the new one (SPEC section 6 clock epochs).
#[test]
fn entry_bounds_keep_entry_epoch_exit_bounds_use_the_new_one() {
    let t = 8 * NS;
    let origin = TCKSRE;
    let mut s = sim();
    issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
    s.start_clock_epoch(SimTime(origin), t).unwrap();
    // tCKSRX: 5 complete cycles of the restarted CK before SRX (Table 93);
    // one cycle fewer is blocked. tCKSR = MAX(10 x 1 ns, 10 ns) + 6 x 1 ns =
    // 16 ns in the entry epoch (with the new tCK it would be 80 + 48 ns).
    let mut early = s.clone();
    issue(&mut early, origin + 4 * t, "srx", Command::SelfRefreshExit);
    assert!(
        early
            .run_until(SimTime(origin + 4 * t))
            .unwrap_err()
            .contains("tCKSRX")
    );
    let srx = origin + 5 * t;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    assert!(!s.inspect().self_refresh);
    // tXS = MAX(10 x 8 ns, 50 ns) = 80 ns from the SRX first edge.
    let act = |_: u64| Command::Activate {
        bank: bank(),
        row: 3,
    };
    let early = s.evaluate(
        SimTime(srx + 9 * t),
        &CommandInput {
            id: "early".into(),
            command: act(0),
        },
    );
    let early = early.unwrap().decision;
    assert_eq!(early.status, DecisionStatus::BlockedUntil);
    assert_eq!(
        early.conditional_earliest_start,
        Some(SimTime(srx + 10 * t))
    );
    // The old 1 ns grid is gone.
    let off = s
        .evaluate(
            SimTime(srx + 10 * t + NS),
            &CommandInput {
                id: "off".into(),
                command: act(0),
            },
        )
        .unwrap()
        .decision;
    assert_ne!(off.status, DecisionStatus::Allowed);
    issue(&mut s, srx + 10 * t, "act", act(0));
    // tRCD = 10 ns from the ACT's second rising edge (srx + 11t): the first
    // later edge is srx + 13t. RL = 6 cycles of 8 ns.
    let read = srx + 13 * t;
    issue(
        &mut s,
        read,
        "rd",
        Command::Read {
            bank: bank(),
            column: 0,
        },
    );
    s.run_until(SimTime(read + 10 * t)).unwrap();
    let beats: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .map(|o| o.at.0)
        .collect();
    assert_eq!(beats.len(), 8);
    assert_eq!(beats[0], read + 6 * t);
    assert_eq!(beats[1] - beats[0], t / 4, "UI = tCK / 4 in the new epoch");
}

/// MRS after a frequency-changed SRX waits for tXSMRSF; without a declared
/// value the decision stays Indeterminate (Table 93 leaves it blank).
#[test]
fn mrs_after_frequency_change_needs_declared_txsmrsf() {
    let t = 2 * NS;
    for declared in [true, false] {
        let mut c = config();
        if !declared {
            c.self_refresh
                .as_mut()
                .unwrap()
                .exit_mrs_delay_after_frequency_change = None;
        }
        let mut s = Simulator::new(c.validate().unwrap());
        issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
        s.start_clock_epoch(SimTime(TCKSRE), t).unwrap();
        let srx = TCKSRE + 5 * t;
        issue(&mut s, srx, "srx", Command::SelfRefreshExit);
        s.run_until(SimTime(srx)).unwrap();
        let mrs = |at: u64| {
            s.evaluate(
                SimTime(at),
                &CommandInput {
                    id: "mrs".into(),
                    command: Command::ModeRegisterSet {
                        address: 0,
                        value: 0,
                    },
                },
            )
            .unwrap()
            .decision
        };
        // tXSMRSF = 30 ns (synthetic); tXSMRS would be MAX(20, 15) = 20 ns.
        let late = mrs(srx + 15 * t);
        let early = mrs(srx + 14 * t);
        if declared {
            assert_eq!(early.status, DecisionStatus::BlockedUntil);
            assert_eq!(
                early.conditional_earliest_start,
                Some(SimTime(srx + 15 * t))
            );
            assert!(!late.blockers.iter().any(|b| b.rule.rule.contains("tXSMRS")));
        } else {
            assert!(
                late.blockers.iter().any(|b| b.rule.rule.contains("tXSMRSF")
                    && b.status == DecisionStatus::Indeterminate)
            );
        }
    }
}

/// Figure 56 note 1 (REF:4376–4378): during tXS only RNOP/CNOP, except MRS
/// after tXSMRS, or tXSMRSF after a frequency change, which "can be required
/// longer than tXS". Project contract: a non-MRS command needs tXS only, also
/// while a longer tXSMRSF still holds MRS back (JEDEC-REVIEW R.1).
#[test]
fn non_mrs_commands_follow_txs_while_a_longer_txsmrsf_holds_mrs() {
    let t = 2 * NS;
    for declared in [true, false] {
        let mut c = config();
        let sr = c.self_refresh.as_mut().unwrap();
        // tXS = MAX(10 tCK, 50 ns) = 50 ns; tXSMRSF 60 ns (synthetic).
        if declared {
            sr.exit_mrs_delay_after_frequency_change
                .as_mut()
                .unwrap()
                .value = 60 * NS;
        } else {
            sr.exit_mrs_delay_after_frequency_change = None;
        }
        let mut s = Simulator::new(c.validate().unwrap());
        issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
        s.start_clock_epoch(SimTime(TCKSRE), t).unwrap();
        let srx = TCKSRE + 5 * t;
        issue(&mut s, srx, "srx", Command::SelfRefreshExit);
        s.run_until(SimTime(srx)).unwrap();
        let decide = |at: u64, command: Command| {
            s.evaluate(
                SimTime(at),
                &CommandInput {
                    id: "probe".into(),
                    command,
                },
            )
            .unwrap()
            .decision
        };
        let act = |at| {
            decide(
                at,
                Command::Activate {
                    bank: bank(),
                    row: 1,
                },
            )
        };
        let mrs = |at| {
            decide(
                at,
                Command::ModeRegisterSet {
                    address: 0,
                    value: 0,
                },
            )
        };
        assert_ne!(act(srx + 24 * t).status, DecisionStatus::Allowed);
        assert_eq!(act(srx + 25 * t).status, DecisionStatus::Allowed);
        let held = mrs(srx + 25 * t);
        if declared {
            assert_eq!(held.status, DecisionStatus::BlockedUntil);
            assert_eq!(held.conditional_earliest_start, Some(SimTime(srx + 30 * t)));
        } else {
            assert_eq!(held.status, DecisionStatus::Indeterminate);
        }
    }
}

/// A recovery that already finished in its own epoch is not magnified by a
/// later, slower epoch: tXP of a PDX at 16 ns ended at 26 ns with 1 ns CK, so
/// the SRX after an 8 ns restart is not blocked until 16 + 10 x 8 ns.
#[test]
fn finished_exit_recovery_keeps_its_own_epoch() {
    let t = 8 * NS;
    let mut s = sim();
    issue(&mut s, 0, "pde", Command::PowerDownEnter);
    issue(&mut s, 16 * NS, "pdx", Command::PowerDownExit);
    issue(&mut s, 26 * NS, "sre", Command::SelfRefreshEnter);
    let origin = 26 * NS + TCKSRE;
    s.start_clock_epoch(SimTime(origin), t).unwrap();
    let srx = origin + 5 * t;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    assert!(!s.inspect().self_refresh);
}

/// tCKSR = tCPDED + 6 tCK (Table 93) even when the profile's time term is
/// shorter: with tCPDED = 10 ns and tCK = 1 ns, SRX needs 16 ns.
#[test]
fn self_refresh_stay_adds_six_entry_cycles_to_tcpded() {
    let mut c = config();
    c.self_refresh.as_mut().unwrap().minimum_stay.value = 10 * NS;
    for (srx, ok) in [(15 * NS, false), (16 * NS, true)] {
        let mut s = Simulator::new(c.clone().validate().unwrap());
        issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
        issue(&mut s, srx, "srx", Command::SelfRefreshExit);
        let result = s.run_until(SimTime(srx));
        assert_eq!(result.is_ok(), ok, "{srx}: {result:?}");
    }
}

/// A snapshot taken inside a new epoch restores its period, phase and the
/// frequency-change fact; continuing gives the continuous result.
#[test]
fn snapshot_preserves_the_clock_epoch() {
    let t = 2 * NS;
    let mut s = sim();
    issue(&mut s, 0, "sre", Command::SelfRefreshEnter);
    s.start_clock_epoch(SimTime(TCKSRE), t).unwrap();
    s.run_until(SimTime(TCKSRE)).unwrap();
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("epoch").unwrap(), "epoch").unwrap();
    let srx = TCKSRE + 5 * t;
    for model in [&mut s, &mut restored] {
        issue(model, srx, "srx", Command::SelfRefreshExit);
        // Off the new grid, so rejected in both.
        issue(
            model,
            srx + 25 * t + NS,
            "act",
            Command::Activate {
                bank: bank(),
                row: 1,
            },
        );
        assert!(model.run_until(SimTime(srx + 30 * t)).is_err());
    }
    assert_eq!(
        s.snapshot_bytes("epoch").unwrap(),
        restored.snapshot_bytes("epoch").unwrap()
    );
}

mod pins {
    //! The same rules on the pin path: CK edges are the only clock evidence.
    use super::*;
    use hbm3_model::{
        act_pin_session::ActPinSession,
        pins::{Driver, Logic, PinDrive},
        types::SimDuration,
    };
    use std::collections::BTreeMap;
    type Events = BTreeMap<u64, Vec<PinDrive>>;
    fn drive(pin: impl Into<String>, value: Logic) -> PinDrive {
        PinDrive {
            pin: pin.into(),
            driver: Driver::Controller,
            value,
        }
    }
    fn bit(pin: impl Into<String>, b: bool) -> PinDrive {
        drive(pin, if b { Logic::One } else { Logic::Zero })
    }
    fn session() -> ActPinSession {
        ActPinSession::with_data_strobes(
            config().validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic clock epoch fixture; sections 6.3.4.1/2, 6.5".into(),
        )
        .unwrap()
    }
    /// CK edges at `edges` (alternating, first rising). Edge k carries
    /// PDE/SRE + CNOP for k < 22 (11 cycles >= tCPDED), low-power inputs until
    /// `exit` (a rising edge index: PDX/SRX), then RNOP/CNOP; `rows` overrides
    /// the row bits at chosen edges.
    fn wave(sr: bool, edges: &[u64], exit: usize, rows: &[(usize, [bool; 10])]) -> Events {
        let edges: Vec<_> = edges
            .iter()
            .enumerate()
            .map(|(k, t)| (*t, k % 2 == 0))
            .collect();
        wave_with(&edges, |_, k| {
            let mut row: Vec<Logic> = if k < 22 {
                entry_row(sr && k <= 1)
            } else if k < exit {
                low_power_row()
            } else {
                vec![Logic::One; 10]
            };
            if let Some((_, bits)) = rows.iter().find(|(i, _)| *i == k) {
                row = bits
                    .iter()
                    .map(|b| if *b { Logic::One } else { Logic::Zero })
                    .collect();
            }
            let col = if (22..exit).contains(&k) {
                Logic::X
            } else {
                Logic::One
            };
            (row, col)
        })
    }
    /// PDE (or SRE on its first edges) with CNOP: R0, R2 LOW (Table 30).
    fn entry_row(sre: bool) -> Vec<Logic> {
        let mut b = vec![Logic::One; 10];
        b[0] = Logic::Zero;
        b[2] = Logic::Zero;
        if sre {
            b[3] = Logic::Zero;
        }
        b
    }
    /// Low power: R0 held LOW, other AWORD inputs Don't Care (Tables 40/41).
    fn low_power_row() -> Vec<Logic> {
        (0..10)
            .map(|i| if i == 0 { Logic::Zero } else { Logic::X })
            .collect()
    }
    /// CK edges `(time, rising)` with row/column levels chosen per edge; CA
    /// is driven 20 ps before its edge, APAR keeps even parity.
    fn wave_with(edges: &[(u64, bool)], ca: impl Fn(u64, usize) -> (Vec<Logic>, Logic)) -> Events {
        let mut e = Events::new();
        e.insert(
            0,
            ["CK", "WDQS0", "WDQS1"]
                .iter()
                .flat_map(|p| [bit(format!("{p}_t"), false), bit(format!("{p}_c"), true)])
                .collect(),
        );
        for (k, (at, rising)) in edges.iter().copied().enumerate() {
            let (row, col) = ca(at, k);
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
                .extend([bit("CK_t", rising), bit("CK_c", !rising)]);
        }
        e
    }
    fn run(s: &mut ActPinSession, e: Events) -> Result<(), String> {
        let through = *e.keys().last().unwrap() + 10_000;
        for (at, drives) in e {
            s.advance(SimTime(at), &drives)
                .map_err(|err| format!("at {at}: {err}"))?;
        }
        while let Some(next) = s.next_completion().filter(|n| n.0 <= through) {
            s.advance(next, &[])?;
        }
        Ok(())
    }
    /// Edges of 1 ns CK from 1 ns until (excluding) 13 ns, then a restart at
    /// `restart` with `period`, `count` edges long.
    fn edges(restart: u64, period: u64, count: u64) -> Vec<u64> {
        (0..24u64)
            .map(|k| NS + k * NS / 2)
            .chain((0..count).map(|j| restart + j * period / 2))
            .collect()
    }
    fn exits(s: &mut ActPinSession) -> Vec<SimTime> {
        s.drain_observations()
            .iter()
            .filter_map(|o| o.command.as_ref())
            .filter(|r| matches!(r.command, Command::PowerDownExit | Command::SelfRefreshExit))
            .map(|r| r.start)
            .collect()
    }

    /// Power-down: CK stops after tCKPDE and restarts at a phase unrelated to
    /// the old grid; PDX after 5 complete cycles of the new run.
    #[test]
    fn restart_at_any_phase_then_exit_after_five_new_cycles() {
        let restart = 71 * NS + 250_000;
        let mut s = session();
        run(&mut s, wave(false, &edges(restart, NS, 60), 24 + 10, &[])).unwrap();
        assert_eq!(exits(&mut s), vec![SimTime(restart + 5 * NS)]);
        assert!(!s.inspect_core().power_down);
        // Four new cycles are not stable enough (tCKPDX = 5, Table 93).
        let mut s = session();
        let err = run(&mut s, wave(false, &edges(restart, NS, 60), 24 + 8, &[])).unwrap_err();
        assert!(err.contains("5 stable CK"), "{err}");
    }

    /// A pulse of no declared width does not count toward stability: the
    /// count restarts at the next rising edge (Figures 48/56).
    #[test]
    fn a_bad_pulse_restarts_the_stability_count() {
        let restart = 71 * NS;
        let mut glitched = edges(restart, NS, 60);
        // The falling edge after the 4th new rising edge comes 0.25 ns early.
        glitched[24 + 7] -= 250_000;
        for (exit, ok) in [(24 + 10, false), (24 + 18, true)] {
            let mut s = session();
            let result = run(&mut s, wave(false, &glitched, exit, &[]));
            assert_eq!(result.is_ok(), ok, "{exit}: {result:?}");
        }
        // A restart whose pulses match no declared CK period never becomes
        // stable, however long it runs.
        let mut s = session();
        let err = run(
            &mut s,
            wave(true, &edges(restart, 3 * NS / 2, 60), 24 + 20, &[]),
        )
        .unwrap_err();
        assert!(err.contains("5 stable CK"), "{err}");
    }

    /// Self refresh: CK restarts at a declared other period; the core starts a
    /// new epoch and later commands decode on the new grid. Power-down cannot
    /// change the period.
    #[test]
    fn self_refresh_restart_at_new_period_and_refresh_on_the_new_grid() {
        let (restart, t) = (71 * NS, 2 * NS);
        let exit = 24 + 10;
        // REFab after tXS = MAX(10 x 2 ns, 50 ns) = 50 ns: 25 cycles later.
        let refab = (
            exit + 2 * 25,
            [
                true, true, false, false, false, false, false, false, false, false,
            ],
        );
        let events = wave(true, &edges(restart, t, 120), exit, &[refab]);
        let mut s = session();
        // Snapshot while CK is stopped; restored and continuous runs agree.
        let stop = 30 * NS;
        let (before, after): (Events, Events) = events.into_iter().partition(|(at, _)| *at <= stop);
        run(&mut s, before).unwrap();
        let mut restored =
            ActPinSession::from_snapshot_bytes(&s.snapshot_bytes("epoch").unwrap(), "epoch")
                .unwrap();
        for model in [&mut s, &mut restored] {
            run(model, after.clone()).unwrap();
        }
        for model in [&mut s, &mut restored] {
            let observations = model.drain_observations();
            assert!(
                observations
                    .iter()
                    .any(|o| o.kind == "ClockEpochStarted" && o.detail.contains("-> 2000000 fs"))
            );
            let committed: Vec<_> = observations
                .iter()
                .filter_map(|o| o.command.as_ref())
                .map(|r| (r.start, r.command.clone()))
                .collect();
            assert!(committed.contains(&(SimTime(restart + 5 * t), Command::SelfRefreshExit)));
            assert!(
                committed
                    .iter()
                    .any(|(at, c)| *at == SimTime(restart + 30 * t)
                        && matches!(c, Command::RefreshAll { .. }))
            );
        }
        // The same restart in power-down is a frequency-change fault.
        let mut s = session();
        let err = run(&mut s, wave(false, &edges(restart, t, 40), exit, &[])).unwrap_err();
        assert!(err.contains("CK period change"), "{err}");
    }

    /// Table 92 tIS/tIH/tCIPW are speed-bin data (REF:10169–10201): after a
    /// change to a period the profile declares no CA timing for, no CA sample
    /// is certified. The run stops as Indeterminate, not as a controller or
    /// CA parity fault; the declared period runs on.
    #[test]
    fn an_undeclared_ca_timing_period_is_indeterminate() {
        let (restart, t) = (71 * NS, 2 * NS);
        let events = wave(true, &edges(restart, t, 120), 24 + 10, &[]);
        let mut c = config();
        c.ca_input
            .as_mut()
            .unwrap()
            .periods
            .retain(|p| p.period_fs != t);
        let mut s = ActPinSession::with_data_strobes(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic clock epoch fixture; sections 6.3.4.1/2, 6.5".into(),
        )
        .unwrap();
        let err = run(&mut s, events.clone()).unwrap_err();
        assert!(
            err.contains("Indeterminate") && err.contains("Table 92"),
            "{err}"
        );
        assert!(!err.contains("parity"), "{err}");
        // Nothing decodes on the new grid: SRX never commits.
        assert!(exits(&mut s).is_empty());
        run(&mut session(), events).unwrap();
    }

    /// After the change the new period's own tIS/tIH bind the samples: the
    /// fixture drives CA 20 ps before each edge, exactly a declared 2 ns tIS
    /// of 20 ps, and one fs more fails. The frontier waits for the longest
    /// declared confirmation, so the later run still confirms in order.
    #[test]
    fn the_new_period_binds_its_own_ca_input_timing() {
        let (restart, t) = (71 * NS, 2 * NS);
        let refab = (
            24 + 10 + 2 * 25,
            [
                true, true, false, false, false, false, false, false, false, false,
            ],
        );
        let events = wave(true, &edges(restart, t, 120), 24 + 10, &[refab]);
        for (setup, ok) in [(20_000, true), (20_001, false)] {
            let mut c = config();
            let entry = c
                .ca_input
                .as_mut()
                .unwrap()
                .periods
                .iter_mut()
                .find(|p| p.period_fs == t)
                .unwrap();
            entry.setup.value = setup;
            entry.hold.value = 50_000;
            entry.pulse_width.value = setup + 50_000;
            let mut s = ActPinSession::with_data_strobes(
                c.validate().unwrap(),
                SimDuration(10_000),
                SimDuration(10_000),
                "synthetic clock epoch fixture; sections 6.3.4.1/2, 6.5".into(),
            )
            .unwrap();
            let result = run(&mut s, events.clone());
            assert_eq!(result.is_ok(), ok, "{setup}: {result:?}");
            if ok {
                assert_eq!(exits(&mut s), vec![SimTime(restart + 5 * t)]);
                // READ outputs leave their Table 92 windows on the new UI.
                let read = s.read_contract().unwrap();
                assert_eq!(read.ck, SimDuration(t));
                assert_eq!(
                    read.classes,
                    hbm3_model::config::read_window_classes(None, t).0
                );
                assert_eq!(read.classes, vec![(0, 420_000)]);
            }
        }
    }

    fn half_edges(from: u64, period: u64, count: u64, first_rising: bool) -> Vec<(u64, bool)> {
        (0..count)
            .map(|j| (from + j * period / 2, (j % 2 == 0) == first_rising))
            .collect()
    }
    /// CA by time: SRE/PDE entry + CNOP over the first 22 edges of each
    /// entry, low-power inputs until its exit, then RNOP/CNOP.
    fn by_time(
        entries: Vec<(u64, bool, u64)>,
        edges: &[(u64, bool)],
    ) -> impl Fn(u64, usize) -> (Vec<Logic>, Logic) {
        let index: Vec<u64> = edges.iter().map(|(t, _)| *t).collect();
        move |at, k| {
            for (entry, sr, exit) in &entries {
                if at >= *entry && at < *exit {
                    let first = index.iter().position(|t| t == entry).unwrap();
                    return if k < first + 22 {
                        (entry_row(*sr && k <= first + 1), Logic::One)
                    } else {
                        (low_power_row(), Logic::X)
                    };
                }
            }
            (vec![Logic::One; 10], Logic::One)
        }
    }
    fn epochs(s: &mut ActPinSession) -> Vec<String> {
        s.drain_observations()
            .into_iter()
            .filter(|o| o.kind == "ClockEpochStarted")
            .map(|o| o.detail)
            .collect()
    }

    /// After one frequency change, a later self refresh may change back to
    /// the profile's initial period (all declared periods stay legal).
    #[test]
    fn a_second_self_refresh_can_return_to_the_initial_period() {
        let mut e: Vec<(u64, bool)> = half_edges(NS, NS, 24, true);
        e.extend(half_edges(71 * NS, 2 * NS, 84, true));
        e.extend(half_edges(201 * NS, NS, 40, true));
        // SRX after 5 cycles of each restart; tXS = MAX(20, 50) = 50 ns.
        let ca = by_time(vec![(NS, true, 81 * NS), (131 * NS, true, 206 * NS)], &e);
        let mut s = session();
        run(&mut s, wave_with(&e, ca)).unwrap();
        let started = epochs(&mut s);
        assert_eq!(started.len(), 2, "{started:?}");
        assert!(started[1].contains("2000000 fs -> 1000000 fs"));
        assert!(!s.inspect_core().self_refresh);
    }

    /// A restart that gives one rising edge and then rests HIGH violates the
    /// power-down CK state (Table 40) once no declared period can explain
    /// the missing falling edge.
    #[test]
    fn power_down_restart_cannot_rest_high_after_one_rising_edge() {
        let mut e = half_edges(NS, NS, 24, true);
        e.push((71 * NS + 250_000, true));
        let ca = by_time(vec![(NS, false, u64::MAX)], &e);
        let mut events = wave_with(&e, ca);
        events.insert(100 * NS, vec![]);
        let mut s = session();
        let err = run(&mut s, events).unwrap_err();
        assert!(err.contains("missing CK edge"), "{err}");
    }

    /// Section 6.3.4.2: after tCKSRE the controller may change the frequency
    /// without stopping CK. The run is learned from the rising edge that
    /// starts the first longer cycle, so its five cycles count from there.
    #[test]
    fn self_refresh_frequency_change_without_stopping_keeps_the_first_new_cycle() {
        let mut e = half_edges(NS, NS, 24, true);
        e.extend(half_edges(13 * NS, 2 * NS, 30, true));
        let ca = by_time(vec![(NS, true, 23 * NS)], &e);
        let mut s = session();
        run(&mut s, wave_with(&e, ca)).unwrap();
        assert_eq!(exits(&mut s), vec![SimTime(23 * NS)]);
    }

    /// Self refresh after tCKSRE: CK is Don't Care (Table 41), so an invalid
    /// level, or stopping HIGH right after the tCKSRE-th rising edge, is not
    /// a fault; power-down must still rest LOW.
    #[test]
    fn self_refresh_ck_is_dont_care_after_tcksre() {
        let mut e = half_edges(NS, NS, 23, true);
        e.extend(half_edges(71 * NS, NS, 30, true));
        for sr in [true, false] {
            let ca = by_time(vec![(NS, sr, 76 * NS)], &e);
            let mut events = wave_with(&e, ca);
            if sr {
                events.insert(
                    20 * NS,
                    vec![drive("CK_t", Logic::X), drive("CK_c", Logic::X)],
                );
                events.insert(30 * NS, vec![bit("CK_t", false), bit("CK_c", true)]);
            }
            let mut s = session();
            let result = run(&mut s, events);
            if sr {
                result.unwrap();
                assert_eq!(exits(&mut s), vec![SimTime(76 * NS)]);
            } else {
                assert!(result.unwrap_err().contains("missing CK edge"));
            }
        }
    }
}
