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
    assert_eq!(
        applicability(&d),
        Some(DecisionStatus::NeedsAction),
        "{d:?}"
    );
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
        range.period_fs = if range.period_fs == 2 * NS {
            NS
        } else {
            range.period_fs
        };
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
    assert!(
        details.iter().any(|(_, d)| d.contains("MR4 RAS")),
        "{details:?}"
    );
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

fn mrs(address: u8, value: u8) -> Command {
    Command::ModeRegisterSet { address, value }
}
fn mode_rule(d: &CommandDecision) -> Option<DecisionStatus> {
    d.blockers
        .iter()
        .find(|b| b.rule.rule == "mode register encoding/range")
        .map(|b| b.status)
}
/// Speed-bin applicability at MRS (Tables 12/13; section 6.5): an MRS that
/// programs RL or WL is checked against the range declared for the tCK in
/// force, not only against the code range. At 8 ns: RL 7..=10, WL 4..=8.
#[test]
fn mrs_programs_only_latencies_of_the_current_speed_bin() {
    let mut c = config();
    let ranges = &mut c.clock_epochs.as_mut().unwrap().latency_ranges;
    ranges
        .iter_mut()
        .find(|r| r.period_fs == 8 * NS)
        .unwrap()
        .read_latency = [7, 10];
    let t = 8 * NS;
    let (s, srx) = change(c.clone(), t);
    let at = srx + 10 * t;
    for (value, status) in [
        (6, Some(DecisionStatus::NeedsAction)),
        (7, None),
        (10, None),
        (11, Some(DecisionStatus::NeedsAction)),
    ] {
        assert_eq!(
            mode_rule(&decide(&s, at, mrs(2, value))),
            status,
            "RL {value}"
        );
    }
    // MR1 WL (PL 0): 8 fits, 9 does not.
    assert_eq!(mode_rule(&decide(&s, at, mrs(1, 8))), None);
    assert_eq!(
        mode_rule(&decide(&s, at, mrs(1, 9))),
        Some(DecisionStatus::NeedsAction)
    );
    // At the profile's own 1 ns period (no range declared) any code goes.
    let base = Simulator::new(c.clone().validate().unwrap());
    assert_eq!(mode_rule(&decide(&base, 20 * NS, mrs(2, 90))), None);
    // A period without a declared range: the MRS is Indeterminate, not
    // rejected as a controller error.
    c.clock_epochs.as_mut().unwrap().latency_ranges.clear();
    let (s, srx) = change(c, t);
    assert_eq!(
        mode_rule(&decide(&s, srx + 10 * t, mrs(2, 6))),
        Some(DecisionStatus::Indeterminate)
    );
}
#[test]
fn the_profile_configuration_must_fit_its_own_declared_speed_bin() {
    let mut c = config();
    let own = c.clock_epochs.as_ref().unwrap().latency_ranges[0].clone();
    let mut range = own.clone();
    range.period_fs = NS;
    for (rl, wl, ok) in [
        ([6, 6], [4, 4], true),
        ([7, 10], [4, 4], false),
        ([4, 10], [5, 8], false),
    ] {
        range.read_latency = rl;
        range.write_latency = wl;
        let mut c = c.clone();
        c.clock_epochs
            .as_mut()
            .unwrap()
            .latency_ranges
            .push(range.clone());
        assert_eq!(c.validate().is_ok(), ok, "{rl:?} {wl:?}");
    }
    c.clock_epochs.as_mut().unwrap().latency_ranges[0].parity_latency = Some([2, 1]);
    assert!(c.validate().is_err());
}
/// Section 6.4.3 (REF:6054): the supported PL "may be interface speed
/// specific". With a per-period PL range, a parity-enabled READ/WRITE after
/// the change needs a supported PL, and MRS may only program one.
#[test]
fn parity_latency_follows_the_speed_bin_of_the_current_tck() {
    let parity: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json")).unwrap();
    let mut c = config();
    c.features.push("data_parity".into());
    c.data_parity = parity.data_parity.clone();
    c.data_parity.as_mut().unwrap().latency.value = 0;
    let t = 8 * NS;
    c.clock_epochs
        .as_mut()
        .unwrap()
        .latency_ranges
        .iter_mut()
        .find(|r| r.period_fs == t)
        .unwrap()
        .parity_latency = Some([0, 1]);
    // MR0: RPAR/WPAR on; MR1: WL 4, PL 2, both at the profile's 1 ns.
    let mut s = Simulator::new(c.validate().unwrap());
    issue(&mut s, 2 * NS, "mr0", mrs(0, 0x30));
    issue(&mut s, 30 * NS, "mr1", mrs(1, 2 << 5 | 4));
    s.run_until(SimTime(60 * NS)).unwrap();
    let origin = 61 * NS + TCKSRE;
    issue(&mut s, 61 * NS, "sre", Command::SelfRefreshEnter);
    s.start_clock_epoch(SimTime(origin), t).unwrap();
    let srx = origin + 5 * t;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    let act = srx + 10 * t;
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
    let at = act + 3 * t;
    let d = decide(&s, at, read());
    assert_eq!(
        applicability(&d),
        Some(DecisionStatus::NeedsAction),
        "{d:?}"
    );
    assert!(d.blockers.iter().any(|b| b.detail.contains("PL 2")));
    // MRS may program PL 1, not PL 2, at 8 ns.
    assert_eq!(mode_rule(&decide(&s, at, mrs(1, 1 << 5 | 4))), None);
    assert_eq!(
        mode_rule(&decide(&s, at, mrs(1, 2 << 5 | 4))),
        Some(DecisionStatus::NeedsAction)
    );
}
/// A period whose speed-bin row declares RL/WL but no PL range does not
/// certify the profile's period-independent data_parity range there: a
/// nonzero PL is Indeterminate at access and at MRS; PL 0 stays programmable.
#[test]
fn a_period_without_a_pl_range_leaves_a_nonzero_pl_uncertified() {
    let parity: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json")).unwrap();
    let mut c = config();
    c.features.push("data_parity".into());
    c.data_parity = parity.data_parity.clone();
    c.data_parity.as_mut().unwrap().latency.value = 0;
    let t = 2 * NS;
    let mut s = Simulator::new(c.validate().unwrap());
    issue(&mut s, 2 * NS, "mr0", mrs(0, 0x30));
    issue(&mut s, 30 * NS, "mr1", mrs(1, 2 << 5 | 4));
    s.run_until(SimTime(60 * NS)).unwrap();
    let origin = 61 * NS + TCKSRE;
    issue(&mut s, 61 * NS, "sre", Command::SelfRefreshEnter);
    s.start_clock_epoch(SimTime(origin), t).unwrap();
    let srx = origin + 5 * t;
    issue(&mut s, srx, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(srx)).unwrap();
    let act = align(origin, t, srx + 50 * NS);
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
    let at = align(origin, t, act + t + 10 * NS);
    assert_eq!(
        applicability(&decide(&s, at, read())),
        Some(DecisionStatus::Indeterminate)
    );
    assert_eq!(
        mode_rule(&decide(&s, at, mrs(1, 2 << 5 | 4))),
        Some(DecisionStatus::Indeterminate)
    );
    assert_eq!(mode_rule(&decide(&s, at, mrs(1, 4))), None);
}
/// Tables 14-16: the vendor's supported MR3 WR / MR4 RAS / MR5 RTP codes
/// are contiguous ranges; a legal code outside them is unsupported, at MRS
/// and in the profile's own auto-precharge configuration.
#[test]
fn mr3_mr4_mr5_codes_must_be_vendor_supported() {
    let ap: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mut c = ap.clone();
    c.features.push("mrs".into());
    c.mrs = config().mrs;
    let support = |wr, ras, rtp| hbm3_model::config::MrSupportConfig {
        wr: Some(wr),
        ras: Some(ras),
        rtp: Some(rtp),
        evidence: hbm3_model::config::Evidence {
            kind: hbm3_model::config::EvidenceKind::Synthetic,
            document: "mechanism-test".into(),
            locator: "synthetic MR3/MR4/MR5 support ranges; Tables 14-16".into(),
        },
    };
    let a = ap.auto_precharge.clone().unwrap();
    c.mr_support = Some(support(
        [a.wr_cycles, 40],
        [a.ras_cycles, 40],
        [a.rtp_cycles, 8],
    ));
    let s = Simulator::new(c.clone().validate().unwrap());
    for (address, value, ok) in [
        (3, 40, true),
        (3, 41, false),
        (4, 40, true),
        (4, 41, false),
        (5, a.rtp_cycles as u8, true),
        (5, 9, false),
    ] {
        let status = mode_rule(&decide(&s, 2 * NS, mrs(address, value)));
        assert_eq!(
            status,
            if ok {
                None
            } else {
                Some(DecisionStatus::Unsupported)
            },
            "MR{address} {value}"
        );
    }
    let mut bad = c.clone();
    bad.mr_support = Some(support([a.wr_cycles + 1, 40], [a.ras_cycles, 40], [2, 8]));
    assert!(bad.validate().is_err());
    let mut bad = c;
    bad.mr_support = Some(support([8, 7], [4, 40], [2, 8]));
    assert!(bad.validate().is_err());
}

/// Table 93 note 17: tCCDR is vendor specific and frequency dependent,
/// within tCCDS + 1..=tCCDS + 2 nCK (read as such, JEDEC-REVIEW).
#[test]
fn tccdr_must_lie_within_tccds_plus_one_to_two() {
    use hbm3_model::config::Timing;
    let sid = |v: u64| {
        let mut c = config();
        c.density_code = hbm3_model::act::Catalog::embedded()
            .unwrap()
            .profiles
            .iter()
            .find(|p| p.sid_bits > 0)
            .unwrap()
            .density_code
            .clone();
        let mut p = c.timings[&Timing::CcdShort].clone();
        p.value = v;
        c.timings.insert(Timing::CcdReadSid, p);
        c
    };
    for (v, ok) in [(2, false), (3, true), (4, true), (5, false)] {
        assert_eq!(sid(v).validate().is_ok(), ok, "{v}");
    }
    for (v, ok) in [(3, true), (5, false)] {
        let mut c = sid(3);
        c.clock_epochs.as_mut().unwrap().latency_ranges[0].ccdr = Some(v);
        assert_eq!(c.validate().is_ok(), ok, "range {v}");
    }
}
/// After a frequency change the cross-SID READ gap is the tCCDR declared for
/// the new period, or, undeclared, the supported maximum tCCDS + 2.
#[test]
fn tccdr_follows_the_period_and_defaults_to_its_supported_maximum() {
    use hbm3_model::config::Timing;
    let probe = |declared: Option<u64>| {
        let mut c = config();
        c.density_code = hbm3_model::act::Catalog::embedded()
            .unwrap()
            .profiles
            .iter()
            .find(|p| p.sid_bits > 0)
            .unwrap()
            .density_code
            .clone();
        let mut p = c.timings[&Timing::CcdShort].clone();
        p.value = 3;
        c.timings.insert(Timing::CcdReadSid, p);
        let t = 2 * NS;
        c.clock_epochs
            .as_mut()
            .unwrap()
            .latency_ranges
            .iter_mut()
            .find(|r| r.period_fs == t)
            .unwrap()
            .ccdr = declared;
        let (mut s, srx) = change(c, t);
        let act = align(TCKSRE, t, srx + (10 * t).max(50 * NS));
        let other = BankKey {
            pc: 0,
            sid: 1,
            bank: 4,
        };
        issue(
            &mut s,
            act,
            "act0",
            Command::Activate {
                bank: bank(),
                row: 3,
            },
        );
        issue(
            &mut s,
            act + 2 * t,
            "act1",
            Command::Activate {
                bank: other,
                row: 3,
            },
        );
        let read = align(TCKSRE, t, act + 3 * t + 10 * NS);
        issue(
            &mut s,
            read,
            "rd0",
            Command::Read {
                bank: bank(),
                column: 0,
            },
        );
        s.run_until(SimTime(read + t)).unwrap();
        let candidate = CommandInput {
            id: "rd1".into(),
            command: Command::Read {
                bank: other,
                column: 0,
            },
        };
        let q = s
            .evaluate_timing_constraints(SimTime(read + 3 * t), &candidate)
            .unwrap();
        q.assessment
            .violations
            .iter()
            .any(|v| v.rule == "CcdReadSid")
    };
    // Declared 3 at 2 ns: 3 tCK later is legal; undeclared: 4 applies.
    assert!(!probe(Some(3)));
    assert!(probe(None));
}

/// Joint: after a self-refresh change to tCK 8 ns, tRREFD's 3 nCK term
/// (24 ns) outweighs its 8 ns time term: an ACT to another bank activating
/// 16 ns after REFpb waits; at 24 ns it may go. Same-bank and other-PC
/// commands keep their own bounds (tRFCpb; none).
#[test]
fn trrefd_cycle_term_binds_after_a_change_to_a_slow_tck() {
    let t = 8 * NS;
    let (mut s, srx) = change(config(), t);
    let refpb = align(TCKSRE, t, srx + (10 * t).max(50 * NS));
    issue(
        &mut s,
        refpb,
        "refpb",
        Command::RefreshBank { bank: bank() },
    );
    s.run_until(SimTime(refpb)).unwrap();
    let other = BankKey {
        pc: 0,
        sid: 0,
        bank: 4,
    };
    let rrefd = |d: &CommandDecision| d.timing.violations.iter().any(|v| v.rule == "tRREFD.nCK");
    // ACT issued one tCK earlier activates on its second rising edge.
    assert!(rrefd(&decide(
        &s,
        refpb + t,
        Command::Activate {
            bank: other,
            row: 1
        }
    )));
    assert!(!rrefd(&decide(
        &s,
        refpb + 2 * t,
        Command::Activate {
            bank: other,
            row: 1
        }
    )));
    let pc1 = BankKey {
        pc: 1,
        sid: 0,
        bank: 4,
    };
    assert!(!rrefd(&decide(
        &s,
        refpb + t,
        Command::Activate { bank: pc1, row: 1 }
    )));
}
