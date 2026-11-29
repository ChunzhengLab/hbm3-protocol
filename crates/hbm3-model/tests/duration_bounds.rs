//! Table 93 tRAS(max) = tPD(max) = 9 x tREFI (REF:11159–11161,
//! REF:11309–11311) as obligations that expire by time alone. Synthetic
//! tREFI 100 ns, so both bounds are 900 ns; tCK 1 ns.
//!
//! An open bank or a power-down cannot be refreshed, so while refresh
//! accounting runs, the bank's 9 x tREFI refresh gap (section 6.3.2.5,
//! measured from its last refresh, before the ACT/PDE) always fails first
//! and stops the run. The bounds are therefore asserted through their real
//! creation, fulfilment and cancellation paths and through that dominance;
//! the inclusive deadline and the late end are unit-tested in
//! `duration_bounds.rs`.
use hbm3_model::{
    config::{Config, TemperatureRefresh, ViolationPolicy},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    duration_bounds::BoundKind,
    lifecycle::InitAction,
    response::DeviceConsequence,
    thermal::RefreshBand,
    types::SimTime,
};
const NS: u64 = 1_000_000;
const BOUND: u64 = 900 * NS;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap()
}
/// Bank `b` of PC0 (a one-argument `bank` elsewhere takes the PC).
fn pc0_bank(b: u8) -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: b,
    }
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
fn kinds(s: &Simulator) -> Vec<BoundKind> {
    s.duration_bounds().iter().map(|b| b.kind).collect()
}
/// ACT at 10 ns; returns the simulator and the row's activation edge.
fn opened(c: Config) -> (Simulator, u64) {
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        10 * NS,
        "act",
        Command::Activate {
            bank: pc0_bank(0),
            row: 1,
        },
    );
    s.run_until(SimTime(12 * NS)).unwrap();
    let open = s.duration_bounds()[0].clone();
    assert_eq!(open.kind, BoundKind::RowOpen(pc0_bank(0)));
    assert_eq!(open.origin, "act");
    // The row opens on ACT's second rising edge (section 6.3.2.2).
    assert_eq!(open.started, SimTime(11 * NS));
    assert_eq!(open.deadline, Some(SimTime(open.started.0 + BOUND)));
    (s, open.started.0)
}

#[test]
fn explicit_pre_and_preab_end_row_bounds_per_bank() {
    let (mut s, _) = opened(config());
    issue(
        &mut s,
        20 * NS,
        "act1",
        Command::Activate {
            bank: pc0_bank(1),
            row: 1,
        },
    );
    issue(
        &mut s,
        40 * NS,
        "pre",
        Command::Precharge { bank: pc0_bank(0) },
    );
    s.run_until(SimTime(41 * NS)).unwrap();
    // Bank 1 keeps its own, later bound (legal parallelism).
    assert_eq!(kinds(&s), vec![BoundKind::RowOpen(pc0_bank(1))]);
    assert_eq!(s.duration_bounds()[0].started, SimTime(21 * NS));
    issue(&mut s, 60 * NS, "preab", Command::PrechargeAll { pc: 0 });
    s.run_until(SimTime(61 * NS)).unwrap();
    assert!(kinds(&s).is_empty());
}

#[test]
fn auto_precharge_start_ends_the_row_bound() {
    let ap: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mut c = config();
    c.features.push("auto_precharge".into());
    c.auto_precharge = ap.auto_precharge.clone();
    c.timings = ap.timings.clone();
    c.read_latency = ap.read_latency.clone();
    c.write_latency = ap.write_latency;
    let (mut s, _) = opened(c);
    issue(
        &mut s,
        40 * NS,
        "rda",
        Command::ReadAuto {
            bank: pc0_bank(0),
            column: 0,
        },
    );
    // The planned close alone does not end the bound; its start does.
    s.run_until(SimTime(41 * NS)).unwrap();
    assert_eq!(kinds(&s), vec![BoundKind::RowOpen(pc0_bank(0))]);
    s.run_until(SimTime(80 * NS)).unwrap();
    assert!(kinds(&s).is_empty(), "{:?}", s.diagnostics());
}

#[test]
fn power_down_bound_runs_from_pde_to_pdx_beside_open_rows() {
    let (mut s, _) = opened(config());
    issue(&mut s, 30 * NS, "pde", Command::PowerDownEnter);
    s.run_until(SimTime(31 * NS)).unwrap();
    // Active power-down: the row keeps its bound, the channel gains one.
    assert_eq!(
        kinds(&s),
        vec![BoundKind::RowOpen(pc0_bank(0)), BoundKind::PowerDown]
    );
    let pd = s.duration_bounds()[1].clone();
    assert_eq!((pd.origin.as_str(), pd.started), ("pde", SimTime(30 * NS)));
    assert_eq!(pd.deadline, Some(SimTime(30 * NS + BOUND)));
    issue(&mut s, 60 * NS, "pdx", Command::PowerDownExit);
    s.run_until(SimTime(61 * NS)).unwrap();
    // PDX ends only the power-down bound.
    assert_eq!(kinds(&s), vec![BoundKind::RowOpen(pc0_bank(0))]);
}

#[test]
fn refresh_credit_never_extends_a_row_bound_and_the_refresh_gap_fails_first() {
    // Refresh served ahead before the ACT moves neither bound.
    let mut s = Simulator::new(config().validate().unwrap());
    for i in 0..4 {
        issue(
            &mut s,
            (10 + 50 * i) * NS,
            &format!("ref{i}"),
            Command::RefreshAll { pc: 0 },
        );
    }
    issue(
        &mut s,
        300 * NS,
        "act",
        Command::Activate {
            bank: pc0_bank(0),
            row: 1,
        },
    );
    s.run_until(SimTime(302 * NS)).unwrap();
    let open = s.duration_bounds()[0].clone();
    assert_eq!(open.deadline, Some(SimTime(open.started.0 + BOUND)));
    // The open bank cannot be refreshed: its refresh gap ends before the
    // row bound and stops the run, under either host policy.
    for policy in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        let mut c = config();
        c.violation_policy = policy;
        let (mut s, start) = opened(c);
        let error = s.run_until(SimTime(start + BOUND + 1)).unwrap_err();
        assert!(error.contains("refresh"), "{error}");
        assert!(
            s.diagnostics()
                .iter()
                .all(|d| !matches!(d.consequence, DeviceConsequence::DurationLimitExceeded(_)))
        );
        assert!(s.diagnostics().last().unwrap().at.0 < start + BOUND);
    }
}

#[test]
fn reset_cancels_open_bounds_and_snapshot_keeps_them() {
    let (s, _) = opened(config());
    let restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("bounds").unwrap(), "bounds").unwrap();
    assert_eq!(restored.duration_bounds(), s.duration_bounds());
    let mut c = config();
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.mrs = mrs.mrs;
    c.features.push("mrs".into());
    let (mut s, _) = opened(c);
    issue(
        &mut s,
        100 * NS,
        "reset",
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: true },
        },
    );
    s.run_until(SimTime(100 * NS)).unwrap();
    assert!(kinds(&s).is_empty());
}

#[test]
fn without_a_declared_trefi_the_bound_has_no_deadline_and_never_reports() {
    let mut c = config();
    c.refresh_accounting = None;
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        10 * NS,
        "act",
        Command::Activate {
            bank: pc0_bank(0),
            row: 1,
        },
    );
    s.run_until(SimTime(5 * BOUND)).unwrap();
    assert_eq!(s.duration_bounds()[0].deadline, None);
    assert!(s.diagnostics().is_empty());
}

#[test]
fn a_hotter_band_accrues_the_remaining_bound_faster() {
    // Declared policy: progress accrues base tREFI x the Table 44 rate in
    // force. Half the bound at 1x, the rest at 2x: 450 + 225 ns.
    let mut c = config();
    c.refresh_accounting.as_mut().unwrap().temperature = Some(TemperatureRefresh {
        initial: RefreshBand::Base,
        evidence: "synthetic hottest-die evidence; JESD238B.01 Table 44".into(),
    });
    let (mut s, start) = opened(c);
    s.enqueue_refresh_band(
        SimTime(start + BOUND / 2),
        RefreshBand::Double,
        "synthetic sensor",
    )
    .unwrap();
    s.run_until(SimTime(start + BOUND / 2)).unwrap();
    assert_eq!(
        s.duration_bounds()[0].deadline,
        Some(SimTime(start + BOUND / 2 + BOUND / 4))
    );
}
