//! Independent JESD238B.01 CA/AERR tests. All timing profiles are synthetic;
//! these tests are mechanism evidence, not device/electrical compliance.
//! Expected values come from §6.4.1/Table 42/Figures 48,56–60 and the explicitly
//! selected S1–S6 project semantics. No evaluate/plan/checker is used as an oracle.
use hbm3_model::{
    act_pin_session::ActPinSession,
    ca_parity::{CaParity, CaParityOutput},
    clocked::{ClockedConfig, ClockedSampler},
    config::{Config, Startup},
    device::{BankKey, BankState, Command, Observation},
    memory::BurstAddress,
    pins::{Direction, Driver, Logic, PinBus, PinDrive},
    response::ReportPolicy,
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const CK: u64 = 1_000_000;
const HOLD: u64 = 10_000;
const SETUP: u64 = 20_000;
const DELAY: u64 = 2 * CK + CK / 8;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ca-parity.json")).unwrap()
}
fn power_config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap()
}
fn session(mut c: Config, delay: u64) -> ActPinSession {
    c.ca_parity.as_mut().unwrap().report_delay.value = delay;
    ActPinSession::with_data_strobes(
        {
            let mut c = c;
            let ca = c.ca_input.as_mut().unwrap();
            ca.setup.value = HOLD;
            ca.hold.value = HOLD;
            ca.pulse_width.value = ca.setup.value + ca.hold.value;
            c
        }
        .validate()
        .unwrap(),
        SimDuration(HOLD),
        SimDuration(HOLD),
        "synthetic independent CA fixture; JESD238B.01 §6.4.1 Table 42".into(),
    )
    .unwrap()
}
fn drive(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn bit(pin: impl Into<String>, value: bool) -> PinDrive {
    drive(pin, if value { Logic::One } else { Logic::Zero })
}
fn put(e: &mut Events, at: u64, d: PinDrive) {
    let ds = e.entry(at).or_default();
    ds.retain(|old| old.pin != d.pin);
    ds.push(d);
}
fn lanes() -> Vec<String> {
    (0..10)
        .map(|i| format!("R{i}"))
        .chain((0..8).map(|i| format!("C{i}")))
        .chain(["ARFU".into(), "APAR".into()])
        .collect()
}
fn run(s: &mut ActPinSession, e: &Events, from: u64, until: u64) -> Result<(), String> {
    let mut last = None;
    for (&at, ds) in e.range(from..=until) {
        while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
            assert!(
                last.is_none_or(|v| t.0 > v),
                "non-progressing completion {t:?}"
            );
            s.advance(t, &[])?;
            last = Some(t.0);
        }
        s.advance(SimTime(at), ds)?;
        last = Some(at);
    }
    while let Some(t) = s.next_completion().filter(|t| t.0 <= until) {
        assert!(
            last.is_none_or(|v| t.0 > v),
            "non-progressing completion {t:?}"
        );
        s.advance(t, &[])?;
        last = Some(t.0);
    }
    if last != Some(until) {
        s.advance(SimTime(until), &[])?;
    }
    Ok(())
}
fn nops(end: u64) -> Events {
    let mut e = Events::new();
    e.insert(
        0,
        vec![
            bit("CK_t", false),
            bit("CK_c", true),
            bit("RESET_n", true),
            bit("WRST_n", true),
            bit("WDQS0_t", false),
            bit("WDQS0_c", true),
            bit("WDQS1_t", false),
            bit("WDQS1_c", true),
        ],
    );
    for half in 2..=2 * end + 1 {
        let at = half * CK / 2;
        ca_edge(&mut e, at, [true; 10], [true; 8]);
        e.entry(at)
            .or_default()
            .extend([bit("CK_t", half % 2 == 0), bit("CK_c", half % 2 != 0)]);
    }
    e
}
fn ca_edge(e: &mut Events, at: u64, r: [bool; 10], c: [bool; 8]) {
    for (i, v) in r.into_iter().enumerate() {
        put(e, at - SETUP, bit(format!("R{i}"), v));
    }
    for (i, v) in c.into_iter().enumerate() {
        put(e, at - SETUP, bit(format!("C{i}"), v));
    }
    put(e, at - SETUP, bit("ARFU", false));
    // Independent Table 42 even-sum encoder, not the model's parity routine.
    let ones = r.into_iter().chain(c).filter(|v| *v).count();
    put(e, at - SETUP, bit("APAR", ones % 2 == 1));
}
fn flip(e: &mut Events, at: u64, pin: &str) {
    let d = e
        .get_mut(&(at - SETUP))
        .unwrap()
        .iter_mut()
        .find(|d| d.pin == pin)
        .unwrap();
    d.value = match d.value {
        Logic::One => Logic::Zero,
        Logic::Zero => Logic::One,
        _ => panic!("known input required"),
    };
}
fn odd(e: &mut Events, cycle: u64, edge_mask: u8) {
    for edge in 0..2 {
        if edge_mask & (1 << edge) != 0 {
            flip(e, cycle + edge * CK / 2, "APAR");
        }
    }
}
fn outputs(s: &mut ActPinSession) -> Vec<(u64, Logic)> {
    s.drain_ca_outputs()
        .into_iter()
        .map(|o| (o.at.0, o.value))
        .collect()
}
fn unique_times(o: &[CaParityOutput]) {
    let mut times = std::collections::BTreeSet::new();
    for v in o {
        assert!(times.insert(v.at), "two AERR records at {:?}: {o:?}", v.at);
    }
}
fn diagnostics(s: &ActPinSession, consequence: &str) -> Vec<serde_json::Value> {
    s.inspect_core()
        .diagnostics
        .iter()
        .map(|d| serde_json::to_value(d).unwrap())
        .filter(|d| {
            d["kind"] == "CaParity"
                && (d["consequence"] == consequence || d["consequence"].get(consequence).is_some())
        })
        .collect()
}

/// E1/E2: Table 42 and Tables 30/31 note 3 include every bit, even V/ARFU.
/// Use physical pins and confirmed double-edge sampling; do not decode arbitrary
/// bit patterns as commands. The command-execution integration is tested below.
#[test]
fn e1_e2_twenty_physical_inputs_and_independent_edge_sums() {
    for lane in 0..20 {
        for mask in 0..4 {
            for two_on_same_edge in [false, true] {
                let names = lanes();
                let bus = PinBus::new(
                    names
                        .iter()
                        .cloned()
                        .chain(["CK_t".into(), "CK_c".into()])
                        .map(|p| (p, Direction::Input)),
                )
                .unwrap();
                let mut sampler = ClockedSampler::new(
                    bus,
                    ClockedConfig {
                        positive: "CK_t".into(),
                        negative: "CK_c".into(),
                        lanes: names.clone(),
                        setup: SimDuration(HOLD),
                        hold: SimDuration(HOLD),
                        pulse_width: SimDuration(0),
                        latch: vec![],
                        rule: "independent physical CA sampling".into(),
                        source: "Table 42; synthetic aperture".into(),
                    },
                )
                .unwrap();
                let mut p = config().ca_parity.unwrap().report_delay;
                p.value = DELAY;
                let mut ca = CaParity::new(CK, p, true).unwrap();
                ca.drain_outputs();
                sampler
                    .advance(SimTime(0), &[bit("CK_t", false), bit("CK_c", true)])
                    .unwrap();
                let mut reports = vec![];
                for edge in 0..2 {
                    let at = CK + edge * CK / 2;
                    let ds: Vec<_> = names
                        .iter()
                        .enumerate()
                        .map(|(i, pin)| {
                            bit(
                                pin,
                                mask & (1 << edge) != 0
                                    && (i == lane || two_on_same_edge && i == (lane + 1) % 20),
                            )
                        })
                        .collect();
                    sampler.advance(SimTime(at - SETUP), &ds).unwrap();
                    assert!(
                        sampler
                            .advance(
                                SimTime(at),
                                &[bit("CK_t", edge == 0), bit("CK_c", edge != 0)]
                            )
                            .unwrap()
                            .frames
                            .is_empty()
                    );
                    for frame in sampler.advance(SimTime(at + HOLD), &[]).unwrap().frames {
                        assert!(frame.lanes.iter().all(|l| l.faults.is_empty()));
                        if let Some(r) = ca.push(frame).unwrap() {
                            reports.push(r);
                        }
                    }
                }
                let error = mask != 0 && !two_on_same_edge;
                assert_eq!(
                    reports.len(),
                    usize::from(error),
                    "lane={lane}, mask={mask}, pair={two_on_same_edge}"
                );
                if error {
                    assert_eq!(reports[0].value, Logic::One);
                    assert_eq!(reports[0].output_from, Some(SimTime(CK + DELAY)));
                    assert_eq!(reports[0].output_until, Some(SimTime(2 * CK + DELAY)));
                }
                ca.advance_outputs(SimTime(5 * CK)).unwrap();
                assert_eq!(
                    ca.drain_outputs()
                        .iter()
                        .map(|o| (o.at.0, o.value))
                        .collect::<Vec<_>>(),
                    if error {
                        vec![(CK + DELAY, Logic::One), (2 * CK + DELAY, Logic::Zero)]
                    } else {
                        vec![]
                    }
                );
            }
        }
    }
}

/// E3/E4: Figures 58/59 count falling errors from the cycle's rising edge;
/// Figure 60 merges adjacent intervals. Table 93 note 25 permits analog delay.
#[test]
fn e3_e4_pulse_boundaries_separation_and_merge_at_one_fs() {
    for delay in [0, DELAY] {
        for cycles in [
            vec![(4, 1)],
            vec![(4, 2)],
            vec![(4, 3)],
            vec![(4, 2), (6, 3)],
            vec![(4, 1), (5, 2), (6, 3)],
        ] {
            let mut e = nops(13);
            for &(t, mask) in &cycles {
                odd(&mut e, t * CK, mask);
            }
            let mut s = session(config(), delay);
            // The zero-delay realization records physical time after both edges
            // are confirmed; it cannot expose a falling-edge result beforehand.
            if delay > CK {
                let p = 4 * CK + delay;
                run(&mut s, &e, 0, p - 1 + HOLD).unwrap();
                assert_eq!(s.aerr(), Some(Logic::Zero));
                run(&mut s, &e, p + HOLD, p + HOLD).unwrap();
                assert_eq!(s.aerr(), Some(Logic::One));
                run(&mut s, &e, p + HOLD + 1, 13 * CK + HOLD).unwrap();
            } else {
                run(&mut s, &e, 0, 13 * CK + HOLD).unwrap();
            }
            let o = s.drain_ca_outputs();
            unique_times(&o);
            let expected = if cycles.len() == 3 {
                vec![
                    (0, Logic::Zero),
                    (4 * CK + delay, Logic::One),
                    (7 * CK + delay, Logic::Zero),
                ]
            } else if cycles.len() == 2 {
                vec![
                    (0, Logic::Zero),
                    (4 * CK + delay, Logic::One),
                    (5 * CK + delay, Logic::Zero),
                    (6 * CK + delay, Logic::One),
                    (7 * CK + delay, Logic::Zero),
                ]
            } else {
                vec![
                    (0, Logic::Zero),
                    (4 * CK + delay, Logic::One),
                    (5 * CK + delay, Logic::Zero),
                ]
            };
            assert_eq!(
                o.iter().map(|v| (v.at.0, v.value)).collect::<Vec<_>>(),
                expected
            );
            // Independent half-open interval oracle, at both boundaries ±1 fs.
            for &(t, _) in &cycles {
                for bound in [t * CK + delay, (t + 1) * CK + delay] {
                    for at in [bound - 1, bound, bound + 1] {
                        let actual = o.iter().rev().find(|o| o.at.0 <= at).unwrap().value;
                        let high = cycles
                            .iter()
                            .any(|&(c, _)| c * CK + delay <= at && at < (c + 1) * CK + delay);
                        assert_eq!(actual, if high { Logic::One } else { Logic::Zero });
                    }
                }
            }
        }
    }
}

// Table 31 manual MRS encoding, no model encoder.
fn mrs(e: &mut Events, cycle: u64, address: u8, value: u8) {
    let b = |n: u8| value & (1u8 << n) != 0u8;
    let a = |n: u8| address & (1u8 << n) != 0u8;
    ca_edge(
        e,
        cycle * CK,
        [true; 10],
        [false, false, false, a(4), b(5), b(6), b(7), a(0)],
    );
    ca_edge(
        e,
        cycle * CK + CK / 2,
        [true; 10],
        [a(1), a(2), a(3), b(0), b(1), b(2), b(3), b(4)],
    );
}
/// Figure 57/§6.3.3.4: disabling MRS is checked, enabling MRS is not retroactive.
/// The exact boundaries below select enable_next_cycle_disable_at_tMOD; the
/// standard also permits LOW within its transition windows (not arbitrary HIGH).
#[test]
fn figure57_mrs_uses_previous_mode_and_exact_selected_boundaries() {
    let mut e = nops(52);
    mrs(&mut e, 1, 0, 7); // initially enabled -> disabled at 11 CK
    mrs(&mut e, 20, 0, 0x47); // disabled -> enabled at 21 CK
    mrs(&mut e, 35, 0, 7); // enabled -> disabled at 45 CK
    for t in 1..=50 {
        odd(&mut e, t * CK, 3);
    }
    let mut s = session(config(), 0);
    run(&mut s, &e, 0, 52 * CK + HOLD).unwrap();
    assert_eq!(
        s.drain_ca_reports()
            .iter()
            .map(|r| r.cycle.0 / CK)
            .collect::<Vec<_>>(),
        (1..11).chain(21..45).collect::<Vec<_>>()
    );
    assert_eq!(s.mode_register(0).unwrap(), Some(7));
    assert_eq!(
        outputs(&mut s),
        vec![
            (0, Logic::Zero),
            (CK, Logic::One),
            (11 * CK, Logic::Zero),
            (21 * CK, Logic::One),
            (45 * CK, Logic::Zero)
        ]
    );
    let changed: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ModeRegisterChanged")
        .collect();
    assert_eq!(changed.len(), 3); // Bad APAR must not swallow any of the MRS writes.
}

fn power_wave(sr: bool) -> Events {
    let mut e = nops(130);
    for half in 2..152 {
        let at = half * CK / 2;
        let mut row = [true; 10];
        row[0] = false;
        row[2] = false;
        if sr && half <= 3 {
            row[3] = false;
        }
        ca_edge(&mut e, at, row, [true; 8]);
    }
    e
}
/// S1, Figures 48/56: entry is a two-edge command. Preserving its complete
/// delayed pulse even across suspension is the explicitly selected project rule.
#[test]
fn s1_entry_checks_both_edges_and_preserves_delayed_pulse() {
    for sr in [false, true] {
        for mask in [1, 2, 3] {
            for delay in [0, CK - 1, CK, CK + 1, 20 * CK] {
                let mut e = power_wave(sr);
                odd(&mut e, CK, mask);
                let mut s = session(power_config(), delay);
                run(&mut s, &e, 0, 30 * CK + HOLD).unwrap();
                assert_eq!(s.inspect_core().self_refresh, sr);
                assert_eq!(s.inspect_core().power_down, !sr);
                assert_eq!(s.mode_register(0).unwrap().unwrap() & 0x40, 0x40);
                assert_eq!(
                    s.drain_ca_reports()
                        .iter()
                        .filter(|r| r.checked && r.value == Logic::One)
                        .map(|r| r.cycle.0)
                        .collect::<Vec<_>>(),
                    vec![CK]
                );
                let o = s.drain_ca_outputs();
                unique_times(&o);
                assert_eq!(
                    o.iter()
                        .filter(|o| o.value == Logic::One)
                        .map(|o| o.at.0)
                        .collect::<Vec<_>>(),
                    vec![CK + delay]
                );
                // Allow redundant static LOW records, but never truncate the pulse.
                assert!(!o.iter().any(|o| o.at.0 > CK + delay
                    && o.at.0 < 2 * CK + delay
                    && o.value != Logic::One));
                assert!(
                    o.iter()
                        .any(|o| o.at.0 == 2 * CK + delay && o.value == Logic::Zero)
                );
                assert_eq!(s.aerr(), Some(Logic::Zero));
            }
        }
    }
}
/// S1 host obligation: §6.3.4.1/2 require valid parity throughout tCPDED,
/// independently of the device checking window drawn in Figures 48/56.
#[test]
fn s1_hold_parity_is_an_input_requirement_not_an_aerr_pulse() {
    for sr in [false, true] {
        for t in [2, 5, 10] {
            let mut e = power_wave(sr);
            odd(&mut e, t * CK, 3);
            let mut s = session(power_config(), DELAY);
            // The device no longer checks (no AERR); the violated host input
            // requirement is rejected like the PDE/CNOP hold requirement of
            // the same sentence (project choice, docs/standards-and-limits.md).
            let err = run(&mut s, &e, 0, 30 * CK + HOLD).unwrap_err();
            assert!(
                err.contains("correct CA parity through tCPDED")
                    && err.contains(&format!("cycle {} fs", t * CK)),
                "sr={sr}, cycle={t}: {err}"
            );
            assert!(diagnostics(&s, "CaParityReported").is_empty());
            assert!(s.drain_ca_outputs().iter().all(|o| o.value != Logic::One));
            assert!(s.inspect_core().power_down || s.inspect_core().self_refresh);
        }
    }
}
/// S2: Table 30 note 8 / §6.3.4.1/2 exempt the exit cycle. Next-cycle
/// restoration is the selected realization within the tXP/tXS valid-or-low area.
#[test]
fn s2_exit_cycle_exempt_next_complete_cycle_checked() {
    for sr in [false, true] {
        for mask in [1, 2, 3] {
            let mut e = power_wave(sr);
            odd(&mut e, 76 * CK, mask);
            odd(&mut e, 77 * CK, mask);
            let mut s = session(power_config(), DELAY);
            run(&mut s, &e, 0, 130 * CK + HOLD).unwrap();
            assert!(!s.inspect_core().power_down && !s.inspect_core().self_refresh);
            assert_eq!(
                s.drain_ca_reports()
                    .iter()
                    .filter(|r| r.checked && r.value == Logic::One)
                    .map(|r| r.cycle.0)
                    .collect::<Vec<_>>(),
                vec![77 * CK]
            );
            assert_eq!(
                s.drain_ca_outputs()
                    .iter()
                    .filter(|o| o.value == Logic::One)
                    .map(|o| o.at.0)
                    .collect::<Vec<_>>(),
                vec![77 * CK + DELAY]
            );
        }
    }
}

fn rw_events() -> Events {
    let mut e: Events = include_str!("../../../scenarios/pin-ca-parity-rw.jsonl")
        .lines()
        .skip(1)
        .map(|l| {
            let v: serde_json::Value = serde_json::from_str(l).unwrap();
            (
                v["at"].as_u64().unwrap(),
                serde_json::from_value(v["drives"].clone()).unwrap(),
            )
        })
        .collect();
    // Recompute all parity from actual R/C/ARFU values, removing the fixture's
    // injected errors. No expected command or output is read from the model.
    for ds in e.values_mut() {
        if ds.iter().any(|d| d.pin == "APAR") {
            let n = ds
                .iter()
                .filter(|d| d.pin != "APAR" && lanes().contains(&d.pin) && d.value == Logic::One)
                .count();
            ds.iter_mut().find(|d| d.pin == "APAR").unwrap().value =
                if n % 2 == 1 { Logic::One } else { Logic::Zero };
        }
    }
    // The source fixture leaves host DQ driven. Release both DWORDs after the
    // WRITE hold interval; otherwise an equality comparison could hide contention.
    for i in 0..64 {
        put(&mut e, 22 * CK, drive(format!("DQ{i}"), Logic::Z));
    }
    for i in 0..8 {
        put(&mut e, 22 * CK, drive(format!("DBI{i}"), Logic::Z));
    }
    // Extend to explicit PREpb, REFpb and MRS using Tables 30/31 encodings.
    let tail = nops(95);
    for (at, ds) in tail {
        if at > 41 * CK {
            e.insert(at, ds);
        }
    }
    for (t, pc) in [(45, false), (47, true)] {
        let mut row = [false; 10];
        row[0] = true;
        row[3] = pc;
        ca_edge(&mut e, t * CK, row, [true; 8]);
    }
    ca_edge(&mut e, 60 * CK, [false; 10], [true; 8]); // REFpb PC0 bank0
    mrs(&mut e, 80, 2, 8); // RL changes 6 -> 8
    e
}
fn effect_trace(obs: &[Observation]) -> Vec<serde_json::Value> {
    obs.iter()
        .filter(|o| {
            matches!(
                o.kind.as_str(),
                "CommandCommitted"
                    | "WriteBeatCommitted"
                    | "ReadBeatProduced"
                    | "ModeRegisterChanged"
            )
        })
        .map(|o| serde_json::to_value(o).unwrap())
        .collect()
}
fn address(pc: u8) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    }
}
/// E5: §6.4.1 explicitly says commands execute regardless of parity errors.
/// APAR is the ONLY changed input; real WDQS/DQ, memory and six command kinds
/// are observed, with a positive non-empty execution/data oracle.
#[test]
fn e5_apar_only_errors_preserve_act_read_write_pre_ref_mrs_and_data() {
    let e = rw_events();
    let mut c = config();
    c.refresh = power_config().refresh;
    c.features.push("refresh".into());
    let mut clean = session(c.clone(), DELAY);
    run(&mut clean, &e, 0, 95 * CK + HOLD).unwrap();
    let clean_obs = clean.drain_observations();
    assert!(clean.drain_ca_reports().is_empty());
    let kinds: Vec<_> = clean_obs
        .iter()
        .filter(|o| o.kind == "CommandCommitted")
        .filter_map(|o| o.command.as_ref())
        .collect();
    for matches in [
        kinds
            .iter()
            .any(|r| matches!(r.command, Command::Activate { .. })),
        kinds
            .iter()
            .any(|r| matches!(r.command, Command::Read { .. })),
        kinds
            .iter()
            .any(|r| matches!(r.command, Command::Write { .. })),
        kinds
            .iter()
            .any(|r| matches!(r.command, Command::Precharge { .. })),
        kinds
            .iter()
            .any(|r| matches!(r.command, Command::RefreshBank { .. })),
        kinds
            .iter()
            .any(|r| matches!(r.command, Command::ModeRegisterSet { .. })),
    ] {
        assert!(matches);
    }
    let read: Vec<_> = clean_obs
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(read.len(), 16);
    assert!(read.iter().all(|o| o.beat.unwrap().known_mask == u32::MAX));
    let bad_cycles = [1, 13, 14, 30, 31, 45, 47, 60, 80];
    let mut bad_e = e.clone();
    for t in bad_cycles {
        odd(&mut bad_e, t * CK, 3);
    }
    let mut bad = session(c, DELAY);
    run(&mut bad, &bad_e, 0, 95 * CK + HOLD).unwrap();
    assert_eq!(
        bad.drain_ca_reports()
            .iter()
            .filter(|r| r.checked)
            .map(|r| r.cycle.0 / CK)
            .collect::<Vec<_>>(),
        bad_cycles
    );
    assert_eq!(
        effect_trace(&bad.drain_observations()),
        effect_trace(&clean_obs)
    );
    for pc in 0..2 {
        assert_eq!(bad.read_memory(address(pc)), clean.read_memory(address(pc)));
        assert!(
            bad.read_memory(address(pc))
                .iter()
                .all(|b| b.known_mask == u32::MAX)
        );
        assert_eq!(
            bad.bank(BankKey {
                pc,
                sid: 0,
                bank: 0
            }),
            BankState::Idle
        );
    }
    assert_eq!(bad.mode_register(2).unwrap(), Some(8));
    assert_eq!(
        serde_json::to_value(bad.inspect_core().operations).unwrap(),
        serde_json::to_value(clean.inspect_core().operations).unwrap()
    );
    // Physical data outputs also agree; inspect all outputs for accidental contention.
    let a = bad.drain_read_pins();
    let b = clean.drain_read_pins();
    assert_eq!(data_transitions(a), data_transitions(b));
}

// AERR wakeups add redundant DWORD snapshots. Compare actual pin transitions,
// not the number of host observations, and reject ANY data bus contention.
fn data_transitions(
    pins: Vec<(u8, hbm3_model::read_pins::ReadPinSnapshot)>,
) -> Vec<(u8, String, u64, Logic)> {
    let mut last = BTreeMap::new();
    let mut changes = vec![];
    for (pc, snapshot) in pins {
        for (name, pin) in snapshot.pins {
            assert!(
                !pin.contention,
                "DWORD contention at {:?}: pc={pc} {name}",
                snapshot.at
            );
            let key = (pc, name.clone());
            if last.insert(key, pin.value) != Some(pin.value) {
                changes.push((pc, name, snapshot.at.0, pin.value));
            }
        }
    }
    changes
}

/// Pending first edge, pending output, active HIGH and mode transition snapshots:
/// §6.4.1 pulse semantics plus project A6 restore-equivalence requirement.
#[test]
fn snapshots_preserve_partial_samples_pending_and_active_aerr() {
    let mut e = nops(30);
    odd(&mut e, 4 * CK, 2);
    odd(&mut e, 5 * CK, 3);
    mrs(&mut e, 10, 0, 7);
    odd(&mut e, 19 * CK, 1);
    for cut in [
        4 * CK + HOLD,
        4 * CK + CK / 2 + HOLD,
        6 * CK + CK / 4,
        15 * CK,
    ] {
        let mut s = session(config(), DELAY);
        let before = s.snapshot_bytes("host-control").unwrap();
        host_control(&mut s, HostControl::Policy(ReportPolicy::Continue));
        assert_eq!(s.snapshot_bytes("host-control").unwrap(), before);
        run(&mut s, &e, 0, cut).unwrap();
        let mut restored = ActPinSession::from_snapshot_bytes(
            &s.snapshot_bytes("ca-parity").unwrap(),
            "ca-parity",
        )
        .unwrap();
        for v in [&mut s, &mut restored] {
            run(v, &e, cut + 1, 30 * CK + HOLD).unwrap();
        }
        let a = s.drain_ca_outputs();
        assert_eq!(a, restored.drain_ca_outputs());
        assert_eq!(
            a.iter().map(|o| (o.at.0, o.value)).collect::<Vec<_>>(),
            vec![
                (0, Logic::Zero),
                (4 * CK + DELAY, Logic::One),
                (6 * CK + DELAY, Logic::Zero),
                (19 * CK + DELAY, Logic::One),
                (20 * CK + DELAY, Logic::Zero)
            ]
        );
        assert_eq!(
            s.snapshot_bytes("ca-parity").unwrap(),
            restored.snapshot_bytes("ca-parity").unwrap()
        );
    }
}

fn wrapper_config() -> Config {
    let mut c = config();
    let w: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-joint-wsp.json")).unwrap();
    let m: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    c.wsp = w.wsp;
    c.features.push("mbist".into());
    c.mode_register_port = m.mode_register_port;
    c
}
// Tables 106/134: 20ns WRCK; 100ns reset; three recovery clocks;
// shift the 13-bit WIR LSB first, UpdateWR at falling WRCK=420ns.
fn wir(e: &mut Events, opcode: u16) {
    for (p, v) in [
        ("WRCK", false),
        ("WRST_n", false),
        ("SelectWIR", true),
        ("CaptureWR", false),
        ("ShiftWR", false),
        ("UpdateWR", false),
        ("WSI", false),
    ] {
        put(e, 0, bit(p, v));
    }
    put(e, 108 * CK, bit("WRST_n", true));
    for i in 0..16 {
        let at = (110 + 20 * i) * CK;
        if i >= 3 {
            put(e, at - 2 * CK, bit("ShiftWR", true));
            put(e, at - 2 * CK, bit("WSI", opcode & (1 << (i - 3)) != 0));
            put(e, at + 600_000, bit("ShiftWR", false));
        }
        put(e, at, bit("WRCK", true));
        put(e, at + 10 * CK, bit("WRCK", false));
    }
    put(e, 418 * CK, bit("UpdateWR", true));
    put(e, 420 * CK + 600_000, bit("UpdateWR", false));
    put(e, 430 * CK, bit("SelectWIR", false));
}
fn wdr(e: &mut Events, update: u64, values: &[bool]) {
    let first = update - (values.len() as u64 - 1) * 20 * CK - 10 * CK;
    for (i, &value) in values.iter().enumerate() {
        let at = first + i as u64 * 20 * CK;
        put(e, at - 2 * CK, bit("WSI", value));
        put(e, at - 2 * CK, bit("ShiftWR", true));
        put(e, at, bit("WRCK", true));
        put(e, at + 600_000, bit("ShiftWR", false));
        put(e, at + 10 * CK, bit("WRCK", false));
    }
    put(e, update - 2 * CK, bit("UpdateWR", true));
    put(e, update + 600_000, bit("UpdateWR", false));
}
fn wrapper_disable(update: u64, access: bool) -> Events {
    let mut e = nops(3020);
    // Mission CK starts only near the access; WSP has its own clock.
    e.retain(|at, _| *at == 0 || *at >= 2930 * CK - SETUP);
    wir(&mut e, 0x10); // channel a, MODE_REGISTER_DUMP_SET
    // Table 122 explicit image: MR0 CAPAR off; MR1 WL=5 and MR2 RL=8
    // are deliberately changed as independent witnesses of atomicity.
    let image = [7u8, 5, 8, 10, 20, 4, 0x12, 0, 0, 0, 0, 0, 0, 0, 0x40, 0x40];
    let bits: Vec<_> = (0..128)
        .map(|i| image[i / 8] & (1 << (i % 8)) != 0)
        .collect();
    wdr(&mut e, update, &bits);
    if access {
        let mut row = [false; 10];
        row[0] = true;
        ca_edge(&mut e, 2950 * CK, row, [true; 8]); // legal PREpb even on idle bank
    }
    // MRS is excluded from the agreed access set, and must not move the bound.
    mrs(&mut e, 2970, 0, 0x47);
    e
}
fn wrapper_boundary(update: u64, access: bool, rejected: bool) {
    let e = wrapper_disable(update, access);
    let mut s = session(wrapper_config(), 50 * CK);
    // Capture/shift alone cannot change any MR (§13.5.13).
    run(&mut s, &e, 0, 2940 * CK).unwrap();
    assert_eq!(s.mode_register(0).unwrap(), Some(0x47));
    assert_eq!(s.mode_register(1).unwrap(), Some(4));
    assert_eq!(s.mode_register(2).unwrap(), Some(6));
    run(&mut s, &e, 2940 * CK + 1, update - 1).unwrap();
    let before: Vec<_> = (0..16).map(|a| s.mode_register(a).unwrap()).collect();
    let result = run(&mut s, &e, update, update + CK);
    if rejected {
        assert!(
            result.is_err(),
            "UpdateWR before PRE.start+tPARAC must reject"
        );
        assert_eq!(
            (0..16)
                .map(|a| s.mode_register(a).unwrap())
                .collect::<Vec<_>>(),
            before
        );
        let ds = serde_json::to_string(&s.inspect_core().diagnostics).unwrap();
        assert!(
            ds.contains("CAPAR") || ds.contains("tPARAC"),
            "wrong rejection: {result:?}, {ds}"
        );
    } else {
        result.unwrap();
        assert_eq!(s.mode_register(0).unwrap(), Some(7));
        assert_eq!(s.mode_register(1).unwrap(), Some(5));
        assert_eq!(s.mode_register(2).unwrap(), Some(8));
    }
}
/// S3: §6.4.1 and Figures 58–60 note 2 plus §13.5.13 simultaneous load.
/// U=PRE.start+50ns-1fs; WSP hold confirmation is later than the boundary,
/// so this also detects using confirmation time instead of the WRCK edge.
#[test]
fn s3_wrapper_before_access_bound_rejects_every_mr_update() {
    wrapper_boundary(3000 * CK - 1, true, true);
}
#[test]
fn s3_wrapper_at_and_after_access_bound_and_no_access_are_allowed() {
    for update in [3000 * CK, 3000 * CK + 1] {
        wrapper_boundary(update, true, false);
    }
    wrapper_boundary(3000 * CK - 1, false, false);
}

/// S4: one report per definitely erroneous cycle, including two bad edges.
/// Diagnostic names are inspected through JSON so this compiles before new
/// DiagnosticKind/DeviceConsequence variants are added.
#[test]
fn s4_one_core_diagnostic_per_cycle_without_rejecting_commands() {
    let mut e = nops(16);
    mrs(&mut e, 4, 2, 8);
    for (t, mask) in [(4, 3), (5, 1), (7, 2)] {
        odd(&mut e, t * CK, mask);
    }
    let mut s = session(config(), DELAY);
    run(&mut s, &e, 0, 16 * CK + HOLD).unwrap();
    let ds = diagnostics(&s, "CaParityReported");
    assert_eq!(ds.len(), 3);
    assert!(ds.iter().all(|d| d["host_action"] == "Continue"));
    assert!(diagnostics(&s, "CaParityRequirementViolated").is_empty());
    assert_eq!(s.mode_register(2).unwrap(), Some(8));
    assert!(!s.stopped());
    assert_eq!(
        s.drain_ca_reports()
            .iter()
            .map(|r| r.cycle.0 / CK)
            .collect::<Vec<_>>(),
        vec![4, 5, 7]
    );
}

// Host policy control through the session's public API (docs/architecture.md).
#[derive(Clone, Copy)]
enum HostControl {
    Policy(ReportPolicy),
    Resume,
}
fn host_control(s: &mut ActPinSession, control: HostControl) {
    match control {
        HostControl::Policy(policy) => s.set_report_policy(policy),
        HostControl::Resume => s.resume_after_report().unwrap(),
    }
}
/// S4 / §6.4.1 execution despite parity; Pause/Continue are host policies from
/// docs/architecture.md, not different device behavior. Resume does not replay the MRS.
#[test]
fn s4_pause_then_core_resume_matches_continue_device_state_and_aerr() {
    let mut e = nops(30);
    mrs(&mut e, 4, 2, 8);
    odd(&mut e, 4 * CK, 3);
    mrs(&mut e, 20, 1, 5);
    let mut continuous = session(config(), DELAY);
    run(&mut continuous, &e, 0, 30 * CK + HOLD).unwrap();
    let mut paused = session(config(), DELAY);
    host_control(&mut paused, HostControl::Policy(ReportPolicy::Pause));
    let cut = 4 * CK + CK / 2 + HOLD;
    // A report-producing call may return success or report pause. In either
    // case it must retain the sampled input and the prescribed MRS effect.
    let _ = run(&mut paused, &e, 0, cut);
    assert_eq!(diagnostics(&paused, "CaParityReported").len(), 1);
    assert!(paused.inspect_core().paused_after_report.is_some());
    assert_eq!(
        diagnostics(&paused, "CaParityReported")[0]["host_action"],
        "Pause"
    );
    assert_eq!(paused.mode_register(2).unwrap(), Some(8));
    let snap = paused.snapshot_bytes("paused-ca").unwrap();
    assert!(
        paused
            .advance(SimTime(cut + 1), &[])
            .unwrap_err()
            .contains("paused")
    );
    assert_eq!(paused.snapshot_bytes("paused-ca").unwrap(), snap);
    let mut restored = ActPinSession::from_snapshot_bytes(&snap, "paused-ca").unwrap();
    for s in [&mut paused, &mut restored] {
        host_control(s, HostControl::Resume);
        run(s, &e, cut + 1, 30 * CK + HOLD).unwrap();
        assert_eq!(s.mode_register(1).unwrap(), Some(5));
        assert_eq!(s.mode_register(2).unwrap(), Some(8));
        assert!(!s.stopped());
    }
    assert_eq!(
        paused.snapshot_bytes("paused-ca").unwrap(),
        restored.snapshot_bytes("paused-ca").unwrap()
    );
    assert_eq!(outputs(&mut paused), outputs(&mut continuous));
    assert_eq!(
        effect_trace(&paused.drain_observations()),
        effect_trace(&continuous.drain_observations())
    );
    // Only host policy and diagnostic host actions differ. Every exposed
    // device-state field must agree, including pending obligations and modes.
    let mut resumed_state = paused.inspect_core();
    let mut continued_state = continuous.inspect_core();
    resumed_state.report_policy = ReportPolicy::Continue;
    resumed_state.diagnostics.clear();
    continued_state.diagnostics.clear();
    assert_eq!(resumed_state, continued_state);
    for pc in 0..2 {
        for bank in 0..16 {
            let key = BankKey { pc, sid: 0, bank };
            assert_eq!(paused.bank(key), continuous.bank(key));
        }
    }
}

fn assert_reset_output(o: &[CaParityOutput], reset: u64, high_before: bool) {
    unique_times(o);
    assert!(o.iter().any(|v| v.at.0 == reset && v.value == Logic::X));
    assert!(
        !o.iter().any(|v| v.at.0 >= reset && v.value == Logic::One),
        "cancelled pulse resurrected: {o:?}"
    );
    assert_eq!(
        o.iter().any(|v| v.at.0 < reset && v.value == Logic::One),
        high_before
    );
    for at in [
        reset,
        reset + 1,
        reset + 100 * CK - 1,
        reset + 100 * CK,
        reset + 100 * CK + 1,
    ] {
        assert_eq!(
            o.iter().rev().find(|v| v.at.0 <= at).unwrap().value,
            if at < reset + 100 * CK {
                Logic::X
            } else {
                Logic::Zero
            }
        );
    }
}
/// S5/S6: Table 7 tINIT6 is a MAXIMUM 100ns. X until exactly that bound is
/// the project realization, not a standard-mandated fixed delay. §6.4.1 default
/// CAPAR=0; reset cancels pending reports, including a same-time pulse start.
#[test]
fn s5_reset_n_cancels_before_at_after_pulse_start_and_restores_low_at_tinit6() {
    for reset in [24 * CK - 1, 24 * CK, 24 * CK + 1] {
        let mut e = nops(30);
        odd(&mut e, 4 * CK, 3);
        e.retain(|at, _| *at <= reset);
        put(&mut e, reset, bit("RESET_n", false));
        let mut s = session(config(), 20 * CK);
        run(&mut s, &e, 0, reset + 50 * CK).unwrap();
        assert_eq!(s.mode_register(0).unwrap().unwrap() & 0x40, 0);
        assert_eq!(s.aerr(), Some(Logic::X));
        let mut restored =
            ActPinSession::from_snapshot_bytes(&s.snapshot_bytes("reset-ca").unwrap(), "reset-ca")
                .unwrap();
        for v in [&mut s, &mut restored] {
            run(v, &Events::new(), reset + 50 * CK + 1, reset + 101 * CK).unwrap();
        }
        let out = s.drain_ca_outputs();
        assert_reset_output(&out, reset, reset > 24 * CK);
        assert_eq!(out, restored.drain_ca_outputs());
        assert_eq!(s.aerr(), Some(Logic::Zero));
    }
}
/// S5: §13.5.3 HBM_RESET is functional reset too. Use physical WIR/WDR and
/// choose report delay so the pending pulse starts exactly at UpdateWR.
#[test]
fn s5_hbm_reset_at_pending_aerr_uses_actual_wrck_assertion_time() {
    let mut e = nops(465);
    e.retain(|at, _| *at == 0 || *at >= 430 * CK - SETUP);
    wir(&mut e, 5);
    wdr(&mut e, 460 * CK, &[true]);
    odd(&mut e, 440 * CK, 2);
    let mut s = session(wrapper_config(), 20 * CK);
    run(&mut s, &e, 0, 561 * CK).unwrap();
    assert!(s.inspect_core().test_port.hbm_reset);
    assert_eq!(s.mode_register(0).unwrap().unwrap() & 0x40, 0);
    assert_reset_output(&s.drain_ca_outputs(), 460 * CK, false);
}
/// S5: §4.1 step 2/Table 7. No input supply/reset evidence means no valid
/// initial LOW; first assertion supplies the origin for the 100ns maximum.
#[test]
fn s5_cold_start_aerr_unknown_until_first_reset_tinit6() {
    let mut c = config();
    c.startup = Startup::Reset;
    let mut s = session(c, DELAY);
    assert_eq!(s.aerr(), Some(Logic::X));
    s.advance(SimTime(4 * CK), &[]).unwrap();
    assert_eq!(s.aerr(), Some(Logic::X));
    let reset = 5 * CK;
    s.advance_with_power(
        SimTime(reset),
        &[
            bit("RESET_n", false),
            bit("WRST_n", false),
            bit("CK_t", false),
            bit("CK_c", true),
        ],
        &[],
        &[],
        true,
    )
    .unwrap();
    run(&mut s, &Events::new(), reset + 1, reset + 101 * CK).unwrap();
    let o = s.drain_ca_outputs();
    unique_times(&o);
    assert!(
        !o.iter()
            .any(|v| v.at.0 < reset + 100 * CK && v.value != Logic::X)
    );
    assert_eq!(
        o.iter()
            .rev()
            .find(|v| v.at.0 <= reset + 100 * CK)
            .unwrap()
            .value,
        Logic::Zero
    );
    assert_eq!(s.mode_register(0).unwrap().unwrap() & 0x40, 0);
}
/// S6: the old low-power gate is at entry+tCPDED=11CK. Arrange a HIGH at
/// that exact instant, and at ±1fs; the new S1 policy must emit its full pulse.
#[test]
fn s6_low_power_gate_never_emits_two_records_at_one_timestamp() {
    for sr in [false, true] {
        for delay in [10 * CK, 10 * CK - 1, 10 * CK + 1] {
            let mut e = power_wave(sr);
            odd(&mut e, CK, 3);
            let mut s = session(power_config(), delay);
            run(&mut s, &e, 0, 30 * CK + HOLD).unwrap();
            let o = s.drain_ca_outputs();
            unique_times(&o);
            assert!(
                o.iter()
                    .any(|v| v.at.0 == CK + delay && v.value == Logic::One)
            );
            assert!(
                o.iter()
                    .any(|v| v.at.0 == 2 * CK + delay && v.value == Logic::Zero)
            );
            assert!(
                !o.iter().any(|v| v.at.0 > CK + delay
                    && v.at.0 < 2 * CK + delay
                    && v.value == Logic::Zero)
            );
        }
    }
}
