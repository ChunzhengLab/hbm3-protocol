//! CA parity regressions, using synthetic parameters only.
//! Oracles: JESD238B.01 §6.4.1, Table 42, Figures 56/58–60, Table 133,
//! and docs/architecture.md and docs/profiles-and-adaptation.md. Public execution/inspection APIs are observations, not
//! expected-value generators; no core evaluator, plan compiler or checker oracle.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::{Command, CommandInput, InputBatch, Simulator},
    ieee1500::{Instruction, PortEvent},
    pin_stack::{PinStack, PinStackStep, SHARED_PINS},
    pins::{Driver, Logic, PinDrive},
    response::{DeviceConsequence, DiagnosticKind, HostAction, ReportPolicy},
    stack::Stack,
    types::{SimDuration, SimTime},
};
use std::collections::{BTreeMap, BTreeSet};

const CK: u64 = 1_000_000;
const HOLD: u64 = 10_000;
const SETUP: u64 = 20_000;
const DELAY: u64 = 2 * CK + CK / 8;
type Events = BTreeMap<u64, Vec<PinDrive>>;

fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ca-parity.json")).unwrap()
}

fn session(c: Config) -> ActPinSession {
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
        "synthetic regression aperture".into(),
    )
    .unwrap()
}

fn bit(pin: impl Into<String>, high: bool) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value: if high { Logic::One } else { Logic::Zero },
    }
}

fn put(e: &mut Events, at: u64, drive: PinDrive) {
    let drives = e.entry(at).or_default();
    drives.retain(|old| old.pin != drive.pin);
    drives.push(drive);
}

fn ca_edge(e: &mut Events, at: u64, c: [bool; 8]) {
    for i in 0..10 {
        put(e, at - SETUP, bit(format!("R{i}"), true));
    }
    for (i, value) in c.into_iter().enumerate() {
        put(e, at - SETUP, bit(format!("C{i}"), value));
    }
    put(e, at - SETUP, bit("ARFU", false));
    // Table 42: ten HIGH R bits plus C, ARFU=0; APAR makes the sum even.
    put(
        e,
        at - SETUP,
        bit("APAR", c.into_iter().filter(|v| *v).count() % 2 == 1),
    );
}

fn nops(end: u64) -> Events {
    let mut e = Events::from([(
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
    )]);
    for half in 2..=2 * end + 1 {
        let at = half * CK / 2;
        ca_edge(&mut e, at, [true; 8]);
        put(&mut e, at, bit("CK_t", half % 2 == 0));
        put(&mut e, at, bit("CK_c", half % 2 != 0));
    }
    e
}

fn odd(e: &mut Events, cycle: u64) {
    for at in [cycle, cycle + CK / 2] {
        let apar = e
            .get_mut(&(at - SETUP))
            .unwrap()
            .iter_mut()
            .find(|d| d.pin == "APAR")
            .unwrap();
        apar.value = match apar.value {
            Logic::One => Logic::Zero,
            Logic::Zero => Logic::One,
            _ => panic!("fixture parity must be known"),
        };
    }
}

fn mrs(e: &mut Events, cycle: u64, address: u8, value: u8) {
    // Table 31, transcribed independently; row bus is RNOP.
    let a = |n: u8| address & (1u8 << n) != 0;
    let b = |n: u8| value & (1u8 << n) != 0;
    ca_edge(
        e,
        cycle * CK,
        [false, false, false, a(4), b(5), b(6), b(7), a(0)],
    );
    ca_edge(
        e,
        cycle * CK + CK / 2,
        [a(1), a(2), a(3), b(0), b(1), b(2), b(3), b(4)],
    );
}

fn run(s: &mut ActPinSession, e: &Events, from: u64, until: u64) {
    for (&at, drives) in e.range(from..=until) {
        s.advance(SimTime(at), drives)
            .unwrap_or_else(|err| panic!("at {at} fs: {err}"));
    }
    if !e.contains_key(&until) {
        s.advance(SimTime(until), &[]).unwrap();
    }
}

fn parity_diagnostics(s: &ActPinSession) -> BTreeMap<SimTime, DeviceConsequence> {
    let mut by_cycle = BTreeMap::new();
    for diagnostic in s.inspect_core().diagnostics {
        if diagnostic.kind != DiagnosticKind::CaParity {
            continue;
        }
        let DeviceConsequence::CaParityReported {
            cycle,
            value: Logic::One,
            checked: true,
            output: Some((start, end)),
            ..
        } = diagnostic.consequence
        else {
            panic!("unexpected CA diagnostic: {diagnostic:?}");
        };
        assert_eq!((start.0, end.0), (cycle.0 + DELAY, cycle.0 + DELAY + CK));
        assert!(by_cycle.insert(cycle, diagnostic.consequence).is_none());
    }
    by_cycle
}

fn stack_steps(reporting_channel: u8) -> BTreeMap<u64, PinStackStep> {
    let mut steps = BTreeMap::new();
    for channel in [0, 2] {
        let mut e = nops(30);
        mrs(&mut e, 4, 2, 8);
        mrs(&mut e, 20, 1, 5);
        if channel == reporting_channel {
            odd(&mut e, 4 * CK);
        }
        e.entry(30 * CK + HOLD).or_default();
        for (at, drives) in e {
            let step = steps.entry(at).or_insert_with(|| PinStackStep {
                at: SimTime(at),
                ..Default::default()
            });
            for drive in drives {
                if SHARED_PINS.contains(&drive.pin.as_str()) {
                    if channel == 0 {
                        step.shared.push(drive);
                    }
                } else {
                    step.channels.entry(channel).or_default().push(drive);
                }
            }
        }
    }
    steps
}

fn pin_stack() -> PinStack {
    PinStack::new(BTreeMap::from([
        (0, session(config())),
        (2, session(config())),
    ]))
    .unwrap()
}

/// R1: §6.4.1 executes commands despite parity; docs/architecture.md Pause is a host
/// boundary between global steps, never a device failure or input replay.
#[test]
fn r1_pin_stack_pause_between_global_steps_is_resumable() {
    for reporting_channel in [0, 2] {
        let steps = stack_steps(reporting_channel);
        let mut continuous = pin_stack();
        for step in steps.values() {
            continuous.advance(step.clone()).unwrap();
        }
        let mut paused = pin_stack();
        paused.set_report_policy(ReportPolicy::Pause);
        for channel in [0, 2] {
            assert_eq!(
                paused
                    .channel(channel)
                    .unwrap()
                    .inspect_core()
                    .report_policy,
                ReportPolicy::Pause
            );
        }
        for step in steps.values().filter(|s| s.at.0 <= 4 * CK + CK / 2) {
            paused.advance(step.clone()).unwrap();
        }
        // One advance must confirm the 4 ns cycle at 4.51 ns, then refuse
        // its requested 4.98 ns step. Do not poll the report boundary first.
        let retry = steps[&(5 * CK - SETUP)].clone();
        let error = paused.advance(retry.clone()).unwrap_err();
        assert!(error.contains("paused"), "{error}");
        assert!(!paused.stopped());
        let core = paused.channel(reporting_channel).unwrap().inspect_core();
        assert!(core.paused_after_report.is_some());
        assert_eq!(core.diagnostics.len(), 1);
        assert_eq!(core.diagnostics[0].host_action, HostAction::Pause);
        assert_eq!(
            parity_diagnostics(paused.channel(reporting_channel).unwrap())
                .keys()
                .copied()
                .collect::<Vec<_>>(),
            vec![SimTime(4 * CK)]
        );
        assert_eq!(
            paused
                .channel(reporting_channel)
                .unwrap()
                .mode_register(2)
                .unwrap(),
            Some(8)
        );
        let snapshot = paused.snapshot_bytes("r1-paused").unwrap();
        for at in [retry.at, SimTime(6 * CK)] {
            let error = paused
                .advance(PinStackStep {
                    at,
                    ..Default::default()
                })
                .unwrap_err();
            assert!(error.contains("paused"), "{error}");
            assert!(!paused.stopped());
            assert_eq!(paused.snapshot_bytes("r1-paused").unwrap(), snapshot);
        }
        paused.resume_after_report(reporting_channel).unwrap();
        paused.advance(retry.clone()).unwrap();
        for step in steps.values().filter(|s| s.at > retry.at) {
            paused.advance(step.clone()).unwrap();
        }
        assert!(!paused.stopped());
        for channel in [0, 2] {
            let resumed = paused.channel(channel).unwrap();
            let uninterrupted = continuous.channel(channel).unwrap();
            assert_eq!(resumed.mode_register(1).unwrap(), Some(5));
            assert_eq!(resumed.mode_register(2).unwrap(), Some(8));
            let mut a = resumed.inspect_core();
            let mut b = uninterrupted.inspect_core();
            a.diagnostics.clear();
            b.diagnostics.clear();
            a.report_policy = ReportPolicy::Continue;
            assert_eq!(a, b, "channel {channel}");
            // PinStack exposes immutable sessions; drain clones to observe the
            // complete queues without changing either stack's state.
            let aerr = resumed.clone().drain_ca_outputs();
            assert_eq!(aerr, uninterrupted.clone().drain_ca_outputs());
            let expected = if channel == reporting_channel {
                vec![
                    (0, Logic::Zero),
                    (4 * CK + DELAY, Logic::One),
                    (5 * CK + DELAY, Logic::Zero),
                ]
            } else {
                vec![(0, Logic::Zero)]
            };
            assert_eq!(
                aerr.iter().map(|o| (o.at.0, o.value)).collect::<Vec<_>>(),
                expected
            );
        }
    }
}

/// R2: docs/architecture.md preserve confirmed evidence before a later failed CK
/// obligation. §6.4.1 reports once per erroneous cycle (both bad edges here).
#[test]
fn r2_later_missing_ck_in_same_advance_keeps_confirmed_parity_diagnostic() {
    let mut e = nops(4);
    odd(&mut e, 4 * CK);
    let mut combined = session(config());
    run(&mut combined, &e, 0, 4 * CK + CK / 2);
    assert!(parity_diagnostics(&combined).is_empty());
    let mut split = combined.clone();
    split.advance(SimTime(4 * CK + CK / 2 + HOLD), &[]).unwrap();
    assert_eq!(
        parity_diagnostics(&split)
            .keys()
            .copied()
            .collect::<Vec<_>>(),
        vec![SimTime(4 * CK)]
    );
    for s in [&mut combined, &mut split] {
        let error = s.advance(SimTime(6 * CK), &[]).unwrap_err();
        assert!(error.contains("CK"), "wrong failure: {error}");
        assert!(s.stopped());
        assert_eq!(
            parity_diagnostics(s).keys().copied().collect::<Vec<_>>(),
            vec![SimTime(4 * CK)]
        );
    }
    assert_eq!(parity_diagnostics(&combined), parity_diagnostics(&split));
}

/// Enqueues `command` at `at` fs and runs the simulator (`issue` elsewhere only enqueues).
fn issue_and_run(s: &mut Simulator, at: u64, command: Command) -> Result<(), String> {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("probe-{at}"),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })?;
    s.run_until(SimTime(at))
}

fn shift(s: &mut Simulator, at: &mut u64, select_wir: bool, value: bool) {
    issue_and_run(
        s,
        *at,
        Command::TestPort {
            event: PortEvent::Rising {
                select_wir,
                capture: false,
                shift: true,
                input: if value { Logic::One } else { Logic::Zero },
            },
        },
    )
    .unwrap();
    *at += 1;
}

fn sr_with_capar_disable_image(sre: u64) -> Simulator {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    let modes: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    c.mrs = modes.mrs;
    c.mode_register_port = modes.mode_register_port;
    c.features.push("mrs".into());
    c.features.push("mbist".into());
    c.ca_parity.as_mut().unwrap().report_delay.value = 50 * CK;
    let mut s = Simulator::new(c.validate().unwrap());
    issue_and_run(
        &mut s,
        0,
        Command::TestPort {
            event: PortEvent::Rising {
                select_wir: true,
                capture: false,
                shift: false,
                input: Logic::Zero,
            },
        },
    )
    .unwrap();
    let mut at = 1;
    for bit in 0..13 {
        shift(&mut s, &mut at, true, 0x10 & (1 << bit) != 0);
    }
    issue_and_run(
        &mut s,
        at,
        Command::TestPort {
            event: PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        },
    )
    .unwrap();
    at += 1;
    issue_and_run(
        &mut s,
        at,
        Command::TestPort {
            event: PortEvent::Rising {
                select_wir: false,
                capture: false,
                shift: false,
                input: Logic::Zero,
            },
        },
    )
    .unwrap();
    at += 1;
    // Explicit Table 122 image, not values read back from the core. CAPAR=0;
    // WL=5/RL=8 also witness all-or-nothing rejection of the entire image.
    let image = [4u8, 5, 8, 10, 20, 4, 0x12, 0, 0, 0, 0, 0, 0, 0, 0x40, 0x40];
    for bit in 0..128 {
        shift(
            &mut s,
            &mut at,
            false,
            image[bit / 8] & (1 << (bit % 8)) != 0,
        );
    }
    issue_and_run(&mut s, sre, Command::SelfRefreshEnter).unwrap();
    s.run_until(SimTime(sre + CK)).unwrap();
    assert!(s.inspect().self_refresh);
    s
}

/// R3: Figure 56 note 6 treats PDE after SRE as RNOP, and SRE is not an
/// access either (docs/profiles-and-adaptation.md). The rejected-and-atomic case now
/// lives in design_decision_regressions (a recent PRE still blocks the disable).
#[test]
fn r3_sr_hold_and_sre_do_not_restart_tparac() {
    // Neither the PDE hold (Figure 56 note 6) nor SRE is an access command:
    // low-power entry/exit are excluded
    // (this test first pinned the older, wider access set).
    for (sre, accepted) in [(CK, true), (20 * CK, true)] {
        let mut s = sr_with_capar_disable_image(sre);
        issue_and_run(&mut s, 60 * CK, Command::SelfRefreshHold).unwrap();
        s.run_until(SimTime(61 * CK)).unwrap();
        assert!(s.drain_observations().iter().any(|o| {
            o.kind == "CommandCommitted"
                && o.command
                    .as_ref()
                    .is_some_and(|c| matches!(c.command, Command::SelfRefreshHold))
        }));
        assert!(s.inspect().self_refresh);
        let before: Vec<_> = (0..16).map(|a| s.mode_register(a).unwrap()).collect();
        assert_eq!(before[0].unwrap() & 0x40, 0x40);
        // U=62 ns: hold is 2 ns old; SRE is either 61 ns or 42 ns old.
        let result = issue_and_run(
            &mut s,
            62 * CK,
            Command::TestPort {
                event: PortEvent::Falling {
                    select_wir: false,
                    update: true,
                },
            },
        );
        if accepted {
            result.unwrap();
            assert_eq!(s.mode_register(0).unwrap(), Some(4));
            assert_eq!(s.mode_register(1).unwrap(), Some(5));
            assert_eq!(s.mode_register(2).unwrap(), Some(8));
            assert!(s.inspect().self_refresh);
        } else {
            let error = result.unwrap_err();
            assert!(
                error.contains("tPARAC") || error.contains("CAPAR"),
                "{error}"
            );
            assert_eq!(
                (0..16)
                    .map(|a| s.mode_register(a).unwrap())
                    .collect::<Vec<_>>(),
                before
            );
        }
    }
}

fn mbist_wave(update: u64) -> Events {
    let mut e = nops(430);
    // WSP uses its independent clock; mission CK starts shortly before the
    // injected errors, avoiding hundreds of irrelevant checked NOP cycles.
    e.retain(|at, _| *at == 0 || *at >= 390 * CK - SETUP);
    // Three separated error cycles: a pulse completed before all U, the
    // boundary pulse, and a future pulse that every destructive update cancels.
    for cycle in [398, 400, 402] {
        odd(&mut e, cycle * CK);
    }
    for (pin, high) in [
        ("WRCK", false),
        ("WRST_n", false),
        ("SelectWIR", true),
        ("CaptureWR", false),
        ("ShiftWR", false),
        ("UpdateWR", false),
        ("WSI", false),
    ] {
        put(&mut e, 0, bit(pin, high));
    }
    // Tables 106/134: 100 ns reset, three recovery clocks, 13 WIR bits;
    // MBIST opcode 06h (§13.5.4/Table 113), channel a. WRCK is 20 ns.
    let first = update - 310 * CK;
    put(&mut e, first - 2 * CK, bit("WRST_n", true));
    for i in 0..16 {
        let rise = first + i * 20 * CK;
        if i >= 3 {
            put(&mut e, rise - 2 * CK, bit("ShiftWR", true));
            put(&mut e, rise - 2 * CK, bit("WSI", 6 & (1 << (i - 3)) != 0));
            put(&mut e, rise + 600_000, bit("ShiftWR", false));
        }
        put(&mut e, rise, bit("WRCK", true));
        put(&mut e, rise + 10 * CK, bit("WRCK", false));
    }
    put(&mut e, update - 2 * CK, bit("UpdateWR", true));
    put(&mut e, update + 600_000, bit("UpdateWR", false));
    e
}

/// R4: docs/architecture.md makes mission output precede same-time WSP cancellation;
/// §6.4.1/Figures 58–60 require a complete 1 CK pulse. This is destructive
/// MBIST (Table 133), deliberately distinct from functional reset semantics.
#[test]
fn r4_destructive_wsp_update_preserves_started_aerr_and_cancels_future_pulses() {
    let start = 420 * CK;
    for update in [start - 1, start, start + 1] {
        let mut c = config();
        let wrapper: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-joint-wsp.json"))
                .unwrap();
        c.wsp = wrapper.wsp;
        c.features.push("mbist".into());
        c.ca_parity.as_mut().unwrap().report_delay.value = 20 * CK;
        let mut s = session(c);
        run(&mut s, &mbist_wave(update), 0, 440 * CK);
        let port = s.inspect_core().test_port;
        assert_eq!(port.instruction, Instruction::Mbist { channel_select: 0 });
        assert!(
            port.reset_required.is_some(),
            "destructive MBIST must execute"
        );
        assert_eq!(
            s.drain_ca_reports()
                .iter()
                .filter(|r| r.checked)
                .map(|r| r.cycle.0)
                .collect::<Vec<_>>(),
            vec![398 * CK, 400 * CK, 402 * CK]
        );
        let output = s.drain_ca_outputs();
        let mut times = BTreeSet::new();
        let mut transitions = Vec::new();
        for o in &output {
            assert!(
                times.insert(o.at),
                "duplicate AERR timestamp at U={update}: {output:?}"
            );
            if transitions
                .last()
                .is_none_or(|&(_, value)| value != o.value)
            {
                transitions.push((o.at.0, o.value));
            }
        }
        let mut expected = vec![
            (0, Logic::Zero),
            (418 * CK, Logic::One),
            (419 * CK, Logic::Zero),
        ];
        if update >= start {
            expected.extend([(start, Logic::One), (start + CK, Logic::Zero)]);
        }
        assert_eq!(transitions, expected, "U={update}; raw outputs={output:?}");
        assert_eq!(s.aerr(), Some(Logic::Zero));
        assert!(!s.stopped());
    }
}

/// R5: project snapshot/A6 restore contract, same-version only. Exercise a
/// paused multi-channel report and partial CA sampling/pending/active AERR;
/// byte round trips plus continued execution expose missing queued state.
#[test]
fn r5_current_snapshots_round_trip_and_continue_identically() {
    let mut e = nops(12);
    odd(&mut e, 4 * CK);
    for cut in [4 * CK + HOLD, 4 * CK + CK / 2 + HOLD, 4 * CK + DELAY + HOLD] {
        let mut original = session(config());
        run(&mut original, &e, 0, cut);
        let bytes = original.snapshot_bytes("r5-pin").unwrap();
        let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "r5-pin").unwrap();
        assert_eq!(restored.snapshot_bytes("r5-pin").unwrap(), bytes);
        for s in [&mut original, &mut restored] {
            run(s, &e, cut + 1, 12 * CK + HOLD);
        }
        assert_eq!(
            original.snapshot_bytes("r5-pin").unwrap(),
            restored.snapshot_bytes("r5-pin").unwrap()
        );
        assert_eq!(original.drain_ca_outputs(), restored.drain_ca_outputs());
    }
    let steps = stack_steps(2);
    let mut original = pin_stack();
    original.set_report_policy(ReportPolicy::Pause);
    for step in steps.values().filter(|s| s.at.0 <= 4 * CK + CK / 2) {
        original.advance(step.clone()).unwrap();
    }
    let retry = steps[&(5 * CK - SETUP)].clone();
    assert!(
        original
            .advance(retry.clone())
            .unwrap_err()
            .contains("paused")
    );
    let bytes = original.snapshot_bytes("r5-stack").unwrap();
    let mut restored = PinStack::from_snapshot_bytes(&bytes, "r5-stack").unwrap();
    assert_eq!(restored.snapshot_bytes("r5-stack").unwrap(), bytes);
    for s in [&mut original, &mut restored] {
        assert!(s.advance(retry.clone()).unwrap_err().contains("paused"));
        assert_eq!(s.snapshot_bytes("r5-stack").unwrap(), bytes);
        s.resume_after_report(2).unwrap();
        for step in steps.values().filter(|s| s.at >= retry.at) {
            s.advance(step.clone()).unwrap();
        }
    }
    assert_eq!(
        original.snapshot_bytes("r5-stack").unwrap(),
        restored.snapshot_bytes("r5-stack").unwrap()
    );
    let core = sr_with_capar_disable_image(CK);
    let bytes = core.snapshot_bytes("r5-core").unwrap();
    let restored = Simulator::from_snapshot_bytes(&bytes, "r5-core").unwrap();
    assert_eq!(restored.inspect(), core.inspect());
    assert_eq!(restored.snapshot_bytes("r5-core").unwrap(), bytes);
    let stack = Stack::new(BTreeMap::from([(0, config()), (2, config())])).unwrap();
    let bytes = stack.snapshot_bytes("r5-command-stack").unwrap();
    let restored = Stack::from_snapshot_bytes(&bytes, "r5-command-stack").unwrap();
    assert_eq!(restored.snapshot_bytes("r5-command-stack").unwrap(), bytes);
}
