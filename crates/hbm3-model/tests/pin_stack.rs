//! Multi-channel pin layer (docs/architecture.md; JESD238B.01 sections 3, 3.1,
//! 13.2.3; Table 108 NOTE 2; Table 134 NOTE 1). Expected values follow the
//! standard's scope rules and the synthetic profiles' declared numbers.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, BankState, Command},
    ieee1500::Instruction,
    lifecycle::InitState,
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    stack::StackFactEvent,
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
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
fn refresh_profile(ck: u64) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json")).unwrap();
    c.features.retain(|f| f != "mbist");
    c.ck_period_fs = ck;
    c
}
/// The refresh fixture plus MRS timings, so a reset can start initialization.
fn resettable(ck: u64) -> Config {
    let mut c = refresh_profile(ck);
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.mrs = mrs.mrs;
    c.features.push("mrs".into());
    c
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::new(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic multi-channel fixture".into(),
    )
    .unwrap()
}
/// Steps keyed by time; `shared` and per-channel drives are merged per time.
#[derive(Default)]
struct Plan(BTreeMap<u64, PinStackStep>);
impl Plan {
    fn step(&mut self, at: u64) -> &mut PinStackStep {
        self.0.entry(at).or_insert_with(|| PinStackStep {
            at: SimTime(at),
            ..Default::default()
        })
    }
    fn shared(&mut self, at: u64, d: PinDrive) {
        self.step(at).shared.push(d);
    }
    fn channel(&mut self, at: u64, channel: u8, d: PinDrive) {
        self.step(at).channels.entry(channel).or_default().push(d);
    }
    /// A channel's CK with `ck` period from `ck` on, `cycles` long; REFab on
    /// its first rising edge, RNOP otherwise (Table 30).
    fn clock_with_refab(&mut self, channel: u8, ck: u64, cycles: u64) {
        self.channel(0, channel, bit("CK_t", false));
        self.channel(0, channel, bit("CK_c", true));
        for half in 2..2 * cycles {
            let at = half * ck / 2;
            let bits: [bool; 10] = if half == 2 {
                [
                    true, true, false, false, false, false, false, false, false, false,
                ]
            } else {
                [true; 10]
            };
            for (i, b) in bits.into_iter().enumerate() {
                self.channel(at - 20_000, channel, bit(format!("R{i}"), b));
            }
            self.channel(at, channel, bit("CK_t", half % 2 == 0));
            self.channel(at, channel, bit("CK_c", half % 2 != 0));
        }
    }
    fn run(self, s: &mut PinStack) -> Result<(), String> {
        for (_, step) in self.0 {
            s.advance(step)?;
        }
        Ok(())
    }
}
fn bank(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: 0,
    }
}

/// Section 3: channels are independently clocked. Two channels with
/// different CK periods each decode REFab on their own first rising edge at
/// the same physical time and recover after their own tRFC.
#[test]
fn channels_with_their_own_clocks_execute_same_time_commands_independently() {
    let mut s = PinStack::new(BTreeMap::from([
        (0, session(refresh_profile(NS))),
        (2, session(refresh_profile(2 * NS))),
    ]))
    .unwrap();
    let mut plan = Plan::default();
    plan.clock_with_refab(0, NS, 50);
    plan.clock_with_refab(2, 2 * NS, 25);
    // A snapshot in the middle of both recoveries continues identically.
    let (before, after): (BTreeMap<_, _>, BTreeMap<_, _>) =
        plan.0.into_iter().partition(|(at, _)| *at <= 20 * NS);
    Plan(before).run(&mut s).unwrap();
    let mut restored =
        PinStack::from_snapshot_bytes(&s.snapshot_bytes("stack").unwrap(), "stack").unwrap();
    Plan(after.clone()).run(&mut s).unwrap();
    Plan(after).run(&mut restored).unwrap();
    assert_eq!(
        s.snapshot_bytes("stack").unwrap(),
        restored.snapshot_bytes("stack").unwrap()
    );
    // REFab at 1 ns (channel 0) and 2 ns (channel 2); tRFC = 40 ns.
    let committed: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter_map(|(c, o)| o.command.map(|r| (c, r.start, r.command)))
        .filter(|(_, _, command)| matches!(command, Command::RefreshAll { .. }))
        .collect();
    assert_eq!(committed.len(), 2, "{committed:?}");
    assert!(
        committed
            .iter()
            .any(|(c, at, _)| *c == 0 && *at == SimTime(NS))
    );
    assert!(
        committed
            .iter()
            .any(|(c, at, _)| *c == 2 && *at == SimTime(2 * NS))
    );
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().bank(bank(0)),
            BankState::Idle,
            "channel {channel} recovered"
        );
    }
}

/// Section 3.1: RESET_n is common to all channels; its assertion resets every
/// channel at the same physical time and is a device fact.
#[test]
fn shared_reset_n_reaches_every_channel() {
    let mut s = PinStack::new(BTreeMap::from([
        (0, session(resettable(NS))),
        (2, session(resettable(2 * NS))),
    ]))
    .unwrap();
    let mut plan = Plan::default();
    for channel in [0, 2] {
        plan.channel(0, channel, bit("CK_t", false));
        plan.channel(0, channel, bit("CK_c", true));
    }
    plan.shared(0, bit("RESET_n", true));
    plan.shared(5 * NS, bit("RESET_n", false));
    // Confirmed once the input hold has passed.
    plan.step(6 * NS);
    plan.run(&mut s).unwrap();
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().inspect_core().initialization,
            InitState::ResetHeld,
            "channel {channel}"
        );
    }
    assert!(s.facts().iter().any(
        |f| f.at == SimTime(5 * NS) && matches!(f.event, StackFactEvent::ResetN { low: true })
    ));
}

/// docs/architecture.md: a step with common inputs is a device transaction. One channel
/// rejecting its part withdraws the step everywhere (a model choice).
#[test]
fn a_common_step_rejected_by_one_channel_takes_effect_nowhere() {
    let mut s = PinStack::new(BTreeMap::from([
        (0, session(resettable(NS))),
        (2, session(resettable(NS))),
    ]))
    .unwrap();
    let mut plan = Plan::default();
    for channel in [0, 2] {
        plan.channel(0, channel, bit("CK_t", false));
        plan.channel(0, channel, bit("CK_c", true));
    }
    plan.shared(0, bit("RESET_n", true));
    plan.shared(5 * NS, bit("RESET_n", false));
    plan.channel(5 * NS, 2, bit("NOT_A_PIN", true));
    let mut steps = plan.0.into_values();
    s.advance(steps.next().unwrap()).unwrap();
    let before = s.channel(0).unwrap().snapshot_bytes("tx").unwrap();
    let err = s.advance(steps.next().unwrap()).unwrap_err();
    assert!(
        err.contains("channel 2") && !err.contains("channel 0"),
        "{err}"
    );
    // Channel 0 accepted its part, yet the whole step is withdrawn.
    assert_eq!(s.channel(0).unwrap().snapshot_bytes("tx").unwrap(), before);
    assert!(s.stopped());
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().inspect_core().initialization,
            InitState::Ready,
            "channel {channel} kept its pre-step state"
        );
    }
    assert!(s.diagnostics().iter().all(|d| d.withdrawn));
    assert!(
        s.drain_observations()
            .iter()
            .all(|(_, o)| o.at < SimTime(5 * NS))
    );
}

/// The common IEEE1500 port (WRCK every 20 ns, Figure 106 timing from the
/// synthetic profile): WRST_n LOW until 100 ns, then idle cycles.
fn wsp_profile() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-joint-wsp.json")).unwrap()
}
#[derive(Clone, Copy)]
enum Wsp {
    Idle { select_wir: bool },
    Shift { select_wir: bool, bit: bool },
    Update { select_wir: bool },
}
/// WRCK cycle `k` rises at 110 + 20k ns. Controls settle 2 ns before the
/// rising edge and clear 0.6 ns after it; UpdateWR brackets the falling edge.
fn wsp_cycles(plan: &mut Plan, cycles: &[Wsp]) {
    for pin in [
        "WRCK",
        "SelectWIR",
        "CaptureWR",
        "ShiftWR",
        "UpdateWR",
        "WSI",
    ] {
        plan.shared(0, bit(pin, false));
    }
    plan.shared(0, bit("WRST_n", false));
    plan.shared(100 * NS, bit("WRST_n", true));
    for (k, op) in cycles.iter().enumerate() {
        let rise = (110 + 20 * k as u64) * NS;
        let fall = rise + 10 * NS;
        let (select_wir, shift, wsi, update) = match *op {
            Wsp::Idle { select_wir } => (select_wir, false, false, false),
            Wsp::Shift { select_wir, bit } => (select_wir, true, bit, false),
            Wsp::Update { select_wir } => (select_wir, false, false, true),
        };
        plan.shared(rise - 2 * NS, bit("SelectWIR", select_wir));
        plan.shared(rise - 2 * NS, bit("ShiftWR", shift));
        plan.shared(rise - 2 * NS, bit("WSI", wsi));
        plan.shared(rise, bit("WRCK", true));
        plan.shared(rise + 600_000, bit("ShiftWR", false));
        if update {
            plan.shared(fall - 2 * NS, bit("UpdateWR", true));
            plan.shared(fall + 600_000, bit("UpdateWR", false));
        }
        plan.shared(fall, bit("WRCK", false));
    }
}

/// Table 108 NOTE 2 and Table 134 NOTE 1: channels the active instruction
/// does not select ignore WDR operations, and no timing binds one channel to
/// another, so a WRCK edge inside its hold window holds back only the
/// channels it can act on. WIR operations reach every channel's wrapper.
#[test]
fn wrck_hold_window_binds_only_the_channels_the_port_operation_reaches() {
    let wsp_session = |c: Config| {
        ActPinSession::new(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic multi-channel WSP fixture".into(),
        )
        .unwrap()
    };
    let mut s = PinStack::new(BTreeMap::from([
        (0, wsp_session(wsp_profile())),
        (2, wsp_session(wsp_profile())),
    ]))
    .unwrap();
    // DEVICE_ID (0Eh) selecting channel 2 only: WIR = 0x20E, LSB first.
    let wir: u16 = 0x020e;
    let mut cycles = vec![Wsp::Idle { select_wir: false }; 3];
    cycles.push(Wsp::Idle { select_wir: true });
    for b in 0..13 {
        cycles.push(Wsp::Shift {
            select_wir: true,
            bit: wir & (1 << b) != 0,
        });
    }
    cycles.push(Wsp::Update { select_wir: true });
    cycles.push(Wsp::Idle { select_wir: false });
    for _ in 0..4 {
        cycles.push(Wsp::Shift {
            select_wir: false,
            bit: true,
        });
    }
    let mut plan = Plan::default();
    for channel in [0, 2] {
        plan.channel(0, channel, bit("CK_t", false));
        plan.channel(0, channel, bit("CK_c", true));
    }
    wsp_cycles(&mut plan, &cycles);
    // A WIR shift edge (cycle 6) and a WDR shift edge (cycle 20), each
    // observed again 0.25 ns later, inside the 0.5 ns port hold.
    let wir_edge = (110 + 20 * 6) * NS;
    let wdr_edge = (110 + 20 * 20) * NS;
    for at in [wir_edge, wdr_edge] {
        plan.step(at + 250_000);
    }
    let mut frontiers = BTreeMap::new();
    for (at, step) in plan.0 {
        s.advance(step).unwrap();
        if at == wir_edge + 250_000 || at == wdr_edge + 250_000 {
            frontiers.insert(
                at,
                [0u8, 2].map(|c| s.channel(c).unwrap().confirmed_until().unwrap()),
            );
        }
    }
    // WIR: both channels wait before the pending edge.
    let [c0, c2] = frontiers[&(wir_edge + 250_000)];
    assert!(
        c0 < SimTime(wir_edge) && c2 < SimTime(wir_edge),
        "{c0:?} {c2:?}"
    );
    // WDR of DEVICE_ID(channel 2): only channel 2 waits.
    let [c0, c2] = frontiers[&(wdr_edge + 250_000)];
    assert!(c2 < SimTime(wdr_edge), "{c2:?}");
    assert!(c0 > SimTime(wdr_edge), "{c0:?}");
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel)
                .unwrap()
                .inspect_core()
                .test_port
                .instruction,
            Instruction::DeviceId { channel_select: 2 }
        );
    }
    assert!(!s.channel(0).unwrap().inspect_core().test_port.selected());
    assert!(s.channel(2).unwrap().inspect_core().test_port.selected());
    // WSO is per channel; an unavailable channel drives LOW (section 13.2.3).
    assert_eq!(s.wso(5), Logic::Zero);
    let outputs = s.drain_wso();
    assert!(outputs.iter().any(|(c, _)| *c == 0) && outputs.iter().any(|(c, _)| *c == 2));
}

fn wsp_stack() -> PinStack {
    let wsp_session = |c: Config| {
        ActPinSession::new(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic multi-channel WSP fixture".into(),
        )
        .unwrap()
    };
    PinStack::new(BTreeMap::from([
        (0, wsp_session(wsp_profile())),
        (2, wsp_session(wsp_profile())),
    ]))
    .unwrap()
}
fn load_then(wir: u16, wdr: &[Wsp]) -> Plan {
    let mut cycles = vec![Wsp::Idle { select_wir: false }; 3];
    cycles.push(Wsp::Idle { select_wir: true });
    for b in 0..13 {
        cycles.push(Wsp::Shift {
            select_wir: true,
            bit: wir & (1 << b) != 0,
        });
    }
    cycles.push(Wsp::Update { select_wir: true });
    cycles.push(Wsp::Idle { select_wir: false });
    cycles.extend_from_slice(wdr);
    let mut plan = Plan::default();
    for channel in [0, 2] {
        plan.channel(0, channel, bit("CK_t", false));
        plan.channel(0, channel, bit("CK_c", true));
    }
    wsp_cycles(&mut plan, &cycles);
    plan
}

/// A WDR edge the frontier already passed for an unselected channel stays
/// ignored there: a later WRST_n (section 13.3.4) cannot reach back, and the
/// outcome does not depend on an extra host poll inside the hold window.
#[test]
fn a_later_wrapper_reset_does_not_reclaim_a_passed_wdr_edge() {
    let wdr_edge = (110 + 20 * 19) * NS;
    for poll in [false, true] {
        let mut s = wsp_stack();
        let mut plan = load_then(
            0x020e,
            &[Wsp::Shift {
                select_wir: false,
                bit: true,
            }],
        );
        plan.0.retain(|at, _| *at <= wdr_edge);
        if poll {
            plan.step(wdr_edge + 100_000);
        }
        plan.shared(wdr_edge + 250_000, bit("WRST_n", false));
        plan.step(wdr_edge + 2 * NS);
        plan.run(&mut s).unwrap();
        for channel in [0, 2] {
            assert_eq!(
                s.channel(channel)
                    .unwrap()
                    .inspect_core()
                    .test_port
                    .instruction,
                Instruction::Bypass,
                "poll {poll}, channel {channel}"
            );
        }
    }
}

/// HBM_RESET is a global instruction (Table 108); the device records the
/// merged-reset change at the WDR update's physical time, not at the later
/// step where the port hold confirmed it.
#[test]
fn hbm_reset_device_fact_uses_the_physical_update_time() {
    let mut s = wsp_stack();
    let mut plan = load_then(
        0x0005,
        &[
            Wsp::Shift {
                select_wir: false,
                bit: true,
            },
            Wsp::Update { select_wir: false },
            Wsp::Idle { select_wir: false },
        ],
    );
    // Cycle 20 (3 idle, WIR select, 13 shifts, WIR update, idle, shift)
    // updates the WDR on its falling edge; the hold confirms 0.5 ns later.
    let update = (110 + 20 * 20) * NS + 10 * NS;
    plan.shared(0, bit("RESET_n", true));
    plan.step(update + 5 * NS);
    plan.run(&mut s).unwrap();
    let fact = s
        .facts()
        .iter()
        .find(|f| matches!(f.event, StackFactEvent::HbmReset { asserted: true }))
        .expect("HBM_RESET fact");
    assert_eq!(fact.at, SimTime(update));
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().inspect_core().initialization,
            InitState::ResetHeld
        );
    }
}

/// Table 94 note 2: the host floats an unavailable channel's pins. Z (or no
/// drive) is legal and leaves the available channels running; a level, an
/// unknown pin name or a channel beyond p is a host error. Its WSO is LOW.
#[test]
fn unavailable_channel_pins_float() {
    let new = || {
        PinStack::new(BTreeMap::from([
            (0, session(resettable(NS))),
            (2, session(resettable(2 * NS))),
        ]))
        .unwrap()
    };
    let mut s = new();
    let mut plan = Plan::default();
    for channel in [0, 2] {
        plan.channel(0, channel, bit("CK_t", false));
        plan.channel(0, channel, bit("CK_c", true));
    }
    for pin in ["DQ5", "CK_t", "R0", "WDQS1_c"] {
        plan.channel(NS, 1, drive(pin, Logic::Z));
    }
    plan.step(3 * NS);
    plan.run(&mut s).unwrap();
    assert_eq!(s.wso(1), Logic::Zero);
    for (channel, pin, value, needle) in [
        (1, "DQ5", Logic::One, "floats"),
        (1, "R0", Logic::Zero, "floats"),
        (1, "CK_t", Logic::X, "floats"),
        (1, "NOPE", Logic::Z, "unknown pin"),
        (16, "DQ5", Logic::Z, "beyond p"),
    ] {
        let mut s = new();
        let error = s
            .advance(PinStackStep {
                at: SimTime(NS),
                channels: BTreeMap::from([(channel, vec![drive(pin, value)])]),
                ..Default::default()
            })
            .unwrap_err();
        assert!(error.contains(needle), "{channel}/{pin}: {error}");
    }
}

/// Phase 8 limited continue: a failure of one channel's own input, with no
/// common input awaiting confirmation and nothing device-level depending on
/// that channel, stops only that channel. The others go on; its WSO and an
/// otherwise-LOW CATTRIP become unknown; its later inputs are recorded but
/// not evaluated; a common input then stops the stack; power-off rebuilds.
#[test]
fn a_channel_local_failure_faults_only_that_channel() {
    let start = || {
        let mut s = PinStack::new(BTreeMap::from([
            (0, columns(resettable(NS))),
            (2, columns(resettable(NS))),
        ]))
        .unwrap();
        let mut plan = Plan::default();
        for channel in [0, 2] {
            plan.channel(0, channel, bit("CK_t", false));
            plan.channel(0, channel, bit("CK_c", true));
        }
        plan.shared(0, bit("RESET_n", true));
        plan.step(NS);
        plan.run(&mut s).unwrap();
        s
    };
    let bad = |s: &mut PinStack, at: u64| {
        s.advance(PinStackStep {
            at: SimTime(at),
            channels: BTreeMap::from([(0, vec![drive("NOPE", Logic::One)])]),
            ..Default::default()
        })
    };
    // Inside a common input's confirmation window the cause is not
    // channel-local: the whole stack stops, as before.
    let mut early = PinStack::new(BTreeMap::from([
        (0, columns(resettable(NS))),
        (2, columns(resettable(NS))),
    ]))
    .unwrap();
    early
        .advance(PinStackStep {
            at: SimTime(0),
            shared: vec![bit("RESET_n", true)],
            channels: BTreeMap::from([
                (0, vec![bit("CK_t", false), bit("CK_c", true)]),
                (2, vec![bit("CK_t", false), bit("CK_c", true)]),
            ]),
            ..Default::default()
        })
        .unwrap();
    assert!(bad(&mut early, 5_000).is_err());
    assert!(early.stopped());

    let mut s = start();
    assert_eq!(s.cattrip(), Logic::Zero);
    bad(&mut s, 2 * NS).unwrap();
    assert!(!s.stopped());
    assert_eq!(s.faulted().keys().copied().collect::<Vec<_>>(), [0]);
    assert!(s.faulted()[&0].1.contains("unknown pin NOPE"));
    assert_eq!(s.wso(0), Logic::X);
    assert_eq!(s.cattrip(), Logic::X);
    // Channel c goes on (RNOP/CNOP on its CK); inputs to a are recorded,
    // not evaluated.
    s.advance(PinStackStep {
        at: SimTime(3 * NS - 20_000),
        channels: BTreeMap::from([(
            2,
            (0..10)
                .map(|i| bit(format!("R{i}"), true))
                .chain((0..8).map(|i| bit(format!("C{i}"), true)))
                .collect(),
        )]),
        ..Default::default()
    })
    .unwrap();
    s.advance(PinStackStep {
        at: SimTime(3 * NS),
        channels: BTreeMap::from([
            (0, vec![drive("NOPE", Logic::One)]),
            (2, vec![bit("CK_t", true), bit("CK_c", false)]),
        ]),
        ..Default::default()
    })
    .unwrap();
    s.advance(PinStackStep {
        at: SimTime(3 * NS + NS / 2),
        channels: BTreeMap::from([(2, vec![bit("CK_t", false), bit("CK_c", true)])]),
        ..Default::default()
    })
    .unwrap();
    let observed = s.drain_observations();
    assert!(
        observed
            .iter()
            .any(|(c, o)| *c == 0 && o.kind == "FaultedChannelInputIgnored")
    );
    assert!(observed.iter().any(|(c, _)| *c == 2));
    // A snapshot keeps the fault.
    let restored =
        PinStack::from_snapshot_bytes(&s.snapshot_bytes("fault").unwrap(), "fault").unwrap();
    assert_eq!(restored.faulted(), s.faulted());
    // A common input is not certified with a channel faulted.
    let mut shared = s.clone();
    assert!(
        shared
            .advance(PinStackStep {
                at: SimTime(4 * NS),
                shared: vec![bit("RESET_n", false)],
                ..Default::default()
            })
            .unwrap_err()
            .contains("faulted")
    );
    assert!(shared.stopped());
    // Power removal rebuilds every channel.
    s.advance(PinStackStep {
        at: SimTime(4 * NS),
        power_off: true,
        ..Default::default()
    })
    .unwrap();
    assert!(s.faulted().is_empty());
    assert_eq!(s.wso(0), Logic::Zero);
}
fn columns(c: Config) -> ActPinSession {
    // Column pins too: power-up from reset needs them (CNOP).
    ActPinSession::with_columns(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic multi-channel fixture".into(),
    )
    .unwrap()
}

/// A numbered pin is named canonically: `DQ05` or `DQ+5` is no pin, not an
/// alias of DQ5 that would reach the data path (here, one without write
/// data, which refuses DQ5 itself).
#[test]
fn numbered_pin_names_are_canonical() {
    for (pin, needle) in [
        ("DQ5", "data pins require write-data session"),
        ("DQ05", "unknown pin DQ05"),
        ("DQ+5", "unknown pin DQ+5"),
        ("DBI01", "unknown pin DBI01"),
        ("SEV+1", "unknown pin SEV+1"),
    ] {
        let mut s = session(resettable(NS));
        let error = s.advance(SimTime(NS), &[drive(pin, Logic::Z)]).unwrap_err();
        assert!(error.contains(needle), "{pin}: {error}");
    }
    for (name, number) in [
        ("DQ0", Some(0)),
        ("DQ63", Some(63)),
        ("DQ", None),
        ("DQ00", None),
    ] {
        assert_eq!(hbm3_model::pins::pin_number(name, "DQ"), number, "{name}");
    }
    assert_eq!(hbm3_model::lane_repair::dword_local("DQ033"), None);
    assert!(!hbm3_model::lane_repair::LaneMapping::governs("R+1"));
}
