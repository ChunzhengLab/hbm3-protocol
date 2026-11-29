//! 物理 WSP 的 tINIT3 指令资格；所有配置参数均为 synthetic。
//! Oracle: JESD238B.01 §4.1 step 4、§4.4、§13.2、§13.5.3、
//! Tables 7/106/108/111/112/122/133/134，docs/standards-and-limits.md（tINIT3 内的指令资格，待定决策 #15 的现行读法）。
//! “subset” 未列成员；Table 133 的 at any time 属于 mission-mode 交互。
//! 因而早期非 BYPASS 是 Unsupported，不是推断标准禁止；保持 HBM_RESET
//! 时只豁免其自身清除。所有输入均物理 pins，不调用核心 evaluate/计划作答。
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup},
    decision::DecisionStatus,
    device::Inspection,
    ieee1500::{Instruction, MbistState, PortEvent, PortReport},
    lifecycle::InitState,
    pin_stack::{PinStack, PinStackStep, SHARED_PINS},
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const NS: u64 = 1_000_000;
const US: u64 = 1_000 * NS;
// Table 7: 4 ms，独立于模型常量；WSP 的非零 hold 为 synthetic 0.5 ns。
const INIT3: u64 = 4_000 * US;
const HOLD: u64 = 500_000;
const SNAP: &str = "l1-physical-wsp-v1";
type Events = BTreeMap<u64, Vec<PinDrive>>;
const CODES: [u16; 6] = [0x0e, 0x0f, 0x10, 0x0b, 0x06, 0x05];

fn config(cold: bool) -> Config {
    let mut c: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-pin-initialization.json"
    ))
    .unwrap();
    let channel: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-channel-id.json")).unwrap();
    let modes: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    c.channel_id = channel.channel_id;
    c.mode_register_port = modes.mode_register_port;
    if cold {
        c.startup = Startup::Reset;
    }
    assert_eq!(c.wsp.as_ref().unwrap().rising_hold.value, HOLD);
    assert_eq!(c.wsp.as_ref().unwrap().falling_hold.value, HOLD);
    c
}
fn session(cold: bool) -> ActPinSession {
    ActPinSession::with_data_strobes(
        config(cold).validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic CA/DWORD aperture".into(),
    )
    .unwrap()
}
fn put(e: &mut Events, at: u64, pin: impl Into<String>, high: bool) {
    let pin = pin.into();
    let ds = e.entry(at).or_default();
    ds.retain(|d| d.pin != pin);
    ds.push(PinDrive {
        pin,
        driver: Driver::Controller,
        value: if high { Logic::One } else { Logic::Zero },
    });
}
// Table 106/Figure 100: Capture/Shift on rising WRCK; Update on falling.
// Explicit inactive cycles separate SelectWIR from active control changes.
struct Wire {
    events: Events,
    rise: u64,
}
impl Wire {
    fn new(cold: bool) -> Self {
        let mut w = Self {
            events: Events::new(),
            rise: 110 * NS,
        };
        for p in [
            "WRCK",
            "WRST_n",
            "SelectWIR",
            "CaptureWR",
            "ShiftWR",
            "UpdateWR",
            "WSI",
            "CK_t",
            "WDQS0_t",
            "WDQS1_t",
            "APAR",
            "ARFU",
        ] {
            put(&mut w.events, 0, p, false);
        }
        for p in ["CK_c", "WDQS0_c", "WDQS1_c"] {
            put(&mut w.events, 0, p, true);
        }
        put(&mut w.events, 0, "RESET_n", !cold);
        w.static_pde(0);
        // Table 134: 100 ns WRST_n LOW, then three complete recovery cycles.
        put(&mut w.events, 100 * NS, "WRST_n", true);
        for _ in 0..3 {
            w.cycle(false, None, false, false);
        }
        w
    }
    fn static_pde(&mut self, at: u64) {
        put(&mut self.events, at, "CK_t", false);
        put(&mut self.events, at, "CK_c", true);
        for (i, b) in [true, false, true, false].into_iter().enumerate() {
            put(&mut self.events, at, format!("R{i}"), b);
        }
        for i in 4..10 {
            put(&mut self.events, at, format!("R{i}"), true);
        }
        for i in 0..8 {
            put(&mut self.events, at, format!("C{i}"), true);
        }
    }
    fn reset_n(&mut self, at: u64, low: bool) {
        put(&mut self.events, at, "RESET_n", !low);
        self.static_pde(at);
    }
    fn cycle(&mut self, wir: bool, input: Option<bool>, capture: bool, update: bool) -> u64 {
        let r = self.rise;
        put(&mut self.events, r - 2 * NS, "SelectWIR", wir);
        put(&mut self.events, r - 2 * NS, "WSI", input.unwrap_or(false));
        put(&mut self.events, r - 2 * NS, "ShiftWR", input.is_some());
        put(&mut self.events, r - 2 * NS, "CaptureWR", capture);
        put(&mut self.events, r, "WRCK", true);
        put(&mut self.events, r + 600_000, "ShiftWR", false);
        put(&mut self.events, r + 600_000, "CaptureWR", false);
        if update {
            put(&mut self.events, r + 8 * NS, "UpdateWR", true);
            put(&mut self.events, r + 10 * NS + 600_000, "UpdateWR", false);
        }
        put(&mut self.events, r + 10 * NS, "WRCK", false);
        self.rise += 20 * NS;
        r + 10 * NS
    }
    fn instruction(&mut self, code: u16) -> u64 {
        self.cycle(true, None, false, false);
        for i in 0..13 {
            self.cycle(true, Some(code & (1 << i) != 0), false, false);
        }
        let at = self.cycle(true, None, false, true);
        self.cycle(false, None, false, false);
        at
    }
    fn instruction_at(&mut self, at: u64, code: u16) {
        self.rise = at - 290 * NS;
        assert_eq!(self.instruction(code), at);
    }
    fn bit_at(&mut self, at: u64, value: bool) {
        self.rise = at - 30 * NS;
        self.cycle(false, Some(value), false, false);
        assert_eq!(self.cycle(false, None, false, true), at);
    }
    fn image(&mut self) {
        // Table 122 image independent of core readback. WL=5, RL=8, OP7=1
        // witnesses accidental partial mode writes; vendor/RFU padding zero.
        let bytes = [
            4u8, 5, 8, 10, 20, 4, 0x12, 0x80, 0, 0, 0, 0, 0, 0, 0x40, 0x40,
        ];
        for i in 0..128 {
            self.cycle(
                false,
                Some(bytes[i / 8] & (1 << (i % 8)) != 0),
                false,
                false,
            );
        }
    }
}
fn run(s: &mut ActPinSession, e: &Events, from: u64, until: u64, cold: bool) -> Result<(), String> {
    for (&at, ds) in e.range(from..=until) {
        // WSP uses its own clock; no artificial mission CK/PDX/MRS is generated
        // during the 4 ms wait. Supply is explicit only for cold startup.
        s.advance_with_power(SimTime(at), ds, &[], &[], cold && at == 0)?;
    }
    if !e.contains_key(&until) {
        s.advance(SimTime(until), &[])?;
    }
    Ok(())
}
fn reports(s: &mut ActPinSession) -> Vec<(SimTime, PortReport)> {
    s.drain_observations()
        .into_iter()
        .filter(|o| o.kind == "TestPortEvent")
        .map(|o| (o.at, serde_json::from_str(&o.detail).unwrap()))
        .collect()
}
fn expected_instruction(code: u16) -> Instruction {
    match code {
        0 => Instruction::Bypass,
        5 => Instruction::HbmReset,
        6 => Instruction::Mbist { channel_select: 0 },
        0x0b => Instruction::ChannelId { channel_select: 0 },
        0x0e => Instruction::DeviceId { channel_select: 0 },
        0x0f => Instruction::Temperature,
        0x10 => Instruction::ModeRegisterDumpSet { channel_select: 0 },
        _ => unreachable!(),
    }
}
fn unchanged(before: &Inspection, after: &Inspection) {
    // Ignore host time/stop/diagnostics, but compare the complete wrapper state
    // (including private WDR shift stages), MRs, lifecycle and mission effects.
    assert_eq!(after.test_port, before.test_port);
    assert_eq!(after.mode_registers, before.mode_registers);
    assert_eq!(after.initialization, before.initialization);
    assert_eq!(after.banks, before.banks);
    assert_eq!(after.transfers, before.transfers);
    assert_eq!(after.operations, before.operations);
    assert_eq!(after.background_facts, before.background_facts);
    assert_eq!(after.ecs_effects, before.ecs_effects);
    assert_eq!(after.derr, before.derr);
}
fn unsupported(s: &mut ActPinSession, before: &Inspection, at: u64, error: &str) {
    assert!(
        error.contains("tINIT3") && error.contains("unsupported"),
        "{error}"
    );
    let after = s.inspect_core();
    let diagnostic = after.diagnostics.last().expect("structured rejection");
    let decision = diagnostic
        .decision
        .as_ref()
        .expect("structured Unsupported decision");
    assert_eq!(decision.status, DecisionStatus::Unsupported);
    assert!(
        decision
            .blockers
            .iter()
            .any(|b| b.status == DecisionStatus::Unsupported
                && b.at == SimTime(at)
                && b.rule.rule == "IEEE1500 documented initialization window")
    );
    unchanged(before, &after);
    let obs = s.drain_observations();
    assert!(
        !obs.iter().any(|o| o.at == SimTime(at)
            && matches!(
                o.kind.as_str(),
                "TestPortEvent"
                    | "FunctionalResetStarted"
                    | "ModeRegisterChanged"
                    | "OperationCancelled"
            )),
        "{obs:?}"
    );
}
// Cross a real edge with positive hold; snapshot after sampling, before hold
// confirmation, then compare resumed execution (including pending outputs).
fn boundary(
    mut s: ActPinSession,
    e: &Events,
    from: u64,
    at: u64,
    allowed: bool,
    cold: bool,
) -> ActPinSession {
    run(&mut s, e, from, at - 1, cold).unwrap();
    assert_ne!(s.inspect_core().initialization, InitState::Ready);
    s.drain_observations();
    let before = s.inspect_core();
    let before_wso = s.wso();
    run(&mut s, e, at, at + HOLD / 2, cold).unwrap();
    // T-1 fs + hold/2 is already after T: elapsed hold must not grant access.
    unchanged(&before, &s.inspect_core());
    let mut restored =
        ActPinSession::from_snapshot_bytes(&s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
    let end = at + HOLD + 100_000;
    let a = run(&mut s, e, at + HOLD / 2 + 1, end, cold);
    let b = run(&mut restored, e, at + HOLD / 2 + 1, end, cold);
    assert_eq!(a, b);
    assert_eq!(s.inspect_core(), restored.inspect_core());
    assert_eq!(
        s.snapshot_bytes(SNAP).unwrap(),
        restored.snapshot_bytes(SNAP).unwrap()
    );
    assert_eq!(
        serde_json::to_value(s.drain_wso()).unwrap(),
        serde_json::to_value(restored.drain_wso()).unwrap()
    );
    if allowed {
        a.unwrap_or_else(|err| panic!("edge={at}: {err}"));
        assert!(reports(&mut s).iter().any(|(t, r)| *t == SimTime(at)
            && r.ac_timing_checked
            && r.initialization_timing_checked
            && matches!(
                r.event,
                PortEvent::Rising { capture: true, .. }
                    | PortEvent::Rising { shift: true, .. }
                    | PortEvent::Falling { update: true, .. }
            )));
    } else {
        assert_eq!(s.wso(), before_wso, "rejected edge must not change WSO");
        unsupported(&mut s, &before, at, &a.unwrap_err());
    }
    s
}

#[test]
fn wir_update_boundaries_cover_all_six_instructions_without_ready() {
    let release = 200 * US; // Table 7 cold RESET_n LOW minimum.
    let t = release + INIT3;
    for code in CODES {
        for offset in [-1, 0, 1] {
            let at = t.checked_add_signed(offset).unwrap();
            let mut w = Wire::new(true);
            w.reset_n(release, false);
            w.instruction_at(at, code);
            let s = boundary(session(true), &w.events, 0, at, offset >= 0, true);
            assert_eq!(
                s.inspect_core().test_port.instruction,
                expected_instruction(if offset < 0 { 0 } else { code })
            );
            assert_eq!(
                s.inspect_core().initialization,
                InitState::PrechargedPowerDown
            );
            if code == 6 {
                assert_eq!(
                    s.inspect_core().test_port.mbist,
                    if offset < 0 {
                        MbistState::NotAccessed
                    } else {
                        MbistState::VendorSpecific
                    }
                );
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Action {
    Capture,
    Shift,
    Update,
}
fn action(w: &mut Wire, at: u64, kind: Action) {
    w.rise = if matches!(kind, Action::Update) {
        at - 10 * NS
    } else {
        at
    };
    w.cycle(
        false,
        matches!(kind, Action::Shift).then_some(true),
        matches!(kind, Action::Capture),
        matches!(kind, Action::Update),
    );
}
fn retained_wdr(code: u16, kind: Action, at: u64) -> Wire {
    let mut w = Wire::new(false);
    w.instruction(code);
    if matches!(kind, Action::Update) {
        if code == 0x10 {
            w.image();
        } else {
            w.cycle(false, Some(true), false, false);
        }
    }
    // Ready is explicit Preinitialized fixture scope. Functional RESET_n does
    // not clear the WSP shift stage; WRST_n stays HIGH (docs/standards-and-limits.md and docs/architecture.md).
    w.reset_n(10 * US, true);
    w.reset_n(12 * US, false);
    action(&mut w, at, kind);
    w
}
#[test]
fn wdr_capture_shift_and_update_use_their_physical_edges_not_confirmation() {
    let t = 12 * US + INIT3;
    // Dump and set are separate physical operations for opcode 10h.
    let cases = [
        (0x0e, Action::Capture),
        (0x0e, Action::Shift),
        (0x0f, Action::Capture),
        (0x0f, Action::Shift),
        (0x10, Action::Capture),
        (0x10, Action::Shift),
        (0x10, Action::Update),
        (0x0b, Action::Update),
        (0x06, Action::Capture),
        (0x05, Action::Update),
    ];
    for (code, kind) in cases {
        for offset in [-1, 0, 1] {
            let at = t.checked_add_signed(offset).unwrap();
            let w = retained_wdr(code, kind, at);
            let s = boundary(session(false), &w.events, 0, at, offset >= 0, false);
            assert_eq!(
                s.inspect_core().test_port.instruction,
                expected_instruction(code)
            );
            if offset >= 0 && matches!(kind, Action::Update) {
                match code {
                    0x10 => {
                        assert_eq!(s.mode_register(1).unwrap(), Some(5));
                        assert_eq!(s.mode_register(2).unwrap(), Some(8));
                        assert_eq!(s.mode_register(7).unwrap(), Some(0x80));
                    }
                    0x05 => {
                        assert!(s.inspect_core().test_port.hbm_reset);
                        assert_eq!(s.inspect_core().initialization, InitState::ResetHeld);
                    }
                    0x0b => assert!(s.inspect_core().test_port.channel_id_output.requested_high),
                    _ => unreachable!(),
                }
            }
        }
    }
}

fn held_reset(internal: bool) -> (ActPinSession, Wire, u64) {
    let mut w = Wire::new(false);
    // Select HBM_RESET while Ready in both fixtures, so the prior instruction
    // and private WDR state are comparable when another WIR update is tried.
    w.instruction(5);
    let asserted = 1_000 * NS;
    if internal {
        w.bit_at(asserted, true);
    } else {
        w.reset_n(asserted, true);
    }
    w.static_pde(asserted + NS);
    let mut s = session(false);
    run(&mut s, &w.events, 0, asserted - 1, false).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Ready);
    run(&mut s, &w.events, asserted, asserted + NS + HOLD, false).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::ResetHeld);
    assert_eq!(s.inspect_core().test_port.hbm_reset, internal);
    (s, w, asserted + NS + HOLD + 1)
}
#[test]
fn hbm_reset_and_external_reset_hold_reject_other_instructions_without_effects() {
    for internal in [false, true] {
        for code in [0x06, 0x0e, 0x10] {
            let (s, mut w, from) = held_reset(internal);
            let at = 5 * US;
            w.instruction_at(at, code);
            let s = boundary(s, &w.events, from, at, false, false);
            assert_eq!(
                s.inspect_core().test_port.instruction,
                Instruction::HbmReset
            );
            assert_eq!(s.inspect_core().test_port.mbist, MbistState::NotAccessed);
            assert_eq!(s.inspect_core().test_port.hbm_reset, internal);
        }
    }
}
#[test]
fn hbm_reset_can_clear_itself_then_other_instructions_wait_full_tinit3() {
    let release = 5 * US;
    for offset in [-1, 0, 1] {
        let (mut s, mut w, from) = held_reset(true);
        w.bit_at(release, false);
        run(&mut s, &w.events, from, release + NS, false).unwrap();
        assert!(!s.inspect_core().test_port.hbm_reset);
        assert_eq!(
            s.inspect_core().initialization,
            InitState::PrechargedPowerDown
        );
        assert!(reports(&mut s).iter().any(|(at, r)| *at == SimTime(release)
            && r.functional_reset == Some(false)
            && r.initialization_timing_checked));
        let at = (release + INIT3).checked_add_signed(offset).unwrap();
        w.instruction_at(at, 0x0e);
        boundary(s, &w.events, release + NS + 1, at, offset >= 0, false);
    }
}

#[test]
fn both_reset_clear_orders_start_tinit3_at_the_last_release() {
    let first = 6 * US;
    let last = 8 * US;
    for external_first in [false, true] {
        for (at, allowed) in [
            (first + INIT3, false),
            (last + INIT3 - 1, false),
            (last + INIT3, true),
            (last + INIT3 + 1, true),
        ] {
            let (mut s, mut w, from) = held_reset(true);
            w.reset_n(2 * US, true);
            w.reset_n(if external_first { first } else { last }, false);
            w.bit_at(if external_first { last } else { first }, false);
            run(&mut s, &w.events, from, first + NS, false).unwrap();
            assert_eq!(s.inspect_core().initialization, InitState::ResetHeld);
            assert_eq!(s.inspect_core().test_port.hbm_reset, external_first);
            // Snapshot before the final source clears, including its queued
            // physical sample when that source is HBM_RESET.
            let cut = last + HOLD / 2;
            run(&mut s, &w.events, first + NS + 1, cut, false).unwrap();
            let mut restored =
                ActPinSession::from_snapshot_bytes(&s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
            for model in [&mut s, &mut restored] {
                run(model, &w.events, cut + 1, last + NS, false).unwrap();
                assert_eq!(
                    model.inspect_core().initialization,
                    InitState::PrechargedPowerDown
                );
                assert!(!model.inspect_core().test_port.hbm_reset);
            }
            assert_eq!(
                s.snapshot_bytes(SNAP).unwrap(),
                restored.snapshot_bytes(SNAP).unwrap()
            );
            w.instruction_at(at, 0x0e);
            let mut a = boundary(s, &w.events, last + NS + 1, at, allowed, false);
            let mut b = boundary(restored, &w.events, last + NS + 1, at, allowed, false);
            assert_eq!(a.inspect_core(), b.inspect_core());
            assert_eq!(a.drain_observations(), b.drain_observations());
        }
    }
}

#[test]
fn early_wrst_high_and_bypass_capture_shift_update_are_legal() {
    let release = 200 * US;
    let mut w = Wire::new(true);
    w.reset_n(release, false);
    // Exercise BYPASS both while RESET_n LOW and after release inside tINIT3.
    for start in [US, release + US] {
        w.instruction_at(start, 0);
        w.rise = start + 50 * NS;
        w.cycle(false, None, true, false);
        w.cycle(false, Some(true), false, false);
        w.cycle(false, None, false, true);
    }
    let mut s = session(true);
    run(&mut s, &w.events, 0, 101 * NS, true).unwrap();
    assert!(!s.inspect_core().test_port.reset_asserted);
    assert_eq!(s.inspect_core().initialization, InitState::ResetHeld);
    assert!(s.inspect_core().diagnostics.is_empty());
    let end = release + 2 * US;
    run(&mut s, &w.events, 101 * NS + 1, end, true).unwrap();
    assert_eq!(s.inspect_core().test_port.instruction, Instruction::Bypass);
    assert_eq!(
        s.inspect_core().initialization,
        InitState::PrechargedPowerDown
    );
    let log = reports(&mut s);
    assert!(
        log.iter()
            .any(|(at, r)| at.0 == 100 * NS && r.event == PortEvent::ReleaseReset)
    );
    for start in [US, release + US] {
        assert!(log.iter().any(|(at, r)| at.0 == start
            && r.event
                == PortEvent::Falling {
                    select_wir: true,
                    update: true
                }));
        for at in [start + 50 * NS, start + 70 * NS, start + 100 * NS] {
            assert!(
                log.iter()
                    .any(|(t, r)| t.0 == at && r.initialization_timing_checked)
            );
        }
    }
}

// §3.1/§13.2.3: one physical WSP drive reaches channels a/c. Mission pins
// retain separate per-channel bindings; WIR 1Fh selects both for DEVICE_ID/MBIST.
fn run_stack(s: &mut PinStack, e: &Events, from: u64, until: u64) -> Result<(), String> {
    for (&at, drives) in e.range(from..=until) {
        let (shared, local): (Vec<_>, Vec<_>) = drives
            .iter()
            .cloned()
            .partition(|d| SHARED_PINS.contains(&d.pin.as_str()));
        s.advance(PinStackStep {
            at: SimTime(at),
            shared,
            channels: BTreeMap::from([(0, local.clone()), (2, local)]),
            ..Default::default()
        })?;
    }
    if !e.contains_key(&until) {
        s.advance(PinStackStep {
            at: SimTime(until),
            ..Default::default()
        })?;
    }
    Ok(())
}

fn stack_reset_state(s: &PinStack, held: bool, instruction: Instruction) {
    for channel in [0, 2] {
        let view = s.channel(channel).unwrap().inspect_core();
        assert_eq!(view.test_port.hbm_reset, held, "channel {channel}");
        assert_eq!(view.test_port.instruction, instruction, "channel {channel}");
        assert_eq!(
            view.initialization,
            if held {
                InitState::ResetHeld
            } else {
                InitState::PrechargedPowerDown
            },
            "channel {channel}"
        );
    }
}

fn stack_instruction_probe(
    mut s: PinStack,
    e: &Events,
    from: u64,
    at: u64,
    code: u16,
    allowed: bool,
) {
    run_stack(&mut s, e, from, at - 1).unwrap();
    let before: BTreeMap<_, _> = [0, 2]
        .into_iter()
        .map(|ch| (ch, s.channel(ch).unwrap().inspect_core()))
        .collect();
    let wso = [s.wso(0), s.wso(2)];
    let facts = s.facts().to_vec();
    s.drain_observations();
    let result = run_stack(&mut s, e, at, at + HOLD + 100_000);
    if allowed {
        result.unwrap();
        assert!(s.diagnostics().is_empty());
        let observations = s.drain_observations();
        for ch in [0, 2] {
            let view = s.channel(ch).unwrap().inspect_core();
            assert_eq!(view.initialization, InitState::PrechargedPowerDown);
            assert!(!view.test_port.hbm_reset);
            assert_eq!(
                view.test_port.instruction,
                match code {
                    0x0e => Instruction::DeviceId {
                        channel_select: 0x1f
                    },
                    0x06 => Instruction::Mbist {
                        channel_select: 0x1f
                    },
                    _ => unreachable!(),
                }
            );
            assert_eq!(
                view.test_port.mbist,
                if code == 6 {
                    MbistState::VendorSpecific
                } else {
                    MbistState::NotAccessed
                }
            );
            assert!(observations.iter().any(|(channel, o)| *channel == ch
                && o.at == SimTime(at)
                && o.kind == "TestPortEvent"
                && serde_json::from_str::<PortReport>(&o.detail).is_ok_and(
                    |r| r.ac_timing_checked
                        && r.initialization_timing_checked
                        && r.event
                            == PortEvent::Falling {
                                select_wir: true,
                                update: true
                            }
                )));
        }
    } else {
        let error = result.unwrap_err();
        assert!(s.stopped());
        assert!(
            error.contains("tINIT3") && error.contains("unsupported"),
            "{error}"
        );
        assert_eq!(
            s.diagnostics().len(),
            2,
            "both channels must independently reject"
        );
        for ch in [0, 2] {
            let d = &s
                .diagnostics()
                .iter()
                .find(|d| d.channel == Some(ch))
                .expect("channel-specific rejection")
                .diagnostic;
            let decision = d.decision.as_ref().expect("structured window decision");
            assert_eq!(decision.status, DecisionStatus::Unsupported);
            assert!(decision.blockers.iter().any(|b| b.at == SimTime(at)
                && b.status == DecisionStatus::Unsupported
                && b.rule.rule == "IEEE1500 documented initialization window"));
            unchanged(&before[&ch], &s.channel(ch).unwrap().inspect_core());
        }
        assert_eq!([s.wso(0), s.wso(2)], wso);
        assert_eq!(s.facts(), facts);
        assert!(
            !s.drain_observations()
                .iter()
                .any(|(_, o)| o.at == SimTime(at)
                    && matches!(
                        o.kind.as_str(),
                        "TestPortEvent"
                            | "FunctionalResetStarted"
                            | "ModeRegisterChanged"
                            | "OperationCancelled"
                    ))
        );
    }
}

#[test]
fn pin_stack_shared_wsp_holds_both_channels_and_reselects_hbm_reset_to_clear() {
    let mut w = Wire::new(false);
    w.instruction(5);
    w.bit_at(US, true);
    w.static_pde(US + NS);
    let mut s = PinStack::new(BTreeMap::from([(0, session(false)), (2, session(false))])).unwrap();
    run_stack(&mut s, &w.events, 0, US - 1).unwrap();
    for ch in [0, 2] {
        assert_eq!(
            s.channel(ch).unwrap().inspect_core().initialization,
            InitState::Ready
        );
    }
    let held = US + NS + HOLD;
    run_stack(&mut s, &w.events, US, held).unwrap();
    stack_reset_state(&s, true, Instruction::HbmReset);

    // StrictStop rejection ends that branch. Clone the held state for each
    // negative probe; the separate legal continuation never resumes a failure.
    for code in [0x0e, 0x06] {
        let mut probe = Wire {
            events: Events::new(),
            rise: 0,
        };
        probe.instruction_at(5 * US, 0x1f00 | code);
        stack_instruction_probe(s.clone(), &probe.events, held + 1, 5 * US, code, false);
    }

    // Table 111: changing WIR to BYPASS does not clear the latched reset.
    // The HBM_RESET exception must also allow reselecting HBM_RESET while it holds.
    w.instruction_at(2 * US, 0);
    w.instruction_at(3 * US, 5);
    let release = 5 * US; // >1 us tRES after assertion, CK remains static.
    w.bit_at(release, false);
    run_stack(&mut s, &w.events, held + 1, 2 * US + NS).unwrap();
    stack_reset_state(&s, true, Instruction::Bypass);
    run_stack(&mut s, &w.events, 2 * US + NS + 1, 3 * US + NS).unwrap();
    stack_reset_state(&s, true, Instruction::HbmReset);
    run_stack(&mut s, &w.events, 3 * US + NS + 1, release - 1).unwrap();
    stack_reset_state(&s, true, Instruction::HbmReset);
    s.drain_observations();
    run_stack(&mut s, &w.events, release, release + HOLD / 2).unwrap();
    stack_reset_state(&s, true, Instruction::HbmReset);
    run_stack(&mut s, &w.events, release + HOLD / 2 + 1, release + NS).unwrap();
    stack_reset_state(&s, false, Instruction::HbmReset);
    let observations = s.drain_observations();
    for ch in [0, 2] {
        assert!(observations.iter().any(|(channel, o)| {
            *channel == ch
                && o.kind == "TestPortEvent"
                && o.at == SimTime(release)
                && serde_json::from_str::<PortReport>(&o.detail).is_ok_and(|r| {
                    r.functional_reset == Some(false)
                        && r.ac_timing_checked
                        && r.initialization_timing_checked
                })
        }));
    }
    assert!(s.diagnostics().is_empty());

    // Both channels use the actual shared clear edge, not hold confirmation,
    // as the tINIT3 origin. DEVICE_ID and MBIST select all channels (Table 108).
    for code in [0x0e, 0x06] {
        for offset in [-1, 0, 1] {
            let at = (release + INIT3).checked_add_signed(offset).unwrap();
            let mut probe = Wire {
                events: Events::new(),
                rise: 0,
            };
            probe.instruction_at(at, 0x1f00 | code);
            stack_instruction_probe(
                s.clone(),
                &probe.events,
                release + NS + 1,
                at,
                code,
                offset >= 0,
            );
        }
    }
}
