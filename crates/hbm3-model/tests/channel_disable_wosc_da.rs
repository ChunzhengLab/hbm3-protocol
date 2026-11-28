//! Independent CHANNEL_DISABLE/WOSC/DA regressions. All profile parameters are synthetic.
//! Source anchors: ref/hbm3/JESD238B.01-HBM3.md; no core decisions/encoders
//! or WoscState::bits/stop implementations supply expected results.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Parameter, Startup, Unit},
    decision::DecisionStatus,
    device::{Command, CommandInput, InputBatch, Simulator},
    ieee1500::PortEvent,
    lifecycle::InitAction,
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    stack::{Stack, StackFactEvent},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const RELEASE: u64 = 200_000 * NS;
const OPEN: u64 = RELEASE + 4_000_000 * NS;
const PERIOD: u64 = 10_000;
const SNAP: &str = "synthetic-l6";
fn bit(v: bool) -> Logic {
    if v { Logic::One } else { Logic::Zero }
}
fn bits(v: u64, n: usize) -> Vec<Logic> {
    (0..n).map(|i| bit(v & (1 << i) != 0)).collect()
}
fn config(ready: bool) -> Config {
    let mut v: serde_json::Value =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    let e = serde_json::json!({"kind":"Synthetic","document":"CHANNEL_DISABLE/WOSC/DA independent test","locator":"invented capability and timing, not device certification"});
    v["channel_disable"] = serde_json::json!({"all_channels":e});
    v["wosc"] = serde_json::json!({"period":{"value":PERIOD,"unit":"Fs","evidence":e}});
    v["direct_access"] = serde_json::json!({"evidence":e});
    // Keep an independent MR8 capability for the broad lockout tests;
    // da_only_profile_accepts_lockout below separately checks DA alone.
    v["duty_cycle"] = serde_json::json!({"measurement_time":{"value":NS,"unit":"Fs","evidence":e},"max_ck_period":{"value":NS,"unit":"Fs","evidence":e}});
    v["extest"] = serde_json::json!({"output_valid":{"value":NS,"unit":"Fs","evidence":e},"input_setup":{"value":NS,"unit":"Fs","evidence":e},"input_hold":{"value":NS,"unit":"Fs","evidence":e}});
    v["channel_id"] = serde_json::json!({"drive_high_max":{"value":NS,"unit":"Fs","evidence":e},"return_default_max":{"value":NS,"unit":"Fs","evidence":e}});
    fn syn(v: &mut serde_json::Value, e: &serde_json::Value) {
        if let Some(m) = v.as_object_mut() {
            if m.contains_key("evidence") {
                m.insert("evidence".into(), e.clone());
            }
            for child in m.values_mut() {
                syn(child, e);
            }
        }
    }
    syn(&mut v, &e);
    let mut c: Config = serde_json::from_value(v).unwrap();
    if ready {
        c.startup = Startup::Preinitialized;
    }
    c
}
fn rise(wir: bool, capture: bool, input: Option<Logic>) -> PortEvent {
    PortEvent::Rising {
        select_wir: wir,
        capture,
        shift: input.is_some(),
        input: input.unwrap_or(Logic::Zero),
    }
}
fn update(wir: bool) -> PortEvent {
    PortEvent::Falling {
        select_wir: wir,
        update: true,
    }
}
fn wir(code: u16) -> Vec<PortEvent> {
    std::iter::once(rise(true, false, None))
        .chain(
            bits(u64::from(code), 13)
                .into_iter()
                .map(|b| rise(true, false, Some(b))),
        )
        .chain([update(true), rise(false, false, None)])
        .collect()
}
fn batch(at: u64, cmd: Command) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("l6-{at}"),
            command: cmd,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
struct Core {
    s: Simulator,
    t: u64,
}
impl Core {
    fn new(c: Config, channel: u8) -> Self {
        let reset = c.startup == Startup::Reset;
        let mut p = Self {
            s: Simulator::with_channel(c.validate().unwrap(), channel),
            t: 0,
        };
        if reset {
            p.send(
                0,
                Command::Initialize {
                    action: InitAction::PowerStable {
                        reset_low: true,
                        wrst_low: true,
                    },
                },
            );
            p.send(
                10 * NS,
                Command::Initialize {
                    action: InitAction::ClockStatic,
                },
            );
            p.send(
                RELEASE,
                Command::Initialize {
                    action: InitAction::ReleaseReset,
                },
            );
            p.t = OPEN;
            p.port(PortEvent::ReleaseReset);
        }
        p
    }
    fn fresh() -> Self {
        Self::new(config(false), 0)
    }
    fn send(&mut self, at: u64, cmd: Command) {
        self.s.enqueue_batch(batch(at, cmd)).unwrap();
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn wait(&mut self, at: u64) {
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn port(&mut self, event: PortEvent) -> Logic {
        self.send(self.t + 1, Command::TestPort { event });
        self.s.test_port().serial_out
    }
    fn load(&mut self, code: u16) {
        for e in wir(code) {
            self.port(e);
        }
    }
    fn shift(&mut self, input: &[Logic]) -> Vec<Logic> {
        input
            .iter()
            .map(|&b| self.port(rise(false, false, Some(b))))
            .collect()
    }
    fn program(&mut self, code: u16, v: u64) {
        self.load(code);
        self.shift(&bits(v, 1));
        self.port(update(false));
    }
    fn capture(&mut self) -> Vec<Logic> {
        self.load(0x17);
        self.port(rise(false, true, None));
        self.shift(&[Logic::One; 25])
    }
    fn stop_at(&mut self, at: u64) {
        self.load(0x16);
        self.shift(&[Logic::Zero]);
        assert!(self.t < at);
        self.send(
            at,
            Command::TestPort {
                event: update(false),
            },
        );
    }
    fn fork(&self) -> Self {
        Self {
            s: self.s.snapshot(),
            t: self.t,
        }
    }
    fn mrs(&mut self, v: u8) {
        let at = (self.t + 40 * NS).div_ceil(NS) * NS;
        self.send(
            at,
            Command::ModeRegisterSet {
                address: 8,
                value: v,
            },
        );
        self.wait(at + 12 * NS);
    }
    fn reject(&mut self, at: u64, cmd: Command, status: DecisionStatus, rule: &str) {
        let before = self.s.inspect();
        let w = self.s.wosc().clone();
        let disabled = self.s.channel_disabled();
        let da = self.s.da_locked();
        self.s.enqueue_batch(batch(at, cmd)).unwrap();
        let err = self.s.run_until(SimTime(at + NS)).expect_err(rule);
        assert!(
            self.s
                .diagnostics()
                .iter()
                .any(|d| d.decision.as_ref().is_some_and(|d| d
                    .blockers
                    .iter()
                    .any(|b| b.status == status && b.rule.rule.contains(rule)))),
            "{rule}: {err}"
        );
        assert_eq!(self.s.test_port(), &before.test_port);
        assert_eq!(self.s.wosc(), &w);
        assert_eq!(self.s.channel_disabled(), disabled);
        assert_eq!(self.s.da_locked(), da);
    }
    fn prepare_wir(&mut self, code: u16) {
        for e in wir(code).into_iter().take(14) {
            self.port(e);
        }
    }
}
fn d(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn session(channel: u8) -> ActPinSession {
    ActPinSession::with_data_strobes(
        config(false).validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic aperture".into(),
    )
    .unwrap()
    .on_channel(channel)
}
// Common physical WSP wave: Table134, 20ns WRCK, 2ns setup, .6ns hold.
// Returned rise/fall are protocol edges, not confirmation timestamps.
fn cycle(
    r: u64,
    wir: bool,
    input: Option<Logic>,
    capture: bool,
    upd: bool,
) -> Vec<(u64, Vec<PinDrive>)> {
    let mut e = vec![
        (
            r - 2 * NS,
            vec![
                d("SelectWIR", bit(wir)),
                d("WSI", input.unwrap_or(Logic::Zero)),
                d("ShiftWR", bit(input.is_some())),
                d("CaptureWR", bit(capture)),
            ],
        ),
        (r, vec![d("WRCK", Logic::One)]),
        (
            r + 600_000,
            vec![d("ShiftWR", Logic::Zero), d("CaptureWR", Logic::Zero)],
        ),
    ];
    if upd {
        e.push((r + 8 * NS, vec![d("UpdateWR", Logic::One)]));
    }
    e.push((r + 10 * NS, vec![d("WRCK", Logic::Zero)]));
    e.push((
        r + 10 * NS + 600_000,
        if upd {
            vec![d("UpdateWR", Logic::Zero)]
        } else {
            vec![]
        },
    ));
    e
}
fn initial_shared() -> Vec<PinDrive> {
    [
        "WRCK",
        "WRST_n",
        "SelectWIR",
        "CaptureWR",
        "ShiftWR",
        "UpdateWR",
        "WSI",
        "RESET_n",
    ]
    .into_iter()
    .map(|p| d(p, Logic::Zero))
    .collect()
}
struct Physical {
    s: ActPinSession,
    r: u64,
    t: u64,
}
impl Physical {
    fn new(channel: u8) -> Self {
        Self::with_session(session(channel))
    }
    fn with_session(s: ActPinSession) -> Self {
        let mut p = Self {
            s,
            r: OPEN + 110 * NS,
            t: 0,
        };
        let mut ds = initial_shared();
        ds.extend([d("CK_t", Logic::Zero), d("CK_c", Logic::One)]);
        p.s.advance_with_power(SimTime(0), &ds, &[], &[], true)
            .unwrap();
        p.at(RELEASE, vec![d("RESET_n", Logic::One)]);
        p.at(OPEN + 100 * NS, vec![d("WRST_n", Logic::One)]);
        for _ in 0..3 {
            p.cycle(false, None, false, false);
        }
        p
    }
    fn at(&mut self, at: u64, ds: Vec<PinDrive>) {
        self.try_at(at, ds)
            .unwrap_or_else(|e| panic!("at {at}: {e}"));
    }
    fn try_at(&mut self, at: u64, ds: Vec<PinDrive>) -> Result<(), String> {
        while let Some(t) = self.s.next_completion().filter(|t| t.0 < at) {
            self.s.advance(t, &[])?;
        }
        self.s.advance(SimTime(at), &ds)?;
        self.t = at;
        Ok(())
    }
    fn cycle(&mut self, wir: bool, input: Option<Logic>, capture: bool, upd: bool) -> u64 {
        let r = self.r;
        for (at, ds) in cycle(r, wir, input, capture, upd) {
            self.at(at, ds);
        }
        self.r += 20 * NS;
        r
    }
    fn load(&mut self, code: u16) -> u64 {
        self.cycle(true, None, false, false);
        for b in bits(u64::from(code), 13) {
            self.cycle(true, Some(b), false, false);
        }
        let u = self.cycle(true, None, false, true) + 10 * NS;
        self.cycle(false, None, false, false);
        u
    }
    fn shift(&mut self, input: &[Logic]) -> (u64, Vec<Logic>) {
        let mut out = vec![];
        let mut last = 0;
        for &b in input {
            last = self.cycle(false, Some(b), false, false);
            out.push(self.s.inspect_core().test_port.serial_out);
        }
        (last, out)
    }
}

#[test]
fn disable_bit_is_write_only_zero_never_reenables() {
    // §13.5.16 L15580–15622 / Table125: bit0 W; Capture is inert,
    // writing zero cannot enable. Update time is SPEC's tCHDIS realization.
    let mut c = Core::fresh();
    c.load(0x14);
    c.shift(&[Logic::Zero]);
    c.port(rise(false, true, None));
    c.port(update(false));
    assert!(!c.s.channel_disabled());
    assert_eq!(c.shift(&[Logic::One]), [Logic::Zero]);
    c.port(update(false));
    assert!(c.s.channel_disabled());
    c.shift(&[Logic::Zero]);
    c.port(update(false));
    assert!(c.s.channel_disabled());
}

#[test]
fn disable_tinit3_and_clock_window() {
    // §13.5.16 L15580 and Figure7: after tINIT3, before first CK.
    // SPEC maps the undocumented pre-tINIT3 subset to BYPASS only.
    // tINIT3 belongs to the physical initialization evidence contract;
    // normalized TestPort intentionally does not claim pin-window checking.
    let mut early = Physical {
        s: session(0),
        r: OPEN - 350 * NS - 1,
        t: 0,
    };
    let mut drives = initial_shared();
    drives.extend([d("CK_t", Logic::Zero), d("CK_c", Logic::One)]);
    early
        .s
        .advance_with_power(SimTime(0), &drives, &[], &[], true)
        .unwrap();
    early.at(RELEASE, vec![d("RESET_n", Logic::One)]);
    early.at(OPEN - 500 * NS, vec![d("WRST_n", Logic::One)]);
    for _ in 0..3 {
        early.cycle(false, None, false, false);
    }
    early.cycle(true, None, false, false);
    for b in bits(0x14, 13) {
        early.cycle(true, Some(b), false, false);
    }
    assert_eq!(early.r + 10 * NS, OPEN - 1);
    let outcome: Result<(), String> = (|| {
        for (at, drives) in cycle(early.r, true, None, false, true) {
            early.try_at(at, drives)?;
        }
        Ok(())
    })();
    let error = outcome.unwrap_err();
    assert!(
        error.contains("documented") && error.contains("unsupported"),
        "{error}"
    );
    assert!(!early.s.inspect_core().test_port.disabled);
    for ready in [false, true] {
        let mut c = Core::new(config(ready), 0);
        if !ready {
            c.send(
                OPEN + NS,
                Command::Initialize {
                    action: InitAction::DrivePdeCnop,
                },
            );
            c.send(
                OPEN + 3 * NS,
                Command::Initialize {
                    action: InitAction::StartClock,
                },
            );
        }
        c.load(0x14);
        c.shift(&[Logic::One]);
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(false),
            },
            DecisionStatus::NeedsAction,
            "CHANNEL_DISABLE window",
        );
    }
}

#[test]
fn broadcast_disable_requires_capability_and_clean_history() {
    // §13.5.16 L15582: ONLY BYPASS/DEVICE_ID before the all-channel form.
    for prior in [0, 0x0e] {
        let mut c = Core::fresh();
        c.load(prior);
        c.program(0x1f14, 1);
        assert!(c.s.channel_disabled());
    }
    let mut cfg = config(false);
    cfg.channel_disable.as_mut().unwrap().all_channels = None;
    let mut c = Core::new(cfg, 0);
    c.prepare_wir(0x1f14);
    c.reject(
        c.t + 1,
        Command::TestPort {
            event: update(true),
        },
        DecisionStatus::Unsupported,
        "all-channel CHANNEL_DISABLE",
    );
    // A single-channel CHANNEL_DISABLE is also "another instruction"
    // (L15582); only the all-channel form itself does not count, so loading
    // it again stays eligible (project reading).
    let mut c = Core::fresh();
    c.load(0x1f14);
    c.load(0);
    c.program(0x1f14, 1);
    assert!(c.s.channel_disabled());
    for prior in [0x16, 0x0014] {
        let mut c = Core::fresh();
        c.load(prior);
        c.load(0);
        c.prepare_wir(0x1f14);
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(true),
            },
            DecisionStatus::NeedsAction,
            "history",
        );
    }
    let mut c = Core::fresh();
    c.load(0x16);
    c.load(0);
    c.prepare_wir(0x1f14);
    c.reject(
        c.t + 1,
        Command::TestPort {
            event: update(true),
        },
        DecisionStatus::NeedsAction,
        "history",
    );
}

#[test]
fn disabled_channel_ignores_extest_channel_id_and_rejects_commands() {
    // L15580: EXTEST_RX/TX and CHANNEL_ID must not react; Table133 still
    // requires reset after loading CHANNEL_DISABLE (even before bit1).
    let mut base = Core::fresh();
    base.program(0x14, 1);
    for code in [1, 2, 0x0b] {
        let mut c = base.fork();
        let wbr = c.s.test_port().boundary_bits().to_vec();
        c.load(code);
        c.shift(&[Logic::One; 3]);
        c.port(rise(false, true, None));
        c.port(update(false));
        assert!(c.s.channel_disabled());
        assert_eq!(c.s.test_port().boundary_bits(), wbr);
        assert!(!c.s.test_port().channel_id_output.drive_high);
    }
}
#[test]
fn disabled_channel_rejects_commands_and_initialization() {
    // §13.5.16 L15580: no mission commands; Table133 destructive state.
    let mut base = Core::fresh();
    base.program(0x14, 1);
    let mut c = base.fork();
    c.reject(
        c.t + NS,
        Command::Initialize {
            action: InitAction::StartClock,
        },
        DecisionStatus::NeedsAction,
        "channel disabled",
    );
    let mut c = base.fork();
    c.reject(
        (c.t + NS).div_ceil(NS) * NS,
        Command::RowNop,
        DecisionStatus::NeedsAction,
        "",
    );
    assert!(base.s.test_port().reset_required.is_some());
}

#[test]
fn disable_reset_sources_require_reset_n_and_wrst_together() {
    // §13.5.16 L15584 / Figure7: both reset inputs LOW. HBM_RESET is
    // explicitly not a substitute in SPEC; a standalone WRST preserves it.
    let mut base = Core::fresh();
    base.program(0x14, 1);
    let mut wrst = base.fork();
    wrst.port(PortEvent::Reset);
    assert!(wrst.s.channel_disabled());
    let mut hbm = base.fork();
    hbm.program(5, 1);
    assert!(hbm.s.channel_disabled());
    for together in [false, true] {
        let mut c = base.fork();
        c.send(
            c.t + NS,
            Command::Initialize {
                action: InitAction::FunctionalReset { wrst_low: together },
            },
        );
        assert_eq!(c.s.channel_disabled(), !together);
    }
}

#[test]
fn physical_disable_floats_inputs_drives_hiz_and_wso_low() {
    // §13.5.16 L15580 and Figure7 note1 L995: CK/WDQS may float;
    // all DWORD/RDQS/DERR device buffers off, WSO remains LOW.
    let mut p = Physical::new(0);
    p.load(0x14);
    p.shift(&[Logic::One]);
    p.cycle(false, None, false, true);
    assert!(p.s.inspect_core().test_port.disabled);
    p.s.drain_read_pins();
    p.at(
        p.t + NS,
        vec![
            d("CK_t", Logic::Z),
            d("CK_c", Logic::Z),
            d("WDQS0_t", Logic::X),
            d("WDQS0_c", Logic::Z),
            d("R0", Logic::X),
            d("DQ0", Logic::One),
        ],
    );
    for code in [1, 2, 0x0b, 0] {
        p.load(code);
        p.shift(&[Logic::One]);
        assert_eq!(p.s.wso(), Some(Logic::Zero));
    }
    let log = p.s.drain_read_pins();
    assert!(!log.is_empty());
    for (_, sample) in log {
        for pin in ["DQ0", "DQ31", "RD0", "RD1", "RDQS_t", "RDQS_c", "DERR"] {
            assert_eq!(
                sample.pins[pin]
                    .drivers
                    .get(&Driver::Device)
                    .copied()
                    .unwrap_or(Logic::Z),
                Logic::Z,
                "{pin}"
            );
        }
    }
}

// Table31 MRS handwritten rising/falling C[7:0], with RNOP R[9:0]=1.
// MR8=1: rise00000000, fall BA1=0 BA2=0 BA3=1 OP0=1, rest0.
fn pin_mrs(stack: &mut PinStack, channel: u8, base: u64, value: bool) {
    try_pin_mrs(stack, channel, base, value).unwrap();
}
fn try_pin_mrs(stack: &mut PinStack, channel: u8, base: u64, value: bool) -> Result<(), String> {
    for half in 0..4u64 {
        let at = base + half * NS / 2;
        let col = match half {
            0 => [false; 8],
            1 => [false, false, true, value, false, false, false, false],
            _ => [true; 8],
        };
        let drives = (0..10)
            .map(|i| d(format!("R{i}"), Logic::One))
            .chain(
                col.into_iter()
                    .enumerate()
                    .map(|(i, b)| d(format!("C{i}"), bit(b))),
            )
            .collect();
        stack.advance(PinStackStep {
            at: SimTime(at - 20_000),
            channels: BTreeMap::from([(channel, drives)]),
            ..Default::default()
        })?;
        stack.advance(PinStackStep {
            at: SimTime(at),
            channels: BTreeMap::from([(
                channel,
                vec![d("CK_t", bit(half % 2 == 0)), d("CK_c", bit(half % 2 != 0))],
            )]),
            ..Default::default()
        })?;
    }
    stack.advance(PinStackStep {
        at: SimTime(base + 3 * NS / 2 + 10_000),
        ..Default::default()
    })
}
fn ready_session(channel: u8) -> ActPinSession {
    ActPinSession::with_columns(
        config(true).validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic pins".into(),
    )
    .unwrap()
    .on_channel(channel)
}
#[test]
fn pin_stack_disabled_channel_does_not_block_other_channels_mrs() {
    // §3 independent channels + §13.5.16: disable is channel-local.
    // Channel b continues initialization while channel a floats. Table7:
    // PDE/CNOP before CK, 12 CK before PDX, then >200ns before MRS.
    let mut p = Physical::new(0);
    p.load(0x14);
    p.shift(&[Logic::One]);
    p.cycle(false, None, false, true);
    let other = Physical::new(1);
    let base = (p.t + 10 * NS).div_ceil(NS) * NS;
    let mut stack = PinStack::new(BTreeMap::from([(0, p.s), (1, other.s)])).unwrap();
    let mut setup: Vec<_> = (0..10)
        .map(|i| d(format!("R{i}"), bit(i == 1 || i == 3)))
        .chain((0..8).map(|i| d(format!("C{i}"), Logic::One)))
        .collect();
    for pc in [0, 1] {
        setup.extend([
            d(format!("WDQS{pc}_t"), Logic::Zero),
            d(format!("WDQS{pc}_c"), Logic::One),
        ]);
    }
    stack
        .advance(PinStackStep {
            at: SimTime(base - 3 * NS),
            channels: BTreeMap::from([
                (0, vec![d("CK_t", Logic::Z), d("CK_c", Logic::X)]),
                (1, setup),
            ]),
            ..Default::default()
        })
        .unwrap();
    for half in 0..434u64 {
        let at = base + half * NS / 2;
        if half == 24 || half == 428 || half == 429 || half == 430 {
            let col = match half {
                428 => [false; 8],
                429 => [false, false, true, false, false, false, false, false],
                _ => [true; 8],
            };
            let drives = (0..10)
                .map(|i| d(format!("R{i}"), Logic::One))
                .chain(
                    col.into_iter()
                        .enumerate()
                        .map(|(i, b)| d(format!("C{i}"), bit(b))),
                )
                .collect();
            stack
                .advance(PinStackStep {
                    at: SimTime(at - 20_000),
                    channels: BTreeMap::from([(1, drives)]),
                    ..Default::default()
                })
                .unwrap();
        }
        stack
            .advance(PinStackStep {
                at: SimTime(at),
                channels: BTreeMap::from([(
                    1,
                    vec![d("CK_t", bit(half % 2 == 0)), d("CK_c", bit(half % 2 != 0))],
                )]),
                ..Default::default()
            })
            .unwrap();
    }
    stack
        .advance(PinStackStep {
            at: SimTime(base + 433 * NS / 2 + 10_000),
            ..Default::default()
        })
        .unwrap();
    assert_eq!(stack.channel(1).unwrap().mode_register(8).unwrap(), Some(0));
    assert!(stack.channel(0).unwrap().inspect_core().test_port.disabled);
    assert_eq!(stack.wso(0), Logic::Zero);
}

#[test]
fn wosc_count_layout_and_hand_calculated_elapsed_cycles() {
    // §6.10.1 L6887–6901, Tables127/128 L15753–15796.
    // 13.5 synthetic periods -> 13 whole propagations; WDR=(13<<1)|1=27.
    let mut c = Core::new(config(true), 0);
    c.program(0x16, 1);
    let u = c.t;
    assert_eq!(c.s.wosc().result, (Some(false), Some(0)));
    let running = c.capture();
    assert_eq!(running[0], Logic::Zero);
    assert_eq!(&running[1..], &[Logic::X; 24]);
    c.stop_at(u + 13 * PERIOD + PERIOD / 2);
    assert_eq!(c.s.wosc().result, (Some(true), Some(13)));
    assert_eq!(c.capture(), bits(27, 25));
    c.port(update(false));
    assert_eq!(c.capture(), bits(27, 25));
    assert_eq!(c.shift(&[Logic::One; 25]), [Logic::X; 25]);
}

#[test]
fn wosc_overflow_boundary_is_two_to_the_twenty_four() {
    // §6.10.1 L6893–6901 / Table128: maximum valid count 2^24-1.
    for count in [(1u64 << 24) - 1, 1 << 24, (1 << 24) + 1] {
        let mut c = Core::new(config(true), 0);
        c.program(0x16, 1);
        let u = c.t;
        c.stop_at(u + count * PERIOD);
        let actual = c.capture();
        if count == (1 << 24) - 1 {
            assert_eq!(actual, [Logic::One; 25]);
        } else {
            assert_eq!(actual[0], Logic::Zero);
            assert_eq!(&actual[1..], &[Logic::X; 24]);
        }
    }
}

#[test]
fn wosc_undeclared_period_remains_unknown() {
    // §6.10.1 vendor-specific WDQS delay: SPEC cannot invent a period.
    let mut cfg = config(true);
    cfg.wosc.as_mut().unwrap().period = None;
    let mut c = Core::new(cfg, 0);
    c.program(0x16, 1);
    let u = c.t;
    c.stop_at(u + NS);
    assert_eq!(c.capture(), [Logic::X; 25]);
}

#[test]
fn wosc_wrst_preserves_counting_but_reset_n_invalidates() {
    // §6.10.1 L6899–6903 distinguishes the two reset sources.
    let mut base = Core::new(config(true), 0);
    base.program(0x16, 1);
    let u = base.t;
    let mut wrst = base.fork();
    wrst.port(PortEvent::Reset);
    wrst.wait(u + NS);
    assert_eq!(wrst.s.wosc().running, Some(SimTime(u)));
    wrst.port(PortEvent::ReleaseReset);
    wrst.stop_at(u + 2 * NS);
    assert_eq!(wrst.capture(), bits(401, 25)); // 2ns/10ps=200; VALID at bit0.
    let mut reset = base.fork();
    reset.send(
        u + NS,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: false },
        },
    );
    assert_eq!(reset.s.wosc().running, None);
    assert_eq!(reset.s.wosc().result.0, Some(false));
}

#[test]
fn wosc_repeated_start_keeps_the_run_and_hbm_reset_leaves_it_unknown() {
    // §6.10.1 L6889–6899 / §13.5.18: 1 starts, 0 stops. A further 1 while
    // running is no new start (project reading): the count runs from the
    // first start. HBM_RESET (§13.5.3) is not named for the oscillator:
    // the disturbed run's result is unknown, not continued. The WSP keeps
    // working while HBM_RESET holds the device in reset.
    let mut base = Core::new(config(true), 0);
    base.program(0x16, 1);
    let u = base.t;
    let mut again = base.fork();
    again.wait(u + NS);
    again.program(0x16, 1);
    assert_eq!(again.s.wosc().running, Some(SimTime(u)));
    again.stop_at(u + 2 * NS);
    assert_eq!(again.capture(), bits(401, 25));
    // After an explicit stop, 1 starts a new run.
    let restart = again.t;
    again.program(0x16, 1);
    assert!(again.s.wosc().running.is_some_and(|t| t > SimTime(restart)));
    let mut hbm = base.fork();
    hbm.wait(u + NS);
    hbm.program(0x05, 1);
    let at = hbm.t + NS;
    hbm.stop_at(at);
    assert_eq!(hbm.capture(), vec![Logic::X; 25]);
    // A repeated 1 does not clear the disturbance; a stopped start does.
    let mut disturbed = base.fork();
    disturbed.wait(u + NS);
    disturbed.program(0x05, 1);
    disturbed.program(0x16, 1);
    disturbed.stop_at(disturbed.t + NS);
    assert_eq!(disturbed.capture(), vec![Logic::X; 25]);
    disturbed.program(0x16, 1);
    let start = disturbed.s.wosc().running.unwrap().0;
    disturbed.stop_at(start + 2 * NS);
    assert_eq!(disturbed.capture(), bits(401, 25));
}

#[test]
fn wosc_operates_in_power_down_and_self_refresh_without_clocks() {
    // §6.10.1 L6887 expressly names both low-power states and no clocks.
    for sr in [false, true] {
        let mut cfg = config(true);
        let power: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json"))
                .unwrap();
        cfg.power_down = power.power_down;
        cfg.self_refresh = power.self_refresh;
        cfg.refresh = power.refresh;
        cfg.features
            .extend(["power_down".into(), "self_refresh".into(), "refresh".into()]);
        let mut c = Core::new(cfg, 0);
        c.send(
            20 * NS,
            if sr {
                Command::SelfRefreshEnter
            } else {
                Command::PowerDownEnter
            },
        );
        c.wait(60 * NS);
        c.program(0x16, 1);
        let u = c.t;
        c.stop_at(u + 7 * NS);
        assert_eq!(c.capture(), bits(1401, 25)); // 700 synthetic cycles.
    }
}

#[test]
fn da_lockout_mr8_only_channels_a_and_e() {
    // §13.1.1 L12594, Table20 note3 L1549: OP0 RFU on other channels.
    for channel in [0, 4, 1, 3, 5, 15] {
        let mut c = Core::new(config(true), channel);
        if matches!(channel, 0 | 4) {
            c.mrs(1);
            assert!(c.s.da_locked());
        } else {
            c.reject(
                40 * NS,
                Command::ModeRegisterSet {
                    address: 8,
                    value: 1,
                },
                DecisionStatus::NeedsAction,
                "MR8 OP0 channel",
            );
        }
    }
}

#[test]
fn da_lockout_survives_mrs_zero_reset_n_and_hbm_reset() {
    // §13.1.1 L12594: only removal of power clears the lock.
    let mut c = Core::new(config(true), 0);
    c.mrs(1);
    c.mrs(0);
    assert!(c.s.da_locked());
    let mut reset = c.fork();
    reset.send(
        reset.t + NS,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: true },
        },
    );
    assert!(reset.s.da_locked());
    c.program(5, 1);
    assert!(c.s.da_locked());
    c.send(
        c.t + NS,
        Command::Initialize {
            action: InitAction::ClockStatic,
        },
    );
    c.wait(c.t + 2_000 * NS);
    c.program(5, 0);
    assert!(c.s.da_locked());
}

#[test]
fn pin_stack_da_selection_until_lockout() {
    // §13.1 L12552 / §13.2.1 L12606: DA0 HIGH selects the vendor-defined
    // port (the selection shell is modeled; DA functions are not); X is not
    // a selection. MRS uses handwritten Table31.
    let mut stack = da_stack();
    shared_at(&mut stack, NS, vec![d("DA0", Logic::One)]).unwrap();
    assert!(stack.da_selected());
    let mut stack = PinStack::new(BTreeMap::from([(0, ready_session(0))])).unwrap();
    let before = stack.channel(0).unwrap().inspect_core();
    let err = stack
        .advance(PinStackStep {
            at: SimTime(0),
            shared: vec![d("DA0", Logic::X)],
            ..Default::default()
        })
        .unwrap_err();
    assert!(err.contains("unknown"), "{err}");
    assert_eq!(stack.channel(0).unwrap().inspect_core(), before);
    let mut stack = PinStack::new(BTreeMap::from([(0, ready_session(0))])).unwrap();
    stack
        .advance(PinStackStep {
            at: SimTime(0),
            shared: {
                let mut ds = initial_shared();
                ds.retain(|d| d.pin != "RESET_n");
                ds.push(d("RESET_n", Logic::One));
                ds.push(d("DA0", Logic::Zero));
                ds
            },
            channels: BTreeMap::from([(0, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)])]),
            ..Default::default()
        })
        .unwrap();
    pin_mrs(&mut stack, 0, NS, true);
    // Same enabled clock run; both HIGH and X are irrelevant after lockout.
    for (i, level) in [Logic::One, Logic::X].into_iter().enumerate() {
        stack
            .advance(PinStackStep {
                at: SimTime(5 * NS / 2 + 20_000 + i as u64),
                shared: vec![d("DA0", level)],
                ..Default::default()
            })
            .unwrap();
    }
}

#[test]
fn snapshots_preserve_pending_wosc_disable_and_da_lock() {
    // Stateful effects and pending elapsed-time counts must survive restore.
    let mut c = Core::new(config(true), 0);
    c.mrs(1);
    c.program(0x16, 1);
    let u = c.t;
    c.wait(u + 3 * PERIOD);
    let bytes = c.s.snapshot_bytes(SNAP).unwrap();
    let mut restored = Core {
        s: Simulator::from_snapshot_bytes(&bytes, SNAP).unwrap(),
        t: c.t,
    };
    for branch in [&mut c, &mut restored] {
        branch.stop_at(u + 9 * PERIOD);
        assert_eq!(branch.capture(), bits(19, 25));
        assert!(branch.s.da_locked());
    }
    assert_eq!(c.s.inspect(), restored.s.inspect());
    assert_eq!(c.s.wosc(), restored.s.wosc());
    let mut disabled = Core::fresh();
    disabled.program(0x14, 1);
    let bytes = disabled.s.snapshot_bytes(SNAP).unwrap();
    let restored = Simulator::from_snapshot_bytes(&bytes, SNAP).unwrap();
    assert!(restored.channel_disabled());
    assert_eq!(disabled.s.inspect(), restored.inspect());
}

#[test]
fn da_only_profile_accepts_lockout_without_unrelated_mr8_features() {
    // L12594 / Table20 note3: DA lockout has no prerequisite DCM, ECS,
    // ARFM or WDQS-alignment capability. Keep the successful assertion.
    let mut cfg = config(true);
    cfg.duty_cycle = None;
    let mut c = Core::new(cfg, 0);
    c.mrs(1);
    assert!(c.s.da_locked());
}

#[test]
fn disabled_channel_reenables_in_either_reset_falling_order() {
    // §13.5.16 L15584 requires both LOW, not simultaneous falling edges.
    // Keep CK static: the all-Hi-Z Figure7 initialization is outside scope.
    for first in ["RESET_n", "WRST_n"] {
        let mut p = Physical::new(0);
        p.load(0x14);
        p.shift(&[Logic::One]);
        p.cycle(false, None, false, true);
        p.at(p.t + NS, vec![d(first, Logic::Zero)]);
        p.at(p.t + NS, vec![]);
        assert!(p.s.inspect_core().test_port.disabled, "only {first} LOW");
        let second = if first == "RESET_n" {
            "WRST_n"
        } else {
            "RESET_n"
        };
        p.at(p.t + NS, vec![d(second, Logic::Zero)]);
        p.at(p.t + NS, vec![]);
        assert!(
            !p.s.inspect_core().test_port.disabled,
            "{first} then {second}"
        );
    }
    // Clock evidence is not a mission command. §4.3/Table7 still needs it
    // during reset; ignoring functional input must not block this evidence.
    let mut c = Core::fresh();
    c.program(0x14, 1);
    c.send(
        c.t + NS,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: false },
        },
    );
    for action in [InitAction::ClockUnstable, InitAction::ClockStatic] {
        c.send(c.t + NS, Command::Initialize { action });
        assert!(c.s.channel_disabled());
    }
}

#[test]
fn disable_hiz_record_uses_update_edge_and_wrst_keeps_wso_low() {
    // §13.5.16 L15580/L15596; Table134 note19 gives a maximum tCHDIS,
    // without a value. SPEC chooses immediate UpdateWR protocol time U.
    // Check the actual output record, not the later hold-confirmation time.
    let mut p = Physical::new(0);
    p.load(0x14);
    p.shift(&[Logic::One]);
    p.s.drain_read_pins();
    let u = p.cycle(false, None, false, true) + 10 * NS;
    let log = p.s.drain_read_pins();
    for pc in [0, 1] {
        let sample = log
            .iter()
            .find(|(n, s)| *n == pc && s.at == SimTime(u))
            .unwrap_or_else(|| panic!("missing pc{pc} Hi-Z event at UpdateWR {u}"));
        for pin in [
            "DQ0", "DQ31", "DBI0", "ECC0", "RD0", "RD1", "RDQS_t", "RDQS_c", "DERR",
        ] {
            assert_eq!(
                sample.1.pins[pin]
                    .drivers
                    .get(&Driver::Device)
                    .copied()
                    .unwrap_or(Logic::Z),
                Logic::Z,
                "pc{pc}/{pin}"
            );
        }
    }
    p.at(p.t + NS, vec![d("WRST_n", Logic::Zero)]);
    for delta in [1, NS, 100 * NS] {
        p.at(p.t + delta, vec![]);
        assert!(p.s.inspect_core().test_port.disabled);
        assert_eq!(p.s.wso(), Some(Logic::Zero));
    }
}

#[test]
fn disabled_decode_and_wdr_ignore_unconfigured_extest_and_channel_id() {
    // §13.5.16 L15580: no response even to these instructions. A disabled
    // channel therefore cannot require their optional timing capabilities.
    let mut cfg = config(false);
    cfg.extest = None;
    cfg.channel_id = None;
    let mut base = Core::new(cfg, 0);
    base.program(0x14, 1);
    for code in [1, 2, 0x0b, 0x1f01, 0x1f02, 0x1f0b] {
        let mut c = base.fork();
        let before = c.s.inspect();
        c.load(code);
        c.port(rise(false, true, None));
        c.shift(&[Logic::One, Logic::X, Logic::Zero]);
        c.port(update(false));
        assert!(c.s.channel_disabled());
        assert_eq!(
            c.s.test_port().boundary_bits(),
            before.test_port.boundary_bits()
        );
        assert_eq!(
            c.s.test_port().channel_id_output,
            before.test_port.channel_id_output
        );
        assert_eq!(
            c.s.test_port().reset_required,
            before.test_port.reset_required
        );
        assert_eq!(c.s.inspect().banks, before.banks);
    }
}

#[test]
fn da_lock_bit_readback_is_sticky_and_wrapper_cannot_modify_it() {
    // §13.1.1 L12594 and Table20 note3 L1549: OP0 cannot be cleared
    // without power removal; MODE_REGISTER_DUMP_SET cannot set or clear it.
    // Table122: MR8 OP0 is WDR bit64. Literal host image follows Tables
    // 11–27, with synthetic WL4/RL6/WR10/RAS20/RTP4 and MR6=12h.
    let mut cfg: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    cfg.direct_access = config(true).direct_access;
    // This fixture's parameters are explicitly synthetic, including any
    // source-tagged baseline fields inherited from the reusable profile.
    let mut json = serde_json::to_value(cfg).unwrap();
    fn synthetic(v: &mut serde_json::Value) {
        match v {
            serde_json::Value::Object(m) => {
                if let Some(e) = m.get_mut("evidence") {
                    e["kind"] = serde_json::json!("Synthetic");
                }
                for x in m.values_mut() {
                    synthetic(x);
                }
            }
            serde_json::Value::Array(a) => {
                for x in a {
                    synthetic(x);
                }
            }
            _ => {}
        }
    }
    synthetic(&mut json);
    let cfg: Config = serde_json::from_value(json).unwrap();
    for locked in [false, true] {
        let mut c = Core::new(cfg.clone(), 0);
        if locked {
            c.mrs(1);
            c.mrs(0);
            assert_eq!(c.s.mode_register(8).unwrap().unwrap() & 1, 1);
        }
        c.load(0x10);
        let mr8 = u8::from(!locked); // Try both prohibited directions.
        let image = [4, 4, 6, 10, 20, 4, 0x12, 0, mr8, 0, 0, 0, 0, 0, 0x40, 0x40];
        c.shift(
            &image
                .into_iter()
                .flat_map(|v| bits(u64::from(v), 8))
                .collect::<Vec<_>>(),
        );
        c.port(update(false));
        c.wait(c.t + 20 * NS);
        assert_eq!(c.s.da_locked(), locked);
        assert_eq!(c.s.mode_register(8).unwrap().unwrap() & 1, u8::from(locked));
        c.port(rise(false, true, None));
        let dump = c.shift(&[Logic::Zero; 128]);
        assert_eq!(dump[64], bit(locked));
    }
}

#[test]
fn reset_n_keeps_da_lockout_bit_readback_one() {
    // §13.1.1 L12594 / Table20 note3 L1549: only power removal clears
    // OP0. Minimal trace: channel a MRS MR8=1, then external RESET_n.
    // Other MR8 bits can become unknown; assert only the public OP0 view.
    for wrst_low in [true, false] {
        let mut c = Core::new(config(true), 0);
        c.mrs(1);
        assert_eq!(c.s.known_mode_bit(8, 0), Some(true));
        c.send(
            c.t + NS,
            Command::Initialize {
                action: InitAction::FunctionalReset { wrst_low },
            },
        );
        assert!(c.s.da_locked());
        assert_eq!(c.s.known_mode_bit(8, 0), Some(true));
    }
}

#[test]
fn wosc_powerup_defaults_and_device_configuration_agreement() {
    // §6.10.1 L6887/L6897 and Table128: VALID defaults0, no initial
    // count is specified. The oscillator is device-global, not per channel.
    // SPEC rejects inconsistent declarations in both stack constructors.
    for period_known in [false, true] {
        let mut cfg = config(false);
        if !period_known {
            cfg.wosc.as_mut().unwrap().period = None;
        }
        let mut c = Core::new(cfg, 0);
        let actual = c.capture();
        assert_eq!(actual[0], Logic::Zero);
        assert_eq!(&actual[1..], &[Logic::X; 24]);
    }
    let a = config(true);
    for difference in 0..4 {
        let mut b = a.clone();
        match difference {
            0 => {}
            1 => b.wosc.as_mut().unwrap().period.as_mut().unwrap().value += 1,
            2 => b.wosc.as_mut().unwrap().period = None,
            _ => b.wosc = None,
        }
        let normal = Stack::new(BTreeMap::from([(0, a.clone()), (1, b.clone())]));
        let pins = |cfg: Config, channel| {
            ActPinSession::with_columns(
                cfg.validate().unwrap(),
                SimDuration(10_000),
                SimDuration(10_000),
                "synthetic shared WOSC".into(),
            )
            .unwrap()
            .on_channel(channel)
        };
        let physical = PinStack::new(BTreeMap::from([(0, pins(a.clone(), 0)), (1, pins(b, 1))]));
        assert_eq!(normal.is_ok(), difference == 0, "Stack case {difference}");
        assert_eq!(
            physical.is_ok(),
            difference == 0,
            "PinStack case {difference}"
        );
    }
}

#[test]
fn da0_settles_earlier_pending_lock_mrs_before_selection() {
    // §13.1.1 L12594 + Table31: the earlier sampled MRS locks DA.
    // SPEC's physical hold delays confirmation, not command chronology.
    // Compare a single late DA0 submission with explicit empty advancement.
    let hold = 100_000;
    let s = ActPinSession::with_columns(
        {
            let mut c = config(true);
            let ca = c.ca_input.as_mut().unwrap();
            ca.setup.value = 10_000;
            ca.hold.value = hold;
            ca.pulse_width.value = ca.setup.value + ca.hold.value;
            c
        }
        .validate()
        .unwrap(),
        SimDuration(10_000),
        SimDuration(hold),
        "synthetic DA pending MRS".into(),
    )
    .unwrap();
    let mut stack = PinStack::new(BTreeMap::from([(0, s)])).unwrap();
    let mut shared = initial_shared();
    shared.retain(|d| d.pin != "RESET_n");
    shared.extend([d("RESET_n", Logic::One), d("DA0", Logic::Zero)]);
    stack
        .advance(PinStackStep {
            at: SimTime(0),
            shared,
            channels: BTreeMap::from([(0, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)])]),
            ..Default::default()
        })
        .unwrap();
    for half in 0..2 {
        let at = NS + half * NS / 2;
        // Table31 handwritten MR8 OP0=1, matching pin_mrs above.
        let col = if half == 0 {
            [false; 8]
        } else {
            [false, false, true, true, false, false, false, false]
        };
        let drives = (0..10)
            .map(|i| d(format!("R{i}"), Logic::One))
            .chain(
                col.into_iter()
                    .enumerate()
                    .map(|(i, v)| d(format!("C{i}"), bit(v))),
            )
            .collect();
        stack
            .advance(PinStackStep {
                at: SimTime(at - 20_000),
                channels: BTreeMap::from([(0, drives)]),
                ..Default::default()
            })
            .unwrap();
        stack
            .advance(PinStackStep {
                at: SimTime(at),
                channels: BTreeMap::from([(
                    0,
                    vec![d("CK_t", bit(half == 0)), d("CK_c", bit(half != 0))],
                )]),
                ..Default::default()
            })
            .unwrap();
    }
    let sampled = 3 * NS / 2;
    assert_eq!(
        stack.channel(0).unwrap().mode_register(8).unwrap().unwrap() & 1,
        0
    );
    let bytes = stack.snapshot_bytes(SNAP).unwrap();
    let mut explicit = PinStack::from_snapshot_bytes(&bytes, SNAP).unwrap();
    explicit
        .advance(PinStackStep {
            at: SimTime(sampled + hold),
            ..Default::default()
        })
        .unwrap();
    assert_eq!(
        explicit
            .channel(0)
            .unwrap()
            .mode_register(8)
            .unwrap()
            .unwrap()
            & 1,
        1
    );
    for branch in [&mut stack, &mut explicit] {
        branch
            .advance(PinStackStep {
                at: SimTime(sampled + hold + 1),
                shared: vec![d("DA0", Logic::One)],
                ..Default::default()
            })
            .unwrap();
        assert_eq!(
            branch
                .channel(0)
                .unwrap()
                .mode_register(8)
                .unwrap()
                .unwrap()
                & 1,
            1
        );
    }
    assert_eq!(
        stack.channel(0).unwrap().inspect_core(),
        explicit.channel(0).unwrap().inspect_core()
    );
}

// 补充用例（代表性变异 wso-not-low）：
// §13.5.16 L15580 要求禁用通道的 WSO 静态 LOW；这里检查物理 WSO 输出
// 事件流本身，而不只是会话的 wso() 查询值。
#[test]
fn disabled_channel_wso_output_stream_is_low() {
    let mut p = Physical::new(0);
    p.load(0x14);
    p.shift(&[Logic::One]);
    p.cycle(false, None, false, true);
    p.s.drain_wso();
    for code in [1, 0x0b, 0] {
        p.load(code);
        p.shift(&[Logic::One, Logic::Zero]);
    }
    p.cycle(false, None, false, false);
    let outputs = p.s.drain_wso();
    assert!(!outputs.is_empty());
    assert!(
        outputs.iter().all(|o| o.value == Logic::Zero),
        "{outputs:?}"
    );
}

/// Power-up and reset release with CK_t/CK_c High-Z throughout (Figure 7).
fn floating_physical() -> Physical {
    let mut p = Physical {
        s: session(0),
        r: OPEN + 110 * NS,
        t: 0,
    };
    let mut ds = initial_shared();
    ds.extend([d("CK_t", Logic::Z), d("CK_c", Logic::Z)]);
    p.s.advance_with_power(SimTime(0), &ds, &[], &[], true)
        .unwrap();
    p.at(RELEASE, vec![d("RESET_n", Logic::One)]);
    p.at(OPEN + 100 * NS, vec![d("WRST_n", Logic::One)]);
    for _ in 0..3 {
        p.cycle(false, None, false, false);
    }
    p
}
#[test]
fn figure7_floating_ck_initialization_completes_channel_disable() {
    // Figure 7 note 1 (REF:995-997): CK may be High-Z throughout the
    // initialization sequence with channel disable; the disable itself
    // comes after RESET_n release and tINIT3 (section 13.5.16).
    let mut p = floating_physical();
    p.load(0x14);
    p.shift(&[Logic::One]);
    p.cycle(false, None, false, true);
    p.cycle(false, None, false, false);
    assert!(p.s.inspect_core().test_port.disabled);
    assert!(!p.s.stopped());
}
#[test]
fn figure7_floating_release_cannot_start_the_mission_path() {
    // The same floating release without a disable is not a tINIT2 release:
    // the first PDE/CNOP of the normal sequence is refused.
    let mut p = floating_physical();
    p.at(
        p.t + NS,
        vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)],
    );
    let pde = [
        d("R0", Logic::Zero),
        d("R1", Logic::One),
        d("R2", Logic::Zero),
        d("R3", Logic::One),
        d("C0", Logic::One),
        d("C1", Logic::One),
        d("C2", Logic::One),
    ];
    let at = p.t + NS;
    let error = p
        .try_at(at, pde.to_vec())
        .and_then(|()| p.try_at(at + 10 * NS, vec![]))
        .unwrap_err();
    assert!(error.contains("Figure 7"), "{error}");
    // A static-CK release (the shared helper) accepts the same PDE drive.
    let mut ok = Physical::new(0);
    ok.at(ok.t + NS, pde.to_vec());
    // Normalized core: floating evidence releases reset without tINIT2 but
    // blocks PDE/CNOP and CK start; a new reset with static CK clears it.
    let mut c = Core {
        s: Simulator::with_channel(config(false).validate().unwrap(), 0),
        t: 0,
    };
    for (at, action) in [
        (
            0,
            InitAction::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
        ),
        (10 * NS, InitAction::ClockFloating),
        (RELEASE, InitAction::ReleaseReset),
    ] {
        c.send(at, Command::Initialize { action });
    }
    for action in [InitAction::DrivePdeCnop, InitAction::StartClock] {
        c.fork().reject(
            OPEN,
            Command::Initialize { action },
            DecisionStatus::NeedsAction,
            "Figure 7",
        );
    }
    c.send(
        OPEN,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: false },
        },
    );
    c.send(
        OPEN + NS,
        Command::Initialize {
            action: InitAction::ClockStatic,
        },
    );
    c.send(
        OPEN + 2_000 * NS,
        Command::Initialize {
            action: InitAction::ReleaseReset,
        },
    );
    c.send(
        OPEN + 2_001 * NS,
        Command::Initialize {
            action: InitAction::DrivePdeCnop,
        },
    );
}

fn session_with(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic aperture".into(),
    )
    .unwrap()
    .on_channel(0)
}
fn device_level(log: &[(u8, ReadPinSnapshot)], pc: u8, pin: &str, at: u64) -> Logic {
    log.iter()
        .rev()
        .find(|(n, s)| *n == pc && s.at.0 <= at)
        .unwrap_or_else(|| panic!("no pc{pc} sample by {at}"))
        .1
        .pins[pin]
        .drivers
        .get(&Driver::Device)
        .copied()
        .unwrap_or(Logic::Z)
}
#[test]
fn tchdis_keeps_buffers_on_until_the_declared_maximum() {
    // §13.5.16 REF:15596 and Table 134 notes 19/20: the buffers are off at
    // the latest tCHDIS after the UpdateWR; the realization uses the
    // declared maximum, and that deadline needs no further host input.
    let chdis = 50 * NS;
    let mut c = config(false);
    c.channel_disable.as_mut().unwrap().buffer_disable = Some(Parameter {
        value: chdis,
        unit: Unit::Fs,
        evidence: c
            .channel_disable
            .as_ref()
            .unwrap()
            .all_channels
            .clone()
            .unwrap(),
    });
    let mut p = Physical::with_session(session_with(c));
    p.load(0x14);
    p.shift(&[Logic::One]);
    p.s.drain_read_pins();
    let u = p.cycle(false, None, false, true) + 10 * NS;
    let wake = p.s.next_completion().expect("tCHDIS must wake");
    assert_eq!(wake, SimTime(u + chdis + 10_000));
    p.at(wake.0, vec![]);
    let log = p.s.drain_read_pins();
    for pc in [0, 1] {
        // The destructive CHANNEL_DISABLE load left the interface
        // undefined (X), but still driven until tCHDIS.
        for pin in ["RDQS_t", "RDQS_c", "DERR"] {
            assert_ne!(
                device_level(&log, pc, pin, u + chdis - 1),
                Logic::Z,
                "pc{pc}/{pin}"
            );
        }
        for pin in ["RDQS_t", "RDQS_c", "DERR", "DQ0"] {
            assert_eq!(
                device_level(&log, pc, pin, u + chdis),
                Logic::Z,
                "pc{pc}/{pin}"
            );
        }
    }
    // Before tCHDIS the receivers still see the host; after, only the
    // common pins reach the channel. WSO is LOW from the UpdateWR on.
    assert_eq!(p.s.wso(), Some(Logic::Zero));
}
#[test]
fn tchdis_snapshot_inside_the_window_turns_the_buffers_off_on_time() {
    let chdis = 50 * NS;
    let mut c = config(false);
    c.channel_disable.as_mut().unwrap().buffer_disable = Some(Parameter {
        value: chdis,
        unit: Unit::Fs,
        evidence: c
            .channel_disable
            .as_ref()
            .unwrap()
            .all_channels
            .clone()
            .unwrap(),
    });
    let mut p = Physical::with_session(session_with(c));
    p.load(0x14);
    p.shift(&[Logic::One]);
    let u = p.cycle(false, None, false, true) + 10 * NS;
    p.at(u + NS, vec![]);
    p.s.drain_read_pins();
    let mut restored = Physical {
        s: ActPinSession::from_snapshot_bytes(&p.s.snapshot_bytes("tchdis").unwrap(), "tchdis")
            .unwrap(),
        r: p.r,
        t: p.t,
    };
    for q in [&mut p, &mut restored] {
        // A host drive inside the window still reaches live receivers.
        q.at(u + 2 * NS, vec![d("R1", Logic::One)]);
        let wake = q.s.next_completion().expect("pending tCHDIS");
        assert_eq!(wake, SimTime(u + chdis + 10_000));
        q.at(wake.0, vec![]);
        let log = q.s.drain_read_pins();
        assert_ne!(device_level(&log, 0, "RDQS_c", u + chdis - 1), Logic::Z);
        assert_eq!(device_level(&log, 0, "RDQS_c", u + chdis), Logic::Z);
    }
    assert_eq!(p.s.inspect_core(), restored.s.inspect_core());
}
#[test]
fn reenable_before_tchdis_cancels_the_pending_buffer_off() {
    // Both resets LOW re-enable the channel (REF:15584); a buffer-off
    // deadline still pending from the disable must not fire afterwards.
    let chdis = 2_000 * NS;
    let mut c = config(false);
    c.channel_disable.as_mut().unwrap().buffer_disable = Some(Parameter {
        value: chdis,
        unit: Unit::Fs,
        evidence: c
            .channel_disable
            .as_ref()
            .unwrap()
            .all_channels
            .clone()
            .unwrap(),
    });
    let mut p = Physical::with_session(session_with(c));
    p.load(0x14);
    p.shift(&[Logic::One]);
    let u = p.cycle(false, None, false, true) + 10 * NS;
    p.cycle(false, None, false, false);
    p.at(
        p.t + NS,
        vec![d("RESET_n", Logic::Zero), d("WRST_n", Logic::Zero)],
    );
    p.at(p.t + NS, vec![]);
    assert!(!p.s.inspect_core().test_port.disabled);
    p.s.drain_read_pins();
    p.at(u + chdis + NS, vec![]);
    let log = p.s.drain_read_pins();
    assert!(
        log.iter().all(|(_, s)| s.pins["RDQS_t"]
            .drivers
            .get(&Driver::Device)
            .is_some_and(|l| *l != Logic::Z)),
        "a cancelled tCHDIS tri-stated the re-enabled channel"
    );
}
#[test]
fn reenabled_receivers_see_the_level_held_during_disable() {
    // REF:15584: re-enabled by both resets LOW, then the stable-power
    // initialization. The host made CK static while the buffers were off
    // (Figure 7 lets it float before); the re-enabled receivers take that
    // held level, so the reset release is a tINIT2 static-CK release and
    // the normal PDE/CNOP follows.
    let mut p = floating_physical();
    p.load(0x14);
    p.shift(&[Logic::One]);
    p.cycle(false, None, false, true);
    p.cycle(false, None, false, false);
    assert!(p.s.inspect_core().test_port.disabled);
    // Dropped by the off buffers, but held by the host.
    p.at(
        p.t + NS,
        vec![d("CK_t", Logic::One), d("CK_c", Logic::Zero)],
    );
    p.at(
        p.t + NS,
        vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)],
    );
    p.at(
        p.t + NS,
        vec![d("RESET_n", Logic::Zero), d("WRST_n", Logic::Zero)],
    );
    p.at(p.t + NS, vec![]);
    assert!(!p.s.inspect_core().test_port.disabled);
    let release = p.t + 2_000 * NS;
    p.at(release, vec![d("RESET_n", Logic::One)]);
    let pde = vec![
        d("R0", Logic::Zero),
        d("R1", Logic::One),
        d("R2", Logic::Zero),
        d("R3", Logic::One),
        d("C0", Logic::One),
        d("C1", Logic::One),
        d("C2", Logic::One),
    ];
    p.at(release + NS, pde);
    p.at(release + 10 * NS, vec![]);
    assert!(!p.s.stopped());
}

fn da_stack() -> PinStack {
    let mut stack = PinStack::new(BTreeMap::from([(0, ready_session(0))])).unwrap();
    stack
        .advance(PinStackStep {
            at: SimTime(0),
            shared: {
                let mut ds = initial_shared();
                ds.retain(|d| d.pin != "RESET_n");
                ds.push(d("RESET_n", Logic::One));
                ds.push(d("DA0", Logic::Zero));
                ds
            },
            channels: BTreeMap::from([(0, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)])]),
            ..Default::default()
        })
        .unwrap();
    stack
}
fn shared_at(stack: &mut PinStack, at: u64, shared: Vec<PinDrive>) -> Result<(), String> {
    stack.advance(PinStackStep {
        at: SimTime(at),
        shared,
        ..Default::default()
    })
}
#[test]
fn da_session_ignores_the_wrapper_and_locks_normal_operation_until_reset() {
    // §13.1 REF:12552-12556: DA0 HIGH enables DA[39:1] and disables the
    // IEEE1500 port; CATTRIP/TEMP stay driven but are not valid; DA0 LOW
    // (or floating: pull-down) disables it, and normal operation resumes
    // only after the stable-power initialization (RESET_n LOW after exit).
    let mut stack = da_stack();
    shared_at(&mut stack, NS, vec![d("DA0", Logic::One)]).unwrap();
    assert!(stack.da_selected());
    let port = stack.channel(0).unwrap().inspect_core().test_port;
    // A valid level, but which one the standard leaves open: not certified.
    assert_eq!(stack.wso(0), Logic::X);
    assert_eq!(
        stack.wso(3),
        Logic::Zero,
        "an unavailable channel stays LOW"
    );
    assert_eq!(stack.temp(), [Logic::X, Logic::X]);
    assert_eq!(stack.cattrip(), Logic::X);
    // WSP activity is Don't Care: no sampling, no violation, no effect.
    for (i, level) in [Logic::One, Logic::X, Logic::Zero].into_iter().enumerate() {
        let at = 2 * NS + i as u64 * 300_000;
        shared_at(
            &mut stack,
            at,
            vec![d("WRCK", level), d("SelectWIR", level), d("WRST_n", level)],
        )
        .unwrap();
    }
    // WRST_n HIGH is held but not seen: the wrapper stays in reset.
    shared_at(&mut stack, 2 * NS + 900_000, vec![d("WRST_n", Logic::One)]).unwrap();
    assert_eq!(stack.channel(0).unwrap().inspect_core().test_port, port);
    assert!(port.reset_asserted);
    // DA[39:1]: floating is fine, a level starts a vendor operation.
    shared_at(&mut stack, 3 * NS, vec![d("DA5", Logic::Z)]).unwrap();
    let mut vendor = stack.clone();
    let err = shared_at(&mut vendor, 4 * NS, vec![d("DA39", Logic::One)]).unwrap_err();
    assert!(err.contains("unsupported") && err.contains("DA39"), "{err}");
    // Leaving (DA0 floating: pull-down) locks normal operation: an MRS is
    // refused until RESET_n LOW.
    let mut mrs = stack.clone();
    // (The restored WRST_n HIGH is a deassertion: tWRSTL from time 0.)
    shared_at(&mut mrs, 200 * NS, vec![d("DA0", Logic::Z)]).unwrap();
    assert!(!mrs.da_selected());
    let err = try_pin_mrs(&mut mrs, 0, 210 * NS, true).unwrap_err();
    assert!(
        err.contains("DA test port requires external RESET_n"),
        "{err}"
    );
    // A RESET_n LOW inside the session does not satisfy the exit
    // obligation: the exit sets the lock again.
    shared_at(&mut stack, 4 * NS, vec![d("RESET_n", Logic::Zero)]).unwrap();
    let exit = 4 * NS + 2_000 * NS;
    shared_at(&mut stack, exit - NS, vec![d("RESET_n", Logic::One)]).unwrap();
    shared_at(&mut stack, exit, vec![d("DA0", Logic::Zero)]).unwrap();
    assert!(!stack.da_selected());
    let lock = stack.da_lock().expect("DA exit lock").clone();
    assert_eq!(lock.at, SimTime(exit));
    assert!(stack.facts().iter().any(|f| f.at == SimTime(exit)
        && matches!(f.event, StackFactEvent::DirectAccess { selected: false })));
    // The wrapper receivers return at the held WRST_n HIGH.
    // DA[39:1] are ignored again while DA0 is LOW.
    shared_at(&mut stack, exit + NS, vec![d("DA39", Logic::One)]).unwrap();
    assert!(
        !stack
            .channel(0)
            .unwrap()
            .inspect_core()
            .test_port
            .reset_asserted
    );
    assert_eq!(stack.da_lock(), Some(&lock));
    shared_at(&mut stack, exit + 2 * NS, vec![d("RESET_n", Logic::Zero)]).unwrap();
    assert!(stack.da_lock().is_none());
}
#[test]
fn da_enable_needs_stable_power_and_tinit1() {
    // §13.1 REF:12554: after tINIT0 and at least tINIT1; RESET_n level is
    // irrelevant (held LOW here).
    let tinit1 = 200_000 * NS;
    for (at, ok) in [(tinit1 - 1, false), (tinit1, true)] {
        let mut stack = PinStack::new(BTreeMap::from([(0, session(0))])).unwrap();
        let mut ds = initial_shared();
        ds.push(d("DA0", Logic::Zero));
        stack
            .advance(PinStackStep {
                at: SimTime(0),
                shared: ds,
                channels: BTreeMap::from([(
                    0,
                    vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)],
                )]),
                power_stable: true,
                ..Default::default()
            })
            .unwrap();
        let result = shared_at(&mut stack, at, vec![d("DA0", Logic::One)]);
        assert_eq!(result.is_ok(), ok, "{at}: {result:?}");
        if !ok {
            assert!(result.unwrap_err().contains("tINIT1"));
        }
    }
    let mut stack = PinStack::new(BTreeMap::from([(0, session(0))])).unwrap();
    let err = shared_at(&mut stack, NS, vec![d("DA0", Logic::One)]).unwrap_err();
    assert!(err.contains("stable power"), "{err}");
}
#[test]
fn pin_stack_power_off_clears_lockout_da_session_and_pending_work() {
    // §13.1.1 REF:12594: the MR8 OP0 lockout survives every reset, only
    // power removal clears it. A DA session and its lock, and every event
    // pending in the old sessions, end with the supplies. The host's held
    // levels (RESET_n HIGH here) stay driven into the unpowered channel.
    let tinit1 = 200_000 * NS;
    let mut s = da_stack();
    pin_mrs(&mut s, 0, NS, true);
    // Inside the running CK (the MRS clock stops being checked once the
    // supplies are gone).
    shared_at(&mut s, 5 * NS / 2 + 20_000, vec![d("DA0", Logic::One)]).unwrap();
    assert!(!s.da_selected(), "locked out");
    let off = 5 * NS / 2 + 50_000;
    s.advance(PinStackStep {
        at: SimTime(off),
        power_off: true,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(
        s.channel(0).unwrap().inspect_core().initialization,
        hbm3_model::lifecycle::InitState::Unpowered
    );
    assert!(s.facts().iter().any(
        |f| f.at == SimTime(off) && matches!(f.event, StackFactEvent::Power { stable: false })
    ));
    let restored = PinStack::from_snapshot_bytes(&s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
    let mut branches = [s, restored];
    let on = off + NS;
    for b in &mut branches {
        b.advance(PinStackStep {
            at: SimTime(on),
            shared: vec![d("RESET_n", Logic::Zero), d("WRST_n", Logic::Zero)],
            channels: BTreeMap::from([(0, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)])]),
            power_stable: true,
            ..Default::default()
        })
        .unwrap();
        let mut early = b.clone();
        let err = shared_at(&mut early, on + tinit1 - 1, vec![d("DA0", Logic::One)]).unwrap_err();
        assert!(err.contains("tINIT1"), "{err}");
        shared_at(b, on + tinit1, vec![d("DA0", Logic::One)]).unwrap();
        assert!(b.da_selected(), "the lockout ended with the power");
    }
    let [a, b] = branches;
    assert_eq!(
        a.channel(0).unwrap().inspect_core(),
        b.channel(0).unwrap().inspect_core()
    );
    // The host held CK static through the power cycle without re-driving
    // it: the released reset is a static-CK (tINIT2) release, so the
    // initial PDE/CNOP is accepted (a floating CK would be Figure 7).
    let mut s = da_stack();
    s.advance(PinStackStep {
        at: SimTime(NS),
        power_off: true,
        ..Default::default()
    })
    .unwrap();
    s.advance(PinStackStep {
        at: SimTime(2 * NS),
        shared: vec![d("RESET_n", Logic::Zero), d("WRST_n", Logic::Zero)],
        power_stable: true,
        ..Default::default()
    })
    .unwrap();
    let release = 2 * NS + tinit1;
    shared_at(&mut s, release, vec![d("RESET_n", Logic::One)]).unwrap();
    let pde = (0..4)
        .map(|i| d(format!("R{i}"), bit(i % 2 == 1)))
        .chain((0..3).map(|i| d(format!("C{i}"), Logic::One)))
        .collect();
    s.advance(PinStackStep {
        at: SimTime(release + NS),
        channels: BTreeMap::from([(0, pde)]),
        ..Default::default()
    })
    .unwrap();
    shared_at(&mut s, release + 10 * NS, vec![]).unwrap();
    // A DA session ends with the power as well, with its lock.
    let mut s = da_stack();
    shared_at(&mut s, NS, vec![d("DA0", Logic::One)]).unwrap();
    assert!(s.da_selected());
    s.advance(PinStackStep {
        at: SimTime(2 * NS),
        power_off: true,
        ..Default::default()
    })
    .unwrap();
    assert!(!s.da_selected());
    assert!(s.da_lock().is_none());
    // A power-off step carries only common-pin levels.
    let mut s = da_stack();
    let err = s
        .advance(PinStackStep {
            at: SimTime(NS),
            power_off: true,
            channels: BTreeMap::from([(0, vec![d("CK_t", Logic::Z)])]),
            ..Default::default()
        })
        .unwrap_err();
    assert!(err.contains("power-off"), "{err}");
}
