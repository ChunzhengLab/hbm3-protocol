//!/#9/#13 的独立回归。
//! Oracle: ref/hbm3/JESD238B.01-HBM3.md §6.3.2.4、§6.4.1/Figures
//! 58–60 note 2、§4.1/§4.3/Table 7/Figure 5、§6.6.2；docs/architecture.md and docs/profiles-and-adaptation.md。
//! PRE/REF/RFM 的 access 分类是裁决指定的项目策略，不声称原文逐项列举。
//! 所有 profile/改写参数均 synthetic；只执行并观察，不调用 evaluate/checker/计划作答。
use Logic::{One, X, Zero};
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup, Timing, Unit},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::PortEvent,
    lifecycle::InitAction,
    memory::Beat,
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    stack::{Stack, StackBatch, StackEvent, StackInput},
    thermal::{ThermalEvidence, ThermalOutput, ThermalPin},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const CK: u64 = 1_000_000;
const US: u64 = 1_000 * CK;
// Table 7 原文数值，独立于模型内常量。
const INIT6: u64 = 100 * CK;
const INIT3: u64 = 4_000 * US;
const B: BankKey = BankKey {
    pc: 0,
    sid: 0,
    bank: 0,
};

fn batch(at: u64, id: &str, command: Command) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
fn queue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(batch(at, id, command)).unwrap();
}
/// Enqueues `command` at `at` fs and runs the simulator (`issue` elsewhere only enqueues).
fn issue_and_run(s: &mut Simulator, at: u64, command: Command) {
    queue(s, at, &format!("input-{at}"), command);
    s.run_until(SimTime(at)).unwrap();
}
fn write_beats(s: &mut Simulator, id: &str, first: u64) {
    for index in 0..8 {
        s.enqueue_batch(InputBatch {
            at: SimTime(first + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
                index,
                beat: Beat {
                    value: 0x1234 + u32::from(index),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    }
}
fn ap_config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap()
}
fn column_setup(c: Config, write: bool, ap: bool) -> Simulator {
    // Synthetic WL=4, RL=6, BL8: WRITE at 100 CK, E=100+4+2=106 CK.
    assert_eq!(c.write_latency.value, 4);
    let mut s = Simulator::new(c.validate().unwrap());
    queue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate { bank: B, row: 7 },
    );
    let command = match (write, ap) {
        (true, false) => Command::Write { bank: B, column: 0 },
        (true, true) => Command::WriteAuto { bank: B, column: 0 },
        (false, false) => Command::Read { bank: B, column: 0 },
        (false, true) => Command::ReadAuto { bank: B, column: 0 },
    };
    queue(&mut s, 100 * CK, "column", command);
    if write {
        write_beats(&mut s, "column", 104 * CK);
    }
    s
}
fn explicit_pre_cases(c: Config, write: bool, anchor: u64, cases: &[(u64, bool)]) {
    for all in [false, true] {
        for &(offset, accepted) in cases {
            let mut s = column_setup(c.clone(), write, false);
            let at = anchor + offset;
            // Complete the producer first, so a failed setup cannot masquerade as PRE rejection.
            s.run_until(SimTime(109 * CK)).unwrap();
            queue(
                &mut s,
                at,
                "pre",
                if all {
                    Command::PrechargeAll { pc: 0 }
                } else {
                    Command::Precharge { bank: B }
                },
            );
            let result = s.run_until(SimTime(at));
            if accepted {
                result
                    .unwrap_or_else(|e| panic!("write={write}, PREab={all}, offset={offset}: {e}"));
                assert_eq!(
                    s.bank(B),
                    BankState::Precharging {
                        until: at + 10 * CK
                    }
                );
                s.run_until(SimTime(at + 10 * CK)).unwrap();
                assert_eq!(s.bank(B), BankState::Idle);
            } else {
                let error = result.unwrap_err();
                assert!(
                    error.contains("PRE recovery") && error.contains("reference=column:"),
                    "{error}"
                );
                assert_eq!(s.bank(B), BankState::Active { row: 7 });
            }
        }
    }
}

#[test]
fn d7_fractional_write_recovery_uses_first_eligible_pre_edge() {
    let mut c = ap_config();
    c.timings.get_mut(&Timing::Wr).unwrap().value = 20 * CK + CK / 4;
    c.auto_precharge.as_mut().unwrap().wr_cycles = 21;
    // §6.3.2.4: NWR=.5*ceil(40.5)=20.5. Rising PRE still ceil(20.25)=21.
    // Table 93 note 32's old RU+.5 would incorrectly reject the 20.5 case.
    explicit_pre_cases(
        c,
        true,
        106 * CK,
        &[
            (19 * CK + CK / 2, false),
            (20 * CK, false),
            (20 * CK + CK / 2, true),
            (21 * CK, true),
            (21 * CK + CK / 2, true),
        ],
    );
}

#[test]
fn d7_integral_read_recovery_respects_rising_and_falling_pre_edges() {
    let mut c = ap_config();
    let rtp = c.timings.get_mut(&Timing::Rtp).unwrap();
    rtp.unit = Unit::CkCycles;
    rtp.value = 12;
    c.auto_precharge.as_mut().unwrap().rtp_cycles = 12;
    // docs/standards-and-limits.md / docs/standards-and-limits.md: use the sourced, quantized tRTP.
    // §6.3.2.4: READ at 100 CK gives a 112 CK lower bound. The first
    // eligible rising PRE is 112 CK; the first falling PRE is 112.5 CK,
    // half a cycle later. The preceding falling edge at 111.5 CK is illegal.
    // explicit_pre_cases checks both PREpb/PREab and actual bank closure.
    explicit_pre_cases(
        c,
        false,
        100 * CK,
        &[
            (11 * CK, false),
            (11 * CK + CK / 2, false),
            (12 * CK, true),
            (12 * CK + CK / 2, true),
        ],
    );
}

#[test]
fn d7_fs_rtp_is_rejected_as_an_explicit_profile_scope_limit() {
    let mut c = ap_config();
    c.timings.get_mut(&Timing::Rtp).unwrap().value = 12;
    c.auto_precharge.as_mut().unwrap().rtp_cycles = 13;
    c.clone().validate().unwrap();
    // docs/standards-and-limits.md, incorporated by docs/standards-and-limits.md: the profile
    // accepts only a sourced, single quantized tRTP in CkCycles. Vendor mapping
    // from fractional analog tRTP is uncertified; Fs rejection is an explicit
    // scope limit, not a model discrepancy or a PRE timing verdict.
    // Even an integral physical duration in Fs is outside this unit contract.
    for value in [12 * CK, 12 * CK + CK / 4] {
        let mut analog = c.clone();
        let rtp = analog.timings.get_mut(&Timing::Rtp).unwrap();
        rtp.unit = Unit::Fs;
        rtp.value = value;
        let error = analog.validate().unwrap_err();
        assert!(error.contains("incorrect unit for Rtp"), "{error}");
    }
}

#[test]
fn d7_ap_keeps_programmed_wr_rtp_and_rising_edges() {
    for write in [false, true] {
        let mut c = ap_config();
        c.timings.get_mut(&Timing::Wr).unwrap().value = 20 * CK + CK / 4;
        // Deliberately different from analog timing; §6.3.2.3.1 and Tables 14/16.
        c.auto_precharge.as_mut().unwrap().wr_cycles = 24;
        c.auto_precharge.as_mut().unwrap().rtp_cycles = 12;
        let expected = if write { 130 * CK } else { 112 * CK };
        let mut s = column_setup(c, write, true);
        s.run_until(SimTime(expected - CK / 2)).unwrap();
        assert_eq!(s.bank(B), BankState::Active { row: 7 });
        assert!(
            !s.drain_observations()
                .iter()
                .any(|o| o.kind == "AutoPrechargeStarted")
        );
        s.run_until(SimTime(expected)).unwrap();
        assert_eq!(
            s.bank(B),
            BankState::Precharging {
                until: expected + 10 * CK
            }
        );
        let starts: Vec<_> = s
            .drain_observations()
            .into_iter()
            .filter(|o| o.kind == "AutoPrechargeStarted")
            .map(|o| o.at)
            .collect();
        assert_eq!(starts, vec![SimTime(expected)]);
        s.run_until(SimTime(expected + 10 * CK)).unwrap();
        assert_eq!(s.bank(B), BankState::Idle);
    }
}

fn capar_config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    let modes: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    let rfm: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-rfm.json")).unwrap();
    c.mrs = modes.mrs;
    c.mode_register_port = modes.mode_register_port;
    c.auto_precharge = modes.auto_precharge;
    c.device_identity = rfm.device_identity;
    c.rfm = rfm.rfm;
    c.rfm.as_mut().unwrap().self_refresh_reset =
        Some(c.self_refresh.as_ref().unwrap().minimum_stay.clone());
    // No long-run refresh debt is needed to classify an individual access.
    c.refresh_accounting = None;
    c.features
        .extend(["mrs", "mbist", "auto_precharge", "rfm"].map(str::to_owned));
    c.ca_parity.as_mut().unwrap().report_delay.value = 400 * CK;
    c
}
fn port(s: &mut Simulator, at: &mut u64, event: PortEvent) {
    issue_and_run(s, *at, Command::TestPort { event });
    *at += 1;
}
fn prepare_disable_image(s: &mut Simulator) {
    // Tables 108/122: opcode 10h, channel a, 13 WIR bits then 128 WDR bits,
    // LSB first. Explicit independent image: CAPAR=0, WL=5, RL=8 witnesses atomicity.
    let mut at = 0;
    port(
        s,
        &mut at,
        PortEvent::Rising {
            select_wir: true,
            capture: false,
            shift: false,
            input: Zero,
        },
    );
    for bit in 0..13 {
        port(
            s,
            &mut at,
            PortEvent::Rising {
                select_wir: true,
                capture: false,
                shift: true,
                input: if 0x10 & (1 << bit) != 0 { One } else { Zero },
            },
        );
    }
    port(
        s,
        &mut at,
        PortEvent::Falling {
            select_wir: true,
            update: true,
        },
    );
    port(
        s,
        &mut at,
        PortEvent::Rising {
            select_wir: false,
            capture: false,
            shift: false,
            input: Zero,
        },
    );
    let image = [4u8, 5, 8, 10, 20, 4, 0x12, 0, 0, 0, 0, 0, 0, 0, 0x40, 0x40];
    for bit in 0..128 {
        port(
            s,
            &mut at,
            PortEvent::Rising {
                select_wir: false,
                capture: false,
                shift: true,
                input: if image[bit / 8] & (1 << (bit % 8)) != 0 {
                    One
                } else {
                    Zero
                },
            },
        );
    }
}
fn capar_sim() -> Simulator {
    let mut s = Simulator::new(capar_config().validate().unwrap());
    prepare_disable_image(&mut s);
    assert_eq!(s.mode_register(0).unwrap().unwrap() & 0x40, 0x40);
    s
}
fn disable(s: &mut Simulator, at: u64, wrapper: bool) -> Result<(), String> {
    queue(
        s,
        at,
        "disable",
        if wrapper {
            Command::TestPort {
                event: PortEvent::Falling {
                    select_wir: false,
                    update: true,
                },
            }
        } else {
            Command::ModeRegisterSet {
                address: 0,
                value: 4,
            }
        },
    );
    s.run_until(SimTime(at + CK))
}
fn registers(s: &Simulator) -> Vec<Option<u8>> {
    (0..16).map(|a| s.mode_register(a).unwrap()).collect()
}
fn assert_disabled(s: &Simulator, wrapper: bool) {
    assert_eq!(s.mode_register(0).unwrap(), Some(4));
    if wrapper {
        assert_eq!(s.mode_register(1).unwrap(), Some(5));
        assert_eq!(s.mode_register(2).unwrap(), Some(8));
    }
}
fn access_commands() -> Vec<Command> {
    vec![
        Command::Activate { bank: B, row: 7 },
        Command::Read { bank: B, column: 0 },
        Command::Write { bank: B, column: 0 },
        Command::ReadAuto { bank: B, column: 0 },
        Command::WriteAuto { bank: B, column: 0 },
        Command::Precharge { bank: B },
        Command::PrechargeAll { pc: 0 },
        Command::RefreshAll { pc: 0 },
        Command::RefreshBank { bank: B },
        Command::RefreshManagementAll { pc: 0 },
        Command::RefreshManagementBank { bank: B },
    ]
}
fn access_setup(command: &Command) -> Simulator {
    let mut s = capar_sim();
    if matches!(
        command,
        Command::Read { .. }
            | Command::Write { .. }
            | Command::ReadAuto { .. }
            | Command::WriteAuto { .. }
    ) {
        // At disable=1100, this ACT is already older than tPARAC=400.
        queue(
            &mut s,
            500 * CK,
            "old-act",
            Command::Activate { bank: B, row: 7 },
        );
    }
    queue(&mut s, 1000 * CK, "target", command.clone());
    if matches!(command, Command::Write { .. } | Command::WriteAuto { .. }) {
        write_beats(&mut s, "target", 1004 * CK);
    }
    s.run_until(SimTime(1099 * CK)).unwrap();
    assert!(
        s.drain_observations()
            .iter()
            .any(|o| o.kind == "CommandCommitted" && o.id == "target")
    );
    s
}
fn access_rejected(wrapper: bool) {
    for command in access_commands() {
        let mut s = access_setup(&command);
        let before = registers(&s);
        let error = disable(&mut s, 1100 * CK, wrapper).unwrap_err();
        // CA MRS also requires idle banks for ACT/READ/WRITE. Require the specific
        // timing rule AND target reference, so an unrelated state failure cannot pass.
        assert!(
            error.contains("CAPAR") || error.contains("tPARAC"),
            "{command:?}: {error}"
        );
        assert!(s.inspect().diagnostics.iter().flat_map(|d| &d.timing).any(|v|
            v.rule.contains("CAPAR") && v.reference_ids.contains(&"target".to_owned())),
            "wrapper={wrapper}, {command:?}: missing target tPARAC violation: {error}");
        assert_eq!(registers(&s), before, "failed disable must be atomic");
    }
}
#[test]
fn d9_ca_mrs_rejects_each_recent_access() {
    access_rejected(false);
}
#[test]
fn d9_wrapper_update_rejects_each_recent_access() {
    access_rejected(true);
}

#[test]
fn d9_both_disable_entries_accept_at_access_hold_boundary() {
    for wrapper in [false, true] {
        for command in access_commands() {
            let mut s = access_setup(&command);
            let at = if matches!(
                command,
                Command::Activate { .. } | Command::Read { .. } | Command::Write { .. }
            ) && !wrapper
            {
                // CA MRS requires precharged banks (§6.3.3.4); cleanup is itself
                // an access. Thus its exact legal hold boundary is 1100+400.
                queue(
                    &mut s,
                    1100 * CK,
                    "cleanup-pre",
                    Command::Precharge { bank: B },
                );
                1500 * CK
            } else {
                1400 * CK
            };
            disable(&mut s, at, wrapper)
                .unwrap_or_else(|e| panic!("wrapper={wrapper}, {command:?}: {e}"));
            assert_disabled(&s, wrapper);
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum NonAccess {
    Pde,
    Sre,
    Pdx,
    Srx,
    SrHold,
    Mrs,
    Rnop,
    Cnop,
}
fn non_access_setup(case: NonAccess, wrapper: bool, pending_access: bool) -> Simulator {
    let mut s = capar_sim();
    if pending_access {
        // A later excluded command must neither restart nor erase this 400 CK hold.
        queue(
            &mut s,
            900 * CK,
            "pending-pre",
            Command::Precharge { bank: B },
        );
    }
    let command = match case {
        NonAccess::Pde => Command::PowerDownEnter,
        NonAccess::Sre => Command::SelfRefreshEnter,
        NonAccess::Pdx => {
            queue(&mut s, 950 * CK, "enter", Command::PowerDownEnter);
            Command::PowerDownExit
        }
        NonAccess::Srx | NonAccess::SrHold => {
            queue(&mut s, 950 * CK, "enter", Command::SelfRefreshEnter);
            if matches!(case, NonAccess::Srx) {
                Command::SelfRefreshExit
            } else {
                Command::SelfRefreshHold
            }
        }
        NonAccess::Mrs => Command::ModeRegisterSet {
            address: 7,
            value: 0,
        },
        NonAccess::Rnop => Command::RowNop,
        NonAccess::Cnop => Command::ColumnNop,
    };
    queue(&mut s, 1000 * CK, "non-access", command);
    if !wrapper {
        // CA MRS cannot execute inside PD/SR. Exit is also excluded; both the
        // named entry/hold and exit remain inside the same tPARAC window.
        match case {
            NonAccess::Pde => queue(&mut s, 1020 * CK, "exit", Command::PowerDownExit),
            NonAccess::Sre | NonAccess::SrHold => {
                queue(&mut s, 1020 * CK, "exit", Command::SelfRefreshExit);
            }
            _ => {}
        }
    }
    s.run_until(SimTime(1099 * CK)).unwrap();
    assert!(
        s.drain_observations()
            .iter()
            .any(|o| o.kind == "CommandCommitted" && o.id == "non-access")
    );
    s
}
fn non_access_cases(wrapper: bool) {
    for case in [
        NonAccess::Pde,
        NonAccess::Sre,
        NonAccess::Pdx,
        NonAccess::Srx,
        NonAccess::SrHold,
        NonAccess::Mrs,
        NonAccess::Rnop,
        NonAccess::Cnop,
    ] {
        let mut s = non_access_setup(case, wrapper, false);
        disable(&mut s, 1100 * CK, wrapper)
            .unwrap_or_else(|e| panic!("wrapper={wrapper}, {case:?}: {e}"));
        assert_disabled(&s, wrapper);
        let mut pending = non_access_setup(case, wrapper, true);
        let before = registers(&pending);
        let error = disable(&mut pending, 1100 * CK, wrapper).unwrap_err();
        assert!(
            error.contains("CAPAR") || error.contains("tPARAC"),
            "{case:?}: {error}"
        );
        assert!(
            pending
                .inspect()
                .diagnostics
                .iter()
                .flat_map(|d| &d.timing)
                .any(|v| v.rule.contains("CAPAR")
                    && v.reference_ids.contains(&"pending-pre".to_owned()))
        );
        assert_eq!(registers(&pending), before);
    }
}
#[test]
fn d9_ca_mrs_excludes_low_power_mrs_nops_without_erasing_prior_access() {
    non_access_cases(false);
}
#[test]
fn d9_wrapper_excludes_low_power_mrs_nops_without_erasing_prior_access() {
    non_access_cases(true);
}

fn thermal_config(cold: bool) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    if cold {
        c.startup = Startup::Reset;
    }
    c
}
fn drive(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn stack_event(s: &mut Stack, at: u64, event: StackEvent) {
    s.enqueue(StackBatch {
        at: SimTime(at),
        stack: vec![StackInput {
            id: format!("device-{at}"),
            event,
        }],
        channels: BTreeMap::new(),
    })
    .unwrap();
}
// Same independent expectations exercised through both public device entries.
// Boxing just keeps this test harness small; no model state is read to derive times.
enum ThermalEntry {
    Logical(Box<Stack>),
    Pins(Box<PinStack>),
}
impl ThermalEntry {
    fn new(pins: bool, cold: bool) -> Self {
        let c = thermal_config(cold);
        if pins {
            let session = |c: Config| {
                ActPinSession::with_columns(
                    c.validate().unwrap(),
                    SimDuration(10_000),
                    SimDuration(10_000),
                    "synthetic decisions aperture".into(),
                )
                .unwrap()
            };
            let mut p =
                PinStack::new(BTreeMap::from([(0, session(c.clone())), (2, session(c))])).unwrap();
            p.advance(PinStackStep {
                at: SimTime(0),
                channels: [0, 2]
                    .into_iter()
                    .map(|ch| (ch, vec![drive("CK_t", Zero), drive("CK_c", One)]))
                    .collect(),
                ..Default::default()
            })
            .unwrap();
            Self::Pins(Box::new(p))
        } else {
            Self::Logical(Box::new(
                Stack::new(BTreeMap::from([(0, c.clone()), (2, c)])).unwrap(),
            ))
        }
    }
    fn at(&mut self, at: u64) {
        match self {
            Self::Logical(s) => s.run_until(SimTime(at)).unwrap(),
            Self::Pins(s) => s
                .advance(PinStackStep {
                    at: SimTime(at),
                    ..Default::default()
                })
                .unwrap(),
        }
    }
    fn level(&self) -> Logic {
        match self {
            Self::Logical(s) => s.cattrip(),
            Self::Pins(s) => s.cattrip(),
        }
    }
    fn outputs(&mut self) -> Vec<ThermalOutput> {
        let outputs = match self {
            Self::Logical(s) => s.drain_thermal_outputs(),
            Self::Pins(s) => s.drain_thermal_outputs(),
        };
        outputs
            .into_iter()
            .filter(|o| o.pin == ThermalPin::Cattrip)
            .collect()
    }
    fn trip(&mut self, at: u64) {
        match self {
            Self::Logical(s) => stack_event(s, at, StackEvent::CattripSensorTrip),
            Self::Pins(s) => s
                .thermal(SimTime(at), ThermalEvidence::CattripSensorTrip)
                .unwrap(),
        }
    }
    fn reset(&mut self, at: u64, low: bool, cold: bool) {
        match self {
            Self::Logical(s) => {
                stack_event(
                    s,
                    at,
                    if cold {
                        StackEvent::PowerStable {
                            reset_low: true,
                            wrst_low: true,
                        }
                    } else {
                        StackEvent::ResetN { low }
                    },
                );
                if low {
                    // Static-clock evidence well before release; Table 7 tINIT2=10 ns.
                    s.enqueue(StackBatch {
                        at: SimTime(at + 10 * CK),
                        stack: vec![],
                        channels: [0, 2]
                            .into_iter()
                            .map(|ch| {
                                (
                                    ch,
                                    batch(
                                        at + 10 * CK,
                                        "static-ck",
                                        Command::Initialize {
                                            action: InitAction::ClockStatic,
                                        },
                                    ),
                                )
                            })
                            .collect(),
                    })
                    .unwrap();
                }
                s.run_until(SimTime(at)).unwrap();
            }
            Self::Pins(s) => s
                .advance(PinStackStep {
                    at: SimTime(at),
                    power_stable: cold,
                    shared: vec![
                        drive("RESET_n", if low { Zero } else { One }),
                        drive("WRST_n", Zero),
                    ],
                    channels: [0, 2]
                        .into_iter()
                        .map(|ch| {
                            let mut pins = vec![drive("CK_t", Zero), drive("CK_c", One)];
                            pins.extend(
                                [One, Zero, One, Zero]
                                    .into_iter()
                                    .enumerate()
                                    .map(|(i, v)| drive(format!("R{i}"), v)),
                            );
                            pins.extend((0..3).map(|i| drive(format!("C{i}"), One)));
                            (ch, pins)
                        })
                        .collect(),
                    ..Default::default()
                })
                .unwrap(),
        }
    }
}
fn high(at: u64) -> ThermalOutput {
    thermal_output(at, One)
}
fn thermal_output(at: u64, value: Logic) -> ThermalOutput {
    ThermalOutput {
        at: SimTime(at),
        pin: ThermalPin::Cattrip,
        value,
    }
}
fn new_trip_during_functional_reset(pins: bool) {
    let reset = 100 * CK;
    let release = reset + 2 * US;
    // Trip both while RESET_n is asserted and after release inside tINIT3.
    for trip in [reset + CK, release + CK] {
        let mut s = ThermalEntry::new(pins, false);
        assert_eq!(s.level(), Zero);
        s.outputs();
        s.reset(reset, true, false);
        assert_eq!(s.level(), Zero);
        assert!(s.outputs().is_empty());
        if trip > release {
            s.reset(release, false, false);
        }
        s.trip(trip);
        s.at(trip - 1);
        assert_eq!(s.level(), Zero);
        s.at(trip);
        assert_eq!(
            s.level(),
            One,
            "§6.6.2: new trip must override functional-reset hold immediately"
        );
        assert_eq!(s.outputs(), vec![high(trip)]);
        // Repeat evidence is idempotent; sticky HIGH survives tINIT6 and tINIT3.
        s.trip(trip + CK);
        if trip < release {
            s.reset(release, false, false);
        }
        for at in [release + INIT3 - 1, release + INIT3, release + INIT3 + 1] {
            s.at(at);
            assert_eq!(s.level(), One);
            assert!(s.outputs().is_empty());
        }
    }
    // A late host poll must retain the actual sensor timestamp, not the poll time.
    let mut s = ThermalEntry::new(pins, false);
    s.outputs();
    s.reset(reset, true, false);
    s.trip(reset + CK);
    s.at(reset + INIT6 + 17);
    assert_eq!(s.level(), One);
    assert_eq!(s.outputs(), vec![high(reset + CK)]);
}
#[test]
fn d13_stack_new_trip_is_immediate_sticky_and_timestamped() {
    new_trip_during_functional_reset(false);
}
#[test]
fn d13_pin_stack_new_trip_is_immediate_sticky_and_timestamped() {
    new_trip_during_functional_reset(true);
}

fn old_level_is_held(pins: bool) {
    for was_high in [false, true] {
        let mut s = ThermalEntry::new(pins, false);
        if was_high {
            s.trip(CK);
            s.at(CK);
        }
        let expected = if was_high { One } else { Zero };
        assert_eq!(s.level(), expected);
        s.outputs();
        let reset = 100 * CK;
        let release = reset + 2 * US;
        s.reset(reset, true, false);
        assert_eq!(s.level(), expected);
        assert!(s.outputs().is_empty());
        for at in [
            reset + 1,
            reset + INIT6 - 1,
            reset + INIT6,
            reset + INIT6 + 1,
        ] {
            s.at(at);
            assert_eq!(s.level(), expected);
            assert!(s.outputs().is_empty());
        }
        s.reset(release, false, false);
        for at in [release + INIT3 - 1, release + INIT3, release + INIT3 + 1] {
            s.at(at);
            assert_eq!(s.level(), expected);
            assert!(s.outputs().is_empty());
        }
    }
}
#[test]
fn d13_stack_preserves_existing_high_and_low() {
    old_level_is_held(false);
}
#[test]
fn d13_pin_stack_preserves_existing_high_and_low() {
    old_level_is_held(true);
}

#[test]
fn d13_forced_high_survives_reset_until_tinit3_then_default_op7_applies() {
    // A forced HIGH is not a sensor latch. Figure 5 must still preserve it
    // while reset clears MR7; only the hold boundary may expose default OP7=0.
    let mut s = ThermalEntry::new(false, false);
    let ThermalEntry::Logical(stack) = &mut s else {
        unreachable!()
    };
    stack
        .enqueue(StackBatch {
            at: SimTime(20 * CK),
            stack: vec![],
            channels: BTreeMap::from([(
                2,
                batch(
                    20 * CK,
                    "force",
                    Command::ModeRegisterSet {
                        address: 7,
                        value: 0x80,
                    },
                ),
            )]),
        })
        .unwrap();
    s.at(21 * CK);
    assert_eq!(s.level(), One);
    s.outputs();
    let reset = 100 * CK;
    let release = reset + 2 * US;
    s.reset(reset, true, false);
    s.at(reset + INIT6);
    assert_eq!(s.level(), One);
    assert!(s.outputs().is_empty());
    s.reset(release, false, false);
    s.at(release + INIT3 - 1);
    assert_eq!(s.level(), One);
    assert!(s.outputs().is_empty());
    s.at(release + INIT3);
    assert_eq!(s.level(), Zero);
    assert_eq!(s.outputs(), vec![thermal_output(release + INIT3, Zero)]);
}
fn cold_low_window(pins: bool) {
    for tripped in [false, true] {
        let mut s = ThermalEntry::new(pins, true);
        assert_eq!(s.level(), X);
        s.outputs();
        let on = 7 * CK;
        let release = on + 200 * US;
        s.reset(on, true, true);
        if tripped {
            s.trip(on + CK);
        }
        s.at(on + INIT6 - 1);
        assert_eq!(s.level(), X);
        assert!(s.outputs().is_empty());
        s.at(on + INIT6);
        assert_eq!(s.level(), Zero);
        assert_eq!(s.outputs(), vec![thermal_output(on + INIT6, Zero)]);
        s.at(on + INIT6 + 1);
        assert_eq!(s.level(), Zero);
        assert!(s.outputs().is_empty());
        s.reset(release, false, false);
        s.at(release + INIT3 - 1);
        assert_eq!(
            s.level(),
            Zero,
            "§4.1 mandatory cold-start LOW overrides sensor until tINIT3"
        );
        assert!(s.outputs().is_empty());
        s.at(release + INIT3);
        assert_eq!(s.level(), if tripped { One } else { Zero });
        assert_eq!(
            s.outputs(),
            if tripped {
                vec![high(release + INIT3)]
            } else {
                vec![]
            }
        );
        s.at(release + INIT3 + 1);
        assert!(s.outputs().is_empty());
    }
}
#[test]
fn d13_stack_cold_start_keeps_mandatory_low_window() {
    cold_low_window(false);
}
#[test]
fn d13_pin_stack_cold_start_keeps_mandatory_low_window() {
    cold_low_window(true);
}
