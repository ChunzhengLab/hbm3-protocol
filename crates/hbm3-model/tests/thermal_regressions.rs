//! 温度与刷新档位的回归测试。Oracle 来自校对原文与 docs/architecture.md and docs/profiles-and-adaptation.md，不复用核心判定。
//! JESD238B.01 §6.3.2.5/6、§6.6.1/Table 44、§6.6.2/Table 18 NOTE 1、
//! §4.1/Table 7、§4.3、§6.9.6、§13.5.4/Table 133。
//! 所有时间参数均为 synthetic；测试通过不代表真实器件合规。
use Logic::{One, X, Zero};
use RefreshBand::{Base, Double, Quadruple};
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup, TemperatureRefresh},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    ieee1500::PortEvent,
    lifecycle::{InitAction, InitState},
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    refresh::{AccountingFailure, RefreshAccounting},
    stack::{Stack, StackBatch, StackEvent, StackInput},
    thermal::{RefreshBand, ThermalEvidence, ThermalOutput, ThermalPin},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const NS: u64 = 1_000_000;
const BASE: u64 = 4_000 * NS;
const HOLD: u64 = 10_000;
const SOURCE: &str = "synthetic explicit Table 44 hottest-die evidence";
const CHANNELS: [u8; 2] = [0, 2];

fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    let m: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.features.push("mrs".into());
    c.mrs = m.mrs;
    let a = c.refresh_accounting.as_mut().unwrap();
    a.interval.value = BASE;
    a.temperature = Some(TemperatureRefresh {
        initial: Base,
        evidence: SOURCE.into(),
    });
    c
}
fn batch(at: u64, command: Command) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("input-{at}"),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
fn command(s: &mut Simulator, at: u64, c: Command) {
    s.enqueue_batch(batch(at, c)).unwrap();
}
fn mrs(address: u8, value: u8) -> Command {
    Command::ModeRegisterSet { address, value }
}
fn stack(c: Config) -> Stack {
    Stack::new(CHANNELS.into_iter().map(|ch| (ch, c.clone())).collect()).unwrap()
}
fn events(s: &mut Stack, at: u64, events: Vec<StackEvent>) {
    s.enqueue(StackBatch {
        at: SimTime(at),
        stack: events
            .into_iter()
            .enumerate()
            .map(|(i, event)| StackInput {
                id: format!("device-{at}-{i}"),
                event,
            })
            .collect(),
        channels: BTreeMap::new(),
    })
    .unwrap();
}
fn channels(s: &mut Stack, at: u64, commands: Vec<(u8, Command)>) {
    s.enqueue(StackBatch {
        at: SimTime(at),
        stack: vec![],
        channels: commands
            .into_iter()
            .map(|(ch, c)| (ch, batch(at, c)))
            .collect(),
    })
    .unwrap();
}
fn band_event(band: RefreshBand) -> StackEvent {
    StackEvent::RefreshBand {
        band,
        source: SOURCE.into(),
    }
}
fn band_evidence(band: RefreshBand) -> ThermalEvidence {
    ThermalEvidence::RefreshBand {
        band,
        source: SOURCE.into(),
    }
}
fn out(at: u64, pin: ThermalPin, value: Logic) -> ThermalOutput {
    ThermalOutput {
        at: SimTime(at),
        pin,
        value,
    }
}
fn drive(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_columns(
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
        "synthetic CA setup/hold".into(),
    )
    .unwrap()
}
fn pins(c: Config) -> PinStack {
    let mut p = PinStack::new(
        CHANNELS
            .into_iter()
            .map(|ch| (ch, session(c.clone())))
            .collect(),
    )
    .unwrap();
    p.advance(PinStackStep {
        at: SimTime(0),
        channels: CHANNELS
            .into_iter()
            .map(|ch| (ch, vec![drive("CK_t", Zero), drive("CK_c", One)]))
            .collect(),
        ..Default::default()
    })
    .unwrap();
    p
}
fn advance(p: &mut PinStack, at: u64) {
    p.advance(PinStackStep {
        at: SimTime(at),
        ..Default::default()
    })
    .unwrap();
}
fn reset_pins(p: &mut PinStack, at: u64, low: bool, power_stable: bool) {
    p.advance(PinStackStep {
        at: SimTime(at),
        power_stable,
        shared: vec![
            drive("RESET_n", if low { Zero } else { One }),
            drive("WRST_n", Zero),
        ],
        channels: CHANNELS
            .into_iter()
            .map(|ch| {
                let mut d = vec![drive("CK_t", Zero), drive("CK_c", One)];
                d.extend(
                    [One, Zero, One, Zero]
                        .into_iter()
                        .enumerate()
                        .map(|(i, v)| drive(format!("R{i}"), v)),
                );
                d.extend((0..3).map(|i| drive(format!("C{i}"), One)));
                (ch, d)
            })
            .collect(),
        ..Default::default()
    })
    .unwrap();
}

#[test]
fn regression_1_ecc_exit_inter_edge_switch_and_later_switch_audit_on_time() {
    // §6.9.6：ECCTM 不保证 retention；项目冻结相位，退出首沿恢复。
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ecc-test.json")).unwrap();
    let a = config();
    c.features.push("refresh".into());
    c.refresh = a.refresh;
    c.refresh_accounting = a.refresh_accounting;
    let mut s = Simulator::new(c.validate().unwrap());
    command(&mut s, 0, mrs(9, 6));
    command(&mut s, 100 * NS, mrs(9, 2));
    s.enqueue_refresh_band(SimTime(100 * NS + NS / 4), Double, SOURCE)
        .unwrap();
    s.enqueue_refresh_band(SimTime(1_850 * NS + NS / 4), Quadruple, SOURCE)
        .unwrap();
    // 暂停 [0,100]ns；100→100.25: .25；100.25→1850.25: 3500。
    // 1850.25 + (9*4000 - 3500.25)/4 = 9975.1875 ns。
    let due = 9_975 * NS + 187_500;
    s.run_until(SimTime(due - 1)).unwrap();
    assert_eq!(s.mode_register(9).unwrap(), Some(2));
    assert_eq!(s.refresh_band(), Some(Quadruple));
    let obligations = s.inspect().refresh_obligations;
    assert_eq!(obligations.len(), 32);
    assert!(
        obligations.iter().all(|o| o.deadline == Some(SimTime(due))),
        "{obligations:?}"
    );
    let error = s.run_until(SimTime(due)).unwrap_err();
    assert!(error.contains("refresh obligation"), "{error}");
    assert_eq!(s.inspect().now, SimTime(due));
}

#[test]
fn regression_2_downshift_retains_services_outside_old_short_window() {
    // §6.3.2.5 + docs/profiles-and-adaptation.md：(t-current_tREFI,t] 最多九次。
    // 第八次仍在4×，使短窗外历史有机会被裁剪；再降档扩窗。
    let key = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    let mut ledger = RefreshAccounting::new_with_rate(0, BASE, 4, vec![key]).unwrap();
    for at in (0..7).map(|n| n * 50 * NS).chain([1_200 * NS]) {
        ledger.service(at, &[key]).unwrap();
    }
    ledger.set_rate(1_300 * NS, 1).unwrap();
    ledger.service(1_350 * NS, &[key]).unwrap();
    let (_, violations) = ledger.prepare_service(1_400 * NS, &[key]).unwrap();
    assert_eq!(violations.len(), 1, "{violations:?}");
    assert_eq!(violations[0].kind, AccountingFailure::DenseRate);

    // 同一输入也必须到达真实命令拒绝路径。
    let mut c = config();
    c.refresh_accounting
        .as_mut()
        .unwrap()
        .temperature
        .as_mut()
        .unwrap()
        .initial = Quadruple;
    let mut s = Simulator::new(c.validate().unwrap());
    for at in (0..7)
        .map(|n| n * 50 * NS)
        .chain([1_200 * NS, 1_350 * NS, 1_400 * NS])
    {
        command(&mut s, at, Command::RefreshAll { pc: 0 });
    }
    s.enqueue_refresh_band(SimTime(1_300 * NS), Base, SOURCE)
        .unwrap();
    s.run_until(SimTime(1_400 * NS - 1)).unwrap();
    let error = s.run_until(SimTime(1_400 * NS)).unwrap_err();
    assert!(error.contains("more than 9"), "{error}");
}

fn cancellation_preserves_future_band(wrapper: bool) {
    let mut c = config();
    c.features.push("mbist".into());
    let mut early = Simulator::new(c.clone().validate().unwrap());
    let mut late = Simulator::new(c.validate().unwrap());
    early
        .enqueue_refresh_band(SimTime(500 * NS), Quadruple, SOURCE)
        .unwrap();
    for s in [&mut early, &mut late] {
        if wrapper {
            // §13.5.4：13-bit WIR，选择 channel a，opcode 06h；Table133 破坏性。
            command(
                s,
                100 * NS,
                Command::TestPort {
                    event: PortEvent::Rising {
                        select_wir: true,
                        capture: false,
                        shift: false,
                        input: Zero,
                    },
                },
            );
            for bit in 0..13 {
                command(
                    s,
                    (101 + bit) * NS,
                    Command::TestPort {
                        event: PortEvent::Rising {
                            select_wir: true,
                            capture: false,
                            shift: true,
                            input: if 6 & (1 << bit) != 0 { One } else { Zero },
                        },
                    },
                );
            }
            command(
                s,
                114 * NS,
                Command::TestPort {
                    event: PortEvent::Falling {
                        select_wir: true,
                        update: true,
                    },
                },
            );
        } else {
            command(
                s,
                100 * NS,
                Command::Initialize {
                    action: InitAction::FunctionalReset { wrst_low: true },
                },
            );
        }
        s.run_until(SimTime(200 * NS)).unwrap();
        if wrapper {
            assert!(s.inspect().test_port.reset_required.is_some());
        } else {
            assert_ne!(s.initialization_state(), InitState::Ready);
        }
        s.drain_observations();
    }
    // 输入证据不属于被取消的器件未来工作；提交先后不能影响其生效。
    late.enqueue_refresh_band(SimTime(500 * NS), Quadruple, SOURCE)
        .unwrap();
    for s in [&mut early, &mut late] {
        s.run_until(SimTime(501 * NS)).unwrap();
        assert_eq!(s.refresh_band(), Some(Quadruple));
    }
    let projection = |s: &mut Simulator| {
        s.drain_observations()
            .into_iter()
            .filter(|o| o.kind == "RefreshBandChanged")
            .map(|o| (o.at, o.detail))
            .collect::<Vec<_>>()
    };
    let expected = projection(&mut late);
    assert_eq!(expected.len(), 1);
    assert_eq!(expected[0].0, SimTime(500 * NS));
    assert_eq!(projection(&mut early), expected);
    assert_eq!(early.inspect(), late.inspect());
}
#[test]
fn regression_3a_functional_reset_keeps_queued_external_band() {
    cancellation_preserves_future_band(false);
}
#[test]
fn regression_3b_destructive_wrapper_keeps_queued_external_band() {
    cancellation_preserves_future_band(true);
}

#[test]
fn regression_4a_power_off_unknown_output_is_not_backdated_to_mr7() {
    let mut s = stack(config());
    channels(&mut s, 20 * NS, vec![(0, mrs(7, 0x80))]);
    s.run_until(SimTime(30 * NS)).unwrap();
    assert_eq!(s.cattrip(), One);
    s.drain_thermal_outputs();
    events(&mut s, 100 * NS, vec![StackEvent::PowerOff]);
    s.run_until(SimTime(150 * NS)).unwrap();
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![out(100 * NS, ThermalPin::Cattrip, X)]
    );
}

// Table31 独立手工编码 MR7 OP7。参数：(上升沿 ns, channel, force)。
fn physical_mrs(
    p: &mut PinStack,
    changes: &[(u64, u8, bool)],
    end_half: u64,
    extra_poll: Option<u64>,
) {
    for half in 2..=end_half {
        let at = half * NS / 2;
        let d = CHANNELS
            .into_iter()
            .map(|ch| {
                let change = changes.iter().find(|(start, target, _)| {
                    *target == ch && (half == 2 * start || half == 2 * start + 1)
                });
                let c = match change {
                    Some((start, _, force)) if half == 2 * start => [
                        Zero,
                        Zero,
                        Zero,
                        Zero,
                        Zero,
                        Zero,
                        if *force { One } else { Zero },
                        One,
                    ],
                    Some(_) => [One, One, Zero, Zero, Zero, Zero, Zero, Zero],
                    None => [One; 8],
                };
                let mut d: Vec<_> = (0..10).map(|i| drive(format!("R{i}"), One)).collect();
                d.extend(
                    c.into_iter()
                        .enumerate()
                        .map(|(i, v)| drive(format!("C{i}"), v)),
                );
                d.extend([drive("APAR", Zero), drive("ARFU", Zero)]);
                (ch, d)
            })
            .collect();
        p.advance(PinStackStep {
            at: SimTime(at - 2 * HOLD),
            channels: d,
            ..Default::default()
        })
        .unwrap();
        p.advance(PinStackStep {
            at: SimTime(at),
            channels: CHANNELS
                .into_iter()
                .map(|ch| {
                    (
                        ch,
                        vec![
                            drive("CK_t", if half % 2 == 0 { One } else { Zero }),
                            drive("CK_c", if half % 2 == 0 { Zero } else { One }),
                        ],
                    )
                })
                .collect(),
            ..Default::default()
        })
        .unwrap();
        if let Some(t) = extra_poll.filter(|t| *t > at && *t < at + HOLD) {
            advance(p, t);
        }
        advance(p, at + HOLD);
    }
}

#[test]
fn regression_4b_pin_mrs_and_new_band_keep_distinct_effect_times() {
    let t = 20 * NS + NS / 2;
    assert_mrs_band_times(None, t);
}

// docs/architecture.md：MR7 输出在 MRS 事实时刻 T，不能因宿主空推进移至确认时刻。
// 实测插入20.505ns空推进后，CATTRIP错误记在20.510ns而非20.500ns。
#[test]
fn regression_4b_pin_mrs_and_new_band_keep_distinct_effect_times_under_polling() {
    let t = 20 * NS + NS / 2;
    assert_mrs_band_times(None, t);
    assert_mrs_band_times(Some(t + HOLD / 2), t);
}

fn assert_mrs_band_times(poll: Option<u64>, t: u64) {
    let expected = vec![
        out(t, ThermalPin::Cattrip, One),
        out(t + HOLD, ThermalPin::Temp1, One),
        out(t + HOLD, ThermalPin::Temp0, One),
    ];
    let mut p = pins(config());
    p.drain_thermal_outputs();
    p.thermal(SimTime(t + HOLD), band_evidence(Quadruple))
        .unwrap();
    physical_mrs(&mut p, &[(20, 0, true)], 41, poll);
    assert_eq!(p.channel(0).unwrap().mode_register(7).unwrap(), Some(0x80));
    assert_eq!(p.drain_thermal_outputs(), expected, "extra poll={poll:?}");
}

#[test]
fn regression_5_same_time_force_handoff_is_atomic_and_channel_symmetric() {
    // Table18 NOTE1：OR 所有通道；docs/architecture.md：同刻效果统一汇入。
    let expected = vec![out(20 * NS + NS / 2, ThermalPin::Cattrip, One)];
    for (from, to) in [(0, 2), (2, 0)] {
        let mut s = stack(config());
        s.drain_thermal_outputs();
        channels(&mut s, 20 * NS, vec![(from, mrs(7, 0x80))]);
        channels(&mut s, 40 * NS, vec![(from, mrs(7, 0)), (to, mrs(7, 0x80))]);
        s.run_until(SimTime(41 * NS)).unwrap();
        assert_eq!(s.cattrip(), One);
        assert_eq!(s.drain_thermal_outputs(), expected);
        let mut p = pins(config());
        p.drain_thermal_outputs();
        physical_mrs(
            &mut p,
            &[(20, from, true), (40, from, false), (40, to, true)],
            81,
            None,
        );
        assert_eq!(p.cattrip(), One);
        assert_eq!(p.drain_thermal_outputs(), expected);
    }
}

fn cold_initialize(s: &mut Stack, on: u64) -> u64 {
    let release = on + 200_000 * NS;
    let exit = release + 4_000_000 * NS;
    let first_mrs = exit + 200 * NS;
    events(
        s,
        on,
        vec![StackEvent::PowerStable {
            reset_low: true,
            wrst_low: true,
        }],
    );
    for (at, action) in [
        (on + NS, InitAction::ClockStatic),
        (release + NS, InitAction::DrivePdeCnop),
        (release + 3 * NS, InitAction::StartClock),
        (exit, InitAction::ExitPowerDown { wdqs_static: true }),
    ] {
        channels(
            s,
            at,
            CHANNELS
                .into_iter()
                .map(|ch| {
                    (
                        ch,
                        Command::Initialize {
                            action: action.clone(),
                        },
                    )
                })
                .collect(),
        );
    }
    events(s, release, vec![StackEvent::ResetN { low: false }]);
    for (address, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
        channels(
            s,
            first_mrs + address as u64 * 4 * NS,
            CHANNELS
                .into_iter()
                .map(|ch| (ch, mrs(address as u8, value)))
                .collect(),
        );
    }
    let ready = first_mrs + 34 * NS;
    channels(
        s,
        ready,
        CHANNELS
            .into_iter()
            .map(|ch| {
                (
                    ch,
                    Command::Initialize {
                        action: InitAction::Complete,
                    },
                )
            })
            .collect(),
    );
    ready
}

#[test]
fn regression_6_unpowered_band_cannot_contaminate_core_or_later_refresh_epoch() {
    let mut c = config();
    c.startup = Startup::Reset;
    let mut s = stack(c.clone());
    let mut clean = stack(c.clone());
    events(&mut s, NS, vec![band_event(Quadruple)]);
    s.run_until(SimTime(NS)).unwrap();
    assert_eq!(s.temp(), [X, X]);
    for ch in CHANNELS {
        assert_eq!(s.channel(ch).unwrap().refresh_band(), Some(Base));
    }
    let ready = cold_initialize(&mut s, 10 * NS);
    assert_eq!(cold_initialize(&mut clean, 10 * NS), ready);
    for model in [&mut s, &mut clean] {
        model.run_until(SimTime(ready)).unwrap();
        for ch in CHANNELS {
            let core = model.channel(ch).unwrap();
            assert_eq!(core.initialization_state(), InitState::Ready);
            let obligations = core.inspect().refresh_obligations;
            assert_eq!(obligations.len(), 32);
            assert!(
                obligations
                    .iter()
                    .all(|o| o.deadline == Some(SimTime(ready + 9 * BASE)))
            );
        }
        model.run_until(SimTime(ready + 9 * BASE - 1)).unwrap();
        assert!(model.run_until(SimTime(ready + 9 * BASE)).is_err());
    }
    for ch in CHANNELS {
        assert_eq!(
            s.channel(ch).unwrap().inspect().refresh_obligations,
            clean.channel(ch).unwrap().inspect().refresh_obligations
        );
    }
    let mut p = pins(c);
    p.drain_observations();
    p.thermal(SimTime(NS), band_evidence(Quadruple)).unwrap();
    advance(&mut p, NS);
    assert_eq!(p.temp(), [X, X]);
    assert!(
        !p.drain_observations()
            .iter()
            .any(|(_, o)| o.kind == "RefreshBandChanged")
    );
}

#[test]
fn regression_7_power_stable_same_time_band_and_trip_survive_on_both_entries() {
    // Table7：先供电，TEMP 立即生效；CATTRIP 在 tINIT6 LOW，tINIT3 后显示锁存 trip。
    let mut c = config();
    c.startup = Startup::Reset;
    let mut s = stack(c.clone());
    let mut p = pins(c);
    s.drain_thermal_outputs();
    p.drain_thermal_outputs();
    let on = 10 * NS;
    let release = on + 200_000 * NS;
    events(
        &mut s,
        on,
        vec![
            StackEvent::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
            band_event(Quadruple),
            StackEvent::CattripSensorTrip,
        ],
    );
    p.thermal(SimTime(on), band_evidence(Quadruple)).unwrap();
    p.thermal(SimTime(on), ThermalEvidence::CattripSensorTrip)
        .unwrap();
    reset_pins(&mut p, on, true, true);
    s.run_until(SimTime(on)).unwrap();
    assert_eq!(s.temp(), [One, One]);
    assert_eq!(p.temp(), [One, One]);
    channels(
        &mut s,
        release - 10 * NS,
        CHANNELS
            .into_iter()
            .map(|ch| {
                (
                    ch,
                    Command::Initialize {
                        action: InitAction::ClockStatic,
                    },
                )
            })
            .collect(),
    );
    events(&mut s, release, vec![StackEvent::ResetN { low: false }]);
    reset_pins(&mut p, release, false, false);
    let valid = release + 4_000_000 * NS;
    s.run_until(SimTime(valid)).unwrap();
    advance(&mut p, valid);
    let expected = vec![
        out(on, ThermalPin::Temp1, One),
        out(on, ThermalPin::Temp0, One),
        out(on + 100 * NS, ThermalPin::Cattrip, Zero),
        out(valid, ThermalPin::Cattrip, One),
    ];
    assert_eq!(s.drain_thermal_outputs(), expected);
    assert_eq!(p.drain_thermal_outputs(), expected);
    for ch in CHANNELS {
        assert_eq!(s.channel(ch).unwrap().refresh_band(), Some(Quadruple));
    }
    let bands: Vec<_> = p
        .drain_observations()
        .into_iter()
        .filter(|(_, o)| o.kind == "RefreshBandChanged")
        .collect();
    assert_eq!(bands.len(), 2);
    assert!(bands.iter().all(|(_, o)| o.at == SimTime(on)));
}

#[test]
fn regression_8_enqueue_band_immediately_updates_pin_session_wakeup() {
    let mut s = session(config());
    s.advance(SimTime(0), &[drive("CK_t", Zero), drive("CK_c", One)])
        .unwrap();
    let at = 10 * NS;
    assert!(s.next_completion().is_none_or(|t| t > SimTime(at + HOLD)));
    s.enqueue_refresh_band(SimTime(at), Double, SOURCE).unwrap();
    // 核心时刻 at 经 CA hold 确认；宿主必须无需额外 advance 即可看到唤醒。
    assert_eq!(s.next_completion(), Some(SimTime(at + HOLD)));
    s.advance(SimTime(at + HOLD), &[]).unwrap();
    assert!(
        s.drain_observations()
            .iter()
            .any(|o| o.kind == "RefreshBandChanged" && o.at == SimTime(at))
    );
}

#[test]
fn regression_9_fixed_rate_gap_reports_actual_last_service() {
    // §6.3.2.5：50 + 9*100 = 950，950 合法；951 超期。单位为 fs。
    let key = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    let mut ledger = RefreshAccounting::new(0, 100, vec![key]).unwrap();
    ledger.service(50, &[key]).unwrap();
    assert!(ledger.assess_deadlines(950).unwrap().is_empty());
    let violations = ledger.assess_deadlines(951).unwrap();
    assert_eq!(violations.len(), 1, "{violations:?}");
    assert_eq!(violations[0].kind, AccountingFailure::GapOverdue);
    assert_eq!(violations[0].last, Some(50));
    assert_eq!(violations[0].at, 951);
    assert_eq!(violations[0].interval, 100);
    assert_eq!(violations[0].serviced, 1);
}
