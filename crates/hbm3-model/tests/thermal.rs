//! 温度与刷新档位的独立测试；来源为 ref/hbm3/JESD238B.01-HBM3.md：
//! §6.6.1/Table 44、§6.6.2/Table 18 OP7、§6.3.2.5/6、§6.3.4.2、
//! §4.1/Table 7、§4.3/Figure 5 脚注 1。
//! 项目策略：相位按 multiplier/base 累积，换档保留整数债务和分数，
//! 债务与 9*tREFI 间隔按相位，密集窗为当前有效 tREFI 的 (t-I,t]；
//! 自刷新冻结相位；无电/无证据 TEMP=X；CATTRIP 在规定阶段边界输出。
//! 所有 expected 均为下列 synthetic 参数的手算值；不调用核心判定生成答案。
//! inspect 仅作为实际结果读取，不作为 oracle；不代表真实器件参数合规。
use Logic::{One, X, Zero};
use RefreshBand::{Base, Double, Quadruple};
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup, TemperatureRefresh},
    device::{BankKey, Command, CommandInput, InputBatch, Inspection, Simulator},
    lifecycle::InitAction,
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    stack::{Stack, StackBatch, StackEvent, StackInput},
    thermal::{RefreshBand, ThermalEvidence, ThermalOutput, ThermalPin},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const NS: u64 = 1_000_000;
const US: u64 = 1_000_000_000;
const BASE: u64 = 4_000 * NS;
// Table 7 原文值，刻意不引用模型的 T_INIT* 常量。
const INIT6: u64 = 100 * NS;
const INIT3: u64 = 4_000 * US;
const SOURCE: &str = "synthetic hottest-die evidence; JESD238B.01 Table 44";
const SNAP: &str = "thermal-independent-v1";

fn config(band: RefreshBand) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    let a = c.refresh_accounting.as_mut().unwrap();
    a.interval.value = BASE;
    a.temperature = Some(TemperatureRefresh {
        initial: band,
        evidence: SOURCE.into(),
    });
    c
}
fn mrs_config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap()
}
fn sim(band: RefreshBand) -> Simulator {
    Simulator::new(config(band).validate().unwrap())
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
fn cmd(s: &mut Simulator, at: u64, command: Command) {
    s.enqueue_batch(batch(at, command)).unwrap();
}
fn band(s: &mut Simulator, at: u64, value: RefreshBand) {
    s.enqueue_refresh_band(SimTime(at), value, SOURCE).unwrap();
}
fn bank(pc: u8, n: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: n,
    }
}
fn deadlines(view: &Inspection, expected: u64) {
    assert_eq!(view.refresh_obligations.len(), 32, "two PCs, 16 banks each");
    for o in &view.refresh_obligations {
        assert_eq!(o.deadline, Some(SimTime(expected)), "bank {:?}", o.bank);
    }
}
fn fails_at(mut s: Simulator, due: u64) {
    s.run_until(SimTime(due - 1)).unwrap();
    deadlines(&s.inspect(), due);
    let error = s.run_until(SimTime(due)).unwrap_err();
    assert!(error.contains("refresh obligation"), "{error}");
    assert_eq!(s.inspect().now, SimTime(due));
}
fn stack(c: Config) -> Stack {
    Stack::new(BTreeMap::from([(0, c.clone()), (2, c)])).unwrap()
}
fn event(s: &mut Stack, at: u64, e: StackEvent) {
    s.enqueue(StackBatch {
        at: SimTime(at),
        stack: vec![StackInput {
            id: format!("device-{at}"),
            event: e,
        }],
        channels: BTreeMap::new(),
    })
    .unwrap();
}
fn stack_cmd(s: &mut Stack, at: u64, channel: u8, command: Command) {
    s.enqueue(StackBatch {
        at: SimTime(at),
        stack: vec![],
        channels: BTreeMap::from([(channel, batch(at, command))]),
    })
    .unwrap();
}
fn static_clock(s: &mut Stack, at: u64) {
    s.enqueue(StackBatch {
        at: SimTime(at),
        stack: vec![],
        channels: [0, 2]
            .into_iter()
            .map(|c| {
                (
                    c,
                    batch(
                        at,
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
fn thermal_band(value: RefreshBand) -> ThermalEvidence {
    ThermalEvidence::RefreshBand {
        band: value,
        source: SOURCE.into(),
    }
}
fn stack_band(s: &mut Stack, at: u64, value: RefreshBand) {
    event(
        s,
        at,
        StackEvent::RefreshBand {
            band: value,
            source: SOURCE.into(),
        },
    );
}
fn output(at: u64, pin: ThermalPin, value: Logic) -> ThermalOutput {
    ThermalOutput {
        at: SimTime(at),
        pin,
        value,
    }
}
fn only(outputs: Vec<ThermalOutput>, pin: ThermalPin) -> Vec<ThermalOutput> {
    outputs.into_iter().filter(|o| o.pin == pin).collect()
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_columns(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic pin timings".into(),
    )
    .unwrap()
}
fn pin_stack(c: Config) -> PinStack {
    let mut s = PinStack::new(BTreeMap::from([(0, session(c.clone())), (2, session(c))])).unwrap();
    s.advance(PinStackStep {
        at: SimTime(0),
        channels: [0, 2]
            .into_iter()
            .map(|ch| (ch, vec![drive("CK_t", Zero), drive("CK_c", One)]))
            .collect(),
        ..Default::default()
    })
    .unwrap();
    s
}
fn pin_step(s: &mut PinStack, at: u64) -> Result<(), String> {
    s.advance(PinStackStep {
        at: SimTime(at),
        ..Default::default()
    })
}
fn drive(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}

#[test]
fn table44_three_codes_and_no_reserved_code() {
    for (b, multiplier, code) in [
        (Base, 1, [Zero, Zero]),
        (Double, 2, [Zero, One]),
        (Quadruple, 4, [One, One]),
    ] {
        assert_eq!(b.multiplier(), multiplier);
        assert_eq!(b.temp_code(), code);
        assert_ne!(b.temp_code(), [One, Zero], "Table 44 reserved 10");
    }
}

#[test]
fn fixed_profile_rejects_band_and_temperature_requires_quarter_resolution_and_source() {
    let mut c = config(Base);
    c.refresh_accounting.as_mut().unwrap().temperature = None;
    let mut s = Simulator::new(c.clone().validate().unwrap());
    assert!(s.enqueue_refresh_band(SimTime(NS), Double, SOURCE).is_err());
    assert_eq!(s.refresh_band(), None);
    let mut pins = session(c);
    assert!(
        pins.enqueue_refresh_band(SimTime(NS), Double, SOURCE)
            .is_err()
    );
    for invalid in [1, 2, 3] {
        let mut c = config(Base);
        c.refresh_accounting.as_mut().unwrap().interval.value += invalid;
        assert!(
            c.validate().is_err(),
            "base tREFI must be divisible by four"
        );
    }
    let mut c = config(Base);
    c.refresh_accounting
        .as_mut()
        .unwrap()
        .temperature
        .as_mut()
        .unwrap()
        .evidence
        .clear();
    assert!(c.validate().is_err());
    assert!(
        sim(Base)
            .enqueue_refresh_band(SimTime(NS), Double, " ")
            .is_err()
    );
}

#[test]
fn debt_deadlines_at_one_two_four_x_minus_exact_plus_one_fs() {
    // §6.3.2.5: 第九份未服务刷新到期即超过八次推迟。
    for (b, effective) in [(Base, BASE), (Double, BASE / 2), (Quadruple, BASE / 4)] {
        let due = 9 * effective;
        for horizon in [due - 1, due, due + 1] {
            let mut s = sim(b);
            assert_eq!(s.refresh_band(), Some(b));
            let result = s.run_until(SimTime(horizon));
            assert_eq!(
                result.is_ok(),
                horizon < due,
                "{b:?}, {horizon}: {result:?}"
            );
            if horizon >= due {
                assert!(result.unwrap_err().contains("refresh obligation"));
                assert_eq!(
                    s.inspect().now,
                    SimTime(due),
                    "late polling must not delay audit"
                );
            }
        }
    }
}

#[test]
fn refresh_at_exact_debt_deadline_precedes_audit_in_all_bands() {
    for (b, effective) in [(Base, BASE), (Double, BASE / 2), (Quadruple, BASE / 4)] {
        let due = 9 * effective;
        let mut s = sim(b);
        // 共用 R 总线：PC1 提前一 CK，PC0 恰在截止，不能同刻发两条 REF。
        cmd(&mut s, due - NS, Command::RefreshAll { pc: 1 });
        cmd(&mut s, due, Command::RefreshAll { pc: 0 });
        s.run_until(SimTime(due + 1)).unwrap();
        deadlines(&s.inspect(), 10 * effective);
        fails_at(s, 10 * effective);
    }
}

fn credit(b: RefreshBand, count: u64) -> Simulator {
    let mut s = sim(b);
    // 50ns > synthetic tRFCab=40ns，两 PC 相邻 1ns，信用先于间隔截止。
    for n in 0..count {
        for pc in 0..2 {
            cmd(
                &mut s,
                (50 * n + u64::from(pc)) * NS,
                Command::RefreshAll { pc },
            );
        }
    }
    s
}

#[test]
fn nine_trefi_gap_is_independent_of_credit_and_has_one_fs_boundary() {
    for (b, effective) in [(Base, BASE), (Double, BASE / 2), (Quadruple, BASE / 4)] {
        // 九次早刷使平均债务尚未到九；最后 PC0 REF 在 400ns。
        let limit = 400 * NS + 9 * effective;
        for horizon in [limit - 1, limit, limit + 1] {
            let mut s = credit(b, 9);
            let result = s.run_until(SimTime(horizon));
            assert_eq!(
                result.is_ok(),
                horizon <= limit,
                "{b:?}, {horizon}: {result:?}"
            );
            if horizon > limit {
                assert!(result.unwrap_err().contains("9*tREFI"));
                assert_eq!(s.inspect().now, SimTime(limit + 1));
            }
        }
        let mut exact = credit(b, 9);
        cmd(&mut exact, limit, Command::RefreshAll { pc: 0 });
        cmd(&mut exact, limit + NS, Command::RefreshAll { pc: 1 });
        exact.run_until(SimTime(limit + NS + 1)).unwrap();
    }
}

#[test]
fn dense_ninth_allowed_tenth_rejected_and_window_left_edge_excluded() {
    for (b, effective) in [(Base, BASE), (Double, BASE / 2), (Quadruple, BASE / 4)] {
        let mut nine = credit(b, 9);
        nine.run_until(SimTime(402 * NS)).unwrap();
        let mut ten = credit(b, 10);
        let error = ten.run_until(SimTime(452 * NS)).unwrap_err();
        assert!(error.contains("more than 9"), "{b:?}: {error}");
        // 项目策略：(t-effective,t]。恰在 effective 时，0ns 已离开窗口。
        let mut rolling = credit(b, 9);
        cmd(&mut rolling, effective, Command::RefreshAll { pc: 0 });
        cmd(&mut rolling, effective + NS, Command::RefreshAll { pc: 1 });
        rolling.run_until(SimTime(effective + NS + 1)).unwrap();
    }
}

#[test]
fn transitions_preserve_integer_debt_fraction_and_never_retroactively_reprice() {
    // 项目策略，手算积分：(t1*m1 + (t-t1)*m2)/BASE = 9。
    for (initial, at, next, due) in [
        (Base, 6 * BASE, Quadruple, 6 * BASE + 3 * BASE / 4), // 已欠 6 次
        (Base, BASE / 2, Quadruple, 21 * BASE / 8),           // 已欠 0.5 次，升档不追溯
        (Quadruple, 2 * BASE, Base, 3 * BASE),                // 已欠 8 次，降档不清债
        (Double, 13 * BASE / 4, Base, 23 * BASE / 4),         // 已欠 6.5 次
        (Base, 3 * BASE / 2, Base, 9 * BASE),                 // 同档不能重启 epoch
    ] {
        let mut s = sim(initial);
        band(&mut s, at, next);
        s.run_until(SimTime(at)).unwrap();
        assert_eq!(s.refresh_band(), Some(next));
        deadlines(&s.inspect(), due);
        fails_at(s, due);
    }
}

#[test]
fn switching_exactly_at_debt_deadline_cannot_erase_the_due_ninth_refresh() {
    for next in [Base, Double, Quadruple] {
        let mut s = sim(Double);
        let due = 9 * BASE / 2;
        band(&mut s, due, next);
        fails_at(s, due);
    }
}

#[test]
fn exact_deadline_switch_and_service_preserve_fractional_phase() {
    let due = 9 * BASE;
    let mut s = sim(Base);
    band(&mut s, due, Quadruple);
    cmd(&mut s, due - NS, Command::RefreshAll { pc: 1 });
    cmd(&mut s, due, Command::RefreshAll { pc: 0 });
    s.run_until(SimTime(due + 1)).unwrap();
    fails_at(s, due + BASE / 4);
}

#[test]
fn gap_across_upshift_and_downshift_uses_phase_not_current_interval_retroactively() {
    for (initial, at, next, limit) in [
        // 最后刷新 400ns，切换前 1x 600ns；余下 35400 相位 ns /4。
        (Base, 1_000 * NS, Quadruple, 9_850 * NS),
        // 最后刷新 400ns，4x 600ns 已走 2400；余下 33600 相位 ns /1。
        (Quadruple, 1_000 * NS, Base, 34_600 * NS),
    ] {
        let mut s = credit(initial, 9);
        band(&mut s, at, next);
        s.run_until(SimTime(limit - 1)).unwrap();
        s.run_until(SimTime(limit)).unwrap();
        let error = s.run_until(SimTime(limit + 1)).unwrap_err();
        assert!(error.contains("9*tREFI"), "{error}");
    }
}

#[test]
fn dense_window_uses_current_physical_interval_after_switch() {
    // 项目策略：降档扩窗。九次 REF 仍在新的 4000ns 窗内，第十次禁止，
    // 即使 1x 的相位增长慢于旧 4x；没有把窗口换算成相位距离。
    let mut s = credit(Quadruple, 9);
    band(&mut s, 800 * NS, Base);
    cmd(&mut s, 1_200 * NS, Command::RefreshAll { pc: 0 });
    let error = s.run_until(SimTime(1_201 * NS)).unwrap_err();
    assert!(error.contains("more than 9"), "{error}");
    // 升档缩窗：同样九次早刷全部离开当前 1000ns 窗。
    let mut s = credit(Base, 9);
    band(&mut s, 800 * NS, Quadruple);
    cmd(&mut s, 1_500 * NS, Command::RefreshAll { pc: 0 });
    s.run_until(SimTime(1_501 * NS)).unwrap();
}

#[test]
fn refpb_services_exactly_one_bank_and_band_changes_every_unpaid_bank() {
    let mut s = sim(Base);
    cmd(&mut s, BASE, Command::RefreshBank { bank: bank(0, 7) });
    band(&mut s, 2 * BASE, Double);
    s.run_until(SimTime(2 * BASE)).unwrap();
    for o in s.inspect().refresh_obligations {
        let target = o.bank == bank(0, 7);
        assert_eq!(o.serviced, u64::from(target), "{:?}", o.bank);
        // Phase=2；未服务尚余7，目标尚余8；2x 下分别 3.5/4 base。
        assert_eq!(
            o.deadline,
            Some(SimTime(if target { 6 * BASE } else { 11 * BASE / 2 }))
        );
    }
    s.run_until(SimTime(11 * BASE / 2 - 1)).unwrap();
    assert!(
        s.run_until(SimTime(11 * BASE / 2))
            .unwrap_err()
            .contains("refresh obligation")
    );
}

#[test]
fn same_band_repetition_does_not_change_deadline_or_service_count() {
    let mut s = sim(Double);
    for at in [1, BASE / 3, BASE, 2 * BASE] {
        band(&mut s, at, Double);
    }
    s.run_until(SimTime(2 * BASE)).unwrap();
    deadlines(&s.inspect(), 9 * BASE / 2);
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.serviced == 0)
    );
    fails_at(s, 9 * BASE / 2);
}

#[test]
fn self_refresh_freezes_integer_and_fraction_then_uses_last_band_on_exit() {
    let mut c = config(Base);
    let sr: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-self-refresh.json"
    ))
    .unwrap();
    c.self_refresh = sr.self_refresh;
    c.features.push("self_refresh".into());
    let mut continuous = Simulator::new(c.validate().unwrap());
    let enter = 17 * BASE / 2; // phase=8.5 <9，保留八次整数推迟和半份相位。
    let exit = 100_000 * NS;
    cmd(&mut continuous, enter, Command::SelfRefreshEnter);
    band(&mut continuous, enter + 100 * NS, Double);
    band(&mut continuous, enter + BASE, Quadruple);
    cmd(&mut continuous, exit, Command::SelfRefreshExit);
    continuous.run_until(SimTime(enter + 2 * BASE)).unwrap();
    assert!(continuous.inspect().self_refresh);
    assert!(
        continuous
            .inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.serviced == 0 && o.paused_at.is_some())
    );
    let bytes = continuous.snapshot_bytes(SNAP).unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, SNAP).unwrap();
    // §6.3.4.2 + 项目策略：SR 中无论过多久仍欠8.5，退出后4x只需500ns到9。
    let due = exit + BASE / 8;
    for s in [&mut continuous, &mut restored] {
        s.run_until(SimTime(due - 1)).unwrap();
        assert!(!s.inspect().self_refresh);
        assert_eq!(s.refresh_band(), Some(Quadruple));
        deadlines(&s.inspect(), due);
        assert!(
            s.run_until(SimTime(due))
                .unwrap_err()
                .contains("refresh obligation")
        );
    }
    assert_eq!(
        continuous.snapshot_bytes(SNAP).unwrap(),
        restored.snapshot_bytes(SNAP).unwrap()
    );
}

#[test]
fn stack_broadcast_changes_both_channels_and_temp_at_evidence_time() {
    let mut s = stack(config(Base));
    s.drain_thermal_outputs();
    stack_band(&mut s, BASE / 2, Double);
    s.run_until(SimTime(BASE / 2)).unwrap();
    assert_eq!(s.temp(), [Zero, One]);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![
            output(BASE / 2, ThermalPin::Temp1, Zero),
            output(BASE / 2, ThermalPin::Temp0, One)
        ]
    );
    for ch in [0, 2] {
        assert_eq!(s.channel(ch).unwrap().refresh_band(), Some(Double));
        deadlines(&s.channel(ch).unwrap().inspect(), 19 * BASE / 4);
    }
    stack_band(&mut s, BASE, Quadruple);
    stack_band(&mut s, BASE + 1, Quadruple);
    s.run_until(SimTime(BASE + 2)).unwrap();
    assert_eq!(s.temp(), [One, One]);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![output(BASE, ThermalPin::Temp1, One)]
    );
    // phase(BASE)=1.5；余7.5 /4，加 BASE = 23/8 BASE。
    for ch in [0, 2] {
        deadlines(&s.channel(ch).unwrap().inspect(), 23 * BASE / 8);
    }
    s.run_until(SimTime(23 * BASE / 8 - 1)).unwrap();
    assert!(
        s.run_until(SimTime(23 * BASE / 8))
            .unwrap_err()
            .contains("refresh obligation")
    );
}

#[test]
fn pin_stack_broadcast_changes_both_channels_and_output_time_not_poll_time() {
    let mut s = pin_stack(config(Base));
    s.drain_thermal_outputs();
    s.thermal(SimTime(BASE / 2), thermal_band(Double)).unwrap();
    s.thermal(SimTime(BASE), thermal_band(Quadruple)).unwrap();
    s.thermal(SimTime(BASE + 1), thermal_band(Quadruple))
        .unwrap();
    // Pin core confirmation lags by the declared 10_000fs hold.
    pin_step(&mut s, BASE + 10_000 + 2).unwrap();
    assert_eq!(s.temp(), [One, One]);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![
            output(BASE / 2, ThermalPin::Temp1, Zero),
            output(BASE / 2, ThermalPin::Temp0, One),
            output(BASE, ThermalPin::Temp1, One),
        ]
    );
    for ch in [0, 2] {
        deadlines(&s.channel(ch).unwrap().inspect_core(), 23 * BASE / 8);
    }
    pin_step(&mut s, 23 * BASE / 8 - 1).unwrap();
    assert!(
        pin_step(&mut s, 23 * BASE / 8 + 10_000)
            .unwrap_err()
            .contains("refresh obligation")
    );
}

#[test]
fn act_pin_session_band_input_reaches_real_debt_audit() {
    let mut s = session(config(Base));
    s.advance(SimTime(0), &[drive("CK_t", Zero), drive("CK_c", One)])
        .unwrap();
    s.enqueue_refresh_band(SimTime(BASE / 2), Quadruple, SOURCE)
        .unwrap();
    let due = 21 * BASE / 8;
    s.advance(SimTime(due - 1), &[]).unwrap();
    deadlines(&s.inspect_core(), due);
    assert!(
        s.advance(SimTime(due + 10_000), &[])
            .unwrap_err()
            .contains("refresh obligation")
    );
    assert_eq!(s.inspect_core().now, SimTime(due));
}

#[test]
fn temp_unknown_without_evidence_and_power_off_clears_it() {
    // 项目策略：TEMP 的未知不能伪装成 Table44 的 00。
    let mut s = stack(mrs_config());
    assert_eq!(s.temp(), [X, X]);
    s.drain_thermal_outputs();
    for (at, b, code) in [
        (NS, Base, [Zero, Zero]),
        (2 * NS, Double, [Zero, One]),
        (3 * NS, Quadruple, [One, One]),
    ] {
        stack_band(&mut s, at, b);
        s.run_until(SimTime(at)).unwrap();
        assert_eq!(s.temp(), code);
        assert_ne!(s.temp(), [One, Zero]);
    }
    s.drain_thermal_outputs();
    event(&mut s, 4 * NS, StackEvent::PowerOff);
    s.run_until(SimTime(4 * NS)).unwrap();
    assert_eq!(s.temp(), [X, X]);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![
            output(4 * NS, ThermalPin::Temp1, X),
            output(4 * NS, ThermalPin::Temp0, X),
            output(4 * NS, ThermalPin::Cattrip, X)
        ]
    );
    event(
        &mut s,
        5 * NS,
        StackEvent::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
    );
    s.run_until(SimTime(5 * NS + INIT6 + 1)).unwrap();
    assert_eq!(s.temp(), [X, X], "old band must not revive on power-up");
}

#[test]
fn unpowered_temp_ignores_evidence_on_both_stack_entries() {
    let mut c = config(Base);
    c.startup = Startup::Reset;
    // Reset startup needs MRS for the later initialization path.
    c.features.push("mrs".into());
    c.mrs = mrs_config().mrs;
    let mut s = stack(c.clone());
    stack_band(&mut s, NS, Quadruple);
    s.run_until(SimTime(NS)).unwrap();
    assert_eq!(s.temp(), [X, X]);
    let mut p = pin_stack(c);
    p.thermal(SimTime(NS), thermal_band(Quadruple)).unwrap();
    pin_step(&mut p, NS).unwrap();
    assert_eq!(p.temp(), [X, X]);
}

#[test]
fn cattrip_force_or_unforce_sensor_sticky_output_records_at_commit() {
    let mut s = stack(mrs_config());
    s.drain_thermal_outputs();
    for (at, ch, value) in [
        (20, 2, 0x80),
        (40, 0, 0x80),
        (60, 2, 0),
        (80, 0, 0),
        (120, 2, 0x80),
        (140, 2, 0),
    ] {
        stack_cmd(
            &mut s,
            at * NS,
            ch,
            Command::ModeRegisterSet { address: 7, value },
        );
    }
    event(&mut s, 100 * NS, StackEvent::CattripSensorTrip);
    event(&mut s, 160 * NS, StackEvent::CattripSensorTrip);
    s.run_until(SimTime(200 * NS)).unwrap();
    // Table31 MRS 在下降沿完成；无关 host poll 不改变记录的生效时刻。
    assert_eq!(
        only(s.drain_thermal_outputs(), ThermalPin::Cattrip),
        vec![
            output(20 * NS + NS / 2, ThermalPin::Cattrip, One),
            output(80 * NS + NS / 2, ThermalPin::Cattrip, Zero),
            output(100 * NS, ThermalPin::Cattrip, One),
        ]
    );
    assert_eq!(s.cattrip(), One);
}

#[test]
fn functional_reset_holds_high_or_low_until_tinit3_and_default_op7_is_known() {
    for (force, trip_during) in [(true, false), (true, true), (false, true)] {
        let mut s = stack(mrs_config());
        if force {
            stack_cmd(
                &mut s,
                20 * NS,
                2,
                Command::ModeRegisterSet {
                    address: 7,
                    value: 0x80,
                },
            );
        }
        let reset = 100 * NS;
        let release = reset + 2 * US;
        event(&mut s, reset, StackEvent::ResetN { low: true });
        if trip_during {
            event(&mut s, reset + NS, StackEvent::CattripSensorTrip);
        }
        static_clock(&mut s, reset + US);
        event(&mut s, release, StackEvent::ResetN { low: false });
        s.run_until(SimTime(reset)).unwrap();
        let held = if force { One } else { Zero };
        assert_eq!(s.cattrip(), held);
        s.drain_thermal_outputs();
        // A real trip in the hold drives HIGH at once and stays (6.6.2); the
        // Figure 5 hold only keeps the old level from being cleared
        // (design decision #13).
        s.run_until(SimTime(reset + NS)).unwrap();
        let during = if trip_during { One } else { held };
        assert_eq!(s.cattrip(), during);
        let tripped = if trip_during && held == Zero {
            vec![output(reset + NS, ThermalPin::Cattrip, One)]
        } else {
            vec![]
        };
        assert_eq!(s.drain_thermal_outputs(), tripped);
        for at in [
            reset + INIT6 - 1,
            reset + INIT6,
            reset + INIT6 + 1,
            release + INIT3 - 1,
        ] {
            s.run_until(SimTime(at)).unwrap();
            assert_eq!(
                s.cattrip(),
                during,
                "Figure5 holds even a LOW value, at {at}"
            );
            assert!(s.drain_thermal_outputs().is_empty());
        }
        let after = if trip_during { One } else { Zero };
        s.run_until(SimTime(release + INIT3)).unwrap();
        assert_eq!(s.cattrip(), after);
        let expected = if during == after {
            vec![]
        } else {
            vec![output(release + INIT3, ThermalPin::Cattrip, after)]
        };
        assert_eq!(s.drain_thermal_outputs(), expected);
        s.run_until(SimTime(release + INIT3 + 1)).unwrap();
        assert!(s.drain_thermal_outputs().is_empty());
        for ch in [0, 2] {
            assert_eq!(s.channel(ch).unwrap().mode_register(7).unwrap(), None);
            assert_eq!(
                s.channel(ch).unwrap().known_mode_bit(7, 7),
                Some(false),
                "Table18 default is a known bit in an unprogrammed MR"
            );
        }
    }
}

fn cold_stack() -> (Stack, u64, u64) {
    let mut c = mrs_config();
    c.startup = Startup::Reset;
    let mut s = stack(c);
    let on = 7 * NS;
    let release = on + 200 * US;
    event(
        &mut s,
        on,
        StackEvent::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
    );
    // Sensor during reset must not bypass the mandatory LOW interval.
    event(&mut s, on + NS, StackEvent::CattripSensorTrip);
    static_clock(&mut s, release - 10 * NS);
    event(&mut s, release, StackEvent::ResetN { low: false });
    (s, on, release)
}

#[test]
fn cold_cattrip_tinit6_and_tinit3_boundaries_plus_minus_one_fs() {
    let (mut s, on, release) = cold_stack();
    assert_eq!(s.cattrip(), X);
    s.drain_thermal_outputs();
    s.run_until(SimTime(on + INIT6 - 1)).unwrap();
    assert_eq!(s.cattrip(), X);
    assert!(s.drain_thermal_outputs().is_empty());
    s.run_until(SimTime(on + INIT6)).unwrap();
    assert_eq!(s.cattrip(), Zero);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![output(on + INIT6, ThermalPin::Cattrip, Zero)]
    );
    for at in [on + INIT6 + 1, release + INIT3 - 1] {
        s.run_until(SimTime(at)).unwrap();
        assert_eq!(s.cattrip(), Zero);
        assert!(s.drain_thermal_outputs().is_empty());
    }
    s.run_until(SimTime(release + INIT3)).unwrap();
    assert_eq!(s.cattrip(), One);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![output(release + INIT3, ThermalPin::Cattrip, One)]
    );
    s.run_until(SimTime(release + INIT3 + 1)).unwrap();
    assert!(s.drain_thermal_outputs().is_empty());
}

#[test]
fn cold_boundaries_wake_without_inputs_snapshot_preserves_undelivered_output_and_trip() {
    let (mut s, on, release) = cold_stack();
    s.run_until(SimTime(on + INIT6 - 1)).unwrap();
    let mut restored = Stack::from_snapshot_bytes(&s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
    let horizon = release + INIT3 + 123;
    s.run_until(SimTime(horizon)).unwrap();
    restored.run_until(SimTime(horizon)).unwrap();
    assert_eq!(
        s.snapshot_bytes(SNAP).unwrap(),
        restored.snapshot_bytes(SNAP).unwrap()
    );
    let outputs = s.drain_thermal_outputs();
    assert_eq!(outputs, restored.drain_thermal_outputs());
    assert_eq!(
        only(outputs, ThermalPin::Cattrip),
        vec![
            output(0, ThermalPin::Cattrip, X),
            output(on + INIT6, ThermalPin::Cattrip, Zero),
            output(release + INIT3, ThermalPin::Cattrip, One)
        ]
    );
}

#[test]
fn power_off_cancels_pending_thermal_boundaries_and_clears_sensor() {
    let (mut s, on, release) = cold_stack();
    // Advance until reset release, then power off before its pending tINIT3.
    s.run_until(SimTime(release)).unwrap();
    s.drain_thermal_outputs();
    event(&mut s, release + NS, StackEvent::PowerOff);
    s.run_until(SimTime(release + INIT3 + 1)).unwrap();
    assert_eq!(s.cattrip(), X);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![output(release + NS, ThermalPin::Cattrip, X)]
    );
    let again = release + INIT3 + 2 * NS;
    event(
        &mut s,
        again,
        StackEvent::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
    );
    static_clock(&mut s, again + 200 * US - 10 * NS);
    event(&mut s, again + 200 * US, StackEvent::ResetN { low: false });
    s.run_until(SimTime(again + 200 * US + INIT3 + 1)).unwrap();
    assert_eq!(s.cattrip(), Zero, "old sensor latch cleared by power-off");
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![output(again + INIT6, ThermalPin::Cattrip, Zero)]
    );
    assert!(on < release);
}

#[test]
fn pin_stack_snapshot_preserves_pending_bands_and_sensor_output() {
    let mut s = pin_stack(config(Base));
    s.thermal(SimTime(BASE / 2), thermal_band(Double)).unwrap();
    s.thermal(SimTime(BASE), thermal_band(Quadruple)).unwrap();
    s.thermal(SimTime(BASE + 17), ThermalEvidence::CattripSensorTrip)
        .unwrap();
    pin_step(&mut s, BASE / 2).unwrap();
    let mut restored =
        PinStack::from_snapshot_bytes(&s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
    for p in [&mut s, &mut restored] {
        pin_step(p, BASE + 10_000 + 100).unwrap();
        assert_eq!(p.temp(), [One, One]);
        assert_eq!(p.cattrip(), One);
        for ch in [0, 2] {
            deadlines(&p.channel(ch).unwrap().inspect_core(), 23 * BASE / 8);
        }
    }
    assert_eq!(
        s.snapshot_bytes(SNAP).unwrap(),
        restored.snapshot_bytes(SNAP).unwrap()
    );
    let outputs = s.drain_thermal_outputs();
    assert_eq!(outputs, restored.drain_thermal_outputs());
    assert!(outputs.contains(&output(BASE + 17, ThermalPin::Cattrip, One)));
}

#[test]
fn physical_mrs_force_and_unforce_record_commit_time_before_hold_confirmation() {
    let mut s = pin_stack(mrs_config());
    s.drain_thermal_outputs();
    for half in 2..=180 {
        let at = half * NS / 2;
        let channels = [0, 2]
            .into_iter()
            .map(|ch| {
                let mrs = [(20, 2, true), (40, 0, true), (60, 2, false), (80, 0, false)]
                    .into_iter()
                    .find(|(start, target, _)| {
                        *target == ch && (half == 2 * start || half == 2 * start + 1)
                    });
                // Table31: MR7 OP7，MA=00111；其余 OP=0。独立手工转写 R/F。
                let c = match mrs {
                    Some((start, _, force)) if half == 2 * start => [
                        Zero,
                        Zero,
                        Zero,
                        Zero,
                        Zero,
                        Zero,
                        if force { One } else { Zero },
                        One,
                    ],
                    Some(_) => [One, One, Zero, Zero, Zero, Zero, Zero, Zero],
                    None => [One; 8],
                };
                let mut drives: Vec<_> = (0..10).map(|i| drive(format!("R{i}"), One)).collect();
                drives.extend(
                    c.into_iter()
                        .enumerate()
                        .map(|(i, b)| drive(format!("C{i}"), b)),
                );
                drives.extend([drive("APAR", Zero), drive("ARFU", Zero)]);
                (ch, drives)
            })
            .collect();
        s.advance(PinStackStep {
            at: SimTime(at - 20_000),
            channels,
            ..Default::default()
        })
        .unwrap();
        s.advance(PinStackStep {
            at: SimTime(at),
            channels: [0, 2]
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
        pin_step(&mut s, at + 10_000).unwrap();
    }
    assert_eq!(s.cattrip(), Zero);
    assert_eq!(
        only(s.drain_thermal_outputs(), ThermalPin::Cattrip),
        vec![
            output(20 * NS + NS / 2, ThermalPin::Cattrip, One),
            output(80 * NS + NS / 2, ThermalPin::Cattrip, Zero),
        ]
    );
}

fn pin_reset_drive(s: &mut PinStack, at: u64, low: bool, power_stable: bool) {
    s.advance(PinStackStep {
        at: SimTime(at),
        power_stable,
        shared: vec![
            drive("RESET_n", if low { Zero } else { One }),
            drive("WRST_n", Zero),
        ],
        channels: [0, 2]
            .into_iter()
            .map(|ch| {
                // Table7: actual static CK before release; PDE/CNOP at release.
                let mut drives = vec![drive("CK_t", Zero), drive("CK_c", One)];
                drives.extend(
                    [One, Zero, One, Zero]
                        .into_iter()
                        .enumerate()
                        .map(|(i, b)| drive(format!("R{i}"), b)),
                );
                drives.extend((0..3).map(|i| drive(format!("C{i}"), One)));
                (ch, drives)
            })
            .collect(),
        ..Default::default()
    })
    .unwrap();
}

#[test]
fn pin_cold_start_outputs_at_tinit6_and_tinit3_without_clock_or_work() {
    let mut c = mrs_config();
    c.startup = Startup::Reset;
    let mut s = pin_stack(c);
    let on = 7 * NS;
    let release = on + 200 * US;
    assert_eq!(s.temp(), [X, X]);
    assert_eq!(s.cattrip(), X);
    s.drain_thermal_outputs();
    pin_reset_drive(&mut s, on, true, true);
    s.thermal(SimTime(on + NS), ThermalEvidence::CattripSensorTrip)
        .unwrap();
    for (at, expected) in [
        (on + INIT6 - 1, X),
        (on + INIT6, Zero),
        (on + INIT6 + 1, Zero),
    ] {
        pin_step(&mut s, at).unwrap();
        assert_eq!(s.cattrip(), expected);
    }
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![output(on + INIT6, ThermalPin::Cattrip, Zero)]
    );
    pin_reset_drive(&mut s, release, false, false);
    let mut restored =
        PinStack::from_snapshot_bytes(&s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
    for (at, expected) in [
        (release + INIT3 - 1, Zero),
        (release + INIT3, One),
        (release + INIT3 + 1, One),
    ] {
        pin_step(&mut s, at).unwrap();
        assert_eq!(s.cattrip(), expected);
    }
    // Restored path polls only once, so stage wake must not depend on host stepping.
    pin_step(&mut restored, release + INIT3 + 1).unwrap();
    let expected = vec![output(release + INIT3, ThermalPin::Cattrip, One)];
    assert_eq!(s.drain_thermal_outputs(), expected);
    assert_eq!(restored.drain_thermal_outputs(), expected);
    assert_eq!(s.temp(), [X, X]);
}

#[test]
fn pin_functional_reset_shows_a_new_trip_at_once_and_keeps_it() {
    // Design decision #13: a real trip during the reset
    // hold drives HIGH immediately and stays; the hold only keeps an older
    // level from being cleared. The test first pinned the delayed reading.
    let mut s = pin_stack(mrs_config());
    s.drain_thermal_outputs();
    let reset = NS;
    let release = reset + 2 * US;
    pin_reset_drive(&mut s, reset, true, false);
    s.thermal(SimTime(reset + NS), ThermalEvidence::CattripSensorTrip)
        .unwrap();
    pin_step(&mut s, reset + INIT6 + 1).unwrap();
    assert_eq!(s.cattrip(), One);
    assert_eq!(
        s.drain_thermal_outputs(),
        vec![output(reset + NS, ThermalPin::Cattrip, One)]
    );
    pin_reset_drive(&mut s, release, false, false);
    for at in [release + INIT3 - 1, release + INIT3 + 1] {
        pin_step(&mut s, at).unwrap();
        assert_eq!(s.cattrip(), One);
        assert!(s.drain_thermal_outputs().is_empty());
    }
}

#[test]
fn simulator_snapshot_with_fraction_and_future_switch_matches_continuous_execution() {
    let mut s = sim(Base);
    band(&mut s, BASE / 2, Double);
    band(&mut s, BASE, Quadruple);
    s.run_until(SimTime(BASE / 2 + 1)).unwrap();
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
    let due = 23 * BASE / 8;
    for model in [&mut s, &mut restored] {
        model.run_until(SimTime(due - 1)).unwrap();
        deadlines(&model.inspect(), due);
        assert!(
            model
                .run_until(SimTime(due + 1))
                .unwrap_err()
                .contains("refresh obligation")
        );
        assert_eq!(model.inspect().now, SimTime(due));
    }
    assert_eq!(
        s.snapshot_bytes(SNAP).unwrap(),
        restored.snapshot_bytes(SNAP).unwrap()
    );
}
