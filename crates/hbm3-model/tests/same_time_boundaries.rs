//! Same-time and late-confirmation boundaries (docs/standards-and-limits.md, "同刻与晚确认
//! 裁决"). Each test names its table row. Expected values follow that table
//! and the cited JESD238B.01 text; no core plan or decision answers them.
use hbm3_model::{
    config::Config,
    device::{BankKey, Command, CommandInput, InputBatch, Observation, Simulator, WriteInput},
    ieee1500::{Instruction, MbistState, PortEvent},
    lifecycle::{InitAction, InitState},
    memory::Beat,
    pins::{Driver, Logic, PinDrive},
    stack::{Stack, StackBatch, StackEvent, StackInput},
    types::SimTime,
    wsp::WspPinSession,
};
use std::collections::BTreeMap;

const CK: u64 = 1_000_000;
const NS: u64 = 1_000_000;

fn ap_config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.mrs = mrs.mrs;
    c.features.push("mrs".into());
    c
}
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn batch(at: u64, commands: Vec<CommandInput>, writes: Vec<WriteInput>) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands,
        writes,
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(batch(
        at,
        vec![CommandInput {
            id: id.into(),
            command,
        }],
        vec![],
    ))
    .unwrap();
}
fn beat(s: &mut Simulator, at: u64, transfer: &str, index: u8) {
    s.enqueue_batch(batch(
        at,
        vec![],
        vec![WriteInput {
            transfer: transfer.into(),
            index,
            beat: Beat {
                value: 0x55,
                known_mask: u32::MAX,
                ..Default::default()
            },
            raw: None,
        }],
    ))
    .unwrap();
}
fn reset() -> Command {
    Command::Initialize {
        action: InitAction::FunctionalReset { wrst_low: false },
    }
}
fn at(trace: &[Observation], kind: &str, time: u64) -> usize {
    trace
        .iter()
        .filter(|o| o.kind == kind && o.at.0 == time)
        .count()
}

/// Row "复位与同刻内部完成": §4.3 makes the functional reset asynchronous;
/// the project policy lets it precede every same-time device effect, so the
/// AP start and planned milestones of that instant are not recorded.
#[test]
fn reset_precedes_same_time_internal_completion() {
    let mut s = Simulator::new(ap_config().validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    // synthetic-ap: WL 4, WR 10, RAS 20 -> AP starts at 100 + 4 + 2 + 10.
    issue(
        &mut s,
        100 * CK,
        "wra",
        Command::WriteAuto {
            bank: bank(),
            column: 0,
        },
    );
    for i in 0..8u8 {
        beat(&mut s, 104 * CK + u64::from(i) * CK / 4, "wra", i);
    }
    let ap = 116 * CK;
    issue(&mut s, ap, "reset", reset());
    s.run_until(SimTime(ap + 10 * CK)).unwrap();
    let trace = s.drain_observations();
    assert_eq!(at(&trace, "AutoPrechargeStarted", ap), 0);
    assert_eq!(at(&trace, "FactConfirmed", ap), 0);
    assert_eq!(at(&trace, "OperationCancelled", ap), 1);
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    // Control: without the reset the AP starts exactly then.
    let mut s = Simulator::new(ap_config().validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "wra",
        Command::WriteAuto {
            bank: bank(),
            column: 0,
        },
    );
    for i in 0..8u8 {
        beat(&mut s, 104 * CK + u64::from(i) * CK / 4, "wra", i);
    }
    s.run_until(SimTime(ap + 10 * CK)).unwrap();
    assert_eq!(at(&s.drain_observations(), "AutoPrechargeStarted", ap), 1);
}

/// Row "复位与同刻采样／输出": outputs of the reset instant are not delivered,
/// earlier ones are kept (§4.1 step 2 drives outputs to defaults on reset).
#[test]
fn reset_suppresses_same_time_output_and_keeps_earlier_beats() {
    let mut s = Simulator::new(ap_config().validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    // RL 6: beats at 106, 106.25, 106.5, ...
    issue(
        &mut s,
        100 * CK,
        "read",
        Command::Read {
            bank: bank(),
            column: 0,
        },
    );
    let reset_at = 106 * CK + CK / 2;
    issue(&mut s, reset_at, "reset", reset());
    s.run_until(SimTime(110 * CK)).unwrap();
    let beats: Vec<u64> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .map(|o| o.at.0)
        .collect();
    assert_eq!(beats, vec![106 * CK, 106 * CK + CK / 4]);
}

/// Row "复位与同刻采样／输出": §4.3 lets other inputs be undefined during and
/// after the reset; evidence for work the reset cancelled is ignored and
/// recorded. Evidence for a transfer never accepted stays an input error.
#[test]
fn evidence_for_cancelled_work_is_ignored_but_unbound_evidence_is_an_error() {
    let mut s = Simulator::new(ap_config().validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "w",
        Command::Write {
            bank: bank(),
            column: 0,
        },
    );
    for i in 0..4u8 {
        beat(&mut s, 104 * CK + u64::from(i) * CK / 4, "w", i);
    }
    issue(&mut s, 105 * CK, "reset", reset());
    for i in 5..8u8 {
        beat(&mut s, 104 * CK + u64::from(i) * CK / 4, "w", i);
    }
    s.run_until(SimTime(110 * CK)).unwrap();
    let trace = s.drain_observations();
    assert_eq!(
        trace
            .iter()
            .filter(|o| o.kind == "InputIgnoredAfterCancellation" && o.id == "w")
            .count(),
        3
    );
    assert!(s.diagnostics().is_empty());
    let mut s = Simulator::new(ap_config().validate().unwrap());
    beat(&mut s, 104 * CK, "never-accepted", 0);
    assert!(s.run_until(SimTime(110 * CK)).is_err());
}

/// Row "输出／审计与同刻 WSP 取消": a destructive wrapper update (CHANNEL_ID,
/// Table 133) at the deadline of a missing WRITE beat follows the same-time
/// audit, so the missing-beat fault stands.
#[test]
fn same_time_wrapper_cancellation_keeps_the_same_time_missing_beat_fault() {
    let config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-channel-id.json")).unwrap();
    let mut s = Simulator::new(config.validate().unwrap());
    let mut t = 0;
    let mut port = |s: &mut Simulator, e: PortEvent| {
        issue(s, t, &format!("p-{t}"), Command::TestPort { event: e });
        s.run_until(SimTime(t)).unwrap();
        t += 1;
    };
    port(
        &mut s,
        PortEvent::Rising {
            select_wir: true,
            capture: false,
            shift: false,
            input: Logic::Zero,
        },
    );
    for bit in 0..13 {
        port(
            &mut s,
            PortEvent::Rising {
                select_wir: true,
                capture: false,
                shift: true,
                input: if 0x0b & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            },
        );
    }
    issue(
        &mut s,
        70 * CK,
        "a",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "w",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    for i in 0..4u8 {
        beat(&mut s, 104 * CK + u64::from(i) * CK / 4, "w", i);
    }
    // Beat 4 is due at 105 CK and never arrives; CHANNEL_ID updates then.
    issue(
        &mut s,
        105 * CK,
        "channel-id",
        Command::TestPort {
            event: PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        },
    );
    let error = s.run_until(SimTime(110 * CK)).unwrap_err();
    assert!(error.contains("missing BL8 beat 4"), "{error}");
}

/// Row "RESET_n 与 HBM_RESET 同刻交接": §13.5.3 forbids a release while either
/// source holds. A reset assertion and a same-time port update are separate
/// inputs: the reset precedes every same-time effect, the wrapper update
/// follows, and no release pulse or initialization start occurs.
#[test]
fn reset_sources_changing_together_never_produce_a_release() {
    let config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mbist.json")).unwrap();
    let mut s = Simulator::new(config.clone().validate().unwrap());
    let pair = batch(
        10 * CK,
        vec![
            CommandInput {
                id: "reset".into(),
                command: reset(),
            },
            CommandInput {
                id: "port".into(),
                command: Command::TestPort {
                    event: PortEvent::Falling {
                        select_wir: false,
                        update: true,
                    },
                },
            },
        ],
        vec![],
    );
    s.enqueue_batch(pair).unwrap();
    s.run_until(SimTime(11 * CK)).unwrap();
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "InitializationStateChanged" && o.detail != "ResetHeld")
    );
    let mut stack = Stack::new(BTreeMap::from([(0, config.clone()), (1, config)])).unwrap();
    stack
        .enqueue(StackBatch {
            at: SimTime(10 * CK),
            stack: vec![
                StackInput {
                    id: "reset".into(),
                    event: StackEvent::ResetN { low: true },
                },
                StackInput {
                    id: "port".into(),
                    event: StackEvent::Port(PortEvent::Falling {
                        select_wir: false,
                        update: true,
                    }),
                },
            ],
            channels: BTreeMap::new(),
        })
        .unwrap();
    stack.run_until(SimTime(11 * CK)).unwrap();
    for (_, channel) in stack.channels() {
        assert_eq!(channel.initialization_state(), InitState::ResetHeld);
    }
    assert!(
        !stack
            .drain_observations()
            .iter()
            .any(|(_, o)| o.kind == "InitializationStateChanged" && o.detail != "ResetHeld")
    );
}

type Events = BTreeMap<u64, Vec<PinDrive>>;
fn bit(name: &str, b: bool) -> PinDrive {
    PinDrive {
        pin: name.into(),
        driver: Driver::Controller,
        value: if b { Logic::One } else { Logic::Zero },
    }
}
fn put(e: &mut Events, at: u64, name: &str, b: bool) {
    let ds = e.entry(at).or_default();
    ds.retain(|d| d.pin != name);
    ds.push(bit(name, b));
}
/// Physical WSP load of `opcode` (pattern of tests/wsp.rs): the WIR update
/// is sampled on the WRCK falling edge at 440 ns.
fn wir_load(opcode: u16) -> Events {
    let mut e = Events::new();
    e.insert(
        0,
        [
            "WRCK",
            "WRST_n",
            "SelectWIR",
            "CaptureWR",
            "ShiftWR",
            "UpdateWR",
            "WSI",
        ]
        .into_iter()
        .map(|p| bit(p, false))
        .collect(),
    );
    put(&mut e, 100 * NS, "WRST_n", true);
    for n in 0..=19u64 {
        let rise = (110 + 20 * n) * NS;
        let fall = rise + 10 * NS;
        let input = (4..=16).contains(&n) && opcode & (1 << (n - 4)) != 0;
        let ds = e.entry(rise - 2 * NS).or_default();
        ds.extend([
            bit("SelectWIR", (3..=16).contains(&n)),
            bit("CaptureWR", false),
            bit("ShiftWR", (4..=16).contains(&n)),
            bit("WSI", input),
        ]);
        put(&mut e, rise, "WRCK", true);
        e.entry(rise + 600_000)
            .or_default()
            .extend([bit("ShiftWR", false)]);
        put(&mut e, fall - 2 * NS, "UpdateWR", n == 16);
        put(&mut e, fall, "WRCK", false);
        put(&mut e, fall + 600_000, "UpdateWR", false);
    }
    e
}
fn run_wsp(s: &mut WspPinSession, e: Events, through: u64) -> Result<(), String> {
    for (at, ds) in e.into_iter().filter(|(at, _)| *at <= through) {
        while let Some(next) = s.next_completion().filter(|n| n.0 < at) {
            s.advance(next, &[])?;
        }
        s.advance(SimTime(at), &ds)?;
    }
    while let Some(next) = s.next_completion().filter(|n| n.0 <= through) {
        s.advance(next, &[])?;
    }
    if s.external_frontier().is_none_or(|at| at.0 < through) {
        s.advance(SimTime(through), &[])?;
    }
    Ok(())
}

/// Rows "WRST_n 在 MBIST 更新 hold 窗口内到达" and "WRST_n 与 WRCK 更新恰好
/// 同刻": §13.3.4 makes WRST_n an asynchronous wrapper reset; Table 133 makes
/// an accepted MBIST destructive. An update sampled before WRST_n keeps its
/// destructive effect (tests/wsp.rs covers the hold window); at the very
/// instant of the update, the WRST_n level change comes first (project
/// policy), so the update lands on a reset wrapper and loads nothing.
#[test]
fn wrst_n_at_the_update_edge_discards_the_same_time_update() {
    let config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-wsp.json")).unwrap();
    for (wrst_at, expect_mbist) in [(440 * NS, false), (440 * NS + 100_000, true)] {
        let mut s = WspPinSession::new(config.clone().validate().unwrap()).unwrap();
        let mut e = wir_load(6);
        put(&mut e, wrst_at, "WRST_n", false);
        run_wsp(&mut s, e, 445 * NS).unwrap();
        let port = s.inspect_core().test_port;
        assert_eq!(port.instruction, Instruction::Bypass, "{wrst_at}");
        assert_eq!(
            matches!(port.mbist, MbistState::Terminated { .. }),
            expect_mbist,
            "WRST_n at {wrst_at}: {:?}",
            port.mbist
        );
        if !expect_mbist {
            assert_eq!(port.mbist, MbistState::NotAccessed);
        }
    }
}

/// Row "复位与同刻采样／输出", narrowed: only well-formed evidence at
/// a cancelled slot's own time is ignored. Misdirected, malformed or
/// mistimed evidence stays an input error whatever was cancelled.
#[test]
fn only_well_formed_on_time_evidence_for_cancelled_work_is_ignored() {
    let cancelled_write = |s: &mut Simulator| {
        issue(
            s,
            70 * CK,
            "act",
            Command::Activate {
                bank: bank(),
                row: 1,
            },
        );
        issue(
            s,
            100 * CK,
            "w",
            Command::Write {
                bank: bank(),
                column: 0,
            },
        );
        issue(s, 101 * CK, "reset", reset());
    };
    // Misdirected: a WRITE beat naming a cancelled READ.
    let mut s = Simulator::new(ap_config().validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "r",
        Command::Read {
            bank: bank(),
            column: 0,
        },
    );
    issue(&mut s, 101 * CK, "reset", reset());
    beat(&mut s, 104 * CK, "r", 0);
    assert!(s.run_until(SimTime(110 * CK)).is_err());
    // Mistimed: beat 0 of the cancelled WRITE is due at 104 CK, not 104.5.
    let mut s = Simulator::new(ap_config().validate().unwrap());
    cancelled_write(&mut s);
    beat(&mut s, 104 * CK + CK / 2, "w", 0);
    assert!(s.run_until(SimTime(110 * CK)).is_err());
    // Out of range index.
    let mut s = Simulator::new(ap_config().validate().unwrap());
    cancelled_write(&mut s);
    beat(&mut s, 104 * CK, "w", 200);
    assert!(s.run_until(SimTime(110 * CK)).is_err());
    // On time and well formed: ignored.
    let mut s = Simulator::new(ap_config().validate().unwrap());
    cancelled_write(&mut s);
    beat(&mut s, 104 * CK, "w", 0);
    s.run_until(SimTime(110 * CK)).unwrap();
    assert!(
        s.drain_observations()
            .iter()
            .any(|o| o.kind == "InputIgnoredAfterCancellation" && o.index == Some(0))
    );
}

/// Same row: a vendor ECC outcome (Table 59 evidence) for a READ the reset
/// cancelled, delivered no later than the READ's first data UI, is ignored;
/// one for an active READ is still checked as before.
#[test]
fn ecc_outcome_for_a_cancelled_read_is_ignored() {
    let config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ecc-read.json")).unwrap();
    let mut s = Simulator::new(config.validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "r",
        Command::Read {
            bank: bank(),
            column: 0,
        },
    );
    issue(&mut s, 101 * CK, "reset", reset());
    let mut input = batch(102 * CK, vec![], vec![]);
    input.ecc_reads.push(hbm3_model::ecc::ReadOutcome {
        transfer: "r".into(),
        severity: hbm3_model::ecc::Severity::Ne,
        output: None,
        ces_above_threshold: None,
        source: "synthetic vendor-engine result".into(),
    });
    s.enqueue_batch(input).unwrap();
    s.run_until(SimTime(110 * CK)).unwrap();
    assert!(
        s.drain_observations()
            .iter()
            .any(|o| o.kind == "InputIgnoredAfterCancellation" && o.id == "r")
    );
}
