//! Stack container and cross-channel couplings (docs/architecture.md). Sources:
//! CATTRIP Table 18 note 1, section 6.6.2, sections 4.1/4.3 and Figure 5
//! footnote 1; IEEE1500 selection section 13.2.3 and Table 108; ARFM section
//! 6.3.2.8; RESET_n/HBM_RESET sections 4.3 and 13.5.3. Synthetic parameters.
use hbm3_model::{
    config::Config,
    contracts::{FactRef, Status},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, WriteInput},
    ieee1500::{Instruction, PortEvent, SensorReadings, TemperatureReading},
    lifecycle::{InitAction, InitState},
    memory::Beat,
    pins::Logic,
    response::{Cause, DeviceConsequence, DiagnosticKind},
    stack::{ArfmAgreement, Stack, StackBatch, StackEvent, StackInput, T_INIT3_FS, T_INIT6_FS},
    types::SimTime,
};
use std::collections::BTreeMap;

const CK: u64 = 1_000_000;
const US: u64 = 1_000_000_000;

fn profile(text: &str) -> Config {
    serde_json::from_str(text).unwrap()
}
fn mbist() -> Config {
    profile(include_str!("../../../profiles/synthetic-mbist.json"))
}
fn stack(channels: &[u8], config: Config) -> Stack {
    Stack::new(channels.iter().map(|c| (*c, config.clone())).collect()).unwrap()
}
fn bank(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}

/// Inputs grouped per timestamp, as the stack requires.
#[derive(Default)]
struct Plan(BTreeMap<u64, StackBatch>);
impl Plan {
    fn batch(&mut self, at: u64) -> &mut StackBatch {
        self.0.entry(at).or_insert_with(|| StackBatch {
            at: SimTime(at),
            stack: vec![],
            channels: BTreeMap::new(),
        })
    }
    fn channel(&mut self, at: u64, channel: u8) -> &mut InputBatch {
        self.batch(at)
            .channels
            .entry(channel)
            .or_insert_with(|| InputBatch {
                at: SimTime(at),
                commands: vec![],
                writes: vec![],
                parities: vec![],
                ecc_reads: vec![],
                ecs_cycles: vec![],
            })
    }
    fn cmd(&mut self, at: u64, channel: u8, id: &str, command: Command) -> &mut Self {
        self.channel(at, channel).commands.push(CommandInput {
            id: id.into(),
            command,
        });
        self
    }
    fn device(&mut self, at: u64, id: &str, event: StackEvent) -> &mut Self {
        self.batch(at).stack.push(StackInput {
            id: id.into(),
            event,
        });
        self
    }
    fn port(&mut self, at: u64, event: PortEvent) -> &mut Self {
        self.device(at, &format!("port-{at}"), StackEvent::Port(event))
    }
    /// Shift a 13-bit WIR value and update it (section 13.4).
    fn load(&mut self, at: u64, wir: u16) -> u64 {
        self.port(at, rising(true, false, false, Logic::Zero));
        for bit in 0..13 {
            let value = if wir & (1 << bit) == 0 {
                Logic::Zero
            } else {
                Logic::One
            };
            self.port(at + (1 + bit) * CK, rising(true, false, true, value));
        }
        self.port(
            at + 14 * CK,
            PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        );
        at + 15 * CK
    }
    /// Load the WIR, return SelectWIR low on an idle edge (Figure 100), then
    /// capture the selected WDR.
    fn capture(&mut self, at: u64, wir: u16) -> u64 {
        let at = self.load(at, wir);
        self.port(at, rising(false, false, false, Logic::Zero));
        self.port(at + CK, rising(false, true, false, Logic::Zero));
        at + CK
    }
    fn submit(&mut self, s: &mut Stack) {
        for (_, batch) in std::mem::take(&mut self.0) {
            s.enqueue(batch).unwrap();
        }
    }
}
fn rising(select_wir: bool, capture: bool, shift: bool, input: Logic) -> PortEvent {
    PortEvent::Rising {
        select_wir,
        capture,
        shift,
        input,
    }
}
fn mrs(address: u8, value: u8) -> Command {
    Command::ModeRegisterSet { address, value }
}
fn resolves(s: &Stack, channel: u8, fact: &FactRef) -> bool {
    let state = s.channel(channel).unwrap().inspect();
    state.control_facts.iter().any(|f| &f.reference == fact)
        || state
            .operations
            .iter()
            .any(|p| p.id == fact.operation && p.facts.contains_key(&fact.fact))
}

#[test]
fn cattrip_is_the_or_of_every_channel_force_bit_and_a_sticky_sensor() {
    let mut s = stack(&[0, 1, 2], mbist());
    s.run_until(SimTime(10 * CK)).unwrap();
    assert_eq!(s.cattrip(), Logic::Zero, "no force bit and no sensor trip");
    // Table 18 note 1: channel c alone forces the shared pin.
    Plan::default()
        .cmd(20 * CK, 2, "force", mrs(7, 0x80))
        .cmd(60 * CK, 2, "unforce", mrs(7, 0))
        .submit(&mut s);
    s.run_until(SimTime(40 * CK)).unwrap();
    assert_eq!(s.cattrip(), Logic::One);
    for other in [0, 1] {
        assert_eq!(s.channel(other).unwrap().mode_register(7), Ok(Some(0)));
    }
    let force = s
        .facts()
        .iter()
        .rev()
        .find(|f| {
            matches!(
                f.event,
                hbm3_model::stack::StackFactEvent::CattripForce {
                    channel: 2,
                    forced: Some(true)
                }
            )
        })
        .expect("stack fact for the force bit");
    assert!(force.sources.iter().all(|(c, f)| resolves(&s, *c, f)));
    // Section 6.6.2: writing 0 releases a forced HIGH.
    s.run_until(SimTime(80 * CK)).unwrap();
    assert_eq!(s.cattrip(), Logic::Zero);
    // A sensor trip is sticky: later force/unforce cannot clear it.
    Plan::default()
        .device(100 * CK, "trip", StackEvent::CattripSensorTrip)
        .cmd(120 * CK, 0, "force0", mrs(7, 0x80))
        .cmd(160 * CK, 0, "unforce0", mrs(7, 0))
        .submit(&mut s);
    s.run_until(SimTime(200 * CK)).unwrap();
    assert_eq!(s.cattrip(), Logic::One);
}

/// Functional reset keeps the pre-reset CATTRIP value until tINIT3 after
/// release (Figure 5 footnote 1) and does not clear a sensor trip (4.3); only
/// power-off clears it (6.6.2); power-up drives LOW from tINIT6 (4.1).
#[test]
fn reset_holds_cattrip_until_tinit3_and_only_power_off_clears_the_trip() {
    for sensor in [false, true] {
        let mut s = stack(&[0, 1], mbist());
        let reset = 100 * CK;
        let release = reset + 2 * US;
        let mut plan = Plan::default();
        plan.cmd(20 * CK, 1, "force", mrs(7, 0x80));
        if sensor {
            plan.device(30 * CK, "trip", StackEvent::CattripSensorTrip);
        }
        plan.device(reset, "reset", StackEvent::ResetN { low: true });
        for channel in [0, 1] {
            plan.cmd(
                reset + US,
                channel,
                &format!("static{channel}"),
                Command::Initialize {
                    action: InitAction::ClockStatic,
                },
            );
        }
        plan.device(release, "release", StackEvent::ResetN { low: false });
        plan.submit(&mut s);
        s.run_until(SimTime(reset + CK)).unwrap();
        assert_eq!(s.cattrip(), Logic::One, "held at reset");
        for channel in [0, 1] {
            assert_eq!(
                s.channel(channel).unwrap().initialization_state(),
                InitState::ResetHeld
            );
        }
        s.run_until(SimTime(release + T_INIT3_FS - 1)).unwrap();
        assert_eq!(s.cattrip(), Logic::One, "held until the end of tINIT3");
        s.run_until(SimTime(release + T_INIT3_FS)).unwrap();
        // The force bit did not survive reset; only the sensor trip does.
        if sensor {
            assert_eq!(s.cattrip(), Logic::One);
        } else {
            assert_ne!(s.cattrip(), Logic::One, "force bit cleared by reset");
        }
        let now = release + T_INIT3_FS + CK;
        Plan::default()
            .device(now, "off", StackEvent::PowerOff)
            .device(
                now + US,
                "on",
                StackEvent::PowerStable {
                    reset_low: true,
                    wrst_low: true,
                },
            )
            .submit(&mut s);
        s.run_until(SimTime(now)).unwrap();
        assert_eq!(s.cattrip(), Logic::X, "unpowered");
        s.run_until(SimTime(now + US + T_INIT6_FS - 1)).unwrap();
        assert_eq!(s.cattrip(), Logic::X, "before tINIT6");
        s.run_until(SimTime(now + US + T_INIT6_FS)).unwrap();
        assert_eq!(
            s.cattrip(),
            Logic::Zero,
            "power-up drives LOW; trip cleared"
        );
        for channel in [0, 1] {
            assert_eq!(
                s.channel(channel).unwrap().initialization_state(),
                InitState::ResetHeld
            );
        }
    }
}
/// Section 13.2.3 / Table 108: every wrapper sees the same port inputs; only
/// selected channels capture, an unavailable channel drives WSO LOW, 1Fh
/// selects all and a global instruction gives identical output everywhere.
#[test]
fn wrapper_selection_acts_only_on_named_and_available_channels() {
    // DEVICE_ID bits 0-7 hold the declared model part number (Table 120).
    let identity = || profile(include_str!("../../../profiles/synthetic-device-id.json"));
    let shift_out = |s: &mut Stack, from: u64, bits: u64| -> BTreeMap<u8, Vec<Logic>> {
        let mut out: BTreeMap<u8, Vec<Logic>> = BTreeMap::new();
        for i in 0..bits {
            let at = from + i * CK;
            Plan::default()
                .port(at, rising(false, false, true, Logic::Zero))
                .submit(s);
            s.run_until(SimTime(at)).unwrap();
            for channel in 0..4 {
                out.entry(channel).or_default().push(s.wso(channel));
            }
        }
        out
    };
    // Channel b (1) selected; channels a and d available, c (2) absent.
    let mut s = stack(&[0, 1, 3], identity());
    let mut plan = Plan::default();
    let at = plan.capture(10 * CK, 0x0e | (1 << 8));
    plan.submit(&mut s);
    s.run_until(SimTime(at)).unwrap();
    let out = shift_out(&mut s, at + CK, 8);
    assert!(
        out[&1].iter().all(|b| *b != Logic::X),
        "selected channel captured"
    );
    assert!(
        out[&0].iter().all(|b| *b == Logic::X),
        "unselected ignores capture"
    );
    assert!(out[&3].iter().all(|b| *b == Logic::X));
    assert!(
        out[&2].iter().all(|b| *b == Logic::Zero),
        "absent channel WSO LOW"
    );
    for channel in [0, 1, 3] {
        assert_eq!(
            s.channel(channel).unwrap().test_port().instruction,
            Instruction::DeviceId { channel_select: 1 },
            "every wrapper decoded the same WIR"
        );
    }
    // Naming the absent channel: nobody responds.
    let mut s = stack(&[0, 1, 3], identity());
    let mut plan = Plan::default();
    let at = plan.capture(10 * CK, 0x0e | (2 << 8));
    plan.submit(&mut s);
    s.run_until(SimTime(at)).unwrap();
    let out = shift_out(&mut s, at + CK, 4);
    assert!(
        [0, 1, 3]
            .iter()
            .all(|c| out[c].iter().all(|b| *b == Logic::X))
    );
    // 1Fh and the global TEMPERATURE instruction: identical data everywhere.
    for (wir, sensors) in [(0x0e | (0x1f << 8), false), (0x0f, true)] {
        let mut s = stack(&[0, 1, 3], identity());
        let mut plan = Plan::default();
        if sensors {
            plan.port(
                5 * CK,
                PortEvent::Sensors {
                    readings: SensorReadings {
                        global: Some(TemperatureReading {
                            celsius: 85,
                            valid: true,
                        }),
                        by_sid: [None; 4],
                    },
                },
            );
        }
        let at = plan.capture(10 * CK, wir);
        plan.submit(&mut s);
        s.run_until(SimTime(at)).unwrap();
        // WSO is read after each shift: 8 reads cover the 9-bit register.
        let out = shift_out(&mut s, at + CK, 8);
        assert!(out[&0].iter().all(|b| *b != Logic::X), "{wir:#x}");
        assert_eq!(out[&0], out[&1]);
        assert_eq!(out[&0], out[&3]);
    }
}

/// Stack-wide inputs take effect in every channel or none: a WIR update one
/// channel cannot accept leaves every wrapper unchanged and stops the stack.
/// SELF_REP (1Ah) with group 1Ch is the vendor-group case: unsupported here.
#[test]
fn a_broadcast_rejected_by_one_channel_takes_effect_nowhere() {
    let with_port = profile(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ));
    let mut without = with_port.clone();
    without.mode_register_port = None;
    let mut s = Stack::new(BTreeMap::from([(0, with_port.clone()), (1, without)])).unwrap();
    let mut plan = Plan::default();
    plan.load(10 * CK, 0x10 | (0x1f << 8));
    plan.submit(&mut s);
    assert!(s.run_until(SimTime(40 * CK)).is_err());
    assert!(s.stopped());
    for channel in [0, 1] {
        assert_eq!(
            s.channel(channel).unwrap().test_port().instruction,
            Instruction::Bypass,
            "channel {channel} must not keep a partial broadcast"
        );
    }
    let d = s.diagnostics().last().unwrap();
    assert_eq!(d.channel, Some(1));
    assert_ne!(d.diagnostic.kind, DiagnosticKind::InternalError);
    // Vendor channel groups are not invented.
    let mut s = stack(&[0, 1], with_port);
    let mut plan = Plan::default();
    plan.load(10 * CK, 0x1a | (0x1c << 8));
    plan.submit(&mut s);
    assert!(s.run_until(SimTime(40 * CK)).is_err());
    assert!(
        s.diagnostics()
            .iter()
            .all(|d| d.diagnostic.evidence_complete || d.diagnostic.evidence_limit.is_some())
    );
    assert!(
        s.channels()
            .all(|(_, c)| c.test_port().instruction == Instruction::Bypass)
    );
}

/// Sections 4.3/13.5.3: RESET_n is shared; asserting it cancels pending work
/// in every channel at the same time and no ghost failure follows.
#[test]
fn reset_n_cancels_pending_work_in_every_channel_without_ghosts() {
    let config = profile(include_str!("../../../profiles/synthetic-ap.json"));
    let mut config = config;
    let mrs: Config = profile(include_str!("../../../profiles/synthetic-mrs.json"));
    config.mrs = mrs.mrs;
    config.features.push("mrs".into());
    let mut s = stack(&[0, 1], config);
    let wl = 4;
    let mut plan = Plan::default();
    for channel in [0, 1] {
        plan.cmd(
            70 * CK,
            channel,
            "act",
            Command::Activate {
                bank: bank(0, 0),
                row: 3,
            },
        );
    }
    plan.cmd(
        100 * CK,
        0,
        "write",
        Command::Write {
            bank: bank(0, 0),
            column: 1,
        },
    );
    plan.cmd(
        100 * CK,
        1,
        "read",
        Command::Read {
            bank: bank(0, 0),
            column: 1,
        },
    );
    // Only half of the WRITE's beats arrive before reset.
    for index in 0..4u8 {
        plan.channel((100 + wl) * CK + u64::from(index) * CK / 4, 0)
            .writes
            .push(WriteInput {
                transfer: "write".into(),
                index,
                beat: Beat {
                    value: 7,
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            });
    }
    let reset = (100 + wl + 1) * CK;
    plan.device(reset, "reset", StackEvent::ResetN { low: true });
    plan.submit(&mut s);
    s.run_until(SimTime(reset + 100 * CK)).unwrap();
    for channel in [0, 1] {
        let state = s.channel(channel).unwrap().inspect();
        assert_eq!(state.initialization, InitState::ResetHeld);
        assert!(!state.operations.is_empty());
        for plan in &state.operations {
            assert_eq!(
                plan.cancellation.as_ref().map(|c| c.0),
                Some(SimTime(reset))
            );
            assert!(
                plan.obligations
                    .iter()
                    .all(|o| !matches!(o.status, Status::Failed { .. }))
            );
        }
        assert!(s.channel(channel).unwrap().diagnostics().is_empty());
    }
    assert!(s.diagnostics().is_empty() && !s.stopped());
}

/// Section 6.3.2.8 requires the same RFM level on all channels; docs/architecture.md
/// reports (does not reject) a level-dependent command executed while known
/// levels disagree, judged on the pre-step snapshot.
#[test]
fn arfm_disagreement_is_reported_without_rejecting_and_same_time_order_is_irrelevant() {
    let config = profile(include_str!("../../../profiles/synthetic-arfm.json"));
    let act = |b: u8| Command::Activate {
        bank: bank(0, b),
        row: 1,
    };
    // Disagreement: channel 0 moves to level A, channel 1 activates.
    let mut s = stack(&[0, 1], config.clone());
    assert_eq!(s.arfm_agreement(), ArfmAgreement::Consistent(0));
    Plan::default()
        .cmd(20 * CK, 0, "level-a", mrs(8, 0x10))
        .cmd(40 * CK, 1, "act1", act(0))
        .submit(&mut s);
    s.run_until(SimTime(60 * CK)).unwrap();
    assert_eq!(
        s.arfm_agreement(),
        ArfmAgreement::Inconsistent(vec![(0, 1), (1, 0)])
    );
    assert_eq!(
        s.channel(1).unwrap().bank(bank(0, 0)),
        BankState::Active { row: 1 }
    );
    let reports: Vec<_> = s
        .diagnostics()
        .iter()
        .filter(|d| d.diagnostic.kind == DiagnosticKind::DeviceCoupling)
        .collect();
    assert_eq!(reports.len(), 1);
    let d = &reports[0].diagnostic;
    assert!(matches!(&d.consequence,
        DeviceConsequence::ArfmLevelMismatch { channel: 1, operation, levels }
            if operation == "act1" && levels == &vec![(0, 1), (1, 0)]));
    assert!(d.evidence_complete && d.evidence_limit.is_none());
    for cause in &d.causes {
        let Cause::ChannelFact { channel, fact } = cause else {
            panic!("stack causes are channel-qualified")
        };
        assert!(resolves(&s, *channel, fact), "{fact:?}");
    }
    assert!(!s.stopped());
    // Agreement: both channels at level A, then ACT on both: no report.
    let mut s = stack(&[0, 1], config.clone());
    Plan::default()
        .cmd(20 * CK, 0, "level-a", mrs(8, 0x10))
        .cmd(20 * CK, 1, "level-a", mrs(8, 0x10))
        .cmd(40 * CK, 0, "act0", act(0))
        .cmd(40 * CK, 1, "act1", act(0))
        .submit(&mut s);
    s.run_until(SimTime(60 * CK)).unwrap();
    assert!(s.diagnostics().is_empty());
    assert_eq!(s.arfm_agreement(), ArfmAgreement::Consistent(1));
    // Same commit time on independent clocks: MRS commits half a cycle of a
    // 2 ns CK after its start, ACT on its second rising edge of a 1 ns CK.
    // Both see the same pre-step snapshot, whichever channel runs first.
    let mut slow = config.clone();
    slow.ck_period_fs = 2 * CK;
    for (mrs_channel, act_channel) in [(0, 1), (1, 0)] {
        let mut s = Stack::new(BTreeMap::from([
            (mrs_channel, slow.clone()),
            (act_channel, config.clone()),
        ]))
        .unwrap();
        Plan::default()
            .cmd(40 * CK, mrs_channel, "level-a", mrs(8, 0x10))
            .cmd(40 * CK, act_channel, "act", act(0))
            .submit(&mut s);
        s.run_until(SimTime(60 * CK)).unwrap();
        let commits: Vec<u64> = s
            .drain_observations()
            .into_iter()
            .filter(|(_, o)| o.kind == "CommandCommitted")
            .map(|(_, o)| o.at.0)
            .collect();
        assert_eq!(commits, vec![41 * CK, 41 * CK], "same commit time");
        assert!(s.diagnostics().is_empty(), "{mrs_channel}->{act_channel}");
        // From the next step on, the disagreement is visible to an ACT.
        Plan::default()
            .cmd(70 * CK, act_channel, "act2", act(1))
            .submit(&mut s);
        s.run_until(SimTime(80 * CK)).unwrap();
        assert_eq!(s.diagnostics().len(), 1, "{mrs_channel}->{act_channel}");
    }
}

/// Sections 4.3/13.5.3: the global HBM_RESET instruction resets every channel
/// at once and is ORed with RESET_n; after both release, each channel
/// re-initializes through its own path (section 4.1 steps 3-6) and serves
/// READs again.
#[test]
fn hbm_reset_is_ored_with_reset_n_and_every_channel_recovers() {
    let mut s = stack(&[0, 2], mbist());
    let mut plan = Plan::default();
    let at = plan.load(10 * CK, 0x05);
    plan.port(at, rising(false, false, false, Logic::Zero));
    plan.port(at + CK, rising(false, false, true, Logic::One));
    let set = at + 2 * CK;
    plan.port(
        set,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
    plan.submit(&mut s);
    s.run_until(SimTime(set)).unwrap();
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().initialization_state(),
            InitState::ResetHeld,
            "channel {channel} reset by the global instruction"
        );
    }
    assert!(s.facts().iter().any(|f| matches!(
        f.event,
        hbm3_model::stack::StackFactEvent::HbmReset { asserted: true }
    )));
    // RESET_n pulses while HBM_RESET still holds: the OR keeps reset.
    let low = set + CK;
    let high = low + 2 * US;
    let clear = high + US;
    let mut plan = Plan::default();
    plan.device(low, "reset-low", StackEvent::ResetN { low: true });
    for channel in [0, 2] {
        plan.cmd(
            low + US,
            channel,
            "static",
            Command::Initialize {
                action: InitAction::ClockStatic,
            },
        );
    }
    plan.device(high, "reset-high", StackEvent::ResetN { low: false });
    plan.port(clear, rising(false, false, true, Logic::Zero));
    plan.port(
        clear + CK,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
    plan.submit(&mut s);
    s.run_until(SimTime(clear)).unwrap();
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().initialization_state(),
            InitState::ResetHeld
        );
    }
    let release = clear + CK;
    s.run_until(SimTime(release)).unwrap();
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().initialization_state(),
            InitState::PrechargedPowerDown
        );
    }
    // Per-channel re-initialization, as in tests/lifecycle.rs.
    let exit = release + T_INIT3_FS;
    let first_mrs = exit + 200_000_000;
    let mut plan = Plan::default();
    for channel in [0, 2] {
        let c = channel;
        plan.cmd(
            release + CK,
            c,
            "pde",
            Command::Initialize {
                action: InitAction::DrivePdeCnop,
            },
        );
        plan.cmd(
            release + 3 * CK,
            c,
            "clock",
            Command::Initialize {
                action: InitAction::StartClock,
            },
        );
        plan.cmd(
            exit,
            c,
            "exit",
            Command::Initialize {
                action: InitAction::ExitPowerDown { wdqs_static: true },
            },
        );
        for (address, value) in [4u8, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
            plan.cmd(
                first_mrs + address as u64 * 4 * CK,
                c,
                &format!("mr{address}"),
                mrs(address as u8, value),
            );
        }
        plan.cmd(
            first_mrs + 34 * CK,
            c,
            "ready",
            Command::Initialize {
                action: InitAction::Complete,
            },
        );
        let t = first_mrs + 35 * CK;
        plan.cmd(
            t,
            c,
            "act",
            Command::Activate {
                bank: bank(0, 0),
                row: 0,
            },
        );
        plan.cmd(
            t + 12 * CK,
            c,
            "read",
            Command::Read {
                bank: bank(0, 0),
                column: 0,
            },
        );
    }
    plan.submit(&mut s);
    s.drain_observations();
    s.run_until(SimTime(first_mrs + 60 * CK)).unwrap();
    let observations = s.drain_observations();
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().initialization_state(),
            InitState::Ready
        );
        assert_eq!(
            observations
                .iter()
                .filter(|(c, o)| *c == channel && o.kind == "ReadBeatProduced")
                .count(),
            8
        );
    }
}

/// A rolled-back broadcast step leaves no trace of the withdrawn work: the
/// committed trace shows nothing from that step, the attempt is kept apart
/// and marked withdrawn.
#[test]
fn withdrawn_broadcast_step_leaves_no_committed_trace() {
    let with_port = profile(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ));
    let mut without = with_port.clone();
    without.mode_register_port = None;
    let mut s = Stack::new(BTreeMap::from([(0, with_port), (1, without)])).unwrap();
    let mut plan = Plan::default();
    // WRCK runs half a CK off the mission clock (a normalized port event may
    // not share a channel's timestamp batch with a mission command).
    let update = plan.load(10 * CK + CK / 2, 0x10 | (0x1f << 8)) - CK;
    // Channel 0's MRS commits half a CK after its start: in the same step as
    // the WIR update that channel 1 rejects.
    plan.cmd(update - CK / 2, 0, "force", mrs(7, 0x80));
    plan.submit(&mut s);
    assert!(s.run_until(SimTime(update + 10 * CK)).is_err());
    let d = s.diagnostics().last().unwrap().clone();
    assert_eq!(d.channel, Some(1), "{}", d.diagnostic.message);
    assert!(d.withdrawn);
    assert!(
        d.attempt
            .iter()
            .any(|(c, o)| *c == 0 && o.id == "force" && o.kind == "CommandCommitted")
    );
    assert_eq!(s.channel(0).unwrap().mode_register(7), Ok(Some(0)));
    assert_eq!(s.cattrip(), Logic::Zero);
    let trace = s.drain_observations();
    assert!(
        !trace.iter().any(|(_, o)| o.at.0 >= update),
        "withdrawn step must not appear in the committed trace"
    );
}

/// Table 108: ECS_ERROR_LOG (18h) selects a single channel (0Fh-00h); 1Fh is
/// reserved for it, unlike DEVICE_ID or MODE_REGISTER_DUMP_SET.
#[test]
fn ecs_error_log_cannot_select_all_channels() {
    let config = profile(include_str!("../../../profiles/synthetic-ecs.json"));
    for (select, accepted) in [(0x1fu16, false), (1, true)] {
        let mut s = stack(&[0, 1], config.clone());
        let mut plan = Plan::default();
        let at = plan.load(10 * CK, 0x18 | (select << 8));
        plan.submit(&mut s);
        assert_eq!(s.run_until(SimTime(at)).is_ok(), accepted, "{select:#x}");
        if !accepted {
            assert!(
                s.diagnostics()
                    .iter()
                    .any(|d| d.diagnostic.message.contains("ECS log channel selection"))
            );
            assert!(
                s.channels()
                    .all(|(_, c)| c.test_port().instruction == Instruction::Bypass)
            );
        }
    }
}

/// A port event and a channel's mission command at the same timestamp are
/// independent inputs (docs/standards-and-limits.md same-time table): the mission work of
/// that time runs first, the wrapper operation after it.
#[test]
fn port_event_and_mission_command_share_a_timestamp() {
    let mut s = stack(&[0, 2], mbist());
    let mut plan = Plan::default();
    let at = 10 * CK;
    plan.cmd(
        at,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    plan.port(at, rising(true, false, false, Logic::Zero));
    plan.submit(&mut s);
    s.run_until(SimTime(at + CK)).unwrap();
    assert_eq!(
        s.channel(0).unwrap().bank(bank(0, 0)),
        BankState::Active { row: 7 }
    );
    // Both channels' wrappers took the port event; channel 0's ACT decoded.
    let observations = s.drain_observations();
    for channel in [0, 2] {
        assert!(
            observations
                .iter()
                .any(|(c, o)| *c == channel && o.kind == "TestPortEvent" && o.at == SimTime(at))
        );
    }
    assert!(
        observations
            .iter()
            .any(|(c, o)| *c == 0 && o.kind == "CommandCommitted" && o.id == "act")
    );
}

/// Section 13.5.3: RESET_n LOW and HBM_RESET are ORed. When one source ends
/// at the very time the other begins (or ends), the merged reset changes only
/// as the OR does: no zero-width release, and a joint end releases once.
#[test]
fn reset_n_and_hbm_reset_hand_over_at_the_same_time() {
    for joint_release in [false, true] {
        let mut s = stack(&[0, 2], mbist());
        let mut plan = Plan::default();
        let at = plan.load(10 * CK, 0x05);
        plan.port(at, rising(false, false, false, Logic::Zero));
        plan.port(at + CK, rising(false, false, true, Logic::One));
        let set = at + 2 * CK;
        plan.port(
            set,
            PortEvent::Falling {
                select_wir: false,
                update: true,
            },
        );
        let clear = set + 2 * US;
        plan.port(clear - CK, rising(false, false, true, Logic::Zero));
        if joint_release {
            plan.device(set + US, "reset-low", StackEvent::ResetN { low: true });
            for channel in [0, 2] {
                plan.cmd(
                    set + US + CK,
                    channel,
                    "static",
                    Command::Initialize {
                        action: InitAction::ClockStatic,
                    },
                );
            }
        }
        // At `clear` HBM_RESET ends; RESET_n either ends too or begins.
        plan.port(
            clear,
            PortEvent::Falling {
                select_wir: false,
                update: true,
            },
        );
        plan.device(
            clear,
            "reset",
            StackEvent::ResetN {
                low: !joint_release,
            },
        );
        if !joint_release {
            for channel in [0, 2] {
                plan.cmd(
                    clear + CK,
                    channel,
                    "static",
                    Command::Initialize {
                        action: InitAction::ClockStatic,
                    },
                );
            }
        }
        plan.submit(&mut s);
        s.run_until(SimTime(clear)).unwrap();
        let released: Vec<_> = s
            .drain_observations()
            .into_iter()
            .filter(|(_, o)| {
                o.kind == "InitializationStateChanged"
                    && o.at == SimTime(clear)
                    && o.detail != "ResetHeld"
            })
            .collect();
        for channel in [0, 2] {
            assert_eq!(
                s.channel(channel).unwrap().initialization_state(),
                if joint_release {
                    InitState::PrechargedPowerDown
                } else {
                    InitState::ResetHeld
                },
                "joint release {joint_release}, channel {channel}"
            );
        }
        if !joint_release {
            assert!(released.is_empty(), "no zero-width release: {released:?}");
        }
    }
}

/// RESET_n ends at the very time HBM_RESET begins: the merged reset (OR of
/// both sources, section 13.5.3) never deasserts, so there is no release and
/// no new reset start, only the hand-over of the source.
#[test]
fn hbm_reset_set_at_the_reset_n_release_keeps_the_merged_reset() {
    let mut s = stack(&[0, 2], mbist());
    let mut plan = Plan::default();
    let at = plan.load(10 * CK, 0x05);
    plan.port(at, rising(false, false, false, Logic::Zero));
    plan.port(at + CK, rising(false, false, true, Logic::One));
    let low = at + 2 * CK;
    plan.device(low, "reset-low", StackEvent::ResetN { low: true });
    for channel in [0, 2] {
        plan.cmd(
            low + CK,
            channel,
            "static",
            Command::Initialize {
                action: InitAction::ClockStatic,
            },
        );
    }
    let release = low + 2 * US;
    plan.device(release, "reset-high", StackEvent::ResetN { low: false });
    plan.port(
        release,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
    plan.submit(&mut s);
    s.run_until(SimTime(release - 1)).unwrap();
    s.drain_observations();
    s.run_until(SimTime(release)).unwrap();
    let observations = s.drain_observations();
    assert!(
        !observations
            .iter()
            .any(|(_, o)| o.kind == "InitializationStateChanged" && o.detail != "ResetHeld"),
        "{observations:?}"
    );
    for channel in [0, 2] {
        assert_eq!(
            s.channel(channel).unwrap().initialization_state(),
            InitState::ResetHeld
        );
        assert!(s.channel(channel).unwrap().test_port().hbm_reset);
    }
}

/// docs/architecture.md: in a step without common inputs each channel commits by its own
/// failure semantics; work a channel committed before the stack stopped is
/// part of the device view (here a CATTRIP force bit).
#[test]
fn a_channel_failure_without_common_inputs_keeps_committed_device_facts() {
    let mut s = stack(&[0, 1], mbist());
    Plan::default()
        .cmd(20 * CK, 0, "force", mrs(7, 0x80))
        .cmd(
            20 * CK,
            1,
            "orphan-read",
            Command::Read {
                bank: bank(0, 0),
                column: 0,
            },
        )
        .submit(&mut s);
    assert!(s.run_until(SimTime(40 * CK)).is_err());
    assert!(s.stopped());
    assert_eq!(s.channel(0).unwrap().mode_register(7), Ok(Some(0x80)));
    assert_eq!(s.cattrip(), Logic::One);
    assert!(s.facts().iter().any(|f| matches!(
        f.event,
        hbm3_model::stack::StackFactEvent::CattripForce {
            channel: 0,
            forced: Some(true)
        }
    )));
}

/// Table 120: CHANNEL_AVAILABLE bit 8 = a .. bit 23 = p is the stack's
/// topology, identical in every available channel's DEVICE_ID, and kept
/// across a power cycle (re-created channels).
#[test]
fn device_id_channel_available_is_the_stack_topology() {
    let identity = profile(include_str!("../../../profiles/synthetic-device-id.json"));
    let read = |s: &mut Stack, channel: u8| -> u64 {
        let mut plan = Plan::default();
        let at = plan.capture(10 * CK, 0x0e | (u16::from(channel) << 8));
        plan.submit(s);
        s.run_until(SimTime(at)).unwrap();
        let mut bits = vec![s.wso(channel)];
        for i in 1..24 {
            let at = at + i * CK;
            Plan::default()
                .port(at, rising(false, false, true, Logic::Zero))
                .submit(s);
            s.run_until(SimTime(at)).unwrap();
            bits.push(s.wso(channel));
        }
        bits[8..24].iter().enumerate().fold(0, |v, (i, b)| match b {
            Logic::One => v | (1 << i),
            Logic::Zero => v,
            other => panic!("bit {} is {other:?}", i + 8),
        })
    };
    for channel in [0, 4, 15] {
        let mut s = stack(&[0, 4, 15], identity.clone());
        assert_eq!(read(&mut s, channel), 0x8011, "channel {channel}");
    }
    let mut s = stack(&[2], identity);
    assert_eq!(read(&mut s, 2), 0x0004);
}
// Review finding: power-off rebuilds every channel from reset, which a
// Preinitialized profile without MRS timings cannot do. The step used to
// return that error half applied (its batch consumed, the repair lock set),
// with no diagnostic and the stack still "running". It is now refused like
// any other step: withdrawn, diagnosed with the channel, stopped.
#[test]
fn a_power_off_a_channel_cannot_restart_from_is_withdrawn_and_stops_the_stack() {
    let preinitialized = profile(include_str!("../../../profiles/synthetic.json"));
    assert!(preinitialized.mrs.is_none());
    let mut s = stack(&[0, 1], preinitialized);
    Plan::default()
        .cmd(
            0,
            0,
            "act",
            Command::Activate {
                bank: bank(0, 0),
                row: 7,
            },
        )
        .device(20 * CK, "off", StackEvent::PowerOff)
        .submit(&mut s);
    let error = s.run_until(SimTime(40 * CK)).unwrap_err();
    assert!(
        error.contains("channel 0 cannot restart from reset"),
        "{error}"
    );
    assert!(s.stopped());
    let last = s.diagnostics().last().unwrap();
    assert!(last.withdrawn);
    assert!(
        last.diagnostic
            .message
            .contains("cannot restart from reset")
    );
    // Nothing of the refused step is a fact.
    assert!(!s.facts().iter().any(|f| {
        f.reference.operation == "off"
            || matches!(f.event, hbm3_model::stack::StackFactEvent::Power { .. })
    }));
}
