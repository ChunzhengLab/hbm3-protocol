//! JESD238B.01 sections 13.2–13.6, Tables 108/113/133 and Figure 100.
//! Normalized control events exercise the shell, not vendor MBIST internals.
use hbm3_model::{
    config::Config,
    contracts::Status,
    data_trust::UnknownCause,
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::{Instruction, MbistState, PortEvent, PortState},
    lifecycle::{InitAction, InitState},
    memory::{Beat, BurstAddress},
    pins::Logic,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn rising(select_wir: bool, capture: bool, shift: bool, input: Logic) -> PortEvent {
    PortEvent::Rising {
        select_wir,
        capture,
        shift,
        input,
    }
}
fn instruction_events(wir: u16) -> Vec<PortEvent> {
    let mut events = vec![rising(true, false, false, Logic::Zero)];
    for i in 0..13 {
        events.push(rising(
            true,
            false,
            true,
            if wir & (1 << i) == 0 {
                Logic::Zero
            } else {
                Logic::One
            },
        ));
    }
    events.push(PortEvent::Falling {
        select_wir: true,
        update: true,
    });
    events
}
fn load(port: &mut PortState, wir: u16) -> bool {
    let mut destructive = false;
    for (i, event) in instruction_events(wir).iter().enumerate() {
        destructive |= port
            .apply(SimTime(i as u64), "load", event)
            .unwrap()
            .destructive;
    }
    destructive
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
    })
    .unwrap();
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.features.push("mbist".into());
    c
}
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn address() -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    }
}

#[test]
fn instruction_shift_decode_and_channel_selection_use_thirteen_bits() {
    for channel in [0, 1, 15, 31] {
        let mut port = PortState::default();
        let destructive = load(&mut port, (channel << 8) | 6);
        assert_eq!(port.wir_value, (channel << 8) | 6);
        assert_eq!(
            port.instruction,
            Instruction::Mbist {
                channel_select: channel as u8
            }
        );
        assert_eq!(destructive, channel == 0 || channel == 31);
        assert_eq!(port.reset_required.is_some(), destructive);
        assert_eq!(
            port.mbist,
            if destructive {
                MbistState::VendorSpecific
            } else {
                MbistState::NotAccessed
            }
        );
    }
    for wir in [0x1006, 0x1c06, 0x0001, 0x0040] {
        let mut port = PortState::default();
        let mut events = instruction_events(wir);
        let update = events.pop().unwrap();
        for event in events {
            port.apply(SimTime(0), "shift", &event).unwrap();
        }
        let before = port.clone();
        assert!(port.apply(SimTime(0), "unsupported", &update).is_err());
        assert_eq!(port, before);
    }
    for wir in [0x0003, 0x0004, 0x000c, 0x001c, 0x003f] {
        let mut port = PortState::default();
        assert!(load(&mut port, 6));
        assert!(!load(&mut port, wir));
        assert_eq!(port.instruction, Instruction::Bypass);
        assert_eq!(port.wir_value, wir);
        assert!(port.reset_required.is_some());
    }
}

#[test]
fn wir_capture_unknown_input_and_select_transition_preserve_atomicity() {
    let mut port = PortState::default();
    port.apply(
        SimTime(0),
        "select",
        &rising(true, false, false, Logic::Zero),
    )
    .unwrap();
    let before = port.clone();
    port.apply(
        SimTime(1),
        "capture",
        &rising(true, true, false, Logic::One),
    )
    .unwrap();
    assert_eq!(port, before); // CaptureWR does not capture the WIR, section 13.4.
    // Shift the unknown serial input all the way into opcode bit 0.
    for i in 0..13 {
        port.apply(
            SimTime(2),
            "unknown",
            &rising(
                true,
                false,
                true,
                if i == 0 { Logic::X } else { Logic::Zero },
            ),
        )
        .unwrap();
    }
    let before = port.clone();
    assert!(
        port.apply(
            SimTime(3),
            "update",
            &PortEvent::Falling {
                select_wir: true,
                update: true
            }
        )
        .unwrap_err()
        .contains("indeterminate")
    );
    assert_eq!(port, before);
    assert!(
        port.apply(
            SimTime(4),
            "bad-select",
            &rising(false, false, true, Logic::One)
        )
        .is_err()
    );
    assert_eq!(port, before);
}

#[test]
fn bypass_ignores_unknown_channel_bits_but_mbist_requires_known_selection() {
    for opcode in [0u16, 6] {
        let mut port = PortState::default();
        port.apply(
            SimTime(0),
            "select",
            &rising(true, false, false, Logic::Zero),
        )
        .unwrap();
        for i in 0..13 {
            let bit = if i >= 8 {
                Logic::X
            } else if opcode & (1 << i) == 0 {
                Logic::Zero
            } else {
                Logic::One
            };
            port.apply(SimTime(1), "shift", &rising(true, false, true, bit))
                .unwrap();
        }
        let before = port.clone();
        let update = PortEvent::Falling {
            select_wir: true,
            update: true,
        };
        let result = port.apply(SimTime(2), "update", &update);
        if opcode == 0 {
            result.unwrap();
            assert_eq!(port.instruction, Instruction::Bypass);
            assert!(port.reset_required.is_none());
        } else {
            assert!(result.unwrap_err().contains("indeterminate"));
            assert_eq!(port, before);
        }
    }
}

#[test]
fn bypass_delays_one_bit_and_mbist_register_reports_vendor_unknown() {
    let mut port = PortState::default();
    assert_eq!(
        port.apply(SimTime(0), "shift", &rising(false, false, true, Logic::One))
            .unwrap()
            .state
            .serial_out,
        Logic::X
    );
    assert_eq!(
        port.apply(
            SimTime(1),
            "shift",
            &rising(false, false, true, Logic::Zero)
        )
        .unwrap()
        .state
        .serial_out,
        Logic::One
    );
    assert!(load(&mut port, 6));
    port.apply(
        SimTime(20),
        "data-select",
        &rising(false, false, false, Logic::Zero),
    )
    .unwrap();
    for event in [
        rising(false, true, false, Logic::One),
        rising(false, false, true, Logic::One),
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    ] {
        let report = port.apply(SimTime(21), "wdr", &event).unwrap();
        assert_eq!(report.state.serial_out, Logic::X);
        assert_eq!(report.state.mbist, MbistState::VendorSpecific);
        assert!(!report.ac_timing_checked);
        assert!(report.source.contains("113"));
    }
    port.apply(SimTime(22), "reset", &PortEvent::Reset).unwrap();
    assert_eq!(port.mbist, MbistState::Terminated { at: SimTime(22) });
    assert_eq!(port.instruction, Instruction::Bypass);
    assert!(port.reset_required.is_some());
    let before = port.clone();
    port.apply(
        SimTime(23),
        "ignored-clock",
        &rising(true, false, true, Logic::One),
    )
    .unwrap();
    assert_eq!(port, before);
    port.apply(SimTime(24), "release", &PortEvent::ReleaseReset)
        .unwrap();
    assert!(!port.reset_asserted);
    assert!(port.reset_required.is_some());
}

#[test]
fn mbist_cancels_unfinished_write_invalidates_data_and_requires_functional_reset() {
    const UPDATE: u64 = 104 * CK + 7 * CK / 8;
    let mut s = Simulator::new(config().validate().unwrap());
    let events = instruction_events(6);
    for (i, event) in events[..events.len() - 1].iter().enumerate() {
        issue(
            &mut s,
            i as u64 * CK,
            &format!("wir-{i}"),
            Command::TestPort {
                event: event.clone(),
            },
        );
    }
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "write",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    for index in 0..4 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(104 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: "write".into(),
                index,
                beat: Beat {
                    value: index.into(),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
    // Strictly before beat 4's deadline at 105 CK: a same-time wrapper update
    // would follow the missing-beat audit (docs/standards-and-limits.md same-time policy).
    issue(
        &mut s,
        UPDATE,
        "mbist",
        Command::TestPort {
            event: events.last().unwrap().clone(),
        },
    );
    s.run_until(SimTime(104 * CK + 3 * CK / 4)).unwrap();
    assert_eq!(s.read_memory(address())[0].known_mask, u32::MAX);
    let before = s.snapshot_bytes("mbist-test").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&before, "mbist-test").unwrap();
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(110 * CK)).unwrap();
        assert!(
            core.read_memory(address())
                .iter()
                .all(|b| b.known_mask == 0)
        );
        assert!(core.read_memory_evidence(address()).iter().all(
            |e| matches!(&e.unknown[0].cause, UnknownCause::Mbist { operation, at }
                if operation == "mbist" && *at == SimTime(UPDATE))
        ));
        let plan = &core.inspect().operations[0];
        assert!(plan.cancellation.is_some());
        assert!(
            plan.obligations[..4]
                .iter()
                .all(|o| o.status == Status::Confirmed)
        );
        assert!(
            plan.obligations[4..]
                .iter()
                .all(|o| matches!(o.status, Status::Cancelled { .. }))
        );
        let input = CommandInput {
            id: "next-read".into(),
            command: Command::Read {
                bank: bank(),
                column: 3,
            },
        };
        let query = core.evaluate(SimTime(130 * CK), &input).unwrap();
        assert_eq!(query.decision.status, DecisionStatus::NeedsAction);
        assert!(
            query
                .decision
                .blockers
                .iter()
                .any(|b| b.rule.source.contains("133"))
        );
        issue(
            core,
            111 * CK,
            "wrapper-reset",
            Command::TestPort {
                event: PortEvent::Reset,
            },
        );
        core.run_until(SimTime(112 * CK)).unwrap();
        assert_eq!(
            core.evaluate(SimTime(130 * CK), &input)
                .unwrap()
                .decision
                .status,
            DecisionStatus::NeedsAction
        );
        issue(
            core,
            113 * CK,
            "functional-reset",
            Command::Initialize {
                action: InitAction::FunctionalReset { wrst_low: true },
            },
        );
        core.run_until(SimTime(114 * CK)).unwrap();
        assert!(core.inspect().test_port.reset_required.is_none());
        assert_eq!(core.initialization_state(), InitState::ResetHeld);
        // Follow the existing digital functional-reset initialization contract;
        // only after this sequence can normal commands execute again.
        let release = 113 * CK + 1_000_000_000;
        let exit = release + 4_000_000_000_000;
        let mrs = exit + 200_000_000;
        for (at, id, action) in [
            (115 * CK, "static", InitAction::ClockStatic),
            (release, "release", InitAction::ReleaseReset),
            (release + CK, "pde", InitAction::DrivePdeCnop),
            (release + 3 * CK, "clock", InitAction::StartClock),
            (
                exit,
                "exit",
                InitAction::ExitPowerDown { wdqs_static: true },
            ),
        ] {
            issue(core, at, id, Command::Initialize { action });
        }
        for (address, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
            issue(
                core,
                mrs + address as u64 * 4 * CK,
                &format!("mr{address}"),
                Command::ModeRegisterSet {
                    address: address as u8,
                    value,
                },
            );
        }
        issue(
            core,
            mrs + 34 * CK,
            "ready",
            Command::Initialize {
                action: InitAction::Complete,
            },
        );
        issue(
            core,
            mrs + 35 * CK,
            "new-act",
            Command::Activate {
                bank: bank(),
                row: 7,
            },
        );
        core.run_until(SimTime(mrs + 37 * CK)).unwrap();
        assert_eq!(core.initialization_state(), InitState::Ready);
        assert_eq!(
            core.evaluate(SimTime(mrs + 47 * CK), &input)
                .unwrap()
                .decision
                .status,
            DecisionStatus::Allowed
        );
        assert!(
            core.read_memory(address())
                .iter()
                .all(|beat| beat.known_mask == 0)
        );
    }
    assert_eq!(
        s.snapshot_bytes("mbist-test").unwrap(),
        restored.snapshot_bytes("mbist-test").unwrap()
    );
}

#[test]
fn mbist_feature_is_explicit_and_unavailable_channel_preserves_mission_mode() {
    let mut disabled = config();
    disabled.features.retain(|f| f != "mbist");
    let mut s = Simulator::new(disabled.validate().unwrap());
    assert!(
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(0),
            commands: vec![CommandInput {
                id: "port".into(),
                command: Command::TestPort {
                    event: PortEvent::Reset
                },
            }],
            writes: vec![]
        })
        .unwrap_err()
        .contains("not enabled")
    );
    let mut s = Simulator::new(config().validate().unwrap());
    for (i, event) in instruction_events(0x0106).into_iter().enumerate() {
        issue(
            &mut s,
            i as u64 * CK,
            &format!("port-{i}"),
            Command::TestPort { event },
        );
    }
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    s.run_until(SimTime(72 * CK)).unwrap();
    assert!(s.inspect().test_port.reset_required.is_none());
    assert!(s.inspect().operations.is_empty());
    assert!(s.diagnostics().is_empty());
}
