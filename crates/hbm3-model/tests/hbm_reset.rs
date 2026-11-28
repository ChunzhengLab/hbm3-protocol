//! JESD238B.01 §13.5.3 Tables 111/112 and §4.3: WDR latch,
//! independent reset sources, tRES and mission-mode initialization recovery.
use hbm3_model::{
    config::Config,
    contracts::Status,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::{Instruction, MbistState, PortEvent, PortState},
    lifecycle::{InitAction, InitState},
    memory::{Beat, BurstAddress},
    pins::Logic,
    types::SimTime,
};
const CK: u64 = 1_000_000;
const TRES: u64 = 1_000_000_000;
fn edge(select_wir: bool, capture: bool, shift: bool, input: Logic) -> PortEvent {
    PortEvent::Rising {
        select_wir,
        capture,
        shift,
        input,
    }
}
fn instruction(wir: u16) -> Vec<PortEvent> {
    let mut events = vec![edge(true, false, false, Logic::Zero)];
    for bit in 0..13 {
        events.push(edge(
            true,
            false,
            true,
            if wir & (1 << bit) == 0 {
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
fn update() -> PortEvent {
    PortEvent::Falling {
        select_wir: false,
        update: true,
    }
}
fn issue(s: &mut Simulator, at: u64, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("event-{at}"),
            command,
        }],
        writes: vec![],
    })
    .unwrap();
}
fn port(s: &mut Simulator, at: u64, event: PortEvent) {
    issue(s, at, Command::TestPort { event });
}
fn control(s: &mut Simulator, at: u64, action: InitAction) {
    issue(s, at, Command::Initialize { action });
}
fn load(s: &mut Simulator, at: u64, wir: u16) {
    for (i, event) in instruction(wir).into_iter().enumerate() {
        port(s, at + i as u64 * CK, event);
    }
}
fn set(s: &mut Simulator, at: u64, bit: Logic) {
    port(s, at, edge(false, false, false, Logic::Zero));
    port(s, at + CK, edge(false, false, true, bit));
    port(s, at + 2 * CK, update());
}
fn core() -> Simulator {
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mbist.json")).unwrap();
    Simulator::new(c.validate().unwrap())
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
fn wdr_update_latches_reset_without_resetting_wrapper_and_ignores_channel_bits() {
    let mut p = PortState::default();
    for (i, event) in instruction(5).iter().enumerate() {
        let mut event = event.clone();
        // Global opcode 05h ignores even unknown channel-selection bits.
        if i >= 9
            && let PortEvent::Rising { input, .. } = &mut event
        {
            *input = Logic::X;
        }
        p.apply(SimTime(i as u64), "wir", &event).unwrap();
    }
    assert_eq!(p.instruction, Instruction::HbmReset);
    p.apply(
        SimTime(20),
        "select",
        &edge(false, false, false, Logic::Zero),
    )
    .unwrap();
    p.apply(SimTime(21), "shift", &edge(false, false, true, Logic::One))
        .unwrap();
    assert!(!p.hbm_reset);
    p.apply(
        SimTime(22),
        "capture",
        &edge(false, true, false, Logic::Zero),
    )
    .unwrap();
    let r = p.apply(SimTime(23), "update", &update()).unwrap();
    assert_eq!(r.functional_reset, Some(true));
    assert!(!r.ac_timing_checked);
    assert!(!p.reset_asserted);
    assert_eq!(p.instruction, Instruction::HbmReset);
    for event in instruction(0) {
        p.apply(SimTime(24), "bypass", &event).unwrap();
    }
    assert!(p.hbm_reset); // Not self-clearing, including across WIR changes.
    for event in instruction(5) {
        p.apply(SimTime(25), "reset", &event).unwrap();
    }
    p.apply(
        SimTime(26),
        "select",
        &edge(false, false, false, Logic::Zero),
    )
    .unwrap();
    p.apply(SimTime(27), "shift-x", &edge(false, false, true, Logic::X))
        .unwrap();
    let before = p.clone();
    assert!(
        p.apply(SimTime(28), "unknown", &update())
            .unwrap_err()
            .contains("indeterminate")
    );
    assert_eq!(p, before);
    p.apply(
        SimTime(29),
        "shift-zero",
        &edge(false, false, true, Logic::Zero),
    )
    .unwrap();
    assert!(p.hbm_reset);
    assert_eq!(
        p.apply(SimTime(30), "clear", &update())
            .unwrap()
            .functional_reset,
        Some(false)
    );
    assert_eq!(p.instruction, Instruction::HbmReset);
}

#[test]
fn both_reset_sources_must_clear_in_either_order() {
    // Table 112 (REF:13988–14015), by hand: RESET_n LOW / HBM_RESET 0 and 1
    // hold reset; HIGH / 1 holds reset; only HIGH / 0 leaves it (to the
    // initialization sequence, not straight to Ready).
    for external_first in [false, true] {
        let mut s = core();
        control(&mut s, 0, InitAction::FunctionalReset { wrst_low: true });
        port(&mut s, CK, PortEvent::ReleaseReset);
        load(&mut s, 2 * CK, 5);
        s.run_until(SimTime(19 * CK)).unwrap();
        // Row LOW / 0.
        assert!(!s.inspect().test_port.hbm_reset);
        assert_eq!(s.initialization_state(), InitState::ResetHeld);
        set(&mut s, 20 * CK, Logic::One);
        control(&mut s, 23 * CK, InitAction::ClockStatic);
        s.run_until(SimTime(23 * CK)).unwrap();
        // Row LOW / 1.
        assert!(s.inspect().test_port.hbm_reset);
        assert_eq!(s.initialization_state(), InitState::ResetHeld);
        let first = 22 * CK + TRES;
        if external_first {
            control(&mut s, first, InitAction::ReleaseReset);
            s.run_until(SimTime(first)).unwrap();
            // Row HIGH / 1 (asserted below).
            assert!(s.inspect().test_port.hbm_reset);
            set(&mut s, first + CK, Logic::Zero);
        } else {
            set(&mut s, first - 2 * CK, Logic::Zero);
            s.run_until(SimTime(first)).unwrap();
            assert!(!s.inspect().test_port.hbm_reset);
            control(&mut s, first + 3 * CK, InitAction::ReleaseReset);
        }
        assert_eq!(s.initialization_state(), InitState::ResetHeld);
        s.run_until(SimTime(first + 3 * CK)).unwrap();
        // Row HIGH / 0.
        assert!(!s.inspect().test_port.hbm_reset);
        assert_eq!(s.initialization_state(), InitState::PrechargedPowerDown);
        assert_eq!(s.inspect().test_port.instruction, Instruction::HbmReset);
        assert!(!s.inspect().test_port.reset_asserted);
    }
}

#[test]
fn external_reset_without_wrst_preserves_the_wrapper_latch_and_snapshot() {
    // R.1-6/30: Figure 5 / section 13.5.3, Table 111. RESET_n alone
    // cannot reset the WSP, clear its WDR or release a second reset source.
    let mut s = core();
    load(&mut s, 0, 5);
    set(&mut s, 20 * CK, Logic::One);
    control(
        &mut s,
        30 * CK,
        InitAction::FunctionalReset { wrst_low: false },
    );
    control(&mut s, 31 * CK, InitAction::ClockStatic);
    s.run_until(SimTime(40 * CK)).unwrap();
    assert!(s.inspect().test_port.hbm_reset);
    assert!(!s.inspect().test_port.reset_asserted);
    assert_eq!(s.inspect().test_port.instruction, Instruction::HbmReset);
    let mut restored = Simulator::from_snapshot_bytes(
        &s.snapshot_bytes("independent-reset").unwrap(),
        "independent-reset",
    )
    .unwrap();
    for model in [&mut s, &mut restored] {
        control(model, TRES + 30 * CK, InitAction::ReleaseReset);
        model.run_until(SimTime(TRES + 30 * CK)).unwrap();
        assert_eq!(model.initialization_state(), InitState::ResetHeld);
        assert!(model.inspect().test_port.hbm_reset);
        set(model, TRES + 40 * CK, Logic::Zero);
        model.run_until(SimTime(TRES + 42 * CK)).unwrap();
        assert_eq!(model.initialization_state(), InitState::PrechargedPowerDown);
    }
    assert_eq!(
        s.snapshot_bytes("independent-reset").unwrap(),
        restored.snapshot_bytes("independent-reset").unwrap()
    );
}

#[test]
fn tres_boundary_is_checked_for_the_wdr_bit_even_with_external_reset_held() {
    for external in [false, true] {
        for offset in [-1i64, 0, 1] {
            let mut s = core();
            if external {
                control(&mut s, 0, InitAction::FunctionalReset { wrst_low: true });
                port(&mut s, CK, PortEvent::ReleaseReset);
            }
            load(&mut s, 2 * CK, 5);
            set(&mut s, 20 * CK, Logic::One);
            control(&mut s, 23 * CK, InitAction::ClockStatic);
            let end = (22 * CK + TRES).checked_add_signed(offset).unwrap();
            set(&mut s, end - 2 * CK, Logic::Zero);
            let result = s.run_until(SimTime(end));
            if offset < 0 {
                assert!(result.unwrap_err().contains("tRES"));
                assert!(s.inspect().test_port.hbm_reset);
                assert_eq!(s.initialization_state(), InitState::ResetHeld);
            } else {
                result.unwrap();
                assert!(!s.inspect().test_port.hbm_reset);
                assert_eq!(
                    s.initialization_state(),
                    if external {
                        InitState::ResetHeld
                    } else {
                        InitState::PrechargedPowerDown
                    }
                );
            }
        }
    }
}

#[test]
fn a_later_external_reset_keeps_its_own_minimum_pulse_after_hbm_reset() {
    for offset in [-1i64, 0, 1] {
        let mut s = core();
        load(&mut s, 0, 5);
        set(&mut s, 20 * CK, Logic::One);
        control(&mut s, 23 * CK, InitAction::ClockStatic);
        let external = 22 * CK + TRES;
        control(
            &mut s,
            external,
            InitAction::FunctionalReset { wrst_low: true },
        );
        let release = (external + TRES).checked_add_signed(offset).unwrap();
        control(&mut s, release, InitAction::ReleaseReset);
        let result = s.run_until(SimTime(release));
        if offset < 0 {
            assert!(result.unwrap_err().contains("tPW_RESET"));
            assert_eq!(s.initialization_state(), InitState::ResetHeld);
        } else {
            result.unwrap();
            assert_eq!(s.initialization_state(), InitState::PrechargedPowerDown);
        }
        assert!(!s.inspect().test_port.hbm_reset);
        assert!(s.inspect().test_port.reset_asserted);
    }
}

#[test]
fn wrapper_reset_clears_hbm_reset_but_still_checks_pulse_and_static_ck() {
    for static_ck in [false, true] {
        let mut s = core();
        load(&mut s, 0, 5);
        set(&mut s, 20 * CK, Logic::One);
        if static_ck {
            control(&mut s, 23 * CK, InitAction::ClockStatic);
        }
        port(&mut s, 22 * CK + TRES, PortEvent::Reset);
        let result = s.run_until(SimTime(22 * CK + TRES));
        if static_ck {
            result.unwrap();
            assert_eq!(s.initialization_state(), InitState::PrechargedPowerDown);
            assert!(!s.inspect().test_port.hbm_reset);
            assert!(s.inspect().test_port.reset_asserted);
            assert_eq!(s.inspect().test_port.instruction, Instruction::Bypass);
        } else {
            assert!(result.unwrap_err().contains("CK static"));
            assert!(s.inspect().test_port.hbm_reset);
            assert!(!s.inspect().test_port.reset_asserted);
        }
    }
}

#[test]
fn mbist_then_hbm_reset_initialization_and_write_read_survive_snapshot() {
    let mut s = core();
    load(&mut s, 0, 6);
    load(&mut s, 16 * CK, 5);
    set(&mut s, 32 * CK, Logic::One);
    control(&mut s, 35 * CK, InitAction::ClockStatic);
    let release = 34 * CK + TRES;
    set(&mut s, release - 2 * CK, Logic::Zero);
    let exit = release + 4_000_000_000_000;
    let mrs = exit + 200_000_000;
    control(&mut s, release + CK, InitAction::DrivePdeCnop);
    control(&mut s, release + 3 * CK, InitAction::StartClock);
    control(
        &mut s,
        exit,
        InitAction::ExitPowerDown { wdqs_static: true },
    );
    for (address, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
        issue(
            &mut s,
            mrs + address as u64 * 4 * CK,
            Command::ModeRegisterSet {
                address: address as u8,
                value,
            },
        );
    }
    control(&mut s, mrs + 34 * CK, InitAction::Complete);
    issue(
        &mut s,
        mrs + 35 * CK,
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    let write = mrs + 47 * CK;
    issue(
        &mut s,
        write,
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    for index in 0..8 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(write + 4 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: format!("event-{write}"),
                index,
                beat: Beat {
                    value: 100 + u32::from(index),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
    issue(
        &mut s,
        write + 20 * CK,
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    s.run_until(SimTime(release - CK)).unwrap(); // WDR shift zero, update stage still one.
    assert!(s.inspect().test_port.hbm_reset);
    assert!(!s.inspect().test_port.reset_asserted);
    assert!(s.inspect().test_port.reset_required.is_none());
    assert_eq!(s.inspect().test_port.mbist, MbistState::VendorSpecific);
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("hbm-reset").unwrap(), "hbm-reset")
            .unwrap();
    for s in [&mut s, &mut restored] {
        s.run_until(SimTime(write + 30 * CK)).unwrap();
        assert_eq!(s.initialization_state(), InitState::Ready);
        assert_eq!(s.inspect().test_port.instruction, Instruction::HbmReset);
        assert_eq!(s.inspect().test_port.mbist, MbistState::VendorSpecific);
        assert!(!s.inspect().test_port.hbm_reset);
        assert_eq!(
            s.read_memory(address()).map(|b| b.value),
            [100, 101, 102, 103, 104, 105, 106, 107]
        );
        assert_eq!(
            s.drain_observations()
                .iter()
                .filter(|o| o.kind == "ReadBeatProduced")
                .count(),
            8
        );
    }
    assert_eq!(
        s.snapshot_bytes("hbm-reset").unwrap(),
        restored.snapshot_bytes("hbm-reset").unwrap()
    );
}

#[test]
fn hbm_reset_cancels_only_pending_write_obligations_and_preserves_confirmed_history() {
    let mut s = core();
    load(&mut s, 0, 5);
    port(&mut s, 15 * CK, edge(false, false, false, Logic::Zero));
    port(&mut s, 16 * CK, edge(false, false, true, Logic::One));
    issue(
        &mut s,
        70 * CK,
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    let write = 100 * CK;
    issue(
        &mut s,
        write,
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(104 * CK),
        commands: vec![],
        writes: vec![WriteInput {
            transfer: format!("event-{write}"),
            index: 0,
            beat: Beat {
                value: 123,
                known_mask: u32::MAX,
                ..Default::default()
            },
            raw: None,
        }],
    })
    .unwrap();
    port(&mut s, 104 * CK + CK / 8, update());
    s.run_until(SimTime(110 * CK)).unwrap();
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    assert_eq!(s.inspect().test_port.instruction, Instruction::HbmReset);
    let plan = &s.inspect().operations[0];
    assert_eq!(plan.obligations[0].status, Status::Confirmed);
    assert!(
        plan.obligations[1..]
            .iter()
            .all(|o| matches!(o.status, Status::Cancelled { .. }))
    );
    assert!(s.read_memory(address()).iter().all(|b| b.known_mask == 0));
    assert_eq!(s.mode_register(2).unwrap(), None);
}
