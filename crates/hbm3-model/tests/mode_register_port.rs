//! §13.5.13/Tables 122/134: WDR layout, simultaneous effects and distinct clocks.
use hbm3_model::{
    config::{Config, Startup, Unit},
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ecc::{ReadOutcome, Severity},
    ieee1500::{Instruction, PortEvent},
    lifecycle::{InitAction, InitState},
    memory::Beat,
    pins::Logic,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap()
}
fn batch(at: u64) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
/// Enqueues `command` at `at` fs and runs the simulator (`issue` elsewhere only enqueues).
fn issue_and_run(s: &mut Simulator, at: u64, command: Command) -> Result<(), String> {
    let mut b = batch(at);
    b.commands.push(CommandInput {
        id: format!("cmd{at}"),
        command,
    });
    s.enqueue_batch(b)?;
    s.run_until(SimTime(at))
}
fn event(s: &mut Simulator, at: &mut u64, event: PortEvent) {
    issue_and_run(s, *at, Command::TestPort { event }).unwrap();
    *at += 1;
}
fn rising(select_wir: bool, capture: bool, shift: bool, input: Logic) -> PortEvent {
    PortEvent::Rising {
        select_wir,
        capture,
        shift,
        input,
    }
}
fn load(s: &mut Simulator, at: &mut u64, wir: u16) {
    event(s, at, rising(true, false, false, Logic::Zero));
    for bit in 0..13 {
        event(
            s,
            at,
            rising(
                true,
                false,
                true,
                if wir & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            ),
        );
    }
    event(
        s,
        at,
        PortEvent::Falling {
            select_wir: true,
            update: true,
        },
    );
    event(s, at, rising(false, false, false, Logic::Zero));
}
fn image(s: &Simulator) -> [u8; 16] {
    std::array::from_fn(|i| s.mode_register(i as u8).unwrap().unwrap_or(0))
}
fn shift_image(s: &mut Simulator, at: &mut u64, bytes: [u8; 16]) {
    for bit in 0..128 {
        event(
            s,
            at,
            rising(
                false,
                false,
                true,
                if bytes[bit / 8] & (1 << (bit % 8)) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            ),
        );
    }
}
fn update(s: &mut Simulator, at: &mut u64) -> u64 {
    let updated = *at;
    event(
        s,
        at,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
    updated
}
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn seed() -> Simulator {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_and_run(
        &mut s,
        0,
        Command::Activate {
            bank: bank(),
            row: 0,
        },
    )
    .unwrap();
    issue_and_run(
        &mut s,
        12 * CK,
        Command::Write {
            bank: bank(),
            column: 3,
        },
    )
    .unwrap();
    for i in 0..8 {
        let mut b = batch(16 * CK + i * CK / 4);
        b.writes.push(WriteInput {
            transfer: format!("cmd{}", 12 * CK),
            index: i as u8,
            beat: Beat {
                value: 100 + i as u32,
                known_mask: u32::MAX,
                metadata: None,
            },
            raw: None,
        });
        s.enqueue_batch(b).unwrap();
    }
    s.run_until(SimTime(30 * CK)).unwrap();
    s.drain_observations();
    s
}
fn read(s: &mut Simulator, at: u64, id: &str) {
    let mut b = batch(at);
    b.commands.push(CommandInput {
        id: id.into(),
        command: Command::Read {
            bank: bank(),
            column: 3,
        },
    });
    s.enqueue_batch(b).unwrap();
    let mut b = batch(at + CK);
    b.ecc_reads.push(ReadOutcome {
        transfer: id.into(),
        severity: Severity::Ne,
        output: None,
        ces_above_threshold: None,
        source: "synthetic NE observation".into(),
    });
    s.enqueue_batch(b).unwrap();
}
#[test]
fn dump_is_lsb_first_rfu_unknown_and_capture_preserves_memory() {
    let mut s = seed();
    let mut at = 31 * CK;
    load(&mut s, &mut at, 0x1f10);
    assert_eq!(
        s.inspect().test_port.instruction,
        Instruction::ModeRegisterDumpSet { channel_select: 31 }
    );
    event(&mut s, &mut at, rising(false, true, false, Logic::X));
    let expected = image(&s);
    let mut out = vec![];
    for _ in 0..128 {
        event(&mut s, &mut at, rising(false, false, true, Logic::Zero));
        out.push(s.inspect().test_port.serial_out);
    }
    for (address, mask) in [
        0xf7u8, 0xff, 0xff, 0xff, 0xff, 0x0f, 0x3f, 0xbb, 0x3f, 0xff, 0, 0xff, 0, 0, 0x7e, 0x7e,
    ]
    .into_iter()
    .enumerate()
    {
        for bit in 0..8 {
            assert_eq!(
                out[address * 8 + bit],
                if mask & (1 << bit) == 0 {
                    Logic::X
                } else if expected[address] & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
                "MR{address} OP{bit}"
            );
        }
    }
    assert!(s.inspect().test_port.reset_required.is_none());
    read(&mut s, 40 * CK, "rd");
    s.run_until(SimTime(50 * CK)).unwrap();
    let beats: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.id == "rd" && o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(beats.len(), 8);
    for (i, o) in beats.iter().enumerate() {
        assert_eq!(o.beat.unwrap().value, 100 + i as u32);
        assert_eq!(o.beat.unwrap().known_mask, u32::MAX);
    }
}
#[test]
fn set_keeps_inflight_read_snapshot_and_future_read_uses_new_latency() {
    let mut s = seed();
    read(&mut s, 40 * CK, "old");
    s.run_until(SimTime(41 * CK)).unwrap();
    let mut at = 42 * CK;
    load(&mut s, &mut at, 0x10);
    let mut bytes = image(&s);
    bytes[2] = 12;
    bytes[8] |= 1; // lockout input is read-only through WSP.
    shift_image(&mut s, &mut at, bytes);
    let applied = update(&mut s, &mut at);
    assert_eq!(s.mode_register(2).unwrap(), Some(12));
    assert_eq!(s.mode_register(8).unwrap().unwrap() & 1, 0);
    let mut snapshot =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("mr-port").unwrap(), "mr-port").unwrap();
    for model in [&mut s, &mut snapshot] {
        let candidate = CommandInput {
            id: "q".into(),
            command: Command::Read {
                bank: bank(),
                column: 3,
            },
        };
        let early = model
            .evaluate(SimTime(applied + 7 * CK - 1), &candidate)
            .unwrap();
        let block = early
            .decision
            .blockers
            .iter()
            .find(|b| b.rule.rule == "tUPDMRS")
            .unwrap();
        assert_eq!(block.status, DecisionStatus::BlockedUntil);
        assert_eq!(
            block.conditional_earliest_start,
            Some(SimTime(applied + 7 * CK))
        );
        assert_eq!(block.rule.parameters[0].value, 7 * CK);
        assert!(
            !model
                .evaluate(SimTime(applied + 7 * CK), &candidate)
                .unwrap()
                .decision
                .blockers
                .iter()
                .any(|b| b.rule.rule == "tUPDMRS")
        );
        assert!(
            !model
                .evaluate(
                    SimTime(44 * CK),
                    &CommandInput {
                        id: "nop".into(),
                        command: Command::ColumnNop
                    }
                )
                .unwrap()
                .decision
                .blockers
                .iter()
                .any(|b| b.rule.rule == "tUPDMRS")
        );
        read(model, 60 * CK, "new");
        model.run_until(SimTime(80 * CK)).unwrap();
        let obs = model.drain_observations();
        for (id, first) in [("old", 46 * CK), ("new", 72 * CK)] {
            let beats: Vec<_> = obs
                .iter()
                .filter(|o| o.id == id && o.kind == "ReadBeatProduced")
                .collect();
            assert_eq!(beats.len(), 8);
            assert_eq!(beats[0].at, SimTime(first));
            assert!(beats.iter().all(|o| o.beat.unwrap().known_mask == u32::MAX));
        }
    }
}
#[test]
fn update_between_a_command_first_edge_and_decode_is_indeterminate() {
    // §13.5.13 / Table 134 note 14 define only commands after the update;
    // a READ with first edge 42 CK decodes at 42.5 CK, across an UpdateWR at
    // 42 CK + 145 fs. Its mode binding is undefined: nothing is committed.
    let mut s = seed();
    read(&mut s, 42 * CK, "straddle");
    let mut at = 42 * CK + 1;
    load(&mut s, &mut at, 0x10);
    let mut bytes = image(&s);
    bytes[2] = 12;
    shift_image(&mut s, &mut at, bytes);
    assert!(at < 42 * CK + CK / 2);
    let error = issue_and_run(
        &mut s,
        at,
        Command::TestPort {
            event: PortEvent::Falling {
                select_wir: false,
                update: true,
            },
        },
    )
    .unwrap_err();
    assert!(error.contains("first edge and decode"), "{error}");
    assert_eq!(s.mode_register(2).unwrap(), Some(6));
}
#[test]
fn update_is_atomic_and_indeterminate_defined_fields_do_not_commit() {
    for mode in 0..3 {
        let mut c = config();
        c.features.push("ecc_engine_test".into());
        let mut s = Simulator::new(c.validate().unwrap());
        let mut at = 1;
        load(&mut s, &mut at, 0x10);
        let old = image(&s);
        let mut bytes = old;
        bytes[1] = 8;
        bytes[9] = if mode == 0 { 0x04 } else { 0 }; // ECCTM requires SEVR even through wrapper programming.
        if mode == 1 {
            bytes[15] = 0x41;
        } // final RFU bit invalid after earlier proposed changes.
        for bit in 0..128 {
            event(
                &mut s,
                &mut at,
                rising(
                    false,
                    false,
                    true,
                    if mode == 2 && bit == 16 {
                        Logic::X
                    } else if bytes[bit / 8] & (1 << (bit % 8)) == 0 {
                        Logic::Zero
                    } else {
                        Logic::One
                    },
                ),
            );
        }
        assert!(
            issue_and_run(
                &mut s,
                at,
                Command::TestPort {
                    event: PortEvent::Falling {
                        select_wir: false,
                        update: true
                    }
                }
            )
            .is_err()
        );
        assert_eq!(image(&s), old);
        assert!(s.inspect().test_port.reset_required.is_none());
    }
}
#[test]
fn capture_checks_tmrss_even_while_mrs_is_still_decoding() {
    for at in [1, 10 * CK - 1, 10 * CK] {
        let mut s = Simulator::new(config().validate().unwrap());
        let mut cursor = 1;
        load(&mut s, &mut cursor, 0x10);
        issue_and_run(
            &mut s,
            CK,
            Command::ModeRegisterSet {
                address: 2,
                value: 12,
            },
        )
        .unwrap();
        let result = issue_and_run(
            &mut s,
            CK + at,
            Command::TestPort {
                event: rising(false, true, false, Logic::X),
            },
        );
        if at < 10 * CK {
            assert!(result.unwrap_err().contains("tMRSS"));
        } else {
            result.unwrap();
        }
    }
}
#[test]
fn partial_wdr_snapshot_retains_bits_and_unavailable_channel_has_no_effects() {
    let mut s = Simulator::new(config().validate().unwrap());
    let mut at = 1;
    load(&mut s, &mut at, 0x10);
    let mut bytes = image(&s);
    bytes[1] = 8;
    bytes[2] = 15;
    for bit in 0..64 {
        event(
            &mut s,
            &mut at,
            rising(
                false,
                false,
                true,
                if bytes[bit / 8] & (1 << (bit % 8)) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            ),
        );
    }
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("partial").unwrap(), "partial").unwrap();
    for model in [&mut s, &mut restored] {
        let mut cursor = at;
        for bit in 64..128 {
            event(
                model,
                &mut cursor,
                rising(
                    false,
                    false,
                    true,
                    if bytes[bit / 8] & (1 << (bit % 8)) == 0 {
                        Logic::Zero
                    } else {
                        Logic::One
                    },
                ),
            );
        }
        update(model, &mut cursor);
        assert_eq!(model.mode_register(1).unwrap(), Some(8));
        assert_eq!(model.mode_register(2).unwrap(), Some(15));
    }
    let old = image(&s);
    at += 1000;
    load(&mut s, &mut at, 0x110);
    shift_image(&mut s, &mut at, [255; 16]);
    update(&mut s, &mut at);
    assert_eq!(image(&s), old);
}
fn awaiting() -> Simulator {
    let mut c = config();
    c.startup = Startup::Reset;
    let mut s = Simulator::new(c.validate().unwrap());
    for (at, action) in [
        (
            0,
            InitAction::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
        ),
        (CK, InitAction::ClockStatic),
        (200_000_000_000, InitAction::ReleaseReset),
        (200_001_000_000, InitAction::DrivePdeCnop),
        (200_003_000_000, InitAction::StartClock),
        (
            4_200_000_000_000,
            InitAction::ExitPowerDown { wdqs_static: true },
        ),
    ] {
        issue_and_run(&mut s, at, Command::Initialize { action }).unwrap();
    }
    s
}
#[test]
fn wrapper_programming_during_init_does_not_require_ca_tinit5_and_complete_waits() {
    let mut s = awaiting();
    let mut at = 4_200_001_000_000;
    issue_and_run(
        &mut s,
        at,
        Command::TestPort {
            event: PortEvent::ReleaseReset,
        },
    )
    .unwrap();
    at += 1;
    load(&mut s, &mut at, 0x10);
    let bytes = [4, 4, 6, 10, 20, 4, 0x12, 0, 0, 0, 0, 0, 0, 0, 0x40, 0x40];
    shift_image(&mut s, &mut at, bytes);
    update(&mut s, &mut at);
    assert_eq!(s.mode_register(1).unwrap(), Some(4));
    assert_eq!(s.initialization_state(), InitState::AwaitMrs);
    let mut early = s.snapshot();
    assert!(
        issue_and_run(
            &mut early,
            4_200_050_000_000,
            Command::Initialize {
                action: InitAction::Complete
            }
        )
        .unwrap_err()
        .contains("tINIT5")
    );
    issue_and_run(
        &mut s,
        4_200_200_000_000,
        Command::Initialize {
            action: InitAction::Complete,
        },
    )
    .unwrap();
    assert_eq!(s.initialization_state(), InitState::Ready);
    // Programming after tINIT5 must use the independent WSP delay, not tMOD.
    let mut late = awaiting();
    let mut at = 4_200_201_000_000;
    event(&mut late, &mut at, PortEvent::ReleaseReset);
    load(&mut late, &mut at, 0x10);
    shift_image(&mut late, &mut at, bytes);
    let applied = update(&mut late, &mut at);
    let mut early = late.snapshot();
    assert!(
        issue_and_run(
            &mut early,
            applied + 7 * CK - 1,
            Command::Initialize {
                action: InitAction::Complete
            }
        )
        .unwrap_err()
        .contains("tUPDMRS")
    );
    issue_and_run(
        &mut late,
        applied + 7 * CK,
        Command::Initialize {
            action: InitAction::Complete,
        },
    )
    .unwrap();
    assert_eq!(late.initialization_state(), InitState::Ready);
}
/// Unprogrammed MR9 after reset (docs/standards-and-limits.md): Table 21 marks OP2, OP4,
/// OP5 and OP7 default 0 and Table 55 ("Default All Disabled") gives OP6
/// ECSCEM default 0, so the dump reads those bits as 0; OP0/OP1/OP3 have no
/// default and read X. The register itself stays unprogrammed: completing
/// initialization still needs an explicit MR9 (section 6.9.4).
#[test]
fn reset_mr9_dump_reads_documented_defaults_including_ecscem() {
    let mut s = awaiting();
    let mut at = 4_200_001_000_000;
    event(&mut s, &mut at, PortEvent::ReleaseReset);
    load(&mut s, &mut at, 0x10);
    event(&mut s, &mut at, rising(false, true, false, Logic::Zero));
    let mut out = vec![];
    for _ in 0..128 {
        event(&mut s, &mut at, rising(false, false, true, Logic::Zero));
        out.push(s.inspect().test_port.serial_out);
    }
    for bit in 0..8 {
        let expected = if 0xf4 & (1 << bit) != 0 {
            Logic::Zero
        } else {
            Logic::X
        };
        assert_eq!(out[9 * 8 + bit], expected, "MR9 OP{bit}");
    }
    assert_eq!(s.mode_register(9).unwrap(), None);
}
#[test]
fn port_delay_requires_explicit_source_units_and_wrapper_configuration() {
    let mut c = config();
    c.mode_register_port.as_mut().unwrap().update_delay.unit = Unit::CkCycles;
    assert!(c.validate().is_err());
    let mut c = config();
    c.mode_register_port.as_mut().unwrap().update_delay.value = 0;
    assert!(c.validate().is_err());
    let mut c = config();
    c.features.retain(|f| f != "mbist");
    assert!(c.validate().is_err());
    let mut c = config();
    c.mode_register_port = None;
    let mut s = Simulator::new(c.validate().unwrap());
    let mut at = 1;
    event(&mut s, &mut at, rising(true, false, false, Logic::Zero));
    for bit in 0..13 {
        event(
            &mut s,
            &mut at,
            rising(
                true,
                false,
                true,
                if bit == 4 { Logic::One } else { Logic::Zero },
            ),
        );
    }
    assert!(
        issue_and_run(
            &mut s,
            at,
            Command::TestPort {
                event: PortEvent::Falling {
                    select_wir: true,
                    update: true
                }
            }
        )
        .unwrap_err()
        .contains("tUPDMRS")
    );
}

#[test]
fn wrapper_mr9_uses_existing_ecs_lock_and_reset_effects() {
    let mut s = seed();
    issue_and_run(
        &mut s,
        30 * CK + CK / 2,
        Command::Precharge { bank: bank() },
    )
    .unwrap();
    s.run_until(SimTime(42 * CK)).unwrap();
    let mut at = 43 * CK;
    load(&mut s, &mut at, 0x10);
    let mut bytes = image(&s);
    bytes[9] = 0x10;
    shift_image(&mut s, &mut at, bytes);
    update(&mut s, &mut at);
    issue_and_run(&mut s, 60 * CK, Command::RefreshAll { pc: 0 }).unwrap();
    let mut b = batch(65 * CK);
    b.ecs_cycles.push(hbm3_model::ecs::Cycle {
        id: "ecs".into(),
        trigger: format!("cmd{}", 60 * CK),
        started: SimTime(60 * CK),
        address: hbm3_model::memory::BurstAddress {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            row: 0,
            column: 3,
        },
        severity: Severity::Ces,
        corrected: None,
        source: "synthetic vendor cycle".into(),
    });
    s.enqueue_batch(b).unwrap();
    s.run_until(SimTime(66 * CK)).unwrap();
    assert!(s.inspect().ecs.modes_locked);
    let mut rejected = s.snapshot();
    let old = image(&s);
    let mut at = 67 * CK;
    bytes[1] = 8;
    bytes[9] = 0x30;
    shift_image(&mut rejected, &mut at, bytes);
    assert!(
        issue_and_run(
            &mut rejected,
            at,
            Command::TestPort {
                event: PortEvent::Falling {
                    select_wir: false,
                    update: true
                }
            }
        )
        .unwrap_err()
        .contains("ECS mode change")
    );
    assert_eq!(image(&rejected), old);
    let mut at = 67 * CK;
    bytes[9] = 0xb0;
    shift_image(&mut s, &mut at, bytes);
    update(&mut s, &mut at);
    assert_eq!(s.mode_register(9).unwrap(), Some(0x30));
    assert!(!s.inspect().ecs.modes_locked);
    assert_eq!(s.inspect().ecs.counters[0].current, 1);
}

#[test]
fn wrapper_arfm_change_cannot_bypass_existing_raa_precondition() {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-arfm.json")).unwrap();
    c.mode_register_port = config().mode_register_port;
    let mut s = Simulator::new(c.validate().unwrap());
    issue_and_run(
        &mut s,
        0,
        Command::Activate {
            bank: bank(),
            row: 0,
        },
    )
    .unwrap();
    s.run_until(SimTime(2 * CK)).unwrap();
    let mut at = 3 * CK;
    load(&mut s, &mut at, 0x10);
    let old = image(&s);
    let mut bytes = old;
    bytes[1] = 8;
    bytes[8] = 0x10;
    bytes[3] = 20;
    bytes[4] = 40;
    bytes[5] = 8;
    shift_image(&mut s, &mut at, bytes);
    assert!(
        issue_and_run(
            &mut s,
            at,
            Command::TestPort {
                event: PortEvent::Falling {
                    select_wir: false,
                    update: true
                }
            }
        )
        .unwrap_err()
        .contains("RAA")
    );
    assert_eq!(image(&s), old);
}
