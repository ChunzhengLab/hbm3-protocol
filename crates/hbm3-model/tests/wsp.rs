//! Physical WSP, Figures 100/106, Tables 106/113/133/134.
use hbm3_model::{
    config::{Config, Unit},
    contracts::Status,
    device::{BankKey, Command, CommandInput, InputBatch, WriteInput},
    ieee1500::{MbistState, PortEvent, PortReport},
    lifecycle::{InitAction, InitState},
    memory::{Beat, BurstAddress},
    pins::{Driver, Logic, PinDrive},
    types::SimTime,
    wsp::WspPinSession,
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-wsp.json")).unwrap()
}
fn session() -> WspPinSession {
    WspPinSession::new(config().validate().unwrap()).unwrap()
}
fn pin(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn bit(name: impl Into<String>, b: bool) -> PinDrive {
    pin(name, if b { Logic::One } else { Logic::Zero })
}
fn put(e: &mut Events, at: u64, name: &str, b: bool) {
    let ds = e.entry(at).or_default();
    if let Some(d) = ds.iter_mut().find(|d| d.pin == name) {
        d.value = if b { Logic::One } else { Logic::Zero };
    } else {
        ds.push(bit(name, b));
    }
}
fn waveform(opcode: u16, bits: u64) -> Events {
    let mut e = Events::new();
    e.insert(
        0,
        vec![
            bit("WRCK", false),
            bit("WRST_n", false),
            bit("SelectWIR", false),
            bit("CaptureWR", false),
            bit("ShiftWR", false),
            bit("UpdateWR", false),
            bit("WSI", false),
        ],
    );
    put(&mut e, 100 * NS, "WRST_n", true);
    for n in 0..=19 + bits {
        let rise = (110 + 20 * n) * NS;
        let fall = rise + 10 * NS;
        let selected = (3..=16).contains(&n);
        let capture = n == 18;
        let shift = (4..=16).contains(&n) || (19..19 + bits).contains(&n);
        let input = if (4..=16).contains(&n) {
            opcode & (1 << (n - 4)) != 0
        } else {
            true
        };
        e.entry(rise - 2 * NS).or_default().extend([
            bit("SelectWIR", selected),
            bit("CaptureWR", capture),
            bit("ShiftWR", shift),
            bit("WSI", input),
        ]);
        put(&mut e, rise, "WRCK", true);
        e.entry(rise + 600_000)
            .or_default()
            .extend([bit("CaptureWR", false), bit("ShiftWR", false)]);
        put(&mut e, fall - 2 * NS, "UpdateWR", n == 16);
        put(&mut e, fall, "WRCK", false);
        put(&mut e, fall + 600_000, "UpdateWR", false);
    }
    e
}
fn run(s: &mut WspPinSession, e: Events, through: u64) -> Result<(), String> {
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
fn issue(s: &mut WspPinSession, at: u64, id: &str, command: Command) {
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
fn write(s: &mut WspPinSession, at: u64, count: u8) {
    issue(
        s,
        (at / NS - 20) * NS,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    issue(
        s,
        at,
        "write",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    for index in 0..count {
        s.enqueue_batch(batch(
            at + 4 * NS + u64::from(index) * NS / 4,
            vec![],
            vec![WriteInput {
                transfer: "write".into(),
                index,
                beat: Beat {
                    value: 100 + u32::from(index),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        ))
        .unwrap();
    }
}
#[test]
fn physical_mbist_load_cancels_future_work_and_wrst_terminates_without_functional_reset() {
    let mut s = session();
    write(&mut s, 435 * NS, 5);
    let mut e = waveform(6, 0);
    put(&mut e, 450 * NS, "WRST_n", false);
    run(&mut s, e, 451 * NS).unwrap();
    let inspect = s.inspect_core();
    assert!(matches!(inspect.test_port.mbist,MbistState::Terminated {at} if at==SimTime(450*NS)));
    assert!(inspect.test_port.reset_required.is_some());
    assert!(s.read_memory(address()).iter().all(|b| b.known_mask == 0));
    let o = s.drain_observations();
    assert!(
        o.iter()
            .any(|o| o.kind == "OperationCancelled" && o.id == "write")
    );
    let reports: Vec<PortReport> = o
        .iter()
        .filter(|o| o.kind == "TestPortEvent")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect();
    assert!(reports.iter().any(|r| r.destructive && r.ac_timing_checked));
    assert!(inspect.transfers.is_empty());
    let plan = inspect.operations.iter().find(|p| p.id == "write").unwrap();
    assert!(
        plan.obligations[..5]
            .iter()
            .all(|o| o.status == Status::Confirmed)
    );
    assert!(
        plan.obligations[5..]
            .iter()
            .all(|o| matches!(o.status, Status::Cancelled { .. }))
    );
    assert_eq!(s.wso(), Logic::X);
}

#[test]
fn physical_mbist_then_functional_reset_initialization_and_write_read_returns_to_mission() {
    let mut s = session();
    write(&mut s, 435 * NS, 5);
    let mut e = waveform(6, 0);
    put(&mut e, 450 * NS, "WRST_n", false);
    let reset = 1_000 * NS;
    let release = reset + 1_000 * NS;
    let exit = release + 4_000_000_000_000;
    let mrs = exit + 200 * NS;
    for (at, id, action) in [
        (
            reset,
            "functional-reset",
            InitAction::FunctionalReset { wrst_low: true },
        ),
        (reset + 2 * NS, "static", InitAction::ClockStatic),
        (release, "release", InitAction::ReleaseReset),
        (release + NS, "pde", InitAction::DrivePdeCnop),
        (release + 3 * NS, "clock", InitAction::StartClock),
        (
            exit,
            "exit",
            InitAction::ExitPowerDown { wdqs_static: true },
        ),
        (mrs + 34 * NS, "ready", InitAction::Complete),
    ] {
        issue(&mut s, at, id, Command::Initialize { action });
    }
    for (address, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
        issue(
            &mut s,
            mrs + address as u64 * 4 * NS,
            &format!("mr{address}"),
            Command::ModeRegisterSet {
                address: address as u8,
                value,
            },
        );
    }
    issue(
        &mut s,
        mrs + 35 * NS,
        "new-act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    issue(
        &mut s,
        mrs + 47 * NS,
        "new-write",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    for index in 0..8 {
        s.enqueue_batch(batch(
            mrs + 51 * NS + u64::from(index) * NS / 4,
            vec![],
            vec![WriteInput {
                transfer: "new-write".into(),
                index,
                beat: Beat {
                    value: 200 + u32::from(index),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        ))
        .unwrap();
    }
    issue(
        &mut s,
        mrs + 67 * NS,
        "new-read",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    run(&mut s, e, mrs + 80 * NS).unwrap();
    let inspect = s.inspect_core();
    assert_eq!(inspect.initialization, InitState::Ready);
    assert!(inspect.test_port.reset_required.is_none());
    let read: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced" && o.id == "new-read")
        .collect();
    assert_eq!(read.len(), 8);
    for (i, o) in read.iter().enumerate() {
        let beat = o.beat.unwrap();
        assert_eq!(beat.known_mask, u32::MAX);
        assert_eq!(beat.value, 200 + i as u32);
    }
}
#[test]
fn asynchronous_reset_during_update_hold_preserves_earlier_mbist_and_cancels_late_wso() {
    let mut s = session();
    write(&mut s, 435 * NS, 5);
    let mut e = waveform(6, 0);
    put(&mut e, 440 * NS + 100_000, "WRST_n", false);
    run(&mut s, e, 441 * NS).unwrap();
    assert!(
        matches!(s.inspect_core().test_port.mbist,MbistState::Terminated {at} if at==SimTime(440*NS+100_000))
    );
    assert!(s.read_memory(address()).iter().all(|b| b.known_mask == 0));
    let outputs = s.drain_outputs();
    assert!(
        outputs
            .iter()
            .any(|o| o.at == SimTime(440 * NS + 100_000) && o.value == Logic::X)
    );
    assert!(!outputs.iter().any(|o| o.at.0 > 440 * NS + 100_000));
}
#[test]
fn capture_head_is_valid_before_first_shift_and_read_only_serial_input_is_ignored() {
    let mut s = session();
    issue(
        &mut s,
        160 * NS,
        "sensors",
        Command::TestPort {
            event: PortEvent::Sensors {
                readings: hbm3_model::ieee1500::SensorReadings {
                    global: Some(hbm3_model::ieee1500::TemperatureReading {
                        celsius: 58,
                        valid: true,
                    }),
                    by_sid: [None; 4],
                },
            },
        },
    );
    write(&mut s, 467 * NS, 8);
    issue(
        &mut s,
        484 * NS,
        "read",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    let mut e = waveform(0x0f, 10);
    // A read-only WDR ignores even an invalid WSI sample.
    e.insert(490 * NS + 100_000, vec![pin("WSI", Logic::X)]);
    run(&mut s, e, 711 * NS).unwrap();
    let outputs = s.drain_outputs();
    let bits: Vec<_> = (0..9)
        .map(|i| {
            outputs
                .iter()
                .find(|o| o.at == SimTime((480 + 20 * i) * NS + 200_000))
                .unwrap()
                .value
        })
        .collect();
    for (i, b) in bits.iter().enumerate() {
        assert_eq!(
            *b,
            if 197 & (1 << i) == 0 {
                Logic::Zero
            } else {
                Logic::One
            }
        );
    }
    // Check multiple exhausted bits: the first input is invalid, whereas
    // subsequent WSI samples are known '1'. Neither may be echoed by a RO WDR.
    for at in [660, 680, 700] {
        assert_eq!(
            outputs
                .iter()
                .find(|o| o.at == SimTime(at * NS + 200_000))
                .unwrap()
                .value,
            Logic::X
        );
    }
    let read: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(read.len(), 8);
    assert!(read.iter().all(|o| o.beat.unwrap().known_mask == u32::MAX));
    assert!(s.inspect_core().test_port.reset_required.is_none());
}
#[test]
fn reset_width_setup_initialization_and_clock_pulse_requirements_are_checked() {
    for case in 0..6 {
        let mut e = waveform(6, 0);
        let needle = match case {
            0 => {
                let d = e.remove(&(100 * NS)).unwrap();
                e.insert(99 * NS, d);
                "tWRSTL"
            }
            1 => {
                put(&mut e, 100 * NS + 500_000, "WRCK", true);
                "tSWRST"
            }
            2 => {
                put(&mut e, 148 * NS, "ShiftWR", true);
                "tWINIT1"
            }
            3 => {
                put(&mut e, 118 * NS, "WRCK", false);
                "tCKTPH/tCKTPL"
            }
            4 => {
                // Each pulse is >=9 ns, but the rising-to-rising period is 19 ns.
                put(&mut e, 129 * NS, "WRCK", true);
                "tCKTP below"
            }
            _ => {
                put(&mut e, 100 * NS, "WRCK", true);
                "tSWRST"
            }
        };
        let mut s = session();
        let err = run(&mut s, e, 511 * NS).unwrap_err();
        assert!(err.contains(needle), "{err}");
    }
}
#[test]
fn control_window_faults_stop_but_serial_faults_propagate_unknown_bits() {
    for case in 0..4 {
        let mut e = waveform(6, 0);
        match case {
            0 | 1 => put(
                &mut e,
                190 * NS + 200_000,
                if case == 1 { "WSI" } else { "ShiftWR" },
                case == 1,
            ),
            2 => {
                put(&mut e, 188 * NS, "ShiftWR", false);
                put(&mut e, 190 * NS - 500_000, "ShiftWR", true);
            }
            _ => {
                put(&mut e, 438 * NS, "UpdateWR", false);
                put(&mut e, 440 * NS - 500_000, "UpdateWR", true);
            }
        }
        let mut s = session();
        let err = run(&mut s, e, 511 * NS).unwrap_err();
        assert!(
            err.contains(if case == 1 {
                "indeterminate"
            } else {
                "control has unknown"
            }),
            "{err}"
        );
        assert_eq!(s.inspect_core().test_port.mbist, MbistState::NotAccessed);
    }
}
#[test]
fn select_changes_require_all_controls_inactive_in_actual_drive_batch() {
    let mut e = waveform(6, 0);
    put(&mut e, 190 * NS + 100_000, "SelectWIR", false);
    let mut s = session();
    let err = run(&mut s, e, 511 * NS).unwrap_err();
    assert!(err.contains("SelectWIR changes"), "{err}");
}
#[test]
fn partial_samples_shift_register_and_future_wso_survive_snapshot() {
    for boundary in [
        190 * NS + 200_000,
        430 * NS + 600_000,
        440 * NS + 600_000,
        440 * NS + 200_000,
    ] {
        let mut e = waveform(6, 0);
        if boundary == 440 * NS + 200_000 {
            put(&mut e, 440 * NS + 100_000, "WRST_n", false);
        }
        let mut s = session();
        run(&mut s, e.clone(), boundary).unwrap();
        s.drain_observations();
        s.drain_outputs();
        let mut r = WspPinSession::from_snapshot_bytes(
            &s.snapshot_bytes("physical-wsp").unwrap(),
            "physical-wsp",
        )
        .unwrap();
        let tail: Events = e.into_iter().filter(|(at, _)| *at > boundary).collect();
        run(&mut s, tail.clone(), 511 * NS).unwrap();
        run(&mut r, tail, 511 * NS).unwrap();
        assert_eq!(s.inspect_core(), r.inspect_core());
        assert_eq!(
            serde_json::to_value(s.drain_observations()).unwrap(),
            serde_json::to_value(r.drain_observations()).unwrap()
        );
        assert_eq!(
            serde_json::to_value(s.drain_outputs()).unwrap(),
            serde_json::to_value(r.drain_outputs()).unwrap()
        );
    }
}
#[test]
fn port_parameters_are_sourced_and_independent_of_mission_ck() {
    for case in 0..4 {
        let mut c = config();
        let wsp = c.wsp.as_mut().unwrap();
        match case {
            0 => wsp.period.value = 19 * NS,
            1 => wsp.reset_low.value = 99 * NS,
            2 => wsp.rising_setup.unit = Unit::CkCycles,
            _ => wsp.output_valid_max.evidence.locator.clear(),
        };
        assert!(c.validate().is_err());
    }
    let mut c = config();
    c.ck_period_fs = 2 * NS;
    assert_eq!(c.wsp.as_ref().unwrap().period.value, 20 * NS);
    c.validate().unwrap();
    // Zero setup/hold/output delays are permitted when explicitly sourced;
    // Table 134 does not supply a nonzero minimum for these fields.
    let mut c = config();
    let wsp = c.wsp.as_mut().unwrap();
    for p in [
        &mut wsp.reset_setup,
        &mut wsp.rising_setup,
        &mut wsp.rising_hold,
        &mut wsp.falling_setup,
        &mut wsp.falling_hold,
        &mut wsp.output_valid_max,
    ] {
        p.value = 0;
        p.evidence.locator = "explicit ideal zero-delay synthetic realization".into();
    }
    let mut s = WspPinSession::new(c.validate().unwrap()).unwrap();
    run(&mut s, waveform(6, 0), 511 * NS).unwrap();
    assert_eq!(s.inspect_core().test_port.mbist, MbistState::VendorSpecific);
}
/// Table 134 tOVWSO (note 5): WSO changes from a WIR/WBY/WDR shift become
/// valid that long after the falling WRCK edge. The profile declares the
/// vendor's maximum and the model drives the new value exactly then: with
/// 0.2 ns and 3 ns the same TEMPERATURE bits appear at falling + tOVWSO,
/// and before that WSO still shows the previous bit.
#[test]
fn wso_changes_exactly_tovwso_after_the_falling_wrck_edge() {
    let mut seen = vec![];
    for tov in [200_000u64, 3 * NS] {
        let mut c = config();
        c.wsp.as_mut().unwrap().output_valid_max.value = tov;
        let mut s = WspPinSession::new(c.validate().unwrap()).unwrap();
        issue(
            &mut s,
            160 * NS,
            "sensors",
            Command::TestPort {
                event: PortEvent::Sensors {
                    readings: hbm3_model::ieee1500::SensorReadings {
                        global: Some(hbm3_model::ieee1500::TemperatureReading {
                            celsius: 58,
                            valid: true,
                        }),
                        by_sid: [None; 4],
                    },
                },
            },
        );
        let e = waveform(0x0f, 10);
        // Second shift's falling edge at 500 ns; stop one fs before the new
        // value is due and check that WSO still holds the first bit.
        let falling = 500 * NS;
        run(&mut s, e.clone(), falling + tov - 1).unwrap();
        let before = s.wso();
        let tail: Events = e
            .into_iter()
            .filter(|(at, _)| *at > falling + tov - 1)
            .collect();
        run(&mut s, tail, 711 * NS).unwrap();
        let outputs = s.drain_outputs();
        let bits: Vec<_> = (0..9)
            .map(|i| {
                outputs
                    .iter()
                    .find(|o| o.at == SimTime((480 + 20 * i) * NS + tov))
                    .unwrap_or_else(|| panic!("tOVWSO {tov}: no WSO change for bit {i}"))
                    .value
            })
            .collect();
        // 58 C reads as 197 (as in the capture test above): bit 0 = 1.
        assert_eq!(before, bits[0], "tOVWSO {tov}");
        assert_ne!(bits[0], bits[1]);
        seen.push(bits);
    }
    assert_eq!(seen[0], seen[1]);
}
