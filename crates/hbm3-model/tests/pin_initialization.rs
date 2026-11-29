//! Actual §4.1/4.3 / Table7 evidence, with shared lifecycle acceptance.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::Observation,
    lifecycle::InitState,
    pins::{Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    types::{SimDuration, SimTime},
};
use serde::Deserialize;
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const RELEASE: u64 = 200_000 * NS;
const EXIT: u64 = RELEASE + 4_000_000 * NS;
#[derive(Clone, Deserialize)]
struct Input {
    at: SimTime,
    drives: Vec<PinDrive>,
    #[serde(default)]
    power_stable: bool,
}
type Events = BTreeMap<u64, Input>;
#[derive(Default)]
struct Log {
    observations: Vec<Observation>,
    pins: Vec<(u8, ReadPinSnapshot)>,
}
fn fixture(cold: bool) -> (ActPinSession, Events, u64) {
    let profile = if cold {
        include_str!("../../../profiles/synthetic-pin-powerup.json")
    } else {
        include_str!("../../../profiles/synthetic-pin-initialization.json")
    };
    let text = if cold {
        include_str!("../../../scenarios/pin-powerup-rw.jsonl")
    } else {
        include_str!("../../../scenarios/pin-wsp-mbist-reset-rw.jsonl")
    };
    let c: Config = serde_json::from_str(profile).unwrap();
    let mut lines = text.lines();
    let header: serde_json::Value = serde_json::from_str(lines.next().unwrap()).unwrap();
    let events = lines
        .map(|l| {
            let i: Input = serde_json::from_str(l).unwrap();
            (i.at.0, i)
        })
        .collect();
    (session(c), events, header["until_fs"].as_u64().unwrap())
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic physical initialization, Table7".into(),
    )
    .unwrap()
}
fn hbm_reset_fixture() -> (ActPinSession, Events, u64) {
    let config: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-pin-initialization.json"
    ))
    .unwrap();
    let mut lines = include_str!("../../../scenarios/pin-mbist-hbm-reset-rw.jsonl").lines();
    let header: serde_json::Value = serde_json::from_str(lines.next().unwrap()).unwrap();
    let inputs = lines
        .map(|line| {
            let input: Input = serde_json::from_str(line).unwrap();
            (input.at.0, input)
        })
        .collect();
    (
        session(config),
        inputs,
        header["until_fs"].as_u64().unwrap(),
    )
}
fn drive(e: &mut Events, at: u64, pin: &str, value: Logic) {
    let input = e.entry(at).or_insert(Input {
        at: SimTime(at),
        drives: vec![],
        power_stable: false,
    });
    input.drives.retain(|d| d.pin != pin);
    input.drives.push(PinDrive {
        pin: pin.into(),
        driver: hbm3_model::pins::Driver::Controller,
        value,
    });
}
fn load_physical_wir(e: &mut Events, update_at: u64, opcode: u16) {
    let first = update_at - 310 * NS;
    drive(e, first - 2 * NS, "WRST_n", Logic::One);
    drive(e, first - 2 * NS, "SelectWIR", Logic::One);
    for cycle in 0..16 {
        let rise = first + cycle * 20 * NS;
        if cycle >= 3 {
            drive(e, rise - 2 * NS, "SelectWIR", Logic::One);
            drive(e, rise - 2 * NS, "ShiftWR", Logic::One);
            drive(
                e,
                rise - 2 * NS,
                "WSI",
                if opcode & (1 << (cycle - 3)) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            );
            drive(e, rise + 600_000, "ShiftWR", Logic::Zero);
        }
        drive(e, rise, "WRCK", Logic::One);
        drive(e, rise + 10 * NS, "WRCK", Logic::Zero);
    }
    drive(e, update_at - 2 * NS, "UpdateWR", Logic::One);
    drive(e, update_at + 600_000, "UpdateWR", Logic::Zero);
}
fn step(s: &mut ActPinSession, at: u64, input: Option<Input>, log: &mut Log) -> Result<(), String> {
    let result = if let Some(i) = input {
        s.advance_with_power(SimTime(at), &i.drives, &[], &[], i.power_stable)
    } else {
        s.advance(SimTime(at), &[])
    };
    log.observations.extend(s.drain_observations());
    log.pins.extend(s.drain_read_pins());
    s.drain_wso();
    result
}
fn run(s: &mut ActPinSession, e: Events, until: u64, log: &mut Log) -> Result<(), String> {
    let mut last = None;
    for (at, i) in e.into_iter().filter(|(at, _)| *at <= until) {
        while let Some(n) = s.next_completion().filter(|n| n.0 < at) {
            assert!(
                last.is_none_or(|last| n.0 > last),
                "repeated completion {}",
                n.0
            );
            step(s, n.0, None, log)?;
            last = Some(n.0);
        }
        step(s, at, Some(i), log)?;
        last = Some(at);
    }
    while let Some(n) = s.next_completion().filter(|n| n.0 <= until) {
        assert!(
            last.is_none_or(|last| n.0 > last),
            "repeated completion {}",
            n.0
        );
        step(s, n.0, None, log)?;
        last = Some(n.0);
    }
    if last.is_none_or(|last| last < until) {
        step(s, until, None, log)?;
    }
    Ok(())
}
fn move_input(e: &mut Events, old: u64, new: u64) {
    let mut i = e.remove(&old).unwrap();
    i.at = SimTime(new);
    if let Some(existing) = e.get_mut(&new) {
        for drive in i.drives {
            existing
                .drives
                .retain(|old| old.pin != drive.pin || old.driver != drive.driver);
            existing.drives.push(drive);
        }
        existing.power_stable |= i.power_stable;
    } else {
        e.insert(new, i);
    }
}
fn known_reads(log: &Log, after: u64) {
    let read: Vec<_> = log
        .observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced" && o.at.0 > after)
        .collect();
    assert_eq!(read.len(), 16);
    for base in [100u32, 200] {
        for i in 0..8 {
            assert!(read.iter().any(
                |o| o.beat.unwrap().value == base + i && o.beat.unwrap().known_mask == u32::MAX
            ));
        }
    }
}
#[test]
fn actual_cold_start_waits_for_supplies_and_all_supported_registers_before_read_write() {
    let (mut s, e, until) = fixture(true);
    let mut log = Log::default();
    run(&mut s, e, until, &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Ready);
    known_reads(&log, EXIT + 258 * NS);
    assert!(
        log.observations
            .iter()
            .any(|o| o.kind == "InitializationStateChanged"
                && o.at == SimTime(EXIT + 258 * NS)
                && o.detail == "Ready")
    );
    assert!(
        log.pins
            .iter()
            .any(|(_, p)| p.at == SimTime(0) && p.pins["RDQS_t"].value == Logic::X)
    );
    assert!(log.pins.iter().any(|(_, p)| p.at == SimTime(100 * NS)
        && p.pins["RDQS_t"].value == Logic::Zero
        && p.pins["RDQS_c"].value == Logic::One
        && p.pins["DERR"].value == Logic::Zero));
    for a in [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 14, 15] {
        assert!(s.mode_register(a).unwrap().is_some());
    }
}
#[test]
fn physical_mbist_then_functional_reset_reinitializes_the_same_core_and_reads_new_writes() {
    let (mut s, e, until) = fixture(false);
    let mut log = Log::default();
    run(&mut s, e, until, &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Ready);
    assert!(s.inspect_core().test_port.reset_required.is_none());
    known_reads(&log, 4_001_718 * NS);
    assert!(
        log.observations
            .iter()
            .any(|o| o.kind == "InitializationAction"
                && o.at == SimTime(460 * NS)
                && o.detail.contains("FunctionalReset"))
    );
    assert!(
        log.observations
            .iter()
            .any(|o| o.kind == "TestPortEvent" && o.at == SimTime(440 * NS))
    );
}
#[test]
fn further_mode_programming_extends_the_pending_initialization_delay() {
    let (mut s, mut e, until) = fixture(true);
    for offset in [0, NS / 2] {
        let original = EXIT + 248 * NS - 20_000 + offset;
        let repeated = EXIT + 252 * NS - 20_000 + offset;
        let columns: Vec<_> = e[&original]
            .drives
            .iter()
            .filter(|d| d.pin.starts_with('C'))
            .cloned()
            .collect();
        let input = e.get_mut(&repeated).unwrap();
        input.drives.retain(|d| !d.pin.starts_with('C'));
        input.drives.extend(columns);
    }
    let boundary = EXIT + 261 * NS;
    let mut log = Log::default();
    run(&mut s, e.clone(), boundary, &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::AwaitMrs);
    let tail = e.into_iter().filter(|(at, _)| *at > boundary).collect();
    run(&mut s, tail, until, &mut log).unwrap();
    assert!(log.observations.iter().any(|o| {
        o.kind == "InitializationStateChanged"
            && o.at == SimTime(EXIT + 262 * NS)
            && o.detail == "Ready"
    }));
    known_reads(&log, EXIT + 262 * NS);
}
#[test]
fn reset_startup_without_physical_wsp_uses_the_same_initialization_path() {
    let (_, mut e, until) = fixture(true);
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    c.wsp = None;
    c.features.retain(|f| f != "mbist");
    for i in e.values_mut() {
        i.drives.retain(|d| {
            !matches!(
                d.pin.as_str(),
                "WRCK" | "SelectWIR" | "CaptureWR" | "ShiftWR" | "UpdateWR" | "WSI"
            )
        });
    }
    let mut s = session(c);
    let mut log = Log::default();
    run(&mut s, e, until, &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Ready);
    known_reads(&log, EXIT + 258 * NS);
}
/// A ready time the pin path can only learn after the core has closed it
/// (tMOD no longer than the MRS decode offset plus the input hold) must not
/// leave initialization silently stuck in AwaitMrs.
#[test]
fn initialization_ready_before_the_confirmation_frontier_is_an_explicit_error() {
    let (_, mut e, until) = fixture(true);
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    c.wsp = None;
    c.features.retain(|f| f != "mbist");
    c.mrs.as_mut().unwrap().mode_delay.value = 500_000;
    for i in e.values_mut() {
        i.drives.retain(|d| {
            !matches!(
                d.pin.as_str(),
                "WRCK" | "SelectWIR" | "CaptureWR" | "ShiftWR" | "UpdateWR" | "WSI"
            )
        });
    }
    let mut s = session(c);
    let err = run(&mut s, e, until, &mut Log::default()).unwrap_err();
    assert!(err.contains("confirmation frontier"), "{err}");
    assert_ne!(s.inspect_core().initialization, InitState::Ready);
}
/// §4.1 step 3 / Table 7: PDE/CNOP may already be driven while RESET_n is
/// LOW; the levels sampled together with the release are evaluated after it
/// (docs/architecture.md Release region), not rejected as preceding it.
#[test]
fn pde_cnop_driven_before_the_reset_release_is_accepted_with_it() {
    let (mut s, mut e, _) = fixture(true);
    move_input(&mut e, 200_001_000_000, 199_980_000_000);
    let until = 200_002_000_000;
    let e: Events = e.into_iter().filter(|(at, _)| *at <= until).collect();
    run(&mut s, e, until, &mut Log::default()).unwrap();
    assert_eq!(
        s.inspect_core().initialization,
        InitState::PrechargedPowerDown
    );
}

#[test]
fn initialization_counterexamples_do_not_manufacture_timing_or_strobe_evidence() {
    for case in 0..9 {
        let (mut s, mut e, until) = fixture(true);
        let expected = match case {
            0 => {
                move_input(&mut e, RELEASE, RELEASE - 1);
                "tINIT1"
            }
            1 => {
                move_input(&mut e, RELEASE - 20 * NS, RELEASE - 9 * NS);
                "tINIT2"
            }
            2 => {
                move_input(&mut e, RELEASE, RELEASE + 1);
                "tINIT3"
            }
            3 => {
                for t in [
                    EXIT - 11 * NS,
                    EXIT - 11 * NS + NS / 2,
                    EXIT - 10 * NS,
                    EXIT - 10 * NS + NS / 2,
                ] {
                    e.get_mut(&t)
                        .unwrap()
                        .drives
                        .retain(|d| !d.pin.starts_with("CK_"));
                }
                "tINIT4"
            }
            4 => {
                move_input(&mut e, RELEASE + NS, EXIT - 12 * NS + 1);
                "tINIT7"
            }
            5 => {
                for t in [EXIT + 200 * NS - 20_000, EXIT + 200 * NS + NS / 2 - 20_000] {
                    move_input(&mut e, t, t - NS);
                }
                "initialization"
            }
            6 => {
                e.get_mut(&(EXIT - 20_000))
                    .unwrap()
                    .drives
                    .iter_mut()
                    .filter(|d| d.pin == "WDQS0_c")
                    .for_each(|d| d.value = Logic::Zero);
                "static WDQS"
            }
            7 => {
                e.insert(
                    EXIT + 1,
                    Input {
                        at: SimTime(EXIT + 1),
                        drives: vec![PinDrive {
                            pin: "R0".into(),
                            driver: hbm3_model::pins::Driver::Controller,
                            value: Logic::Zero,
                        }],
                        power_stable: false,
                    },
                );
                "PDE"
            }
            _ => {
                for (offset, values) in [
                    (15 * NS, [Logic::X, Logic::X]),
                    (9 * NS, [Logic::Zero, Logic::One]),
                ] {
                    let at = RELEASE - offset;
                    e.insert(
                        at,
                        Input {
                            at: SimTime(at),
                            drives: ["CK_t", "CK_c"]
                                .into_iter()
                                .zip(values)
                                .map(|(pin, value)| PinDrive {
                                    pin: pin.into(),
                                    driver: hbm3_model::pins::Driver::Controller,
                                    value,
                                })
                                .collect(),
                            power_stable: false,
                        },
                    );
                }
                "tINIT2"
            }
        };
        let error = run(&mut s, e, until, &mut Log::default()).unwrap_err();
        assert!(error.contains(expected), "case {case}: {error}");
        assert!(s.stopped());
    }
    let (mut s, mut e, until) = fixture(false);
    move_input(&mut e, 1460 * NS, 1460 * NS - 1);
    assert!(
        run(&mut s, e, until, &mut Log::default())
            .unwrap_err()
            .contains("tPW_RESET")
    );
}
#[test]
fn missing_supported_register_does_not_allow_automatic_ready() {
    let (mut s, mut e, until) = fixture(true);
    for t in [EXIT + 228 * NS - 20_000, EXIT + 228 * NS + NS / 2 - 20_000] {
        for d in &mut e.get_mut(&t).unwrap().drives {
            if d.pin.starts_with('C') {
                d.value = Logic::One;
            }
        }
    }
    let boundary = EXIT + 263 * NS;
    let mut log = Log::default();
    run(&mut s, e.clone(), boundary, &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::AwaitMrs);
    assert_eq!(s.mode_register(7).unwrap(), None);
    let tail = e.into_iter().filter(|(at, _)| *at > boundary).collect();
    assert!(
        run(&mut s, tail, until, &mut log)
            .unwrap_err()
            .contains("initialization")
    );
}
#[test]
fn pending_reset_pdx_mrs_and_automatic_ready_survive_binary_snapshot() {
    for boundary in [
        250_000,
        RELEASE + 200_000,
        EXIT + 5_000,
        EXIT + 248 * NS + 300_000,
        EXIT + 258 * NS + 200_000,
    ] {
        let (mut s, e, until) = fixture(true);
        let mut prefix = Log::default();
        run(&mut s, e.clone(), boundary, &mut prefix).unwrap();
        let mut restored = ActPinSession::from_snapshot_bytes(
            &s.snapshot_bytes("physical-init").unwrap(),
            "physical-init",
        )
        .unwrap();
        let tail: Events = e.into_iter().filter(|(at, _)| *at > boundary).collect();
        let mut a = Log::default();
        let mut b = Log::default();
        run(&mut s, tail.clone(), until, &mut a).unwrap();
        run(&mut restored, tail, until, &mut b).unwrap();
        assert_eq!(s.inspect_core(), restored.inspect_core());
        assert_eq!(a.observations, b.observations);
        assert_eq!(
            serde_json::to_value(a.pins).unwrap(),
            serde_json::to_value(b.pins).unwrap()
        );
    }
}
#[test]
fn asynchronous_reset_preempts_same_time_read_and_ignores_invalid_mission_clock() {
    // Figure 5 keeps WRST_n independent of external RESET_n.
    for reset_wrapper in [false, true] {
        let text = include_str!("../../../scenarios/pin-wsp-mbist.jsonl");
        let mut e: Events = text
            .lines()
            .skip(1)
            .map(|l| {
                let i: Input = serde_json::from_str(l).unwrap();
                (i.at.0, i)
            })
            .collect();
        for i in e.values_mut() {
            for d in &mut i.drives {
                if d.pin == "WSI" {
                    d.value = Logic::Zero;
                }
            }
        }
        let reset = 443 * NS + 250_000;
        e.get_mut(&reset)
            .unwrap()
            .drives
            .retain(|d| !d.pin.starts_with("WDQS"));
        let drive = |p: &str, v: Logic| PinDrive {
            pin: p.into(),
            driver: hbm3_model::pins::Driver::Controller,
            value: v,
        };
        e.get_mut(&0)
            .unwrap()
            .drives
            .push(drive("RESET_n", Logic::One));
        if reset_wrapper {
            e.entry(442 * NS)
                .or_insert(Input {
                    at: SimTime(442 * NS),
                    drives: vec![],
                    power_stable: false,
                })
                .drives
                .push(drive("WRST_n", Logic::Zero));
        }
        e.get_mut(&reset).unwrap().drives.extend([
            drive("RESET_n", Logic::Zero),
            drive("CK_t", Logic::X),
            drive("CK_c", Logic::X),
        ]);
        let c: Config = serde_json::from_str(include_str!(
            "../../../profiles/synthetic-pin-initialization.json"
        ))
        .unwrap();
        let mut s = session(c);
        let mut log = Log::default();
        run(&mut s, e, 444 * NS, &mut log).unwrap();
        assert_eq!(s.inspect_core().initialization, InitState::ResetHeld);
        assert_eq!(s.inspect_core().test_port.reset_asserted, reset_wrapper);
        let read: Vec<_> = log
            .observations
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(read.len(), 6);
        assert!(read.iter().all(|o| o.at.0 < reset));
        assert!(
            s.inspect_core()
                .operations
                .iter()
                .filter(|o| !o.is_write())
                .all(|o| o
                    .cancellation
                    .as_ref()
                    .is_some_and(|c| c.0 == SimTime(reset)))
        );
    }
}

#[test]
fn omitted_supply_evidence_keeps_the_device_unpowered_and_outputs_undefined() {
    let (mut s, mut e, until) = fixture(true);
    e.get_mut(&0).unwrap().power_stable = false;
    let mut log = Log::default();
    run(&mut s, e, until, &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Unpowered);
    assert!(
        !log.observations.iter().any(|o| o.kind == "ReadBeatProduced"
            || o.kind == "InitializationStateChanged" && o.detail == "Ready")
    );
    assert!(
        log.pins
            .iter()
            .any(|(_, p)| p.at == SimTime(0) && p.pins["RDQS_t"].value == Logic::X)
    );
}

#[test]
fn physical_mbist_hbm_reset_and_wdr_clear_restore_actual_dual_pc_read_write() {
    let (mut s, e, until) = hbm_reset_fixture();
    let mut log = Log::default();
    run(&mut s, e, until, &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Ready);
    assert!(!s.inspect_core().test_port.hbm_reset);
    assert!(!s.inspect_core().test_port.reset_asserted);
    assert_eq!(
        s.inspect_core().test_port.mbist,
        hbm3_model::ieee1500::MbistState::VendorSpecific
    );
    assert!(s.inspect_core().test_port.reset_required.is_none());
    known_reads(&log, 4_001_978 * NS);
    let started: Vec<_> = log
        .observations
        .iter()
        .filter(|o| o.kind == "FunctionalResetStarted")
        .collect();
    assert_eq!(started.len(), 1);
    assert_eq!(started[0].at, SimTime(720 * NS));
    assert_eq!(started[0].detail, "\"HbmReset\"");
    assert!(log.pins.iter().any(|(_, p)| p.at == SimTime(820 * NS)
        && p.pins["RDQS_t"].value == Logic::Zero
        && p.pins["DERR"].value == Logic::Zero));
}

#[test]
fn physical_hbm_reset_clear_requires_its_own_pulse_and_static_clock_evidence() {
    for static_fault in [false, true] {
        let (mut s, mut e, until) = hbm_reset_fixture();
        if static_fault {
            for (at, t, c) in [
                (1711 * NS, Logic::X, Logic::X),
                (1715 * NS, Logic::Zero, Logic::One),
            ] {
                drive(&mut e, at, "CK_t", t);
                drive(&mut e, at, "CK_c", c);
            }
        } else {
            move_input(&mut e, 1720 * NS, 1719 * NS);
            move_input(&mut e, 1720 * NS + 600_000, 1719 * NS + 600_000);
        }
        let error = run(&mut s, e, until, &mut Log::default()).unwrap_err();
        assert!(
            error.contains(if static_fault { "tINIT2" } else { "tRES" }),
            "{error}"
        );
        assert!(s.inspect_core().test_port.hbm_reset);
        assert_eq!(s.inspect_core().initialization, InitState::ResetHeld);
    }
}

#[test]
fn physical_external_reset_holds_after_wrapper_clears_and_snapshot_keeps_both_sources() {
    let (mut s, mut e, until) = hbm_reset_fixture();
    let keys: Vec<_> = e.keys().copied().filter(|at| *at >= 1721 * NS).collect();
    for at in keys.into_iter().rev() {
        move_input(&mut e, at, at + 1000 * NS);
    }
    drive(&mut e, 1720 * NS, "RESET_n", Logic::Zero);
    drive(&mut e, 1720 * NS, "WRST_n", Logic::Zero);
    drive(&mut e, 2720 * NS, "RESET_n", Logic::One);
    let boundary = 1720 * NS + 250_000;
    let mut before = Log::default();
    run(&mut s, e.clone(), boundary, &mut before).unwrap();
    let mut restored = ActPinSession::from_snapshot_bytes(
        &s.snapshot_bytes("combined-reset").unwrap(),
        "combined-reset",
    )
    .unwrap();
    let after_clear = 1721 * NS;
    let middle: Events = e
        .iter()
        .filter(|(at, _)| **at > boundary && **at <= after_clear)
        .map(|(at, i)| (*at, i.clone()))
        .collect();
    let mut a = Log::default();
    let mut b = Log::default();
    run(&mut s, middle.clone(), after_clear, &mut a).unwrap();
    run(&mut restored, middle, after_clear, &mut b).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::ResetHeld);
    assert!(!s.inspect_core().test_port.hbm_reset);
    // The wrapper reset is reported at its own time, whichever host call
    // confirmed it (no pending WRCK edge holds this channel back).
    assert!(before.observations.iter().chain(&a.observations).any(|o| {
        o.kind == "TestPortEvent"
            && o.at == SimTime(1720 * NS)
            && serde_json::from_str::<hbm3_model::ieee1500::PortReport>(&o.detail).is_ok_and(|r| {
                r.event == hbm3_model::ieee1500::PortEvent::Reset
                    && r.functional_reset == Some(false)
            })
    }));
    let tail: Events = e.into_iter().filter(|(at, _)| *at > after_clear).collect();
    run(&mut s, tail.clone(), until + 1000 * NS, &mut a).unwrap();
    run(&mut restored, tail, until + 1000 * NS, &mut b).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Ready);
    known_reads(&a, 4_002_978 * NS);
    assert_eq!(s.inspect_core(), restored.inspect_core());
    assert_eq!(a.observations, b.observations);
    assert_eq!(
        serde_json::to_value(a.pins).unwrap(),
        serde_json::to_value(b.pins).unwrap()
    );
}

#[test]
fn physical_wrapper_instruction_window_uses_release_time_without_waiting_for_ready() {
    for offset in [-1i64, 0, 1] {
        let (mut s, mut e, _) = fixture(true);
        let at = EXIT.checked_add_signed(offset).unwrap();
        load_physical_wir(&mut e, at, 0x0e);
        let mut log = Log::default();
        let result = run(&mut s, e, at + 700_000, &mut log);
        if offset < 0 {
            assert!(result.unwrap_err().contains("tINIT3"));
            assert_eq!(
                s.inspect_core().test_port.instruction,
                hbm3_model::ieee1500::Instruction::Bypass
            );
        } else {
            result.unwrap();
            assert!(matches!(
                s.inspect_core().test_port.instruction,
                hbm3_model::ieee1500::Instruction::DeviceId { .. }
            ));
            assert_eq!(s.inspect_core().initialization, InitState::AwaitMrs);
            assert!(log.observations.iter().any(|o| {
                o.kind == "TestPortEvent" && o.at == SimTime(at)
                    && serde_json::from_str::<serde_json::Value>(&o.detail).unwrap()["initialization_timing_checked"] == true
            }));
        }
    }
}

#[test]
fn initial_pdx_drive_cannot_borrow_the_later_sample_time() {
    let (mut s, mut e, _) = fixture(true);
    // The old fixture supplied exactly ten clocks at the PDX sample,
    // but only 9.98 clocks when R[3:0] was actually driven HIGH.
    for at in [EXIT - 11 * NS, EXIT - 11 * NS + NS / 2] {
        e.remove(&at);
    }
    let error = run(&mut s, e, EXIT + NS, &mut Log::default()).unwrap_err();
    assert!(error.contains("tINIT4"), "{error}");
    assert_eq!(
        s.inspect_core().initialization,
        InitState::PrechargedPowerDown
    );
}

#[test]
fn unknown_power_ramp_wsp_inputs_do_not_create_port_or_reset_evidence() {
    let (mut s, mut e, until) = fixture(true);
    let stable = e.remove(&0).unwrap();
    let mut ramp = stable.clone();
    ramp.power_stable = false;
    ramp.drives.iter_mut().for_each(|d| d.value = Logic::X);
    let mut log = Log::default();
    step(&mut s, 0, Some(ramp), &mut log).unwrap();
    assert_eq!(s.inspect_core().initialization, InitState::Unpowered);
    assert!(!log.observations.iter().any(|o| o.kind == "TestPortEvent"));
    let bytes = s.snapshot_bytes("power-ramp").unwrap();
    let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "power-ramp").unwrap();
    let shift = 10 * NS;
    let mut tail: Events = e
        .into_iter()
        .map(|(at, mut i)| {
            i.at.0 += shift;
            (at + shift, i)
        })
        .collect();
    let mut stable = stable;
    stable.at = SimTime(shift);
    tail.insert(shift, stable);
    let mut a = Log::default();
    let mut b = Log::default();
    run(&mut s, tail.clone(), until + shift, &mut a).unwrap();
    run(&mut restored, tail, until + shift, &mut b).unwrap();
    known_reads(&a, EXIT + shift + 258 * NS);
    assert_eq!(
        serde_json::to_value(s.inspect_core()).unwrap(),
        serde_json::to_value(restored.inspect_core()).unwrap()
    );
    assert_eq!(
        serde_json::to_value(a.observations).unwrap(),
        serde_json::to_value(b.observations).unwrap()
    );
    assert_eq!(
        serde_json::to_value(a.pins).unwrap(),
        serde_json::to_value(b.pins).unwrap()
    );
}
