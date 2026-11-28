//! §6.3.4.1/2, Table 30, Tables 40/41 and Table 93 fixed-frequency path.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, BankState, Command},
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const CK: u64 = 1_000_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap()
}
fn drive(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn bit(pin: impl Into<String>, b: bool) -> PinDrive {
    drive(pin, if b { Logic::One } else { Logic::Zero })
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic low-power fixture; sections 6.3.4.1/2".into(),
    )
    .unwrap()
}
fn wave(sr: bool, exit: u64, stop: Option<(u64, u64)>) -> Events {
    let mut e = Events::new();
    e.insert(
        0,
        vec![
            bit("CK_t", false),
            bit("CK_c", true),
            bit("WDQS0_t", false),
            bit("WDQS0_c", true),
            bit("WDQS1_t", false),
            bit("WDQS1_c", true),
        ],
    );
    for half in 2..=2 * (exit + 51) {
        let at = half * CK / 2;
        if stop.is_some_and(|(a, b)| at >= a * CK && at < b * CK) {
            continue;
        }
        let row: Vec<Logic> = if half < 24 {
            let mut b = vec![Logic::One; 10];
            b[0] = Logic::Zero;
            b[2] = Logic::Zero;
            if sr && half <= 3 {
                b[3] = Logic::Zero;
            }
            b
        } else if half < 2 * exit {
            (0..10)
                .map(|i| if i == 0 { Logic::Zero } else { Logic::X })
                .collect()
        } else {
            vec![Logic::One; 10]
        };
        let col = if (24..2 * exit).contains(&half) {
            Logic::X
        } else {
            Logic::One
        };
        // With CAPAR enabled, calculate each edge independently across all 20 pins.
        let odd = row.iter().filter(|v| **v == Logic::One).count()
            + if col == Logic::One { 8 } else { 0 };
        let mut drives: Vec<_> = row
            .into_iter()
            .enumerate()
            .map(|(i, v)| drive(format!("R{i}"), v))
            .collect();
        drives.extend((0..8).map(|i| drive(format!("C{i}"), col)));
        drives.push(bit("ARFU", false));
        drives.push(bit("APAR", odd % 2 != 0));
        e.entry(at - 20_000).or_default().extend(drives);
        e.entry(at)
            .or_default()
            .extend([bit("CK_t", half % 2 == 0), bit("CK_c", half % 2 != 0)]);
    }
    e
}
fn run(s: &mut ActPinSession, e: Events, through: u64) -> Result<(), String> {
    for (at, drives) in e.into_iter().filter(|(at, _)| *at <= through) {
        while let Some(next) = s.next_completion().filter(|n| n.0 < at) {
            s.advance(next, &[])?;
        }
        s.advance(SimTime(at), &drives)?;
    }
    while let Some(next) = s.next_completion().filter(|n| n.0 <= through) {
        s.advance(next, &[])?;
    }
    Ok(())
}
#[test]
fn both_power_modes_ignore_disabled_inputs_stop_clock_and_resume_at_five_cycles() {
    for sr in [false, true] {
        let mut s = session(config());
        let e = wave(sr, 76, Some((13, 71)));
        run(&mut s, e, 127 * CK + 10_000).unwrap();
        assert!(!s.inspect_core().power_down && !s.inspect_core().self_refresh);
        let o = s.drain_observations();
        let exits: Vec<_> = o
            .iter()
            .filter_map(|o| o.command.as_ref())
            .filter(|r| matches!(r.command, Command::PowerDownExit | Command::SelfRefreshExit))
            .collect();
        assert_eq!(exits.len(), 1);
        assert_eq!(exits[0].start, SimTime(76 * CK));
        let outputs = s.drain_read_pins();
        assert!(outputs.iter().any(|(_, v)| v.at == SimTime(12 * CK)
            && v.pins["RDQS_t"].value == Logic::Zero
            && v.pins["DERR"].value == Logic::Zero));
        assert!(s.drain_ca_reports().is_empty());
    }
}
#[test]
fn clock_stop_and_restart_boundaries_are_not_elapsed_sleep_time() {
    for (stop, exit, needle) in [
        (Some((12, 71)), 76, "missing CK"),
        (Some((13, 72)), 76, "5 stable CK"),
    ] {
        let mut s = session(config());
        let err = run(&mut s, wave(false, exit, stop), (exit + 51) * CK + 10_000).unwrap_err();
        assert!(err.contains(needle), "{err}");
    }
}
#[test]
fn pde_cnop_hold_and_active_receiver_requirements_are_enforced() {
    for (at, pin, value, needle) in [
        (5 * CK - 20_000, "R0", Logic::One, "PDE/CNOP"),
        (5 * CK - 20_000, "C0", Logic::Zero, "PDE/CNOP"),
        (12 * CK - 20_000, "R0", Logic::X, "R0"),
        (14 * CK, "WDQS0_t", Logic::One, "WDQS"),
    ] {
        let mut e = wave(false, 76, Some((13, 71)));
        let updates = e.entry(at).or_default();
        if let Some(update) = updates.iter_mut().find(|d| d.pin == pin) {
            update.value = value;
        } else {
            updates.push(drive(pin, value));
        }
        let mut s = session(config());
        let err = run(&mut s, e, 127 * CK + 10_000).unwrap_err();
        assert!(err.contains(needle), "{err}");
    }
}
#[test]
fn stopped_clock_and_partial_power_command_snapshots_preserve_future_behavior() {
    for boundary in [CK + 10_000, 30 * CK, 73 * CK + 10_000, 76 * CK + 10_000] {
        let e = wave(true, 76, Some((13, 71)));
        let mut s = session(config());
        run(&mut s, e.clone(), boundary).unwrap();
        s.drain_observations();
        s.drain_read_pins();
        s.drain_ca_outputs();
        let bytes = s.snapshot_bytes("pin-power-stage").unwrap();
        let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "pin-power-stage").unwrap();
        let tail: Events = e.into_iter().filter(|(at, _)| *at > boundary).collect();
        run(&mut s, tail.clone(), 127 * CK + 10_000).unwrap();
        run(&mut restored, tail, 127 * CK + 10_000).unwrap();
        assert_eq!(
            serde_json::to_value(s.inspect_core()).unwrap(),
            serde_json::to_value(restored.inspect_core()).unwrap()
        );
        assert_eq!(
            serde_json::to_value(s.drain_observations()).unwrap(),
            serde_json::to_value(restored.drain_observations()).unwrap()
        );
        assert_eq!(
            serde_json::to_value(s.drain_read_pins()).unwrap(),
            serde_json::to_value(restored.drain_read_pins()).unwrap()
        );
    }
}
#[test]
fn parity_checks_entry_and_recovery_but_exempts_exit_cycle() {
    for (half, expected) in [(2, true), (2 * 76, false), (2 * 77, true)] {
        let mut e = wave(false, 76, Some((13, 71)));
        let at = half * CK / 2 - 20_000;
        let apar = e
            .get_mut(&at)
            .unwrap()
            .iter_mut()
            .find(|d| d.pin == "APAR")
            .unwrap();
        apar.value = if apar.value == Logic::One {
            Logic::Zero
        } else {
            Logic::One
        };
        let mut s = session(config());
        run(&mut s, e, 127 * CK + 10_000).unwrap();
        let reports = s.drain_ca_reports();
        assert_eq!(
            reports.iter().any(|r| r.checked && r.value == Logic::One),
            expected
        );
    }
}
#[test]
fn power_down_preserves_inflight_refresh_recovery() {
    // A REF on PC1 at the first edge leaves its bank recovering when PDE arrives.
    let mut e = wave(false, 76, Some((14, 71)));
    // Move entry from 1CK to 2CK, making room for one REFpb at 1CK.
    for half in 2..=3 {
        let d = e.get_mut(&(half * CK / 2 - 20_000)).unwrap();
        for i in 0..10 {
            d.iter_mut()
                .find(|d| d.pin == format!("R{i}"))
                .unwrap()
                .value = Logic::One;
        }
    }
    let d = e.get_mut(&(CK - 20_000)).unwrap();
    for i in 0..10 {
        d.iter_mut()
            .find(|d| d.pin == format!("R{i}"))
            .unwrap()
            .value = if i == 3 { Logic::One } else { Logic::Zero };
    }
    // Keep PDE beyond its shifted tCPDED/tCKPDE boundary, not X at old 12CK.
    for half in 24..=25 {
        let d = e.get_mut(&(half * CK / 2 - 20_000)).unwrap();
        for i in 0..10 {
            d.iter_mut()
                .find(|d| d.pin == format!("R{i}"))
                .unwrap()
                .value = if i == 0 || i == 2 {
                Logic::Zero
            } else {
                Logic::One
            };
        }
        for i in 0..8 {
            d.iter_mut()
                .find(|d| d.pin == format!("C{i}"))
                .unwrap()
                .value = Logic::One;
        }
    }
    let mut s = session(config());
    run(&mut s, e.clone(), 3 * CK + 10_000).unwrap();
    assert!(s.inspect_core().power_down);
    assert_eq!(
        s.bank(BankKey {
            pc: 1,
            sid: 0,
            bank: 0
        }),
        BankState::Refreshing { until: 11 * CK }
    );
    run(
        &mut s,
        e.into_iter()
            .filter(|(at, _)| *at > 3 * CK + 10_000)
            .collect(),
        127 * CK + 10_000,
    )
    .unwrap();
    assert_eq!(
        s.bank(BankKey {
            pc: 1,
            sid: 0,
            bank: 0
        }),
        BankState::Idle
    );
}
#[test]
fn write_read_active_power_down_and_read_again_preserve_both_pcs() {
    #[derive(serde::Deserialize)]
    struct Batch {
        at: SimTime,
        drives: Vec<PinDrive>,
    }
    let e: Events = include_str!("../../../scenarios/pin-power-rw.jsonl")
        .lines()
        .skip(1)
        .map(|l| {
            let b: Batch = serde_json::from_str(l).unwrap();
            (b.at.0, b.drives)
        })
        .collect();
    let mut s = session(config());
    run(&mut s, e, 112 * CK + 10_000).unwrap();
    let o = s.drain_observations();
    let read: Vec<_> = o.iter().filter(|o| o.kind == "ReadBeatProduced").collect();
    assert_eq!(read.len(), 32);
    assert!(read.iter().all(|o| o.beat.unwrap().known_mask == u32::MAX));
    let after: Vec<_> = read
        .iter()
        .filter(|o| o.at.0 >= 107 * CK)
        .map(|o| o.beat.unwrap())
        .collect();
    let before: Vec<_> = read
        .iter()
        .filter(|o| o.at.0 < 107 * CK)
        .map(|o| o.beat.unwrap())
        .collect();
    assert_eq!(after, before);
    assert!(matches!(
        s.bank(BankKey {
            pc: 0,
            sid: 0,
            bank: 0
        }),
        BankState::Active { .. }
    ));
    assert!(matches!(
        s.bank(BankKey {
            pc: 1,
            sid: 0,
            bank: 0
        }),
        BankState::Active { .. }
    ));
    assert!(s.drain_ca_reports().is_empty());
}
#[test]
fn self_refresh_cannot_use_precharge_completion_after_its_first_edge() {
    let mut e = wave(true, 76, Some((13, 71)));
    for half in 2..=23 {
        let d = e.get_mut(&(half * CK / 2 - 20_000)).unwrap();
        for i in 0..10 {
            d.iter_mut()
                .find(|d| d.pin == format!("R{i}"))
                .unwrap()
                .value = Logic::One;
        }
        if half == 3 {
            d.iter_mut().find(|d| d.pin == "R1").unwrap().value = Logic::Zero;
        } // PREab PC1 at 1.5CK, tRP completes at 11.5CK.
        if half >= 22 {
            for i in [0, 2, 3] {
                d.iter_mut()
                    .find(|d| d.pin == format!("R{i}"))
                    .unwrap()
                    .value = Logic::Zero;
            }
        }
    }
    let mut s = session(config());
    let err = run(&mut s, e, 12 * CK).unwrap_err();
    assert!(err.contains("first edge"), "{err}");
    assert!(!s.inspect_core().self_refresh);
}
#[test]
fn self_refresh_rejects_active_banks_on_either_pc() {
    #[derive(serde::Deserialize)]
    struct Batch {
        at: SimTime,
        drives: Vec<PinDrive>,
    }
    let mut e: Events = include_str!("../../../scenarios/pin-power-rw.jsonl")
        .lines()
        .skip(1)
        .map(|l| {
            let b: Batch = serde_json::from_str(l).unwrap();
            (b.at.0, b.drives)
        })
        .collect();
    for at in [45 * CK - 20_000, 45 * CK + CK / 2 - 20_000] {
        e.get_mut(&at)
            .unwrap()
            .iter_mut()
            .find(|d| d.pin == "R3")
            .unwrap()
            .value = Logic::Zero;
    }
    let mut s = session(config());
    let err = run(&mut s, e, 46 * CK).unwrap_err();
    assert!(err.contains("first edge"), "{err}");
    assert!(!s.inspect_core().self_refresh);
}
#[test]
fn long_self_refresh_suspends_external_refresh_debt_while_power_down_does_not() {
    for sr in [false, true] {
        let mut s = session(config());
        let result = run(&mut s, wave(sr, 1076, Some((13, 1071))), 1127 * CK + 10_000);
        if sr {
            result.unwrap();
            assert!(!s.inspect_core().self_refresh);
        } else {
            let err = result.unwrap_err();
            assert!(err.contains("refresh") || err.contains("Refresh"), "{err}");
        }
    }
}
#[test]
fn low_power_outputs_preserve_dbi_history_and_mask_pending_derr_until_wake() {
    use hbm3_model::{
        memory::Beat,
        read_pins::{ReadPinAction as A, ReadPinBus},
    };
    let mut bus = ReadPinBus::new().unwrap();
    bus.advance(
        SimTime(0),
        &[],
        &[
            A::ReadDbi(true),
            A::Data(Beat {
                value: u32::MAX,
                known_mask: u32::MAX,
                ..Default::default()
            }),
        ],
    )
    .unwrap();
    let prior: Vec<_> = (0..4)
        .map(|i| bus.inspect(&format!("DBI{i}")).unwrap().value)
        .collect();
    let sleep = bus
        .advance(SimTime(1), &[], &[A::LowPower, A::Derr(Logic::One)])
        .unwrap();
    assert_eq!(sleep.pins["DERR"].value, Logic::Zero);
    assert_eq!(sleep.pins["RDQS_t"].value, Logic::Zero);
    assert_eq!(sleep.pins["RDQS_c"].value, Logic::One);
    assert_eq!(sleep.pins["DQ0"].value, Logic::Z);
    let awake = bus
        .advance(
            SimTime(2),
            &[],
            &[A::Wake, A::PreconditionOdd, A::PreconditionEven],
        )
        .unwrap();
    assert_eq!(awake.pins["DERR"].value, Logic::Zero);
    for (i, value) in prior.iter().enumerate() {
        assert_eq!(awake.pins[&format!("DBI{i}")].value, *value);
    }
    let next = bus
        .advance(
            SimTime(3),
            &[],
            &[A::Data(Beat {
                value: u32::MAX,
                known_mask: u32::MAX,
                ..Default::default()
            })],
        )
        .unwrap();
    for i in 0..32 {
        assert_eq!(next.pins[&format!("DQ{i}")].value, Logic::Zero);
    }
}
#[test]
fn pde_sre_require_matching_command_encoding_on_both_edges() {
    for sr in [false, true] {
        let mut e = wave(sr, 76, Some((13, 71)));
        e.get_mut(&(CK + CK / 2 - 20_000))
            .unwrap()
            .iter_mut()
            .find(|d| d.pin == "R3")
            .unwrap()
            .value = if sr { Logic::One } else { Logic::Zero };
        let mut s = session(config());
        let err = run(&mut s, e, 2 * CK).unwrap_err();
        assert!(err.contains("matching rising and falling"), "{err}");
        assert!(!s.inspect_core().power_down && !s.inspect_core().self_refresh);
    }
}
#[test]
fn fractional_cpded_checks_last_active_rising_edge_without_inventing_falling_input() {
    let mut c = config();
    c.power_down.as_mut().unwrap().command_disable.value = 10 * CK + CK / 4;
    c.power_down.as_mut().unwrap().minimum_stay.value = 17 * CK;
    let mut e = wave(false, 76, Some((14, 71)));
    for half in 24..=25 {
        let d = e.get_mut(&(half * CK / 2 - 20_000)).unwrap();
        for i in 0..10 {
            d.iter_mut()
                .find(|d| d.pin == format!("R{i}"))
                .unwrap()
                .value = if i == 0 || i == 2 {
                Logic::Zero
            } else {
                Logic::One
            };
        }
        for i in 0..8 {
            d.iter_mut()
                .find(|d| d.pin == format!("C{i}"))
                .unwrap()
                .value = Logic::One;
        }
    }
    // Device checking stopped after the entry cycle (Figures 48/56), but the
    // host must keep correct parity through tCPDED: the last active rising
    // edge (11 CK < 11.25 CK) is checked as that input requirement, and the
    // falling edge after tCPDED is not invented or checked.
    for (at, rejected) in [(11 * CK, true), (11 * CK + CK / 2, false)] {
        let mut e = e.clone();
        let apar = e
            .get_mut(&(at - 20_000))
            .unwrap()
            .iter_mut()
            .find(|d| d.pin == "APAR")
            .unwrap();
        apar.value = if apar.value == Logic::One {
            Logic::Zero
        } else {
            Logic::One
        };
        let mut s = session(c.clone());
        let result = run(&mut s, e, 127 * CK + 10_000);
        if rejected {
            let err = result.unwrap_err();
            assert!(
                err.contains("correct CA parity through tCPDED") && err.contains("cycle 11000000"),
                "{err}"
            );
        } else {
            result.unwrap();
            assert!(s.drain_ca_reports().is_empty());
            assert!(s.drain_ca_outputs().iter().all(|o| o.value == Logic::Zero));
        }
    }
}
#[test]
fn pde_reads_shared_write_recovery_for_both_pcs_at_the_first_edge() {
    #[derive(serde::Deserialize)]
    struct Batch {
        at: SimTime,
        drives: Vec<PinDrive>,
    }
    for entry in [30, 31] {
        let mut e: Events = include_str!("../../../scenarios/pin-rw.jsonl")
            .lines()
            .skip(1)
            .map(|l| {
                let b: Batch = serde_json::from_str(l).unwrap();
                (b.at.0, b.drives)
            })
            .collect();
        for (at, d) in &mut e {
            if *at >= 30 * CK - 20_000 {
                for update in d
                    .iter_mut()
                    .filter(|d| d.pin.starts_with('C') && !d.pin.starts_with("CK"))
                {
                    update.value = Logic::One;
                }
            }
            if *at >= entry * CK - 20_000 {
                for update in d.iter_mut().filter(|d| d.pin.starts_with('R')) {
                    update.value = if update.pin == "R0" || update.pin == "R2" {
                        Logic::Zero
                    } else {
                        Logic::One
                    };
                }
            }
        }
        let mut c = config();
        c.ca_parity = None;
        c.features.retain(|f| f != "ca_parity");
        let mut s = session(c);
        let result = run(&mut s, e, 32 * CK + 10_000);
        if entry == 30 {
            let err = result.unwrap_err();
            assert!(err.contains("first edge"), "{err}");
            assert!(!s.inspect_core().power_down);
        } else {
            result.unwrap();
            assert!(s.inspect_core().power_down);
        }
    }
}
#[test]
fn cnop_falling_edge_allows_valid_low_bits_during_entry_exit_and_recovery() {
    for sr in [false, true] {
        let mut e = wave(sr, 76, Some((13, 71)));
        for (at, d) in &mut e {
            if (*at + 20_000) % CK == CK / 2 {
                for update in d
                    .iter_mut()
                    .filter(|d| ["C0", "C1", "C2"].contains(&d.pin.as_str()))
                {
                    if update.value == Logic::One {
                        update.value = Logic::Zero;
                    }
                }
                let apar = d.iter_mut().find(|d| d.pin == "APAR").unwrap();
                if apar.value == Logic::One {
                    apar.value = Logic::Zero;
                } else if apar.value == Logic::Zero {
                    apar.value = Logic::One;
                }
            }
        }
        let mut s = session(config());
        run(&mut s, e, 127 * CK + 10_000).unwrap();
        assert!(s.drain_ca_reports().is_empty());
        assert!(!s.inspect_core().power_down && !s.inspect_core().self_refresh);
    }
}

/// Section 6.1 (REF:1798): the WDQS divider is initialized to its
/// predefined state after power-down or self-refresh exit. One WDQS1 rising
/// edge before PDE flips PC1's divider (predefined 1); it stays flipped
/// through the low-power state and is 1 again once PDX/SRX registers. PC0
/// (predefined 0, never toggled) is unchanged.
#[test]
fn power_down_and_self_refresh_exit_reset_the_wdqs_divider() {
    let align: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-wdqs-alignment.json"
    ))
    .unwrap();
    for sr in [false, true] {
        let mut c = config();
        let mut a = align.wdqs_alignment.clone().unwrap();
        a.divider_initial[1].value = 1;
        c.wdqs_alignment = Some(a);
        if !c.features.iter().any(|f| f == "mrs") {
            c.features.push("mrs".into());
            c.mrs = align.mrs.clone();
        }
        let mut s = session(c);
        let mut e = wave(sr, 76, Some((13, 71)));
        e.entry(4 * CK + CK / 4)
            .or_default()
            .extend([bit("WDQS1_t", true), bit("WDQS1_c", false)]);
        e.entry(4 * CK + 3 * CK / 4)
            .or_default()
            .extend([bit("WDQS1_t", false), bit("WDQS1_c", true)]);
        let divided = |s: &ActPinSession| {
            let v = s.alignment().unwrap();
            (v.detectors[0].divided, v.detectors[1].divided)
        };
        run(&mut s, e.clone(), 5 * CK).unwrap();
        assert_eq!(divided(&s), (Some(false), Some(false)), "sr {sr}");
        run(&mut s, e.clone().split_off(&(5 * CK + 1)), 76 * CK - 1).unwrap();
        assert_eq!(
            divided(&s),
            (Some(false), Some(false)),
            "sr {sr}: before exit"
        );
        run(&mut s, e.split_off(&(76 * CK)), 90 * CK).unwrap();
        assert_eq!(
            divided(&s),
            (Some(false), Some(true)),
            "sr {sr}: after exit"
        );
    }
}
