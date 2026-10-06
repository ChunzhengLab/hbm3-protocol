//! WSP with actual CA/DWORD, §§13.2/13.3/13.6 and Table 133.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    contracts::Status,
    device::Observation,
    memory::BurstAddress,
    pins::{Driver, Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    types::{SimDuration, SimTime},
    wsp::WsoOutput,
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-joint-wsp.json")).unwrap()
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic common mission/WSP window".into(),
    )
    .unwrap()
}
fn events() -> Events {
    include_str!("../../../scenarios/pin-wsp-mbist.jsonl")
        .lines()
        .skip(1)
        .map(|l| {
            let v: serde_json::Value = serde_json::from_str(l).unwrap();
            (
                v["at"].as_u64().unwrap(),
                serde_json::from_value(v["drives"].clone()).unwrap(),
            )
        })
        .collect()
}
fn port(p: &str) -> bool {
    matches!(
        p,
        "WRCK" | "WRST_n" | "SelectWIR" | "CaptureWR" | "ShiftWR" | "UpdateWR" | "WSI"
    )
}
fn put(e: &mut Events, at: u64, p: &str, b: bool) {
    let v = if b { Logic::One } else { Logic::Zero };
    let ds = e.entry(at).or_default();
    if let Some(d) = ds.iter_mut().find(|d| d.pin == p) {
        d.value = v;
    } else {
        ds.push(PinDrive {
            pin: p.into(),
            driver: Driver::Controller,
            value: v,
        });
    }
}
#[derive(Default)]
struct Logs {
    observations: Vec<Observation>,
    pins: Vec<(u8, ReadPinSnapshot)>,
    wso: Vec<WsoOutput>,
}
fn step(s: &mut ActPinSession, at: u64, ds: &[PinDrive], log: &mut Logs) -> Result<(), String> {
    let result = s.advance(SimTime(at), ds);
    log.observations.extend(s.drain_observations());
    log.pins.extend(s.drain_read_pins());
    log.wso.extend(s.drain_wso());
    result
}
fn run(s: &mut ActPinSession, e: Events, through: u64, log: &mut Logs) -> Result<(), String> {
    let mut last = None;
    for (at, ds) in e.into_iter().filter(|(at, _)| *at <= through) {
        while let Some(next) = s.next_completion().filter(|n| n.0 < at) {
            assert!(
                last.is_none_or(|t| next.0 > t),
                "completion repeated at {}",
                next.0
            );
            step(s, next.0, &[], log)?;
            last = Some(next.0);
        }
        step(s, at, &ds, log)?;
        last = Some(at);
    }
    while let Some(next) = s.next_completion().filter(|n| n.0 <= through) {
        assert!(
            last.is_none_or(|t| next.0 > t),
            "completion repeated at {}",
            next.0
        );
        step(s, next.0, &[], log)?;
        last = Some(next.0);
    }
    if last.is_none_or(|t| t < through) {
        step(s, through, &[], log)?;
    }
    Ok(())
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
fn mbist_cancels_actual_read_strobe_and_preserves_completed_write_receipts() {
    let mut s = session(config());
    let mut log = Logs::default();
    run(&mut s, events(), 550 * NS, &mut log).unwrap();
    let state = s.inspect_core();
    let write = state.operations.iter().find(|p| p.is_write()).unwrap();
    assert!(
        write.obligations[..8]
            .iter()
            .all(|o| o.status == Status::Confirmed)
    );
    let read = state.operations.iter().find(|p| !p.is_write()).unwrap();
    assert_eq!(read.cancellation.as_ref().unwrap().0, SimTime(440 * NS));
    assert!(
        !log.observations
            .iter()
            .any(|o| o.kind == "ReadBeatProduced")
    );
    assert!(s.read_memory(address()).iter().all(|b| b.known_mask == 0));
    assert!(state.test_port.reset_required.is_some());
    assert!(
        log.pins
            .iter()
            .any(|(_, s)| s.at == SimTime(440 * NS) && s.pins["DQ0"].value == Logic::X)
    );
    assert!(
        log.pins
            .iter()
            .any(|(_, s)| s.at == SimTime(450 * NS) && s.pins["DQ0"].value == Logic::Z)
    );
    assert_eq!(s.wso(), Some(Logic::X));
}
#[test]
fn partial_both_domains_and_cancelled_output_work_survive_joint_snapshot() {
    for boundary in [439 * NS + 900_000, 440 * NS + 200_000, 440 * NS + 520_000] {
        let e = events();
        let mut s = session(config());
        let mut prefix = Logs::default();
        run(&mut s, e.clone(), boundary, &mut prefix).unwrap();
        let mut restored = ActPinSession::from_snapshot_bytes(
            &s.snapshot_bytes("joint-wsp").unwrap(),
            "joint-wsp",
        )
        .unwrap();
        let tail: Events = e.into_iter().filter(|(at, _)| *at > boundary).collect();
        let mut a = Logs::default();
        let mut b = Logs::default();
        run(&mut s, tail.clone(), 550 * NS, &mut a).unwrap();
        run(&mut restored, tail, 550 * NS, &mut b).unwrap();
        assert_eq!(s.inspect_core(), restored.inspect_core());
        assert_eq!(
            serde_json::to_value(a.observations).unwrap(),
            serde_json::to_value(b.observations).unwrap()
        );
        assert_eq!(
            serde_json::to_value(a.pins).unwrap(),
            serde_json::to_value(b.pins).unwrap()
        );
        assert_eq!(
            serde_json::to_value(a.wso).unwrap(),
            serde_json::to_value(b.wso).unwrap()
        );
    }
}
#[test]
fn bypass_with_hold_longer_than_write_latency_preserves_actual_write_read() {
    let mut c = config();
    c.wsp.as_mut().unwrap().rising_hold.value = 7 * NS;
    c.wsp.as_mut().unwrap().falling_hold.value = 7 * NS;
    let mut e = events();
    for ds in e.values_mut() {
        ds.retain(|d| port(&d.pin));
    }
    for half in 2..=1100 {
        let at = half * NS / 2;
        for i in 0..10 {
            put(&mut e, at - 20_000, &format!("R{i}"), true);
        }
        for i in 0..8 {
            put(&mut e, at - 20_000, &format!("C{i}"), true);
        }
        put(&mut e, at, "CK_t", half % 2 == 0);
        put(&mut e, at, "CK_c", half % 2 != 0);
    }
    for l in include_str!("../../../scenarios/pin-rw.jsonl")
        .lines()
        .skip(1)
    {
        let v: serde_json::Value = serde_json::from_str(l).unwrap();
        let at = v["at"].as_u64().unwrap();
        let ds: Vec<PinDrive> = serde_json::from_value(v["drives"].clone()).unwrap();
        for d in ds {
            let t = if at == 0 { 0 } else { at + 455 * NS };
            let all = e.entry(t).or_default();
            all.retain(|old| old.pin != d.pin);
            all.push(d);
        }
    }
    for n in 4..=16 {
        put(&mut e, (108 + 20 * n) * NS, "WSI", false);
    }
    e.get_mut(&(450 * NS))
        .unwrap()
        .retain(|d| d.pin != "WRST_n");
    put(&mut e, 488 * NS, "ShiftWR", true);
    let mut delayed = vec![];
    for (&at, ds) in &mut e {
        if at >= 110 * NS && at % NS == 600_000 {
            let mut moved = vec![];
            ds.retain(|d| {
                if matches!(d.pin.as_str(), "CaptureWR" | "ShiftWR" | "UpdateWR") {
                    moved.push(d.clone());
                    false
                } else {
                    true
                }
            });
            if !moved.is_empty() {
                delayed.push((at + 6_500_000, moved));
            }
        }
    }
    for (at, ds) in delayed {
        e.entry(at).or_default().extend(ds);
    }
    let mut s = session(c);
    let mut log = Logs::default();
    run(&mut s, e, 550 * NS, &mut log).unwrap();
    let read: Vec<_> = log
        .observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(read.len(), 16);
    assert!(read.iter().all(|o| o.beat.unwrap().known_mask == u32::MAX));
    assert!(s.inspect_core().test_port.reset_required.is_none());
    assert_eq!(
        log.wso
            .iter()
            .find(|o| o.at == SimTime(500 * NS + 200_000))
            .unwrap()
            .value,
        Logic::One
    );
}

#[test]
fn wrapper_before_missing_read_edge_cancels_tail_but_same_time_fault_is_retained() {
    for offset in [245_000, 250_000] {
        let mut e = events();
        let mut shifted = vec![];
        for (&at, ds) in &mut e {
            if at >= 110 * NS {
                let mut moved = vec![];
                ds.retain(|d| {
                    if port(&d.pin) {
                        moved.push(d.clone());
                        false
                    } else {
                        true
                    }
                });
                if !moved.is_empty() {
                    shifted.push((at + offset, moved));
                }
            }
        }
        for (at, ds) in shifted {
            e.entry(at).or_default().extend(ds);
        }
        e.get_mut(&(440 * NS + 250_000))
            .unwrap()
            .retain(|d| !d.pin.starts_with("WDQS0"));
        let mut s = session(config());
        let mut log = Logs::default();
        let result = run(&mut s, e, 550 * NS, &mut log);
        if offset == 245_000 {
            result.unwrap();
            assert!(
                s.inspect_core()
                    .operations
                    .iter()
                    .find(|p| !p.is_write())
                    .unwrap()
                    .cancellation
                    .is_some()
            );
        } else {
            assert!(result.unwrap_err().contains("WDQS"));
            assert!(s.stopped());
        }
    }
}

#[test]
fn simultaneous_wrapper_modes_bind_physical_latencies_and_disable_capar_at_tupdmrs() {
    let mut c = config();
    c.ck_period_fs = 20 * NS;
    // Keep the mission fixture's fs timings proportional to its slower CK;
    // wrapper AC parameters remain in the independent WRCK domain.
    for timing in c.timings.values_mut() {
        if timing.unit == hbm3_model::config::Unit::Fs {
            timing.value *= 20;
        }
    }
    let modes: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    c.mode_register_port = modes.mode_register_port;
    c.mode_register_port.as_mut().unwrap().update_delay.value = 25 * NS;
    let parity: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ca-parity.json")).unwrap();
    c.ca_parity = parity.ca_parity;
    c.ca_parity.as_mut().unwrap().report_delay.value = 40 * NS + 125_000;
    c.features.push("ca_parity".into());
    let initial = hbm3_model::device::Simulator::new(c.clone().validate().unwrap());
    let mut image: [u8; 16] =
        std::array::from_fn(|a| initial.mode_register(a as u8).unwrap().unwrap_or(0));
    image[0] &= !0x40;
    image[1] = 5;
    image[2] = 8;
    image[3] = 10;
    image[4] = 20;
    image[5] = 4;
    let mut e = events();
    for ds in e.values_mut() {
        ds.retain(|d| port(&d.pin));
    }
    e.get_mut(&(450 * NS))
        .unwrap()
        .retain(|d| d.pin != "WRST_n");
    for n in 4..=16 {
        put(
            &mut e,
            (108 + 20 * n) * NS,
            "WSI",
            0x10 & (1 << (n - 4)) != 0,
        );
    }
    for n in 0..128 {
        let rising = (490 + 20 * n) * NS;
        put(
            &mut e,
            rising - 2 * NS,
            "WSI",
            image[n as usize / 8] & (1 << (n % 8)) != 0,
        );
        put(&mut e, rising - 2 * NS, "SelectWIR", false);
        put(&mut e, rising - 2 * NS, "ShiftWR", true);
        put(&mut e, rising, "WRCK", true);
        put(&mut e, rising + 600_000, "ShiftWR", false);
        put(&mut e, rising + 10 * NS, "WRCK", false);
    }
    put(&mut e, 3038 * NS, "UpdateWR", true);
    put(&mut e, 3040 * NS + 600_000, "UpdateWR", false);
    for half in 2..=400 {
        let at = half * 10 * NS;
        for i in 0..10 {
            put(&mut e, at - 400_000, &format!("R{i}"), true);
        }
        for i in 0..8 {
            put(&mut e, at - 400_000, &format!("C{i}"), true);
        }
        // Odd parity during otherwise valid NOPs makes the enable boundary
        // observable; parity reports do not veto mission commands.
        put(&mut e, at - 400_000, "ARFU", true);
        put(&mut e, at - 400_000, "APAR", false);
        put(&mut e, at, "CK_t", half % 2 == 0);
        put(&mut e, at, "CK_c", half % 2 != 0);
    }
    for l in include_str!("../../../scenarios/pin-rw.jsonl")
        .lines()
        .skip(1)
    {
        let v: serde_json::Value = serde_json::from_str(l).unwrap();
        let at = v["at"].as_u64().unwrap();
        let ds: Vec<PinDrive> = serde_json::from_value(v["drives"].clone()).unwrap();
        for offset in [0, 3100 * NS] {
            if offset != 0 && at < 1198 * NS / 100 {
                continue;
            }
            for d in &ds {
                let data = d.pin.starts_with("WDQS")
                    || d.pin.starts_with("DQ")
                    || d.pin.starts_with("DBI");
                let delta = if offset != 0 && data {
                    if at < 30 * NS { 20 * NS } else { 40 * NS }
                } else {
                    0
                };
                // At this 20x scale the Table 92 window around the
                // tWDQS2DQ_I latch (tDIVW = 0.30 UI = 1.5 ns, latch 150 ps
                // after WDQS) needs DQ/DBI set up 600 ps before the edge;
                // drive them 1 ns earlier than the scaled 400 ps lead.
                let lead = if d.pin.starts_with("DQ") || d.pin.starts_with("DBI") {
                    NS
                } else {
                    0
                };
                let t = at * 20 + offset + delta - lead;
                let all = e.entry(t).or_default();
                all.retain(|old| old.pin != d.pin);
                all.push(d.clone());
            }
        }
    }
    // The update takes effect at 3065 ns, between the 3060 ns cycle's edges.
    // Even parity on that rising edge leaves only its falling edge (3070 ns,
    // after the effective time) odd: the project policy binds both edges to
    // the mode at the cycle's rising edge, so the cycle is still checked.
    put(&mut e, 3060 * NS - 400_000, "APAR", true);
    let mut s = session(c);
    let mut log = Logs::default();
    run(&mut s, e, 4000 * NS, &mut log).unwrap();
    let update = log
        .observations
        .iter()
        .find(|o| o.kind == "ModeRegistersUpdated")
        .unwrap();
    assert_eq!(update.at, SimTime(3040 * NS));
    let modes: hbm3_model::registers::WrapperModeUpdate =
        serde_json::from_str(&update.detail).unwrap();
    assert_eq!(modes.before[1], Some(4));
    assert_eq!(modes.after[1], Some(5));
    assert_eq!(modes.after[2], Some(8));
    assert_eq!(modes.update_delay_fs, 25 * NS);
    let later: Vec<_> = log
        .observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced" && o.at.0 > 3100 * NS)
        .collect();
    assert_eq!(later.len(), 16);
    assert!(later.iter().all(|o| o.beat.unwrap().known_mask == u32::MAX));
    assert_eq!(later[0].at, SimTime(3860 * NS));
    assert!(s.inspect_core().test_port.reset_required.is_none());
    let reports = s.drain_ca_reports();
    let boundary = reports
        .iter()
        .find(|r| r.checked && r.cycle == SimTime(3060 * NS))
        .unwrap();
    assert_eq!(boundary.frames.len(), 2);
    assert_eq!(boundary.value, hbm3_model::pins::Logic::One);
    assert!(!reports.iter().any(|r| r.checked && r.cycle.0 >= 3080 * NS));
}

#[test]
fn destructive_update_keeps_delivered_read_prefix_and_retires_remaining_outputs() {
    let mut e = events();
    let mut moved = Vec::new();
    for (&at, ds) in &mut e {
        if at >= 110 * NS {
            let mut shifted = Vec::new();
            ds.retain(|d| {
                if port(&d.pin) {
                    shifted.push(d.clone());
                    false
                } else {
                    true
                }
            });
            if !shifted.is_empty() {
                moved.push((at + 3 * NS + 125_000, shifted));
            }
        }
    }
    for (at, ds) in moved {
        e.entry(at).or_default().extend(ds);
    }
    let mut s = session(config());
    let mut log = Logs::default();
    run(&mut s, e, 550 * NS, &mut log).unwrap();
    let effect = SimTime(443 * NS + 125_000);
    let read: Vec<_> = log
        .observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    // PC0 has produced five beats, PC1 its first beat before this update.
    assert_eq!(read.len(), 6);
    assert!(
        read.iter()
            .all(|o| o.at < effect && o.beat.unwrap().known_mask == u32::MAX)
    );
    assert!(
        log.pins.iter().any(|(pc, p)| *pc == 0
            && p.at == SimTime(442 * NS)
            && p.pins["DQ0"].value != Logic::X)
    );
    assert!(
        log.pins
            .iter()
            .any(|(pc, p)| *pc == 0 && p.at == effect && p.pins["DQ0"].value == Logic::X)
    );
    assert!(!log.pins.iter().any(|(_, p)| p.at > effect
        && p.at < SimTime(453 * NS + 125_000)
        && p.pins["DQ0"].value != Logic::X));
    let read = s
        .inspect_core()
        .operations
        .into_iter()
        .find(|p| !p.is_write())
        .unwrap();
    assert_eq!(read.cancellation.unwrap().0, effect);
}
