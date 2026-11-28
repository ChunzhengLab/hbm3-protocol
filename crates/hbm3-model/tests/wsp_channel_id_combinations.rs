//! Independent CHANNEL_ID/WSP combinations. Oracles: JESD238B.01 §§3.1, 6.1.1,
//! 6.7.2, 6.11.2, 13.5.9, 13.5.13; Tables 20/23/28/65/106/108/118/
//! 122/133/134; SPEC v0.3. No evaluate()/core constraint compiler oracle.
//! All AC numbers/internal clock offsets below are synthetic, not device
//! compliance. Exact CHANNEL_ID deadlines are SPEC's maximum-delay realization;
//! DCM starting at UpdateWR (not UpdateWR+tUPDMRS) is the project policy (design decision #14).
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::{Command, Observation},
    duty_cycle::Measurement,
    lifecycle::InitState,
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    types::{SimDuration, SimTime},
    wdqs_alignment::PhaseSample,
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const HOLD: u64 = 500_000;
const ON: u64 = 5 * NS;
const OFF: u64 = 3 * NS;
const UPD: u64 = 7 * NS;
const CK: u64 = 500_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn profile(s: &str) -> Config {
    serde_json::from_str(s).unwrap()
}
fn config() -> Config {
    let mut c = profile(include_str!("../../../profiles/synthetic-duty-cycle.json"));
    let wsp = profile(include_str!("../../../profiles/synthetic-joint-wsp.json"));
    c.wsp = wsp.wsp;
    c.features.push("mbist".into());
    c.channel_id = profile(include_str!("../../../profiles/synthetic-channel-id.json")).channel_id;
    c.mode_register_port = profile(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .mode_register_port;
    c.wdqs_alignment = profile(include_str!(
        "../../../profiles/synthetic-wdqs-alignment.json"
    ))
    .wdqs_alignment;
    c
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic CA/DWORD windows".into(),
    )
    .unwrap()
}
fn logic(b: bool) -> Logic {
    if b { Logic::One } else { Logic::Zero }
}
fn put(e: &mut Events, at: u64, pin: impl Into<String>, value: Logic) {
    let pin = pin.into();
    let ds = e.entry(at).or_default();
    ds.retain(|d| d.pin != pin);
    ds.push(PinDrive {
        pin,
        driver: Driver::Controller,
        value,
    });
}
fn bit(e: &mut Events, at: u64, pin: impl Into<String>, b: bool) {
    put(e, at, pin, logic(b));
}
fn shared(pin: &str) -> bool {
    matches!(
        pin,
        "WRCK" | "WRST_n" | "SelectWIR" | "CaptureWR" | "ShiftWR" | "UpdateWR" | "WSI" | "RESET_n"
    )
}
/// Table 106/Figure 100: capture/shift rising, update falling; controls are
/// separated from SelectWIR changes. WIR is exactly 13 bits, LSB first.
struct Wire {
    events: Events,
    rise: u64,
}
impl Wire {
    fn new() -> Self {
        let mut w = Self {
            events: Events::new(),
            rise: 110 * NS,
        };
        for p in [
            "WRCK",
            "WRST_n",
            "SelectWIR",
            "CaptureWR",
            "ShiftWR",
            "UpdateWR",
            "WSI",
            "CK_t",
            "WDQS0_t",
            "WDQS1_t",
        ] {
            bit(&mut w.events, 0, p, false);
        }
        for p in ["CK_c", "WDQS0_c", "WDQS1_c", "RESET_n"] {
            bit(&mut w.events, 0, p, true);
        }
        for i in 0..10 {
            bit(&mut w.events, 0, format!("R{i}"), true);
        }
        for i in 0..8 {
            bit(&mut w.events, 0, format!("C{i}"), true);
        }
        bit(&mut w.events, 100 * NS, "WRST_n", true);
        for _ in 0..3 {
            w.cycle(false, None, false, false);
        }
        w
    }
    fn cycle(&mut self, wir: bool, input: Option<bool>, capture: bool, update: bool) -> u64 {
        let r = self.rise;
        bit(&mut self.events, r - 2 * NS, "SelectWIR", wir);
        bit(&mut self.events, r - 2 * NS, "WSI", input.unwrap_or(false));
        bit(&mut self.events, r - 2 * NS, "ShiftWR", input.is_some());
        bit(&mut self.events, r - 2 * NS, "CaptureWR", capture);
        bit(&mut self.events, r, "WRCK", true);
        bit(&mut self.events, r + 600_000, "ShiftWR", false);
        bit(&mut self.events, r + 600_000, "CaptureWR", false);
        if update {
            bit(&mut self.events, r + 8 * NS, "UpdateWR", true);
            bit(&mut self.events, r + 10 * NS + 600_000, "UpdateWR", false);
        }
        bit(&mut self.events, r + 10 * NS, "WRCK", false);
        self.rise += 20 * NS;
        r + 10 * NS
    }
    fn instruction(&mut self, code: u16) -> u64 {
        self.cycle(true, None, false, false);
        for i in 0..13 {
            self.cycle(true, Some(code & (1 << i) != 0), false, false);
        }
        let at = self.cycle(true, None, false, true);
        self.cycle(false, None, false, false);
        at
    }
    fn enable(&mut self, value: bool) -> u64 {
        self.cycle(false, Some(value), false, false);
        self.cycle(false, None, false, true)
    }
    fn image(&mut self, bytes: [u8; 16]) -> u64 {
        for i in 0..128 {
            self.cycle(
                false,
                Some(bytes[i / 8] & (1 << (i % 8)) != 0),
                false,
                false,
            );
        }
        self.cycle(false, None, false, true)
    }
}
/// Explicit programmed image, not read back from Simulator: Tables 11–27.
/// WL=4 RL=6 WR=10 RAS=20 RTP=4, drive=010/010, VREF=100000;
/// DBI/parity/metadata/ECC report/training/DCM disabled. Vendor/RFU padding=0.
fn mr_image(mr8: u8, mr11: u8) -> [u8; 16] {
    [
        4, 4, 6, 10, 20, 4, 0x12, 0, mr8, 0, 0, mr11, 0, 0, 0x20, 0x20,
    ]
}
#[derive(Default)]
struct Log {
    obs: Vec<Observation>,
    pins: Vec<(u8, ReadPinSnapshot)>,
}
fn step(s: &mut ActPinSession, at: u64, ds: &[PinDrive], l: &mut Log) -> Result<(), String> {
    let result = s.advance(SimTime(at), ds);
    l.obs.extend(s.drain_observations());
    l.pins.extend(s.drain_read_pins());
    result
}
fn run(
    s: &mut ActPinSession,
    e: &Events,
    from: u64,
    through: u64,
    l: &mut Log,
) -> Result<(), String> {
    let mut last = None;
    for (&at, ds) in e.range(from..=through) {
        while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
            step(s, t.0, &[], l)?;
        }
        step(s, at, ds, l)?;
        last = Some(at);
    }
    while let Some(t) = s.next_completion().filter(|t| t.0 <= through) {
        step(s, t.0, &[], l)?;
        last = Some(t.0);
    }
    if last != Some(through) {
        step(s, through, &[], l)?;
    }
    Ok(())
}
fn pin_at(l: &Log, pc: u8, at: u64) -> &ReadPinSnapshot {
    l.pins
        .iter()
        .rev()
        .find(|(p, s)| *p == pc && s.at.0 <= at)
        .map(|(_, s)| s)
        .expect("nonempty physical output history")
}
fn dword_names() -> Vec<String> {
    [("DQ", 32), ("DBI", 4), ("ECC", 2), ("SEV", 2), ("RD", 2)]
        .into_iter()
        .flat_map(|(p, n)| (0..n).map(move |i| format!("{p}{i}")))
        .chain(["DPAR".into()])
        .collect()
}
fn assert_dword(l: &Log, at: u64, expected: Logic) {
    for pc in 0..2 {
        let p = pin_at(l, pc, at);
        assert_eq!(p.pins.len(), 46, "43 bidirectional + RDQS pair + DERR");
        for n in dword_names() {
            assert_eq!(p.pins[&n].value, expected, "PC{pc} {n} at {at}");
            if expected != Logic::Z {
                assert_eq!(
                    p.pins[&n].drivers.get(&Driver::Device),
                    Some(&expected),
                    "PC{pc} {n}"
                );
            }
        }
    }
}
fn assert_default_outputs(l: &Log, at: u64) {
    for pc in 0..2 {
        let p = pin_at(l, pc, at);
        for (n, v) in [
            ("RDQS_t", Logic::Zero),
            ("RDQS_c", Logic::One),
            ("DERR", Logic::Zero),
        ] {
            assert_eq!(p.pins[n].value, v, "PC{pc} {n} at {at}");
        }
    }
}
fn restored(s: &ActPinSession) -> ActPinSession {
    ActPinSession::from_snapshot_bytes(
        &s.snapshot_bytes("wsp-channel-id").unwrap(),
        "wsp-channel-id",
    )
    .unwrap()
}
fn assert_same(a: &mut ActPinSession, b: &mut ActPinSession, la: &Log, lb: &Log) {
    assert_eq!(a.inspect_core(), b.inspect_core());
    assert_eq!(
        serde_json::to_value(&la.obs).unwrap(),
        serde_json::to_value(&lb.obs).unwrap()
    );
    assert_eq!(
        serde_json::to_value(&la.pins).unwrap(),
        serde_json::to_value(&lb.pins).unwrap()
    );
    assert_eq!(
        serde_json::to_value(a.drain_wso()).unwrap(),
        serde_json::to_value(b.drain_wso()).unwrap()
    );
    assert_eq!(
        a.snapshot_bytes("end").unwrap(),
        b.snapshot_bytes("end").unwrap()
    );
}
fn clock(e: &mut Events, first: u64, end: u64, ck: u64) {
    for half in 0..=(end - first) * 2 / ck {
        let at = first + half * ck / 2;
        bit(e, at, "CK_t", half % 2 == 0);
        bit(e, at, "CK_c", half % 2 != 0);
    }
}
/// Tables 30/31 MRS C-bus truth table, independently transcribed.
fn ca_mrs(e: &mut Events, at: u64, ck: u64, a: u8, v: u8) {
    let words = [
        [
            false,
            false,
            false,
            a & 16 != 0,
            v & 32 != 0,
            v & 64 != 0,
            v & 128 != 0,
            a & 1 != 0,
        ],
        [
            a & 2 != 0,
            a & 4 != 0,
            a & 8 != 0,
            v & 1 != 0,
            v & 2 != 0,
            v & 4 != 0,
            v & 8 != 0,
            v & 16 != 0,
        ],
        [true; 8],
    ];
    for (edge, bits) in words.into_iter().enumerate() {
        for (i, v) in bits.into_iter().enumerate() {
            bit(e, at + edge as u64 * ck / 2 - 20_000, format!("C{i}"), v);
        }
    }
}
fn refab(e: &mut Events, at: u64, ck: u64) {
    for (i, v) in [
        true, true, false, false, false, false, false, false, false, false,
    ]
    .into_iter()
    .enumerate()
    {
        bit(e, at - 20_000, format!("R{i}"), v);
        bit(e, at + ck / 2 - 20_000, format!("R{i}"), true);
    }
}
fn pulses(e: &mut Events, first: u64, count: u64, high: [u64; 2], ck: u64) {
    for (pc, high) in high.into_iter().enumerate() {
        for i in 0..count {
            let t = first + i * ck / 2;
            for (at, v) in [(t, true), (t + high, false)] {
                bit(e, at, format!("WDQS{pc}_t"), v);
                bit(e, at, format!("WDQS{pc}_c"), !v);
            }
        }
    }
}

#[test]
fn a_channel_id_all_dword_deadlines_shift_capture_and_snapshot() {
    let mut w = Wire::new();
    w.instruction(0x10);
    w.image(mr_image(0, 0)); // explicitly disable features, including MR9
    let load = w.instruction(0x000b);
    let shifted = w.cycle(false, Some(true), false, false);
    w.cycle(false, None, true, false); // Table 118: capture must not erase ENABLE shift stage.
    let on = w.cycle(false, None, false, true);
    let off = w.enable(false);
    let high_again = w.enable(true);
    let bypass = w.instruction(0);
    let mut s = session(config());
    let mut l = Log::default();
    run(&mut s, &w.events, 0, load - 1, &mut l).unwrap();
    assert_dword(&l, load - 1, Logic::Z);
    run(&mut s, &w.events, load, shifted + NS, &mut l).unwrap();
    // Table118: selecting CHANNEL_ID with ENABLE=0 keeps default outputs;
    // shifting ENABLE alone cannot make any lane HIGH.
    assert_dword(&l, shifted + NS, Logic::Z);
    let cut = on + 2 * NS;
    run(&mut s, &w.events, shifted + NS + 1, cut, &mut l).unwrap();
    assert_dword(&l, cut, Logic::Z);
    // Snapshot contains a not-yet-delivered output, or its confirmed prefix.
    let mut b = restored(&s);
    let mut la = Log::default();
    let mut lb = Log::default();
    for model_and_log in [(&mut s, &mut la), (&mut b, &mut lb)] {
        run(
            model_and_log.0,
            &w.events,
            cut + 1,
            bypass + OFF + NS,
            model_and_log.1,
        )
        .unwrap();
    }
    assert_same(&mut s, &mut b, &la, &lb);
    l.pins.extend(la.pins);
    for t in [
        on + ON,
        on + ON + 1,
        off + OFF - 1,
        high_again + ON,
        high_again + ON + 1,
        bypass + OFF - 1,
    ] {
        assert_dword(&l, t, Logic::One);
        assert_default_outputs(&l, t);
    }
    for t in [
        on + ON - 1,
        off + OFF,
        off + OFF + 1,
        high_again + ON - 1,
        bypass + OFF,
        bypass + OFF + 1,
    ] {
        assert_dword(&l, t, Logic::Z);
        assert_default_outputs(&l, t);
    }
    // MR0 DBI/parity disabled and MR9 metadata/ECC-report disabled throughout.
    assert_eq!(s.mode_register(0).unwrap().unwrap() & 0x33, 0);
    assert_eq!(s.mode_register(9).unwrap().unwrap() & 0x43, 0);
    assert!(s.inspect_core().test_port.reset_required.is_some());
}

#[test]
fn a_channel_id_controller_low_has_two_driver_evidence() {
    let mut w = Wire::new();
    w.instruction(11);
    let on = w.enable(true);
    for p in [
        "DQ0", "DQ32", "DBI0", "DBI4", "ECC0", "ECC2", "SEV0", "SEV2", "DPAR0", "DPAR1",
    ] {
        put(&mut w.events, on + ON + NS, p, Logic::Zero);
    }
    let mut s = session(config());
    let mut l = Log::default();
    run(&mut s, &w.events, 0, on + ON + 2 * NS, &mut l).unwrap();
    for pc in 0..2 {
        for name in ["DQ0", "DBI0", "ECC0", "SEV0", "DPAR"] {
            let p = &pin_at(&l, pc, on + ON + NS).pins[name];
            assert_eq!(p.drivers.get(&Driver::Device), Some(&Logic::One));
            assert_eq!(p.drivers.get(&Driver::Controller), Some(&Logic::Zero));
            assert!(p.contention, "PC{pc} {name}");
            assert_eq!(p.value, Logic::X);
        }
    }
}

#[test]
fn a_rd0_to_rd3_controller_inputs_are_not_sampled_and_contend_when_identifying() {
    let mut w = Wire::new();
    let rd = [Logic::Zero, Logic::One, Logic::X, Logic::Zero];
    for (i, value) in rd.into_iter().enumerate() {
        put(&mut w.events, NS, format!("RD{i}"), value);
    }
    // With no lane repair, even an X on RD2 must not contaminate real DQ
    // writes or their readback. The asymmetric pattern also checks PC routing.
    for line in include_str!("../../../scenarios/pin-rw.jsonl")
        .lines()
        .skip(1)
    {
        let v: serde_json::Value = serde_json::from_str(line).unwrap();
        let drives: Vec<PinDrive> = serde_json::from_value(v["drives"].clone()).unwrap();
        for d in drives {
            put(&mut w.events, v["at"].as_u64().unwrap(), d.pin, d.value);
        }
    }
    w.instruction(11);
    let on = w.enable(true);
    // pin-rw.jsonl ends with a rising CK edge at 41 ns; the identification
    // runs hundreds of ns longer in mission mode, which needs a valid CK.
    bit(&mut w.events, 41 * NS + NS / 2, "CK_t", false);
    bit(&mut w.events, 41 * NS + NS / 2, "CK_c", true);
    clock(&mut w.events, 42 * NS, on + ON + 2 * NS, NS);
    let mut c = config();
    c.ck_period_fs = NS; // the existing physical RW fixture's declared CK
    let mut s = session(c);
    let mut l = Log::default();
    run(&mut s, &w.events, 0, on + ON + NS, &mut l).unwrap();
    for pc in 0..2 {
        for lane in 0..2 {
            let name = format!("RD{lane}");
            let before = &pin_at(&l, pc, 2 * NS).pins[&name];
            assert_eq!(
                before
                    .drivers
                    .get(&Driver::Device)
                    .copied()
                    .unwrap_or(Logic::Z),
                Logic::Z
            );
            assert_eq!(
                before.drivers.get(&Driver::Controller),
                Some(&rd[pc as usize * 2 + lane])
            );
            let after = &pin_at(&l, pc, on + ON).pins[&name];
            assert_eq!(after.drivers.get(&Driver::Device), Some(&Logic::One));
            assert!(after.contention);
        }
    }
    let reads: Vec<_> = l
        .obs
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 16);
    for base in [100, 200] {
        for i in 0..8 {
            assert!(reads.iter().any(
                |o| o.beat.unwrap().value == base + i && o.beat.unwrap().known_mask == u32::MAX
            ));
        }
    }
}

#[test]
fn a_each_exit_still_needs_functional_reset_and_initialization_before_write_read() {
    for exit in 0..3 {
        let mut w = Wire::new();
        w.instruction(11);
        w.enable(true);
        let end = match exit {
            0 => {
                let t = w.rise + NS;
                bit(&mut w.events, t, "WRST_n", false);
                t + NS
            }
            1 => w.instruction(0) + OFF + NS,
            _ => w.enable(false) + OFF + NS,
        };
        let mut c = profile(include_str!(
            "../../../profiles/synthetic-pin-initialization.json"
        ));
        c.channel_id = config().channel_id;
        let mut s = session(c);
        let mut l = Log::default();
        run(&mut s, &w.events, 0, end, &mut l).unwrap();
        assert!(s.inspect_core().test_port.reset_required.is_some());
        assert_dword(&l, end - NS, Logic::Z);
        // Attempt a real pin WRITE/READ fixture without functional reset.
        let mut bad = restored(&s);
        let mut attempt = Events::new();
        for line in include_str!("../../../scenarios/pin-rw.jsonl")
            .lines()
            .skip(1)
        {
            let v: serde_json::Value = serde_json::from_str(line).unwrap();
            let ds: Vec<PinDrive> = serde_json::from_value(v["drives"].clone()).unwrap();
            for d in ds {
                put(
                    &mut attempt,
                    end + 10 * NS + v["at"].as_u64().unwrap(),
                    d.pin,
                    d.value,
                );
            }
        }
        let mut denied = Log::default();
        let _ = run(&mut bad, &attempt, end + 1, end + 100 * NS, &mut denied);
        assert!(
            !denied
                .obs
                .iter()
                .any(|o| o.kind == "ReadBeatProduced" || o.kind == "WriteBeatReceived")
        );
        assert!(bad.inspect_core().test_port.reset_required.is_some());
        // Reuse only the existing physical RESET_n + initialization + RW tail.
        // Shift it as a unit: RESET low=1us, tINIT3=4ms, explicit CA MR writes.
        let base = end + 10 * NS;
        let mut recovery = Events::new();
        bit(&mut recovery, base, "WRST_n", false);
        for line in include_str!("../../../scenarios/pin-wsp-mbist-reset-rw.jsonl")
            .lines()
            .skip(1)
        {
            let v: serde_json::Value = serde_json::from_str(line).unwrap();
            let t = v["at"].as_u64().unwrap();
            if t < 460 * NS {
                continue;
            }
            let ds: Vec<PinDrive> = serde_json::from_value(v["drives"].clone()).unwrap();
            for d in ds
                .into_iter()
                .filter(|d| !shared(&d.pin) || d.pin == "RESET_n")
            {
                put(&mut recovery, base + t - 460 * NS, d.pin, d.value);
            }
        }
        let mut recovered = Log::default();
        run(
            &mut s,
            &recovery,
            end + 1,
            base + 4_001_764_010_000 - 460 * NS,
            &mut recovered,
        )
        .unwrap();
        assert_eq!(s.inspect_core().initialization, InitState::Ready);
        assert!(s.inspect_core().test_port.reset_required.is_none());
        let reads: Vec<_> = recovered
            .obs
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(reads.len(), 16, "exit {exit}");
        for base in [100, 200] {
            for i in 0..8 {
                assert!(
                    reads.iter().any(|o| o.beat.unwrap().value == base + i
                        && o.beat.unwrap().known_mask == u32::MAX)
                );
            }
        }
    }
}

#[test]
fn b_wrapper_alignment_phase_deadlines_exit_and_snapshot() {
    let mut w = Wire::new();
    w.instruction(0x10);
    let enter = w.image(mr_image(8, 0));
    // Exit via CA to exercise both entry paths, without a long idle scan.
    let start = enter + UPD + 2 * NS;
    let exit = start + 8 * NS;
    clock(&mut w.events, enter - 2 * NS, exit + 12 * NS, CK);
    for pc in 0..2 {
        let first = if pc == 0 {
            start - 50_000
        } else {
            start + 50_000
        };
        for edge in 0..16 {
            let at = first + edge * CK / 4;
            bit(&mut w.events, at, format!("WDQS{pc}_t"), edge % 2 == 0);
            bit(&mut w.events, at, format!("WDQS{pc}_c"), edge % 2 != 0);
        }
    }
    ca_mrs(&mut w.events, exit, CK, 8, 0);
    let sampled = start + CK;
    let output = sampled + 200_000;
    let cut = output - 1;
    let mut s = session(config());
    let mut head = Log::default();
    run(&mut s, &w.events, 0, cut, &mut head).unwrap();
    let mut b = restored(&s);
    let mut la = Log::default();
    let mut lb = Log::default();
    run(&mut s, &w.events, cut + 1, exit + 11 * NS, &mut la).unwrap();
    run(&mut b, &w.events, cut + 1, exit + 11 * NS, &mut lb).unwrap();
    assert_same(&mut s, &mut b, &la, &lb);
    head.obs.extend(la.obs);
    head.pins.extend(la.pins);
    let phases: Vec<PhaseSample> = head
        .obs
        .iter()
        .filter(|o| o.kind == "WdqsAlignmentSample")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect();
    for pc in 0..2 {
        let expected = if pc == 0 { Logic::One } else { Logic::Zero };
        let p = phases
            .iter()
            .find(|p| p.pc == pc && p.sampled_at == SimTime(sampled))
            .unwrap();
        assert_eq!(p.value, expected);
        assert!(p.running);
        assert_eq!(p.output_at, SimTime(output));
        // At the previous CK, PC0 had its first (early) pulse; PC1 had
        // none yet. PC1 therefore changes X -> LOW at this output deadline.
        assert_eq!(
            pin_at(&head, pc, output - 1).pins["DERR"].value,
            [Logic::One, Logic::X][pc as usize]
        );
        for t in [output, output + 1] {
            assert_eq!(pin_at(&head, pc, t).pins["DERR"].value, expected);
        }
        assert_eq!(
            pin_at(&head, pc, exit + 10 * NS).pins["DERR"].value,
            Logic::Zero
        );
        assert_eq!(
            pin_at(&head, pc, exit + 10 * NS + 1).pins["DERR"].value,
            Logic::Zero
        );
    }
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
    assert!(!s.alignment().unwrap().enabled);
    assert!(
        head.obs
            .iter()
            .any(|o| o.command.as_ref().is_some_and(|c| c.start.0 > enter
                && c.start.0 < enter + UPD
                && matches!(c.command, Command::RowNop | Command::ColumnNop)))
    );
}

#[test]
fn b_tupdmrs_allows_nops_but_refab_only_at_or_after_boundary() {
    // Move UpdateWR by +/-1fs relative to a fixed mission edge. This tests
    // actual CA acceptance at deadline-1/0/+1 without an off-grid CA command.
    for delta in [-1i64, 0, 1] {
        let mut w = Wire::new();
        w.instruction(0x10);
        let update = w.image(mr_image(8, 0));
        let target = update + UPD;
        let mut e = Events::new();
        for (at, ds) in w.events {
            let at = if at > 100 * NS {
                (at as i64 - delta) as u64
            } else {
                at
            };
            for d in ds {
                put(&mut e, at, d.pin, d.value);
            }
        }
        clock(&mut e, target - 5 * NS, target + NS, CK);
        refab(&mut e, target, CK);
        let mut s = session(config());
        let mut l = Log::default();
        let result = run(&mut s, &e, 0, target + NS, &mut l);
        if delta < 0 {
            let error = result.unwrap_err();
            assert!(error.contains("tUPDMRS"), "{error}");
        } else {
            result.unwrap();
            assert!(l.obs.iter().any(|o| {
                o.command.as_ref().is_some_and(|r| {
                    r.start == SimTime(target) && matches!(r.command, Command::RefreshAll { pc: 0 })
                })
            }));
        }
    }
}

fn dcm_wave(code: u8) -> (Wire, u64) {
    let mut w = Wire::new();
    w.instruction(0x10);
    let at = w.image(mr_image(2, code));
    pulses(&mut w.events, at - CK + CK / 4, 28, [110_000, 125_000], CK);
    (w, at)
}
fn measurements(l: &Log) -> Vec<Measurement> {
    l.obs
        .iter()
        .filter(|o| o.kind == "DcmMeasurement")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect()
}
#[test]
fn b_wrapper_dcm_nonzero_mr11_update_edge_measurement_and_snapshot() {
    let (mut w, at) = dcm_wave(0x7f);
    let off = w.image(mr_image(0, 0x7f));
    let deadline = at + 6 * NS;
    let cut = at + 3 * NS;
    let mut s = session(config());
    let mut head = Log::default();
    run(&mut s, &w.events, 0, cut, &mut head).unwrap();
    assert_eq!(s.duty_cycle().unwrap().start, Some(SimTime(at)));
    assert_eq!(s.mode_register(8).unwrap(), Some(2));
    assert_eq!(s.mode_register(11).unwrap(), Some(0x7f));
    let mut b = restored(&s);
    let mut la = Log::default();
    let mut lb = Log::default();
    run(&mut s, &w.events, cut + 1, off + UPD + NS, &mut la).unwrap();
    run(&mut b, &w.events, cut + 1, off + UPD + NS, &mut lb).unwrap();
    assert_same(&mut s, &mut b, &la, &lb);
    head.obs.extend(la.obs);
    head.pins.extend(la.pins);
    let m = measurements(&head);
    assert_eq!(m.len(), 2);
    // Table 23: PC0 code F adds21ps, PC1 code7 subtracts22ps (profile).
    // 110+21=131ps >=125ps; 125-22=103ps <125ps: Table 65 HIGH/LOW.
    for pc in 0..2 {
        let expected = [Logic::One, Logic::Zero][pc as usize];
        let m = &m[pc as usize];
        assert_eq!(m.at, SimTime(deadline));
        assert_eq!(m.pulses, 24);
        assert_eq!(m.dca_code, [15, 7][pc as usize]);
        assert_eq!(m.internal_offset_fs, Some([21_000, -22_000][pc as usize]));
        assert_eq!(m.result, expected);
        assert_eq!(pin_at(&head, pc, deadline - 1).pins["DERR"].value, Logic::X);
        for t in [deadline, deadline + 1, off + UPD - 1] {
            assert_eq!(pin_at(&head, pc, t).pins["DERR"].value, expected);
        }
        for t in [off + UPD, off + UPD + 1] {
            assert_eq!(pin_at(&head, pc, t).pins["DERR"].value, Logic::Zero);
        }
    }
}

#[test]
fn b_active_dcm_mr11_change_is_unsupported_and_entire_image_is_atomic() {
    let (mut w, first) = dcm_wave(0x7f);
    let mut image = mr_image(2, 0x19);
    image[1] = 5;
    image[2] = 8;
    let changed = w.image(image);
    let mut c = config();
    c.duty_cycle.as_mut().unwrap().measurement_time.value = 6000 * NS;
    // Keep WDQS continuous throughout the active, incomplete measurement.
    w.events.retain(|at, ds| {
        if *at > 0 {
            ds.retain(|d| !d.pin.starts_with("WDQS"));
        }
        true
    });
    pulses(
        &mut w.events,
        first - CK + CK / 4,
        (changed - first + 2 * NS) * 2 / CK,
        [110_000, 125_000],
        CK,
    );
    let mut s = session(c);
    let mut l = Log::default();
    run(&mut s, &w.events, 0, changed - 1, &mut l).unwrap();
    let before: Vec<_> = (0..16).map(|a| s.mode_register(a).unwrap()).collect();
    assert!(!s.duty_cycle().unwrap().completed);
    let error = run(&mut s, &w.events, changed, changed + NS, &mut l).unwrap_err();
    assert!(
        error.contains("MR11") && error.contains("not supported"),
        "{error}"
    );
    assert!(
        s.diagnostics()
            .iter()
            .any(|d| d.decision.as_ref().is_some_and(
                |decision| decision.status == hbm3_model::decision::DecisionStatus::Unsupported
            ))
    );
    assert_eq!(
        (0..16)
            .map(|a| s.mode_register(a).unwrap())
            .collect::<Vec<_>>(),
        before
    );
    assert!(measurements(&l).is_empty());
}

#[test]
fn b_dcm_disable_change_mr11_reenable_and_ca_mrs_agree() {
    let (mut w, first) = dcm_wave(0x7f);
    let off = w.image(mr_image(0, 0x7f));
    let changed = w.image(mr_image(0, 0));
    let again = w.image(mr_image(2, 0));
    pulses(
        &mut w.events,
        again - CK + CK / 4,
        28,
        [110_000, 125_000],
        CK,
    );
    let mut s = session(config());
    let mut l = Log::default();
    run(&mut s, &w.events, 0, again + 8 * NS, &mut l).unwrap();
    let m = measurements(&l);
    assert_eq!(m.len(), 4);
    for (n, at, results) in [
        (0, first, [Logic::One, Logic::Zero]),
        (2, again, [Logic::Zero, Logic::One]),
    ] {
        for pc in 0..2 {
            assert_eq!(m[n + pc].result, results[pc]);
            assert_eq!(m[n + pc].at, SimTime(at + 6 * NS));
        }
    }
    assert!(changed > off + UPD && again > changed + UPD);
    // Independent expected results also checked via actual CA programming.
    let mut ca = Wire::new();
    clock(&mut ca.events, NS, 50 * NS, CK);
    ca_mrs(&mut ca.events, NS, CK, 11, 0x7f);
    ca_mrs(&mut ca.events, 12 * NS, CK, 8, 2);
    pulses(
        &mut ca.events,
        12 * NS - CK + CK / 4,
        28,
        [110_000, 125_000],
        CK,
    );
    let mut model = session(config());
    let mut log = Log::default();
    run(&mut model, &ca.events, 0, 20 * NS, &mut log).unwrap();
    let ca_m = measurements(&log);
    assert_eq!(ca_m.len(), 2);
    for pc in 0..2 {
        assert_eq!(ca_m[pc].result, [Logic::One, Logic::Zero][pc]);
        assert_eq!(ca_m[pc].dca_code, m[pc].dca_code);
    }
    assert_eq!(model.mode_register(8).unwrap(), Some(2));
    assert_eq!(model.mode_register(11).unwrap(), Some(0x7f));
}

fn stack() -> PinStack {
    PinStack::new(BTreeMap::from([
        (0, session(config())),
        (2, session(config())),
    ]))
    .unwrap()
}
fn stack_events(w: &Events) -> BTreeMap<u64, PinStackStep> {
    w.iter()
        .map(|(&at, ds)| {
            let mut step = PinStackStep {
                at: SimTime(at),
                ..Default::default()
            };
            for d in ds {
                if shared(&d.pin) {
                    step.shared.push(d.clone());
                } else {
                    for ch in [0, 2] {
                        step.channels.entry(ch).or_default().push(d.clone());
                    }
                }
            }
            (at, step)
        })
        .collect()
}
fn run_stack(s: &mut PinStack, e: &BTreeMap<u64, PinStackStep>, from: u64, end: u64) {
    let mut last = None;
    for step in e.range(from..=end).map(|(_, s)| s) {
        s.advance(step.clone()).unwrap();
        last = Some(step.at.0);
    }
    if last != Some(end) {
        s.advance(PinStackStep {
            at: SimTime(end),
            ..Default::default()
        })
        .unwrap();
    }
}
fn channel_log(s: &PinStack, ch: u8) -> Log {
    let mut c = restored(s.channel(ch).unwrap());
    Log {
        obs: c.drain_observations(),
        pins: c.drain_read_pins(),
    }
}
#[test]
fn c_single_channel_id_preserves_other_channel_pins_modes_and_hold_frontier() {
    let mut w = Wire::new();
    w.instruction(0x020b);
    let on = w.enable(true);
    let shift = on - 30 * NS;
    let mut e = stack_events(&w.events);
    let probe = shift + 250_000;
    e.entry(probe).or_insert(PinStackStep {
        at: SimTime(probe),
        ..Default::default()
    });
    let mut s = stack();
    let initial = s.channel(0).unwrap().inspect_core();
    run_stack(&mut s, &e, 0, probe);
    assert!(s.channel(0).unwrap().confirmed_until().unwrap() > SimTime(shift));
    assert!(s.channel(2).unwrap().confirmed_until().unwrap() < SimTime(shift));
    let mut b =
        PinStack::from_snapshot_bytes(&s.snapshot_bytes("scope").unwrap(), "scope").unwrap();
    let end = on + ON + NS;
    run_stack(&mut s, &e, probe + 1, end);
    run_stack(&mut b, &e, probe + 1, end);
    assert_eq!(
        s.snapshot_bytes("scope").unwrap(),
        b.snapshot_bytes("scope").unwrap()
    );
    let untouched = channel_log(&s, 0);
    let selected = channel_log(&s, 2);
    for t in [on + ON - 1, on + ON, on + ON + 1] {
        assert_dword(&untouched, t, Logic::Z);
        assert_default_outputs(&untouched, t);
        assert_dword(
            &selected,
            t,
            if t < on + ON { Logic::Z } else { Logic::One },
        );
    }
    let ch = s.channel(0).unwrap();
    assert_eq!(ch.inspect_core().mode_registers, initial.mode_registers);
    assert!(!ch.alignment().unwrap().enabled && !ch.duty_cycle().unwrap().enabled);
    assert!(ch.inspect_core().test_port.reset_required.is_none());
}

#[test]
fn c_selected_training_update_has_no_hold_or_tupdmrs_on_other_channel() {
    for mode in [8, 2] {
        let mut w = Wire::new();
        w.instruction(0x0210);
        let at = w.image(mr_image(mode, if mode == 2 { 0x7f } else { 0 }));
        let mut e = stack_events(&w.events);
        // Only selected channel needs WDQS for DCM. Unselected receives a
        // real REFab inside selected tUPDMRS, at its own CK edge.
        if mode == 2 {
            let mut wdqs = Events::new();
            pulses(&mut wdqs, at - CK + CK / 4, 28, [110_000, 125_000], CK);
            for (t, ds) in wdqs {
                e.entry(t)
                    .or_insert_with(|| PinStackStep {
                        at: SimTime(t),
                        ..Default::default()
                    })
                    .channels
                    .entry(2)
                    .or_default()
                    .extend(ds);
            }
        }
        let mut mission = Events::new();
        clock(&mut mission, at - NS, at + 10 * NS, NS);
        refab(&mut mission, at + NS, NS);
        for (t, ds) in mission {
            e.entry(t)
                .or_insert_with(|| PinStackStep {
                    at: SimTime(t),
                    ..Default::default()
                })
                .channels
                .entry(0)
                .or_default()
                .extend(ds);
        }
        // Channel0 uses CK=1ns (independent channel clock, §3.1).
        let mut c0 = config();
        c0.ck_period_fs = NS;
        let mut s =
            PinStack::new(BTreeMap::from([(0, session(c0)), (2, session(config()))])).unwrap();
        let before = s.channel(0).unwrap().inspect_core().mode_registers;
        run_stack(&mut s, &e, 0, at + HOLD - 1);
        assert!(s.channel(0).unwrap().confirmed_until().unwrap() > SimTime(at));
        assert!(s.channel(2).unwrap().confirmed_until().unwrap() < SimTime(at));
        run_stack(&mut s, &e, at + HOLD, at + 9 * NS);
        assert_eq!(s.channel(0).unwrap().inspect_core().mode_registers, before);
        assert_eq!(s.channel(0).unwrap().mode_register(8).unwrap(), Some(0));
        assert_eq!(s.channel(0).unwrap().mode_register(11).unwrap(), Some(0));
        assert!(!s.channel(0).unwrap().alignment().unwrap().enabled);
        assert!(!s.channel(0).unwrap().duty_cycle().unwrap().enabled);
        assert_eq!(s.channel(2).unwrap().mode_register(8).unwrap(), Some(mode));
        if mode == 2 {
            let dcm = s.channel(2).unwrap().duty_cycle().unwrap();
            assert!(dcm.completed);
            assert_eq!(dcm.result, [Logic::One, Logic::Zero]);
        } else {
            assert!(s.channel(2).unwrap().alignment().unwrap().enabled);
        }
        let l = channel_log(&s, 0);
        assert_dword(&l, at + UPD - 1, Logic::Z);
        assert_default_outputs(&l, at + UPD + 1);
        assert!(s.drain_observations().iter().any(|(ch, o)| {
            *ch == 0
                && o.command.as_ref().is_some_and(|r| {
                    r.start == SimTime(at + NS)
                        && matches!(r.command, Command::RefreshAll { pc: 0 })
                })
        }));
    }
}

#[test]
fn c_all_channel_dump_keeps_each_channels_own_mr_content() {
    let mut w = Wire::new();
    w.instruction(0x0010);
    let programmed = w.image(mr_image(0, 0x7f));
    w.instruction(0x1f10);
    let capture_fall = w.cycle(false, None, true, false);
    let mut sample_times = vec![capture_fall + 200_000];
    for _ in 1..128 {
        sample_times.push(w.cycle(false, Some(false), false, false) + 200_000);
    }
    let e = stack_events(&w.events);
    let mut s = stack();
    let cut = sample_times[43];
    run_stack(&mut s, &e, 0, cut);
    let mut b = PinStack::from_snapshot_bytes(&s.snapshot_bytes("dump").unwrap(), "dump").unwrap();
    let end = sample_times[127] + NS;
    run_stack(&mut s, &e, cut + 1, end);
    run_stack(&mut b, &e, cut + 1, end);
    assert_eq!(
        s.snapshot_bytes("dump").unwrap(),
        b.snapshot_bytes("dump").unwrap()
    );
    assert!(capture_fall > programmed + UPD);
    let outputs = s.drain_wso();
    for ch in [0, 2] {
        // Table122 bits88..95 are MR11. 1Fh broadcasts Capture/Shift but
        // does not turn the independently captured data into a global value.
        let expected = if ch == 0 { 0x7f } else { 0 };
        for bit in 0..8 {
            let deadline = sample_times[88 + bit];
            let value = outputs
                .iter()
                .rev()
                .find(|(c, o)| *c == ch && o.at.0 <= deadline)
                .unwrap()
                .1
                .value;
            assert_eq!(
                value,
                logic(expected & (1 << bit) != 0),
                "channel{ch} MR11 OP{bit}"
            );
        }
        assert_eq!(
            s.channel(ch).unwrap().mode_register(11).unwrap(),
            Some(expected)
        );
    }
}

/// The reverse entry/exit pairing: actual CA MR8.OP3 entry followed by
/// physical 128-bit WDR clear. Both paths produce Table28 early/late results.
#[test]
fn b_ca_alignment_then_wrapper_exit_returns_derr_at_tupdmrs() {
    let mut w = Wire::new();
    w.instruction(0x10);
    let exit = w.image(mr_image(0, 0));
    let enter = exit - 20 * NS;
    let start = exit - 8 * NS;
    clock(&mut w.events, enter - 2 * NS, exit + UPD + NS, CK);
    ca_mrs(&mut w.events, enter, CK, 8, 8);
    for pc in 0..2 {
        let first = if pc == 0 {
            start - 50_000
        } else {
            start + 50_000
        };
        for edge in 0..16 {
            let t = first + edge * CK / 4;
            bit(&mut w.events, t, format!("WDQS{pc}_t"), edge % 2 == 0);
            bit(&mut w.events, t, format!("WDQS{pc}_c"), edge % 2 != 0);
        }
    }
    let mut s = session(config());
    let mut l = Log::default();
    run(&mut s, &w.events, 0, exit + UPD + NS, &mut l).unwrap();
    for pc in 0..2 {
        assert_eq!(
            pin_at(&l, pc, start + CK + 200_000).pins["DERR"].value,
            [Logic::One, Logic::Zero][pc as usize]
        );
        // Stopped WDQS leaves no valid phase result until the mode is exited.
        assert_eq!(pin_at(&l, pc, exit + UPD - 1).pins["DERR"].value, Logic::X);
        for t in [exit + UPD, exit + UPD + 1] {
            assert_eq!(pin_at(&l, pc, t).pins["DERR"].value, Logic::Zero);
        }
    }
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
    assert!(!s.alignment().unwrap().enabled);
}

#[test]
fn a_undefined_interface_drives_rd_unknown_and_wrst_cancels_it() {
    let mut w = Wire::new();
    // Table133 MBIST supplies an undefined-interface state; no engine result
    // is invented. This covers RD X independently of CHANNEL_ID's override.
    let undefined = w.instruction(6);
    let reset = w.rise + NS;
    bit(&mut w.events, reset, "WRST_n", false);
    let mut s = session(config());
    let mut l = Log::default();
    run(&mut s, &w.events, 0, reset + NS, &mut l).unwrap();
    assert_dword(&l, undefined + NS, Logic::X);
    assert_dword(&l, reset + NS, Logic::Z);
    assert!(s.inspect_core().test_port.reset_required.is_some());
}
