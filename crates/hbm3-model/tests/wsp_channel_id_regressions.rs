//! CHANNEL_ID/WSP regressions, with expectations from JESD238B.01 and the project design.
//! R1: section 6.7.2 and docs/standards-and-limits.md (CHANNEL_ID): without lane repair,
//! RD inputs are disabled and device RD outputs remain high impedance.
//! R2: sections 6.1.1/6.11.1, Table 23, section 13.5.13/Table 122 and
//! docs/standards-and-limits.md (MODE_REGISTER_DUMP_SET): an unsupported image is atomic.
//! Keeping alignment enabled while changing DCA is Unsupported; clearing OP3
//! in the same image permits the change under the wrapper final-image policy.
//! Helpers copied from wsp_channel_id_combinations; no core evaluator is an oracle.
//! All timing profiles are synthetic mechanism tests, not device compliance.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    decision::DecisionStatus,
    device::{Command, Observation},
    pins::{Driver, Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const CK: u64 = 500_000;
const UPD: u64 = 7 * NS;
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

/// pin-rw has PC0 WRITE at 13ns, WL=4CK, BL8 data at 17..18.75ns;
/// PC1 data is at 18..19.75ns. READ data is at 36..37.75/37..38.75ns.
/// These times and payloads come from the stimulus, not a core timing query.
fn rd_during_write(pin: &str, value: Logic) {
    let mut w = Wire::new();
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
    for rd in ["RD0", "RD1"] {
        put(&mut w.events, NS, rd, Logic::One);
    }
    put(&mut w.events, 18 * NS, pin, value);
    let mut c = config();
    c.ck_period_fs = NS;
    let mut s = session(c);
    let mut l = Log::default();
    run(&mut s, &w.events, 0, 18 * NS - 1, &mut l).unwrap();
    // Confirm actual PC0 reception has started, with its suffix still pending.
    let prefix: Vec<_> = l
        .obs
        .iter()
        .filter(|o| o.kind == "WriteBeatCommitted")
        .collect();
    assert!(!prefix.is_empty() && prefix.len() < 8);
    assert!(
        prefix
            .iter()
            .all(|o| (100..104).contains(&o.beat.unwrap().value))
    );
    run(&mut s, &w.events, 18 * NS, 41 * NS + 10_000, &mut l)
        .unwrap_or_else(|e| panic!("{pin} -> {value:?} at 18ns must be ignored by WRITE: {e}"));
    assert!(!s.stopped());
    for kind in ["WriteBeatCommitted", "ReadBeatProduced"] {
        let actual: Vec<_> = l.obs.iter().filter(|o| o.kind == kind).collect();
        assert_eq!(actual.len(), 16, "{kind}: two complete BL8 transfers");
        for (pc, base) in [(0, 100), (1, 200)] {
            let id = &l
                .obs
                .iter()
                .find(|o| {
                    o.command.as_ref().is_some_and(|r| {
                        if kind == "WriteBeatCommitted" {
                            matches!(r.command, Command::Write { bank, .. } if bank.pc == pc)
                        } else {
                            matches!(r.command, Command::Read { bank, .. } if bank.pc == pc)
                        }
                    })
                })
                .expect("physical command accepted")
                .id;
            let beats: Vec<_> = actual
                .iter()
                .filter(|o| &o.id == id)
                .map(|o| {
                    (
                        o.index.unwrap(),
                        o.beat.unwrap().value,
                        o.beat.unwrap().known_mask,
                    )
                })
                .collect();
            let expected: Vec<_> = (0..8u8)
                .map(|i| (i, base + u32::from(i), u32::MAX))
                .collect();
            assert_eq!(beats, expected, "{pin}={value:?}, PC{pc} {kind}");
        }
    }
    // Include the predrive and release interval, not just data-beat instants.
    for pc in 0..2 {
        let first = pin_at(&l, pc, 34 * NS);
        let window: Vec<_> = std::iter::once(first)
            .chain(
                l.pins
                    .iter()
                    .filter(|(p, snap)| *p == pc && (34 * NS..=40 * NS).contains(&snap.at.0))
                    .map(|(_, snap)| snap),
            )
            .collect();
        assert!(window.len() > 8, "must observe the READ output window");
        for snap in window {
            for rd in ["RD0", "RD1"] {
                assert_eq!(
                    snap.pins[rd]
                        .drivers
                        .get(&Driver::Device)
                        .copied()
                        .unwrap_or(Logic::Z),
                    Logic::Z,
                    "PC{pc} {rd} device driver at {:?}",
                    snap.at
                );
            }
        }
    }
    let driven = &pin_at(&l, 0, 36 * NS).pins[pin];
    assert_eq!(
        driven.value, value,
        "controller RD value remains externally visible"
    );
    assert!(!driven.contention, "device must not drive RD during READ");
}

#[test]
fn r1_rd0_release_during_pc0_write() {
    rd_during_write("RD0", Logic::Z);
}
#[test]
fn r1_rd1_release_during_pc0_write() {
    rd_during_write("RD1", Logic::Z);
}
#[test]
fn r1_rd0_unknown_during_pc0_write() {
    rd_during_write("RD0", Logic::X);
}
#[test]
fn r1_rd1_unknown_during_pc0_write() {
    rd_during_write("RD1", Logic::X);
}

fn alignment_update(keep_enabled: bool) -> (Wire, u64, [u8; 16]) {
    let mut w = Wire::new();
    w.instruction(0x10);
    let enter = w.image(mr_image(8, 0));
    // Section 6.1.1 steps 4/6: eight full pulses on each PC, then static LOW.
    // Stopping is legal and makes pre/post training-state equality unambiguous.
    for pc in 0..2 {
        for edge in 0..16 {
            let at = enter + UPD + NS + edge * CK / 4;
            bit(&mut w.events, at, format!("WDQS{pc}_t"), edge % 2 == 0);
            bit(&mut w.events, at, format!("WDQS{pc}_c"), edge % 2 != 0);
        }
    }
    let mut image = mr_image(if keep_enabled { 8 } else { 0 }, 0x19);
    // Earlier WDR fields must not leak through if MR11 blocks the whole image.
    image[1] = 5;
    image[2] = 8;
    let update = w.image(image);
    (w, update, image)
}

#[test]
fn r2_active_alignment_mr11_change_is_unsupported_and_atomic() {
    let (w, update, _) = alignment_update(true);
    let mut s = session(config());
    let mut l = Log::default();
    run(&mut s, &w.events, 0, update - 1, &mut l).unwrap();
    let before = s.inspect_core().mode_registers;
    let training = serde_json::to_value(s.alignment().unwrap()).unwrap();
    assert_eq!(s.mode_register(8).unwrap(), Some(8));
    assert_eq!(s.mode_register(11).unwrap(), Some(0));
    let a = s.alignment().unwrap();
    assert!(a.enabled && a.output_selected);
    assert!(a.detectors.iter().all(|d| d.pulses == 8 && d.static_low));
    let error = run(&mut s, &w.events, update, update + NS, &mut l).unwrap_err();
    assert!(
        error.contains("MR11") && error.contains("not supported"),
        "{error}"
    );
    assert!(
        s.diagnostics()
            .iter()
            .any(|d| d.decision.as_ref().is_some_and(|decision| {
                decision.status == DecisionStatus::Unsupported
                    && decision.blockers.iter().any(|b| {
                        b.status == DecisionStatus::Unsupported && b.rule.rule.contains("MR11")
                    })
            })),
        "must reject the image as Unsupported for MR11: {:?}",
        s.diagnostics()
    );
    assert_eq!(
        s.inspect_core().mode_registers,
        before,
        "all MR fields stay unchanged"
    );
    assert_eq!(
        serde_json::to_value(s.alignment().unwrap()).unwrap(),
        training,
        "rejected WDR must not restart, exit or reset alignment training"
    );
}

#[test]
fn r2_same_image_disables_alignment_and_changes_mr11() {
    let (w, update, image) = alignment_update(false);
    let mut s = session(config());
    let mut l = Log::default();
    run(&mut s, &w.events, 0, update - 1, &mut l).unwrap();
    assert!(s.alignment().unwrap().enabled);
    assert!(
        s.alignment()
            .unwrap()
            .detectors
            .iter()
            .all(|d| d.pulses == 8 && d.static_low)
    );
    run(&mut s, &w.events, update, update + UPD + NS, &mut l).unwrap();
    assert!(!s.stopped());
    // Vendor/RFU registers are excluded: their contents are explicitly unknown.
    for address in [0u8, 1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 14, 15] {
        assert_eq!(
            s.mode_register(address).unwrap(),
            Some(image[address as usize]),
            "MR{address}"
        );
    }
    let a = s.alignment().unwrap();
    assert!(!a.enabled && !a.output_selected);
    assert_eq!(a.mode_start, Some(SimTime(update)));
    assert_eq!(a.ready, Some(SimTime(update + UPD)));
    for pc in 0..2 {
        assert_eq!(pin_at(&l, pc, update + UPD).pins["DERR"].value, Logic::Zero);
    }
}
