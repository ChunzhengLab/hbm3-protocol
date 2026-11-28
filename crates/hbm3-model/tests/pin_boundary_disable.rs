//! Phase 7 joint acceptance on one PinStack execution path: Figure 7 floating
//! CK, CHANNEL_DISABLE with tCHDIS, EXTEST_RX tSEXT/tHEXT on another channel,
//! an unavailable channel floating, the DA shell, and the re-enable.
//! Sources: ref/hbm3/JESD238B.01-HBM3.md Figure 7 note 1 (REF:995-997),
//! sections 13.1 (REF:12552-12556), 13.5.2 (REF:13229-13263), 13.5.16
//! (REF:15580-15596), Table 94 note 2, Table 134 notes 6/19/20. All profile
//! parameters are synthetic.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const NS: u64 = 1_000_000;
const RELEASE: u64 = 200_000 * NS;
const OPEN: u64 = RELEASE + 4_000_000 * NS;
const CHDIS: u64 = 2_000 * NS;
const SNAP: &str = "synthetic-phase7-joint";

fn d(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn bit(v: bool) -> Logic {
    if v { Logic::One } else { Logic::Zero }
}
fn config() -> Config {
    let mut v: serde_json::Value =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    let e = serde_json::json!({"kind":"Synthetic","document":"phase 7 joint acceptance","locator":"invented capability and timing, not device certification"});
    v["channel_disable"] = serde_json::json!({"all_channels":e,"buffer_disable":{"value":CHDIS,"unit":"Fs","evidence":e}});
    v["direct_access"] = serde_json::json!({"evidence":e});
    v["extest"] = serde_json::json!({"output_valid":{"value":NS,"unit":"Fs","evidence":e},"input_setup":{"value":NS,"unit":"Fs","evidence":e},"input_hold":{"value":NS,"unit":"Fs","evidence":e}});
    fn syn(v: &mut serde_json::Value, e: &serde_json::Value) {
        if let Some(m) = v.as_object_mut() {
            if m.contains_key("evidence") {
                m.insert("evidence".into(), e.clone());
            }
            for child in m.values_mut() {
                syn(child, e);
            }
        }
    }
    syn(&mut v, &e);
    serde_json::from_value(v).unwrap()
}
fn session() -> ActPinSession {
    ActPinSession::with_data_strobes(
        config().validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic aperture".into(),
    )
    .unwrap()
}
/// Table 134 WSP wave (20 ns WRCK, 2 ns setup, 0.6 ns hold).
fn cycle(
    r: u64,
    wir: bool,
    input: Option<Logic>,
    capture: bool,
    upd: bool,
) -> Vec<(u64, Vec<PinDrive>)> {
    let mut e = vec![
        (
            r - 2 * NS,
            vec![
                d("SelectWIR", bit(wir)),
                d("WSI", input.unwrap_or(Logic::Zero)),
                d("ShiftWR", bit(input.is_some())),
                d("CaptureWR", bit(capture)),
            ],
        ),
        (r, vec![d("WRCK", Logic::One)]),
        (
            r + 600_000,
            vec![d("ShiftWR", Logic::Zero), d("CaptureWR", Logic::Zero)],
        ),
    ];
    if upd {
        e.push((r + 8 * NS, vec![d("UpdateWR", Logic::One)]));
    }
    e.push((r + 10 * NS, vec![d("WRCK", Logic::Zero)]));
    e.push((
        r + 10 * NS + 600_000,
        if upd {
            vec![d("UpdateWR", Logic::Zero)]
        } else {
            vec![]
        },
    ));
    e
}
#[derive(Clone)]
struct Joint {
    s: PinStack,
    r: u64,
}
impl Joint {
    fn step(&mut self, at: u64, shared: Vec<PinDrive>, channels: Vec<(u8, Vec<PinDrive>)>) {
        self.s
            .advance(PinStackStep {
                at: SimTime(at),
                shared,
                channels: channels.into_iter().collect(),
                power_stable: false,
                ..Default::default()
            })
            .unwrap_or_else(|e| panic!("at {at}: {e}"));
    }
    fn cycle(&mut self, wir: bool, input: Option<Logic>, capture: bool, upd: bool) -> u64 {
        let r = self.r;
        for (at, ds) in cycle(r, wir, input, capture, upd) {
            self.step(at, ds, vec![]);
        }
        self.r += 20 * NS;
        r
    }
    fn load(&mut self, code: u16) {
        self.cycle(true, None, false, false);
        for i in 0..13 {
            self.cycle(true, Some(bit(code & (1 << i) != 0)), false, false);
        }
        self.cycle(true, None, false, true);
        self.cycle(false, None, false, false);
    }
    fn captured(&self, channel: u8, index: usize) -> Logic {
        self.s
            .channel(channel)
            .unwrap()
            .inspect_core()
            .test_port
            .boundary_bits()[index]
    }
}
fn pde() -> Vec<PinDrive> {
    (0..4)
        .map(|i| d(format!("R{i}"), bit(i % 2 == 1)))
        .chain((0..3).map(|i| d(format!("C{i}"), Logic::One)))
        .collect()
}

#[test]
fn figure7_disable_extest_da_and_reenable_compose_on_one_stack() {
    let s = PinStack::new(BTreeMap::from([(0, session()), (1, session())])).unwrap();
    let mut j = Joint {
        s,
        r: OPEN + 110 * NS,
    };
    // Power-up: channel a floats CK (Figure 7), channel b holds it static;
    // channel c (2) is not in the stack and floats.
    // DA0 floats (internal pull-down).
    let mut shared: Vec<_> = [
        "WRCK",
        "WRST_n",
        "SelectWIR",
        "CaptureWR",
        "ShiftWR",
        "UpdateWR",
        "WSI",
        "RESET_n",
    ]
    .into_iter()
    .map(|p| d(p, Logic::Zero))
    .collect();
    shared.push(d("DA0", Logic::Z));
    j.s.advance(PinStackStep {
        at: SimTime(0),
        shared,
        channels: BTreeMap::from([
            (0, vec![d("CK_t", Logic::Z), d("CK_c", Logic::Z)]),
            (1, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)]),
            (2, vec![d("CK_t", Logic::Z), d("DQ0", Logic::Z)]),
        ]),
        power_stable: true,
        ..Default::default()
    })
    .unwrap();
    j.step(RELEASE, vec![d("RESET_n", Logic::One)], vec![]);
    j.step(OPEN + 100 * NS, vec![d("WRST_n", Logic::One)], vec![]);
    for _ in 0..3 {
        j.cycle(false, None, false, false);
    }
    // CHANNEL_DISABLE on channel a only; its buffers go off tCHDIS later.
    j.load(0x14);
    j.cycle(false, Some(Logic::One), false, false);
    let u = j.cycle(false, None, false, true) + 10 * NS;
    assert!(j.s.channel(0).unwrap().inspect_core().test_port.disabled);
    // EXTEST_RX on channel b while a's tCHDIS is still pending; a's
    // disabled wrapper does not respond.
    j.load((1 << 8) | 1);
    let index = |pin: &str| crate_names(1).iter().position(|n| n == pin).unwrap();
    let (dq5, dq6) = (index("DQ5"), index("DQ6"));
    j.step(
        j.r - 5 * NS,
        vec![],
        vec![(1, vec![d("DQ5", Logic::One), d("DQ6", Logic::One)])],
    );
    let r = j.r;
    let events = cycle(r, false, None, true, false);
    let (early, late): (Vec<_>, Vec<_>) =
        events.into_iter().partition(|(at, _)| *at <= r + 600_000);
    for (at, ds) in early {
        j.step(at, ds, vec![]);
    }
    j.r += 20 * NS;
    assert!(
        r + 20 * NS < u + CHDIS,
        "both obligations pending at the snapshot"
    );
    // Snapshot with a's buffer-off and b's capture hold both pending.
    let restored = Joint {
        s: PinStack::from_snapshot_bytes(&j.s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap(),
        r: j.r,
    };
    let mut branches = [j, restored];
    for b in &mut branches {
        // DQ6 changes inside tHEXT (after the 600ps confirmation).
        b.step(r + 800_000, vec![], vec![(1, vec![d("DQ6", Logic::Zero)])]);
        for (at, ds) in late.clone() {
            b.step(at, ds, vec![]);
        }
        assert_eq!(b.captured(1, dq5), Logic::One);
        assert_eq!(b.captured(1, dq6), Logic::X);
        assert_eq!(b.captured(0, dq5), Logic::X, "disabled a never captured");
        // Channel a's host makes CK static while its buffers are off.
        b.step(
            u + CHDIS + NS,
            vec![],
            vec![(0, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)])],
        );
        b.step(
            u + CHDIS + 2 * NS,
            vec![],
            vec![(2, vec![d("R3", Logic::Z)])],
        );
    }
    let [mut j, restored] = branches;
    for c in [0, 1] {
        assert_eq!(
            j.s.channel(c).unwrap().inspect_core(),
            restored.s.channel(c).unwrap().inspect_core(),
            "channel {c}: snapshot and continuous execution diverged"
        );
    }
    assert_eq!(j.s.facts(), restored.s.facts());
    // DA session (tINIT1 long passed): an available channel's WSO is a
    // valid level the standard leaves open (X); the unavailable channel c
    // keeps its LOW; TEMP/CATTRIP invalid.
    let t = u + CHDIS + 10 * NS;
    j.step(t, vec![d("DA0", Logic::One)], vec![]);
    for (c, wso) in [(0, Logic::X), (1, Logic::X), (2, Logic::Zero)] {
        assert_eq!(j.s.wso(c), wso, "channel {c}");
    }
    assert_eq!(j.s.cattrip(), Logic::X);
    j.step(t + NS, vec![d("DA0", Logic::Z)], vec![]);
    assert!(j.s.da_lock().is_some());
    // Both resets LOW: a is re-enabled with the CK level held during the
    // disable, and the DA lock is satisfied by this RESET_n LOW.
    j.step(
        t + 2 * NS,
        vec![d("RESET_n", Logic::Zero), d("WRST_n", Logic::Zero)],
        vec![],
    );
    j.step(t + 3 * NS, vec![], vec![]);
    assert!(!j.s.channel(0).unwrap().inspect_core().test_port.disabled);
    assert!(j.s.da_lock().is_none());
    // The release (after tPW_RESET) is a static-CK release for a as well:
    // both channels accept the initial PDE/CNOP.
    let release = t + 2 * NS + 2_000 * NS;
    j.step(release, vec![d("RESET_n", Logic::One)], vec![]);
    j.step(release + NS, vec![], vec![(0, pde()), (1, pde())]);
    j.step(release + 10 * NS, vec![], vec![]);
    assert!(!j.s.stopped());
}
/// Table 110 names, for the index assertions above.
fn crate_names(channel: u8) -> Vec<String> {
    hbm3_model::boundary::wbr_pins(channel)
        .into_iter()
        .map(std::option::Option::unwrap_or_default)
        .collect()
}

fn lane_session() -> ActPinSession {
    let mut c = config();
    let e = serde_json::json!({"kind":"Synthetic","document":"phase 8 power-off","locator":"synthetic tSLREP/tHLREP"});
    c.lane_repair = Some(
        serde_json::from_value(serde_json::json!({
            "soft_delay": {"value":SL,"unit":"Fs","evidence":e},
            "hard_delay": {"value":HL,"unit":"Fs","evidence":e}
        }))
        .unwrap(),
    );
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic aperture".into(),
    )
    .unwrap()
}
const SL: u64 = 1_000 * NS;
const HL: u64 = 2_000 * NS;
/// Table 124 lane vector: ten 4-bit fields, 0xF = no repair, LSB first.
fn lane_bits(fields: &[(usize, u8)]) -> Vec<Logic> {
    let mut v = [0xfu8; 10];
    for &(f, x) in fields {
        v[f] = x;
    }
    (0..40)
        .map(|i| bit(v[i / 4] & (1 << (i % 4)) != 0))
        .collect()
}
fn powered_lane_stack() -> Joint {
    let s = PinStack::new(BTreeMap::from([(0, lane_session())])).unwrap();
    let mut j = Joint {
        s,
        r: OPEN + 110 * NS,
    };
    let shared: Vec<_> = [
        "WRCK",
        "WRST_n",
        "SelectWIR",
        "CaptureWR",
        "ShiftWR",
        "UpdateWR",
        "WSI",
        "RESET_n",
    ]
    .into_iter()
    .map(|p| d(p, Logic::Zero))
    .collect();
    j.s.advance(PinStackStep {
        at: SimTime(0),
        shared,
        channels: BTreeMap::from([(0, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)])]),
        power_stable: true,
        ..Default::default()
    })
    .unwrap();
    j.step(RELEASE, vec![d("RESET_n", Logic::One)], vec![]);
    j.step(OPEN + 100 * NS, vec![d("WRST_n", Logic::One)], vec![]);
    for _ in 0..3 {
        j.cycle(false, None, false, false);
    }
    j
}
impl Joint {
    fn program(&mut self, code: u16, data: &[Logic]) -> u64 {
        self.load(code);
        for &b in data {
            self.cycle(false, Some(b), false, false);
        }
        self.cycle(false, None, false, true) + 10 * NS
    }
}
#[test]
fn pin_stack_power_off_keeps_fuses_and_drops_soft_lanes() {
    // Sections 6.7/13.5.15 (REF:14159, 15470-15472): the hard lane fuses
    // survive power removal, the soft vector does not; a fuse still being
    // blown when power goes is outside the model.
    let mut j = powered_lane_stack();
    let hard = j.program(0x13, &lane_bits(&[(5, 0)]));
    j.r = j.r.max(hard + HL + 4 * NS);
    j.step(hard + HL + NS, vec![], vec![]);
    let soft = j.program(0x12, &lane_bits(&[(0, 4)]));
    j.step(soft + SL + NS, vec![], vec![]);
    let lanes = j.s.channel(0).unwrap().lane_repair().clone();
    assert_eq!(lanes.hard.0[5], 0);
    assert_eq!(lanes.shadow.0[0], 4);
    let off = soft + SL + 2 * NS;
    let mut refused = powered_lane_stack();
    let blowing = refused.program(0x13, &lane_bits(&[(5, 0)]));
    let err = refused
        .s
        .advance(PinStackStep {
            at: SimTime(blowing + HL - 1),
            power_off: true,
            ..Default::default()
        })
        .unwrap_err();
    assert!(err.contains("fuses unknown"), "{err}");
    j.s.advance(PinStackStep {
        at: SimTime(off),
        power_off: true,
        ..Default::default()
    })
    .unwrap();
    let lanes = j.s.channel(0).unwrap().lane_repair();
    assert_eq!(lanes.hard.0[5], 0, "fuse kept");
    assert_eq!(lanes.shadow.0[0], 0xf, "soft DQ repair gone");
    assert!(lanes.pending.is_none());
}

/// Phase 8 joint acceptance on one PinStack: hard and soft lane repairs on
/// two channels, a channel-local fault on one, the other going on, a
/// snapshot, then power removal: the fuses survive, the soft vector, the
/// fault and every pending event do not, in restored and continuous runs
/// alike; a common input with the fault present stops the stack.
#[test]
fn fault_power_off_and_repairs_compose_on_one_stack() {
    let s = PinStack::new(BTreeMap::from([(0, lane_session()), (2, lane_session())])).unwrap();
    let mut j = Joint {
        s,
        r: OPEN + 110 * NS,
    };
    let shared: Vec<_> = [
        "WRCK",
        "WRST_n",
        "SelectWIR",
        "CaptureWR",
        "ShiftWR",
        "UpdateWR",
        "WSI",
        "RESET_n",
    ]
    .into_iter()
    .map(|p| d(p, Logic::Zero))
    .collect();
    j.s.advance(PinStackStep {
        at: SimTime(0),
        shared,
        channels: BTreeMap::from([
            (0, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)]),
            (2, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)]),
        ]),
        power_stable: true,
        ..Default::default()
    })
    .unwrap();
    j.step(RELEASE, vec![d("RESET_n", Logic::One)], vec![]);
    j.step(OPEN + 100 * NS, vec![d("WRST_n", Logic::One)], vec![]);
    for _ in 0..3 {
        j.cycle(false, None, false, false);
    }
    // Hard lane repair on a only (WIR channel select 0), soft on c (2).
    let hard = j.program(0x13, &lane_bits(&[(5, 0)]));
    j.r = j.r.max(hard + HL + 4 * NS);
    j.step(hard + HL + NS, vec![], vec![]);
    let soft = j.program((2 << 8) | 0x12, &lane_bits(&[(0, 4)]));
    let quiet = soft + SL + 100 * NS;
    j.step(quiet, vec![], vec![]);
    assert_eq!(j.s.channel(0).unwrap().lane_repair().hard.0[5], 0);
    assert_eq!(j.s.channel(2).unwrap().lane_repair().shadow.0[0], 4);
    // A channel-local input error on c, long after the last common input.
    j.s.advance(PinStackStep {
        at: SimTime(quiet + NS),
        channels: BTreeMap::from([(2, vec![d("NOPE", Logic::One)])]),
        ..Default::default()
    })
    .unwrap();
    assert!(j.s.faulted().contains_key(&2));
    assert_eq!(j.s.wso(2), Logic::X);
    // a goes on with its own pins.
    j.s.advance(PinStackStep {
        at: SimTime(quiet + 2 * NS),
        channels: BTreeMap::from([
            (0, vec![d("DQ0", Logic::Z)]),
            (2, vec![d("DQ0", Logic::One)]),
        ]),
        ..Default::default()
    })
    .unwrap();
    assert!(!j.s.stopped());
    let mut shared_step = j.clone();
    assert!(
        shared_step
            .s
            .advance(PinStackStep {
                at: SimTime(quiet + 3 * NS),
                shared: vec![d("WRST_n", Logic::Zero)],
                ..Default::default()
            })
            .is_err()
    );
    let restored = Joint {
        s: PinStack::from_snapshot_bytes(&j.s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap(),
        r: j.r,
    };
    let mut branches = [j, restored];
    for b in &mut branches {
        b.s.advance(PinStackStep {
            at: SimTime(quiet + 4 * NS),
            power_off: true,
            ..Default::default()
        })
        .unwrap();
        assert!(b.s.faulted().is_empty());
        assert_eq!(
            b.s.channel(0).unwrap().lane_repair().hard.0[5],
            0,
            "fuse kept"
        );
        assert_eq!(
            b.s.channel(2).unwrap().lane_repair().shadow.0[0],
            0xf,
            "soft gone"
        );
        b.s.advance(PinStackStep {
            at: SimTime(quiet + 5 * NS),
            shared: vec![d("RESET_n", Logic::Zero), d("WRST_n", Logic::Zero)],
            power_stable: true,
            ..Default::default()
        })
        .unwrap();
        // Nothing from before the power cycle is still due.
        assert!(b.s.next_completion().is_none_or(|t| t.0 > quiet + 5 * NS));
    }
    let [a, b] = branches;
    for c in [0, 2] {
        assert_eq!(
            a.s.channel(c).unwrap().inspect_core(),
            b.s.channel(c).unwrap().inspect_core()
        );
        assert_eq!(
            a.s.channel(c).unwrap().lane_repair(),
            b.s.channel(c).unwrap().lane_repair()
        );
    }
    assert_eq!(a.s.facts(), b.s.facts());
}
