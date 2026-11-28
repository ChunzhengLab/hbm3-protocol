//! Independent EXTEST regressions; all timing/profile parameters synthetic.
//! Anchors are lines of ref/hbm3/JESD238B.01-HBM3.md. No boundary encoder,
//! wbr_pins(), lane mapping helper or core decision supplies expected values.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup},
    decision::DecisionStatus,
    device::{Command, CommandInput, InputBatch, Simulator},
    ieee1500::{Instruction, PortEvent},
    lifecycle::{InitAction, InitState},
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    stack::{Stack, StackBatch, StackEvent, StackInput},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const RELEASE: u64 = 200_000 * NS;
const INIT3: u64 = 4_000_000 * NS;
const OPEN: u64 = RELEASE + INIT3;
const OV: u64 = 30 * NS;
// Synthetic tSEXT/tHEXT (Table 134 note 6 gives no value).
const SEXT: u64 = NS;
const HEXT: u64 = NS;
const SNAP: &str = "synthetic-l5-extest";
// Table110, manually transcribed in ASCENDING bit order. L13715–13923:
const DWORD0: [&str; 48] = [
    "ECC0", "DQ0", "DQ1", "DQ2", "DQ3", "DPAR0", "RD0", "DQ4", "DQ5", "DQ6", "DQ7", "DBI0", "ECC1",
    "DQ8", "DQ9", "DQ10", "DQ11", "WDQS0_t", "WDQS0_c", "DQ12", "DQ13", "DQ14", "DQ15", "DBI1",
    "SEV0", "DQ16", "DQ17", "DQ18", "DQ19", "RDQS0_t", "RDQS0_c", "DQ20", "DQ21", "DQ22", "DQ23",
    "DBI2", "SEV1", "DQ24", "DQ25", "DQ26", "DQ27", "DERR0", "RD1", "DQ28", "DQ29", "DQ30", "DQ31",
    "DBI3",
];
// Table110 L13548–13665, bits48..71. R0 is63, RA59, CK_t53, CK_c66.
const AWORD: [&str; 24] = [
    "C0", "C1", "C2", "C3", "C4", "CK_t", "C5", "C6", "C7", "APAR", "ARFU", "RA", "R1", "R2", "R3",
    "R0", "R4", "R5", "CK_c", "R6", "R7", "R8", "R9", "AERR",
];
// Table110 L13291–13545, bits72..119. Keep this separate literal list:
// no arithmetic conversion of DWORD0 and no call to the implementation map.
const DWORD1: [&str; 48] = [
    "ECC2", "DQ32", "DQ33", "DQ34", "DQ35", "DPAR1", "RD2", "DQ36", "DQ37", "DQ38", "DQ39", "DBI4",
    "ECC3", "DQ40", "DQ41", "DQ42", "DQ43", "WDQS1_t", "WDQS1_c", "DQ44", "DQ45", "DQ46", "DQ47",
    "DBI5", "SEV2", "DQ48", "DQ49", "DQ50", "DQ51", "RDQS1_t", "RDQS1_c", "DQ52", "DQ53", "DQ54",
    "DQ55", "DBI6", "SEV3", "DQ56", "DQ57", "DQ58", "DQ59", "DERR1", "RD3", "DQ60", "DQ61", "DQ62",
    "DQ63", "DBI7",
];
fn names(channel: u8) -> Vec<Option<String>> {
    let mut out: Vec<_> = DWORD0
        .into_iter()
        .chain(AWORD)
        .chain(DWORD1)
        .map(|p| Some(p.into()))
        .collect();
    // Table110 L13279–13288: n=13:120 TEMP1,121 TEMP0; o=14:120 CATTRIP.
    out.extend(match channel {
        13 => [Some("TEMP1".into()), Some("TEMP0".into())],
        14 => [Some("CATTRIP".into()), None],
        _ => [None, None],
    });
    out
}
fn bit(v: bool) -> Logic {
    if v { Logic::One } else { Logic::Zero }
}
fn bits(value: u64, width: usize) -> Vec<Logic> {
    (0..width).map(|i| bit(value & (1 << i) != 0)).collect()
}
fn pattern(channel: u8) -> Vec<Logic> {
    names(channel)
        .iter()
        .enumerate()
        .map(|(i, p)| bit(p.is_some() && (i % 5 == 1 || i % 7 == 0)))
        .collect()
}
fn config() -> Config {
    let mut v: serde_json::Value =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    let e = serde_json::json!({"kind":"Synthetic","document":"EXTEST independent regression","locator":"invented timing; not vendor certification"});
    v["extest"] = serde_json::json!({"output_valid":{"value":OV,"unit":"Fs","evidence":e},"input_setup":{"value":SEXT,"unit":"Fs","evidence":e},"input_hold":{"value":HEXT,"unit":"Fs","evidence":e}});
    v["lane_repair"] = serde_json::json!({"soft_delay":{"value":100*NS,"unit":"Fs","evidence":e},"hard_delay":{"value":200*NS,"unit":"Fs","evidence":e}});
    fn evidence(v: &mut serde_json::Value, e: &serde_json::Value) {
        if let Some(m) = v.as_object_mut() {
            if m.contains_key("evidence") {
                m.insert("evidence".into(), e.clone());
            }
            for x in m.values_mut() {
                evidence(x, e);
            }
        }
    }
    evidence(&mut v, &e);
    serde_json::from_value(v).unwrap()
}
fn rise(wir: bool, capture: bool, input: Option<Logic>) -> PortEvent {
    PortEvent::Rising {
        select_wir: wir,
        capture,
        shift: input.is_some(),
        input: input.unwrap_or(Logic::Zero),
    }
}
fn update(wir: bool) -> PortEvent {
    PortEvent::Falling {
        select_wir: wir,
        update: true,
    }
}
fn wir(code: u16) -> Vec<PortEvent> {
    std::iter::once(rise(true, false, None))
        .chain(
            bits(u64::from(code), 13)
                .into_iter()
                .map(|b| rise(true, false, Some(b))),
        )
        .chain([update(true), rise(false, false, None)])
        .collect()
}
fn batch(at: u64, cmd: Command) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("l5-{at}"),
            command: cmd,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
struct Core {
    s: Simulator,
    t: u64,
}
impl Core {
    fn new(channel: u8, ready: bool) -> Self {
        let mut c = config();
        c.startup = if ready {
            Startup::Preinitialized
        } else {
            Startup::Reset
        };
        let mut s = Self {
            s: Simulator::with_channel(c.validate().unwrap(), channel),
            t: 0,
        };
        if !ready {
            s.send(
                0,
                Command::Initialize {
                    action: InitAction::PowerStable {
                        reset_low: true,
                        wrst_low: true,
                    },
                },
            );
            s.send(
                10 * NS,
                Command::Initialize {
                    action: InitAction::ClockStatic,
                },
            );
            s.send(
                RELEASE,
                Command::Initialize {
                    action: InitAction::ReleaseReset,
                },
            );
            s.t = OPEN;
            s.port(PortEvent::ReleaseReset);
        }
        s
    }
    fn send(&mut self, at: u64, cmd: Command) {
        self.s.enqueue_batch(batch(at, cmd)).unwrap();
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn port(&mut self, e: PortEvent) -> Logic {
        self.send(self.t + 1, Command::TestPort { event: e });
        self.s.test_port().serial_out
    }
    fn load(&mut self, code: u16) {
        for e in wir(code) {
            self.port(e);
        }
    }
    fn shift(&mut self, input: &[Logic]) -> Vec<Logic> {
        input
            .iter()
            .map(|&b| self.port(rise(false, false, Some(b))))
            .collect()
    }
    fn reject(&mut self, cmd: Command, status: DecisionStatus, rule: &str) {
        let before = self.s.inspect();
        self.s.enqueue_batch(batch(self.t + 1, cmd)).unwrap();
        let err = self.s.run_until(SimTime(self.t + NS)).unwrap_err();
        assert!(
            self.s
                .diagnostics()
                .iter()
                .any(|d| d.decision.as_ref().is_some_and(|d| d
                    .blockers
                    .iter()
                    .any(|b| b.status == status && b.rule.rule.contains(rule)))),
            "{status:?} {rule}: {err}"
        );
        assert_eq!(self.s.test_port(), &before.test_port);
        assert_eq!(self.s.inspect().banks, before.banks);
    }
}
fn d(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn session(channel: u8) -> ActPinSession {
    ActPinSession::with_data_strobes(
        config().validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic aperture".into(),
    )
    .unwrap()
    .on_channel(channel)
}
// Common physical WSP wave: Table134, 20ns WRCK, 2ns setup, .6ns hold.
// Returned rise/fall are protocol edges, not confirmation timestamps.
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
fn initial_shared() -> Vec<PinDrive> {
    [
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
    .collect()
}
struct Physical {
    s: ActPinSession,
    r: u64,
    t: u64,
}
impl Physical {
    fn new(channel: u8) -> Self {
        Self::with_session(session(channel))
    }
    fn with_session(s: ActPinSession) -> Self {
        let mut p = Self {
            s,
            r: OPEN + 110 * NS,
            t: 0,
        };
        let mut ds = initial_shared();
        ds.extend([d("CK_t", Logic::Zero), d("CK_c", Logic::One)]);
        p.s.advance_with_power(SimTime(0), &ds, &[], &[], true)
            .unwrap();
        p.at(RELEASE, vec![d("RESET_n", Logic::One)]);
        p.at(OPEN + 100 * NS, vec![d("WRST_n", Logic::One)]);
        for _ in 0..3 {
            p.cycle(false, None, false, false);
        }
        p
    }
    fn at(&mut self, at: u64, ds: Vec<PinDrive>) {
        self.try_at(at, ds)
            .unwrap_or_else(|e| panic!("at {at}: {e}"));
    }
    fn try_at(&mut self, at: u64, ds: Vec<PinDrive>) -> Result<(), String> {
        while let Some(t) = self.s.next_completion().filter(|t| t.0 < at) {
            self.s.advance(t, &[])?;
        }
        self.s.advance(SimTime(at), &ds)?;
        self.t = at;
        Ok(())
    }
    /// Loads `code` but stops before the WIR update edge, returning that
    /// cycle's rise.
    fn load_to_update(&mut self, code: u16) -> u64 {
        self.cycle(true, None, false, false);
        for b in bits(u64::from(code), 13) {
            self.cycle(true, Some(b), false, false);
        }
        self.r
    }
    fn cycle(&mut self, wir: bool, input: Option<Logic>, capture: bool, upd: bool) -> u64 {
        let r = self.r;
        for (at, ds) in cycle(r, wir, input, capture, upd) {
            self.at(at, ds);
        }
        self.r += 20 * NS;
        r
    }
    fn load(&mut self, code: u16) -> u64 {
        self.cycle(true, None, false, false);
        for b in bits(u64::from(code), 13) {
            self.cycle(true, Some(b), false, false);
        }
        let u = self.cycle(true, None, false, true) + 10 * NS;
        self.cycle(false, None, false, false);
        u
    }
    fn shift(&mut self, input: &[Logic]) -> (u64, Vec<Logic>) {
        let mut out = vec![];
        let mut last = 0;
        for &b in input {
            last = self.cycle(false, Some(b), false, false);
            out.push(self.s.inspect_core().test_port.serial_out);
        }
        (last, out)
    }
    fn release_ck(&mut self) {
        self.at(self.t + NS, vec![d("CK_t", Logic::Z), d("CK_c", Logic::Z)]);
        self.r = self.r.max(self.t + 3 * NS);
    }
    fn outputs(&self, at: u64) -> Vec<(Option<String>, Logic)> {
        self.s.boundary_outputs(SimTime(at))
    }
    fn settled_shift(&mut self, data: &[Logic]) -> u64 {
        let (last, _) = self.shift(data);
        self.at(last + OV, vec![]);
        self.r = self.r.max(self.t + 3 * NS);
        last
    }
    fn repair(&mut self, word: u64) {
        self.load(0x12);
        self.shift(&bits(word, 40));
        let u = self.cycle(false, None, false, true) + 10 * NS;
        self.at(u + 100 * NS, vec![]);
        self.r = self.t + 3 * NS;
    }
}
fn assert_outputs(p: &Physical, channel: u8, data: &[Logic], at: u64) {
    let expected: Vec<_> = names(channel)
        .into_iter()
        .zip(data.iter().copied())
        .collect();
    assert_eq!(p.outputs(at), expected);
}
fn device_pin(log: &[(u8, ReadPinSnapshot)], pc: u8, pin: &str) -> Logic {
    log.iter()
        .rev()
        .find_map(|(ch, s)| (*ch == pc).then(|| s.pins.get(pin)).flatten())
        .unwrap_or_else(|| panic!("missing pc{pc} {pin}"))
        .drivers
        .get(&Driver::Device)
        .copied()
        .unwrap_or(Logic::Z)
}

#[test]
fn table110_tx_all_122_positions_are_physical_and_lsb_first() {
    // §13.5.2 L13225–13259, §13.8 L16557: bit0 first; no update stage.
    let mut p = Physical::new(0);
    p.release_ck();
    p.load(2);
    let data = pattern(0);
    p.settled_shift(&data);
    assert_outputs(&p, 0, &data, p.t);
    assert_eq!(p.s.inspect_core().test_port.boundary_bits(), data);
    // Next shift emits the old bit0 (ECC0), then bit1 (DQ0).
    let (_, out) = p.shift(&[Logic::Zero, Logic::One]);
    assert_eq!(out, &data[..2]);
}
#[test]
fn table110_midstack_tail_positions_on_channels_n_and_o() {
    for channel in [13, 14] {
        let mut p = Physical::new(channel);
        p.release_ck();
        p.load((u16::from(channel) << 8) | 2);
        let mut data = vec![Logic::Zero; 122];
        data[120] = Logic::One;
        data[121] = if channel == 13 {
            Logic::One
        } else {
            Logic::Zero
        };
        p.settled_shift(&data);
        assert_outputs(&p, channel, &data, p.t);
    }
}
#[test]
fn physical_rx_captures_bumps_unknown_and_reserved_bits() {
    // §13.5.2 CaptureWR L13247 and Table110: actual input levels,
    // not the TX shift pattern or core logical data; reserved MSBs read0.
    let mut p = Physical::new(0);
    p.load(1);
    let drives = [
        ("ECC0", Logic::One),
        ("DQ3", Logic::Zero),
        ("DQ32", Logic::One),
        ("R0", Logic::Zero),
        ("R1", Logic::One),
        ("RA", Logic::Zero),
        ("RD0", Logic::One),
        ("RD3", Logic::Zero),
        ("C4", Logic::One),
        ("DQ2", Logic::X),
        ("DQ7", Logic::Z),
    ];
    p.at(p.t + NS, drives.into_iter().map(|(n, v)| d(n, v)).collect());
    p.cycle(false, None, true, false);
    let mut expected = vec![Logic::X; 122];
    for (i, v) in [
        (0, Logic::One),
        (4, Logic::Zero),
        (73, Logic::One),
        (63, Logic::Zero),
        (60, Logic::One),
        (59, Logic::Zero),
        (6, Logic::One),
        (114, Logic::Zero),
        (52, Logic::One),
        (53, Logic::Zero),
        (66, Logic::One),
        (120, Logic::Zero),
        (121, Logic::Zero),
    ] {
        expected[i] = v;
    }
    assert_eq!(p.s.inspect_core().test_port.boundary_bits(), expected);
    assert_eq!(p.shift(&[Logic::One; 122]).1, expected);
}
#[test]
fn physical_rx_high_row_bump_is_scan_data_not_initial_pdx() {
    // §13.5.2 L13225/L13247 and §13.8 L16561–16567: every physical
    // input supports boundary capture, including before CK starts toggling.
    // R0 HIGH is scan data, not a request to exit initialization power-down.
    // Also cover R4→logical R0 after repair, without changing scan indices.
    for repaired in [false, true] {
        let mut p = Physical::new(0);
        if repaired {
            p.repair(0xffff0fffff);
        }
        p.load(1);
        let (pin, index) = if repaired { ("R4", 64) } else { ("R0", 63) };
        p.at(p.t + NS, vec![d(pin, Logic::One)]);
        p.cycle(false, None, true, false);
        assert_eq!(
            p.s.inspect_core().test_port.boundary_bits()[index],
            Logic::One
        );
    }
}
#[test]
fn normalized_rx_has_no_physical_evidence() {
    // SPEC evidence policy: without pins there is no Capture sample,
    // including no physical reserved-bit view; all122 bits are X.
    for channel in [0, 13, 14] {
        let mut c = Core::new(channel, false);
        c.load((u16::from(channel) << 8) | 1);
        c.shift(&[Logic::One; 122]);
        c.port(rise(false, true, None));
        assert_eq!(c.s.test_port().boundary_bits(), &[Logic::X; 122]);
        assert_eq!(c.shift(&[Logic::Zero; 122]), [Logic::X; 122]);
    }
}
#[test]
fn physical_rx_turns_device_dword_drivers_to_z() {
    // §13.5.2 L13229 and §13.8 L16565 explicitly include output-only pins.
    let mut p = Physical::new(0);
    p.s.drain_read_pins();
    p.load(1);
    let log = p.s.drain_read_pins();
    for pc in [0, 1] {
        for pin in [
            "DQ0", "DQ31", "ECC0", "DBI0", "RD0", "RD1", "RDQS_t", "RDQS_c", "DERR", "DPAR",
        ] {
            assert_eq!(device_pin(&log, pc, pin), Logic::Z, "pc{pc}/{pin}");
        }
    }
}
#[test]
fn tx_tovext_minus_exact_plus_and_no_update_stage() {
    // Table134 tOVEXT/note7 L16284/L16483 and §13.5.2 L13255:
    // ShiftWR rise is the source of output timing, not a later UpdateWR.
    let mut p = Physical::new(0);
    p.release_ck();
    p.load(2);
    let data = pattern(0);
    let (last, _) = p.shift(&data);
    p.at(last + OV - 1, vec![]);
    assert!(p.outputs(p.t).iter().all(|(_, v)| *v == Logic::X));
    p.at(last + OV, vec![]);
    assert_outputs(&p, 0, &data, p.t);
    p.at(last + OV + 1, vec![]);
    assert_outputs(&p, 0, &data, p.t);
}
fn assert_tx_contention(result: Result<(), String>, pin: &str) {
    let error = result.expect_err("host drive on an EXTEST_TX output bump");
    assert!(
        error.contains("EXTEST_TX") && error.contains(pin),
        "{error}"
    );
}
#[test]
fn tx_load_requires_host_aword_dword_drivers_high_z() {
    // §13.5.2 REF:13233-13235: the host puts every AWORD/DWORD driver into
    // High-Z before EXTEST_TX becomes current; the bumps then turn outputs.
    // CK held static (no release) is a host driver on CK_t/CK_c.
    let mut p = Physical::new(0);
    let r = p.load_to_update(2);
    let mut result = Ok(());
    for (at, ds) in cycle(r, true, None, false, true) {
        result = p.try_at(at, ds);
        if result.is_err() {
            // Reported when the WSP hold confirms the UpdateWIR falling edge.
            assert_eq!(at, r + 10 * NS + 600_000);
            break;
        }
    }
    assert_tx_contention(result, "CK_");
    assert!(p.s.stopped());
    // A DWORD level left from before the load is the same contention.
    let mut p = Physical::new(0);
    p.release_ck();
    p.at(p.t + NS, vec![d("DQ40", Logic::One)]);
    p.r = p.r.max(p.t + 3 * NS);
    let r = p.load_to_update(2);
    let result = cycle(r, true, None, false, true)
        .into_iter()
        .try_for_each(|(at, ds)| p.try_at(at, ds));
    assert_tx_contention(result, "DQ40");
    // EXTEST_RX tri-states the device instead: the same host levels load.
    let mut p = Physical::new(0);
    p.at(p.t + NS, vec![d("DQ40", Logic::One)]);
    p.r = p.r.max(p.t + 3 * NS);
    p.load(1);
}
#[test]
fn tx_release_inside_the_update_hold_still_contends() {
    // The obligation is at the UpdateWIR falling edge (protocol time), not
    // at its later WSP hold confirmation (10ps after the edge here): a
    // release 5ps after the edge is still a driver at the edge.
    let mut p = Physical::new(0);
    p.release_ck();
    p.at(p.t + NS, vec![d("R5", Logic::One)]);
    p.r = p.r.max(p.t + 3 * NS);
    let r = p.load_to_update(2);
    let fall = r + 10 * NS;
    let mut result = Ok(());
    for (at, ds) in cycle(r, true, None, false, true) {
        if at > fall && result.is_ok() {
            result = p.try_at(fall + 5_000, vec![d("R5", Logic::Z)]);
        }
        if result.is_ok() {
            result = p.try_at(at, ds);
        }
    }
    assert_tx_contention(result, "R5");
    // Released exactly at the edge is legal.
    let mut p = Physical::new(0);
    p.release_ck();
    p.at(p.t + NS, vec![d("R5", Logic::One)]);
    p.r = p.r.max(p.t + 3 * NS);
    let r = p.load_to_update(2);
    for (at, mut ds) in cycle(r, true, None, false, true) {
        if at == r + 10 * NS {
            ds.push(d("R5", Logic::Z));
        }
        p.at(at, ds);
    }
    p.r += 20 * NS;
    p.cycle(false, None, false, false);
    assert_eq!(p.outputs(p.t).len(), 122);
}
#[test]
fn rx_ck_and_wdqs_scan_patterns_are_data_not_clock_events() {
    // §13.5.2: CK_t/CK_c and WDQS_t/WDQS_c are scanned on both pins; under
    // EXTEST_RX an arbitrary pattern is capture data, not a CK start.
    let mut p = Physical::new(0);
    p.load(1);
    let at = p.t + NS;
    p.at(
        at,
        vec![
            d("CK_t", Logic::One),
            d("CK_c", Logic::One),
            d("WDQS0_t", Logic::One),
            d("WDQS0_c", Logic::One),
        ],
    );
    p.at(
        at + NS,
        vec![d("CK_t", Logic::Zero), d("CK_c", Logic::Zero)],
    );
    p.at(
        at + 2 * NS,
        vec![d("CK_t", Logic::One), d("CK_c", Logic::Zero)],
    );
    p.at(
        at + 3 * NS,
        vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)],
    );
    p.at(
        at + 4 * NS,
        vec![d("CK_t", Logic::One), d("CK_c", Logic::One)],
    );
    p.r = p.r.max(p.t + 3 * NS);
    p.cycle(false, None, true, false);
    let bits = p.s.inspect_core().test_port.boundary_bits().to_vec();
    let names = names(0);
    let at_pin = |pin: &str| {
        bits[names
            .iter()
            .position(|n| n.as_deref() == Some(pin))
            .unwrap()]
    };
    assert_eq!(at_pin("CK_t"), Logic::One);
    assert_eq!(at_pin("CK_c"), Logic::One);
    assert_eq!(at_pin("WDQS0_t"), Logic::One);
    assert_eq!(at_pin("WDQS0_c"), Logic::One);
    assert!(!p.s.stopped());
}
#[test]
fn tx_host_drive_contends_until_the_instruction_ends() {
    for (pin, value) in [
        ("C3", Logic::Zero),
        ("WDQS1_c", Logic::One),
        ("CK_c", Logic::X),
    ] {
        let mut p = Physical::new(0);
        p.release_ck();
        p.load(2);
        // Z keeps the bump a pure device output.
        p.at(p.t + NS, vec![d(pin, Logic::Z), d("DQ0", Logic::Z)]);
        let at = p.t + NS;
        assert_tx_contention(p.try_at(at, vec![d(pin, value)]), pin);
    }
    // Leaving EXTEST_TX (here WRST) returns the bumps to inputs.
    let mut p = Physical::new(0);
    p.release_ck();
    p.load(2);
    p.at(p.t + NS, vec![d("WRST_n", Logic::Zero)]);
    p.at(p.t + NS, vec![d("DQ0", Logic::One), d("CK_t", Logic::Zero)]);
    assert!(p.outputs(p.t).is_empty());
}
#[test]
fn tx_capture_and_update_do_not_change_wbr_or_outputs() {
    let mut p = Physical::new(0);
    p.release_ck();
    p.load(2);
    let data = pattern(0);
    p.settled_shift(&data);
    p.cycle(false, None, true, false);
    assert_outputs(&p, 0, &data, p.t);
    p.cycle(false, None, false, true);
    assert_outputs(&p, 0, &data, p.t);
    assert_eq!(p.s.inspect_core().test_port.boundary_bits(), data);
}
#[test]
fn repaired_r0_still_has_its_own_rx_scan_position() {
    // Table110 names physical bumps. design decision #25 resolves unspecified repair
    // precedence in favor of scanning ALL bumps, including badR0 and RA.
    let mut p = Physical::new(0);
    p.repair(0xffff0fffff); // Table124 row nibble[23:20]=0.
    p.load(1);
    p.at(
        p.t + NS,
        vec![d("R0", Logic::Zero), d("R4", Logic::X), d("RA", Logic::One)],
    );
    p.cycle(false, None, true, false);
    let state = p.s.inspect_core();
    assert_eq!(state.test_port.boundary_bits()[63], Logic::Zero);
    assert_eq!(state.test_port.boundary_bits()[64], Logic::X);
    assert_eq!(state.test_port.boundary_bits()[59], Logic::One);
}
#[test]
fn repaired_dq3_is_driven_by_tx_scan_including_rd0() {
    // Table124 DWORD0 byte0 nibble=4 repairsDQ3. Table110 positions4/6
    // still mean physicalDQ3/RD0, rather than logicalDQ3's repaired route.
    let mut p = Physical::new(0);
    p.repair(0xfffffffff4);
    p.release_ck();
    p.load(2);
    let mut data = vec![Logic::Zero; 122];
    data[4] = Logic::One;
    data[6] = Logic::One;
    let last = p.settled_shift(&data);
    assert_outputs(&p, 0, &data, p.t);
    // The pin log is published after the synthetic 10ps mission hold.
    // Confirm the output event at Shift+tOVEXT, not the previous snapshot.
    p.at(last + OV + 10_000, vec![]);
    let log = p.s.drain_read_pins();
    assert_eq!(log.last().unwrap().1.at, SimTime(last + OV));
    assert_eq!(device_pin(&log, 0, "DQ3"), Logic::One);
    assert_eq!(device_pin(&log, 0, "RD0"), Logic::One);
    assert_eq!(device_pin(&log, 0, "DQ4"), Logic::Zero);
}
#[test]
fn extest_load_is_destructive_and_wrst_does_not_satisfy_reset() {
    // Table133 third group L16137 and §13.8 L16567; design decision #24 chooses
    // these mandatory reset requirements over Figure6 note1's "may".
    for opcode in [1, 2] {
        // Inside the entry window: tINIT3 has elapsed, CK has not started.
        let mut c = Core::new(0, false);
        c.load(opcode);
        assert!(c.s.test_port().reset_required.is_some());
        c.shift(&[Logic::One; 122]);
        c.port(PortEvent::Reset);
        assert!(matches!(c.s.test_port().instruction, Instruction::Bypass));
        assert_eq!(c.s.test_port().boundary_bits(), &[Logic::X; 122]);
        assert!(c.s.test_port().reset_required.is_some());
        // Initialization goes on to AwaitMrs so that an otherwise legal RNOP
        // reaches the destructive-access gate rather than the tINIT5 gate.
        let base = (c.t / NS + 1) * NS;
        for (dt, action) in [
            (0, InitAction::DrivePdeCnop),
            (2 * NS, InitAction::StartClock),
            (14 * NS, InitAction::ExitPowerDown { wdqs_static: true }),
        ] {
            c.send(base + dt, Command::Initialize { action });
        }
        c.t = base + 15 * NS - 1;
        c.reject(
            Command::RowNop,
            DecisionStatus::NeedsAction,
            "requires functional reset",
        );
    }
}
#[test]
fn extest_entry_window_closes_at_the_first_ck_edge() {
    // §4.4 L949 opens the port after tINIT3; §13.8 L16567 places boundary
    // scan before normal operation, "e.g. before CK starts toggling". The
    // project contract closes the window at the first CK edge since reset,
    // also before Ready (SPEC EXTEST paragraph; JEDEC-REVIEW R.1).
    for opcode in [1, 2] {
        let mut open = Core::new(0, false);
        open.send(
            OPEN + NS,
            Command::Initialize {
                action: InitAction::DrivePdeCnop,
            },
        );
        // PDE/CNOP held, CK still static: loading is allowed.
        let mut inside = Core {
            s: open.s.snapshot(),
            t: open.t,
        };
        inside.load(opcode);
        assert!(inside.s.test_port().reset_required.is_some());
        open.send(
            OPEN + 3 * NS,
            Command::Initialize {
                action: InitAction::StartClock,
            },
        );
        assert_ne!(open.s.initialization_state(), InitState::Ready);
        for e in wir(opcode).into_iter().take(14) {
            open.port(e);
        }
        open.reject(
            Command::TestPort {
                event: update(true),
            },
            DecisionStatus::Unsupported,
            "EXTEST after first CK",
        );
    }
}
#[test]
fn changing_instruction_ends_scan_but_does_not_satisfy_reset() {
    // §13.5.2 L13235: another instruction ends output mode; §13.8
    // L16567 still requires reset. Only WRST_n makes WBR undefined
    // (§13.3.4 L12808); switching WIR retains its contents (SPEC §2).
    let mut p = Physical::new(0);
    p.release_ck();
    p.load(2);
    p.settled_shift(&pattern(0));
    p.load(0);
    assert!(p.outputs(p.t).is_empty());
    assert!(p.s.inspect_core().test_port.reset_required.is_some());
    assert_eq!(p.s.inspect_core().test_port.boundary_bits(), pattern(0));
}
#[test]
fn functional_reset_clears_extest_reset_requirement() {
    for opcode in [1, 2] {
        let mut c = Core::new(0, false);
        c.load(opcode);
        c.send(
            c.t + 1,
            Command::Initialize {
                action: InitAction::FunctionalReset { wrst_low: true },
            },
        );
        assert!(c.s.test_port().reset_required.is_none());
        assert_eq!(c.s.initialization_state(), InitState::ResetHeld);
    }
}
#[test]
fn ready_channel_rejects_selected_extest_but_unselected_is_unchanged() {
    // §4.4 L949 / §13.8 L16567: the project's entry window is tINIT3 to the
    // first CK edge; a Ready channel is past it.
    for op in [1, 2] {
        let mut c = Core::new(0, true);
        for e in wir(op).into_iter().take(14) {
            c.port(e);
        }
        c.reject(
            Command::TestPort {
                event: update(true),
            },
            DecisionStatus::Unsupported,
            "EXTEST after first CK",
        );
        let mut other = Core::new(1, true);
        let before = other.s.inspect();
        other.load(op);
        other.shift(&[Logic::One; 122]);
        other.port(rise(false, true, None));
        assert!(other.s.test_port().reset_required.is_none());
        assert_eq!(other.s.test_port().boundary_bits(), &[Logic::X; 122]);
        assert_eq!(other.s.inspect().banks, before.banks);
        assert_eq!(other.s.initialization_state(), InitState::Ready);
    }
}
#[test]
fn extest_rejects_reserved_channel_selection() {
    // Table108 01h/02h: 00h..0Fh and1Fh only.
    for op in [0x1001, 0x1e02] {
        let mut c = Core::new(0, false);
        for e in wir(op).into_iter().take(14) {
            c.port(e);
        }
        c.reject(
            Command::TestPort {
                event: update(true),
            },
            DecisionStatus::NeedsAction,
            "EXTEST channel selection",
        );
    }
}

struct Shared {
    s: PinStack,
    r: u64,
    t: u64,
    ids: Vec<u8>,
}
impl Shared {
    fn new(ids: &[u8]) -> Self {
        let mut p = Self {
            s: PinStack::new(ids.iter().map(|&id| (id, session(id))).collect()).unwrap(),
            r: OPEN + 110 * NS,
            t: 0,
            ids: ids.to_vec(),
        };
        p.s.advance(PinStackStep {
            at: SimTime(0),
            shared: initial_shared(),
            channels: ids
                .iter()
                .map(|&id| (id, vec![d("CK_t", Logic::Zero), d("CK_c", Logic::One)]))
                .collect(),
            power_stable: true,
            ..Default::default()
        })
        .unwrap();
        p.at(RELEASE, vec![d("RESET_n", Logic::One)]);
        p.at(OPEN + 100 * NS, vec![d("WRST_n", Logic::One)]);
        for _ in 0..3 {
            p.cycle(false, None, false, false);
        }
        p
    }
    fn at(&mut self, at: u64, shared: Vec<PinDrive>) {
        self.s
            .advance(PinStackStep {
                at: SimTime(at),
                shared,
                ..Default::default()
            })
            .unwrap();
        self.t = at;
    }
    fn release_ck(&mut self) {
        self.s
            .advance(PinStackStep {
                at: SimTime(self.t + NS),
                channels: self
                    .ids
                    .iter()
                    .map(|&id| (id, vec![d("CK_t", Logic::Z), d("CK_c", Logic::Z)]))
                    .collect(),
                ..Default::default()
            })
            .unwrap();
        self.t += NS;
    }
    fn cycle(&mut self, wir: bool, input: Option<Logic>, capture: bool, upd: bool) -> u64 {
        let r = self.r;
        for (at, ds) in cycle(r, wir, input, capture, upd) {
            self.at(at, ds);
        }
        self.r += 20 * NS;
        r
    }
    fn load(&mut self, code: u16) {
        self.cycle(true, None, false, false);
        for b in bits(u64::from(code), 13) {
            self.cycle(true, Some(b), false, false);
        }
        self.cycle(true, None, false, true);
        self.cycle(false, None, false, false);
    }
    fn shift(&mut self, input: &[Logic]) -> u64 {
        let mut last = 0;
        for &b in input {
            last = self.cycle(false, Some(b), false, false);
        }
        last
    }
}
#[test]
fn two_channel_pin_stack_selection_broadcast_and_unselected_state() {
    // §13.2.3 L12751 gates WDR Capture/Shift/Update for unselected channels;
    // §13.8 L16559 gives equal122-bit chains for simultaneous1Fh loading.
    let mut p = Shared::new(&[0, 1]);
    p.release_ck();
    p.load(2);
    let data = pattern(0);
    let last = p.shift(&data);
    p.at(last + OV, vec![]);
    assert_eq!(
        p.s.channel(0).unwrap().boundary_outputs(SimTime(p.t)),
        names(0).into_iter().zip(data).collect::<Vec<_>>()
    );
    let untouched = p.s.channel(1).unwrap().inspect_core();
    assert!(untouched.test_port.reset_required.is_none());
    assert_eq!(untouched.test_port.boundary_bits(), &[Logic::X; 122]);
    assert!(
        p.s.channel(1)
            .unwrap()
            .boundary_outputs(SimTime(p.t))
            .is_empty()
    );
    // The unselected channel's bumps stay inputs: its host may drive them.
    for value in [Logic::One, Logic::Z] {
        p.t += NS;
        p.s.advance(PinStackStep {
            at: SimTime(p.t),
            channels: [(1, vec![d("DQ5", value)])].into_iter().collect(),
            ..Default::default()
        })
        .unwrap();
    }
    p.r = p.t + 3 * NS;
    p.load(0x1f02);
    let shared = vec![Logic::One; 122];
    let last = p.shift(&shared);
    p.at(last + OV, vec![]);
    for id in [0, 1] {
        let s = p.s.channel(id).unwrap();
        assert_eq!(s.inspect_core().test_port.boundary_bits(), shared);
        assert!(s.inspect_core().test_port.reset_required.is_some());
        assert_eq!(
            s.boundary_outputs(SimTime(p.t)),
            names(id)
                .into_iter()
                .zip(shared.iter().copied())
                .collect::<Vec<_>>()
        );
    }
}
struct NormalStack {
    s: Stack,
    t: u64,
}
impl NormalStack {
    fn new() -> Self {
        let mut s = Self {
            s: Stack::new([13, 14].into_iter().map(|id| (id, config())).collect()).unwrap(),
            t: 0,
        };
        s.event(
            0,
            StackEvent::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
        );
        s.s.enqueue(StackBatch {
            at: SimTime(10 * NS),
            stack: vec![],
            channels: [13, 14]
                .into_iter()
                .map(|id| {
                    (
                        id,
                        batch(
                            10 * NS,
                            Command::Initialize {
                                action: InitAction::ClockStatic,
                            },
                        ),
                    )
                })
                .collect(),
        })
        .unwrap();
        s.s.run_until(SimTime(10 * NS)).unwrap();
        s.event(RELEASE, StackEvent::ResetN { low: false });
        s.event(OPEN + 1, StackEvent::Port(PortEvent::ReleaseReset));
        s
    }
    fn event(&mut self, at: u64, event: StackEvent) {
        self.s
            .enqueue(StackBatch {
                at: SimTime(at),
                stack: vec![StackInput {
                    id: format!("stack-l5-{at}"),
                    event,
                }],
                channels: BTreeMap::new(),
            })
            .unwrap();
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn port(&mut self, e: PortEvent) {
        self.event(self.t + 1, StackEvent::Port(e));
    }
    fn load(&mut self, code: u16) {
        for e in wir(code) {
            self.port(e);
        }
    }
    fn shift(&mut self, v: &[Logic]) {
        for &b in v {
            self.port(rise(false, false, Some(b)));
        }
    }
}
#[test]
fn normalized_stack_temp_cattrip_are_owned_by_n_o_scan_chains() {
    // Table110 L13279–13288 / §13.8 L16559: TEMP1/TEMP0 in n,
    // CATTRIP in o. RX Z must override the normal thermal output logic.
    let mut p = NormalStack::new();
    p.load(0x1f01);
    assert_eq!(p.s.temp(), [Logic::Z; 2]);
    assert_eq!(p.s.cattrip(), Logic::Z);
    p.load(0x0d02);
    let mut n = vec![Logic::Zero; 122];
    n[120] = Logic::One;
    p.shift(&n);
    assert_eq!(p.s.temp(), [Logic::One, Logic::Zero]);
    // Select o separately. n is now unselected and must not shift further.
    let n_before =
        p.s.channel(13)
            .unwrap()
            .test_port()
            .boundary_bits()
            .to_vec();
    p.load(0x0e02);
    let mut o = vec![Logic::Zero; 122];
    o[120] = Logic::One;
    p.shift(&o);
    assert_eq!(p.s.cattrip(), Logic::One);
    assert_eq!(
        p.s.channel(13).unwrap().test_port().boundary_bits(),
        n_before
    );
    p.load(0x1f02);
    p.shift(&[Logic::Zero; 122]);
    assert_eq!(p.s.temp(), [Logic::Zero; 2]);
    assert_eq!(p.s.cattrip(), Logic::Zero);
}
#[test]
fn physical_stack_temp_cattrip_follow_rx_and_tx_output_deadline() {
    let mut p = Shared::new(&[13, 14]);
    p.release_ck();
    p.load(0x1f01);
    assert_eq!(p.s.temp(), [Logic::Z; 2]);
    assert_eq!(p.s.cattrip(), Logic::Z);
    p.load(0x1f02);
    let mut data = vec![Logic::Zero; 122];
    data[120] = Logic::One;
    let last = p.shift(&data);
    p.at(last + OV - 1, vec![]);
    assert_eq!(p.s.temp(), [Logic::X; 2]);
    assert_eq!(p.s.cattrip(), Logic::X);
    p.at(last + OV, vec![]);
    assert_eq!(p.s.temp(), [Logic::One, Logic::Zero]);
    assert_eq!(p.s.cattrip(), Logic::One);
    p.at(last + OV + 1, vec![]);
    assert_eq!(p.s.temp(), [Logic::One, Logic::Zero]);
    assert_eq!(p.s.cattrip(), Logic::One);
}
/// One EXTEST_RX CaptureWR cycle at the next rise with extra bump drives at
/// signed offsets from that rise; returns the rise.
fn capture_with(p: &mut Physical, drives: &[(i64, PinDrive)]) -> u64 {
    let r = p.r;
    let mut events: std::collections::BTreeMap<u64, Vec<PinDrive>> =
        cycle(r, false, None, true, false).into_iter().collect();
    for (offset, drive) in drives {
        let at = r.checked_add_signed(*offset).unwrap();
        events.entry(at).or_default().push(drive.clone());
    }
    for (at, ds) in events {
        p.at(at, ds);
    }
    p.r += 20 * NS;
    r
}
fn captured(p: &Physical, pin: &str) -> Logic {
    let index = names(0)
        .iter()
        .position(|n| n.as_deref() == Some(pin))
        .unwrap();
    p.s.inspect_core().test_port.boundary_bits()[index]
}
#[test]
fn capture_setup_and_hold_windows_uncertify_only_the_changed_bump() {
    // §13.5.2 REF:13251 and Table 134 note 6: inputs are stable tSEXT
    // before and tHEXT after the CaptureWR cycle's WRCK rising edge. A
    // change exactly at the window edges is legal; one fs inside is X.
    // The WSP hold confirms the capture 600ps after the edge, so a hold
    // violation can arrive before or after that confirmation.
    let s = SEXT as i64;
    let h = HEXT as i64;
    for (offset, certified) in [
        (-s, true),
        (-s + 1, false),
        (0, false),
        (300_000, false),
        (h - 1, false),
        (h, true),
    ] {
        let mut p = Physical::new(0);
        p.load(1);
        p.at(p.t + NS, vec![d("DQ0", Logic::One), d("DQ1", Logic::One)]);
        p.r = p.r.max(p.t + 3 * NS);
        capture_with(&mut p, &[(offset, d("DQ0", Logic::Zero))]);
        let expected = if !certified {
            Logic::X
        } else if offset < 0 {
            Logic::Zero
        } else {
            Logic::One
        };
        assert_eq!(captured(&p, "DQ0"), expected, "offset {offset}");
        assert_eq!(captured(&p, "DQ1"), Logic::One, "offset {offset}");
    }
    // tHEXT (10ps) no longer than the WSP hold (10ps): the whole window is
    // known when the capture is confirmed; its end is still exclusive.
    for (offset, expected) in [(9_999, Logic::X), (10_000, Logic::One)] {
        // EXTEST-only profile: AWORD bumps (no DWORD adapter).
        let mut p = extest_only(100_000, OV);
        p.load(1);
        p.at(p.t + NS, vec![d("R1", Logic::One)]);
        p.r = p.r.max(p.t + 3 * NS);
        capture_with(&mut p, &[(offset, d("R1", Logic::Zero))]);
        assert_eq!(captured(&p, "R1"), expected, "offset {offset}");
    }
}
#[test]
fn capture_without_declared_window_certifies_no_bump() {
    // No tSEXT/tHEXT: a captured bump value is not certified; the reserved
    // bits still read 0 (Table 110).
    let mut c = config();
    let e = c.extest.as_mut().unwrap();
    e.input_setup = None;
    e.input_hold = None;
    let mut p = Physical::with_session(
        ActPinSession::with_data_strobes(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic aperture".into(),
        )
        .unwrap()
        .on_channel(0),
    );
    p.load(1);
    p.at(p.t + NS, vec![d("DQ0", Logic::One)]);
    p.r = p.r.max(p.t + 3 * NS);
    p.cycle(false, None, true, false);
    let bits = p.s.inspect_core().test_port.boundary_bits().to_vec();
    for (bit, name) in names(0).iter().enumerate() {
        let expected = if name.is_some() {
            Logic::X
        } else {
            Logic::Zero
        };
        assert_eq!(bits[bit], expected, "{name:?}");
    }
    // A half-declared window is rejected.
    let mut c = config();
    c.extest.as_mut().unwrap().input_hold = None;
    assert!(c.validate().is_err());
    let mut c = config();
    c.extest
        .as_mut()
        .unwrap()
        .input_hold
        .as_mut()
        .unwrap()
        .value = 20 * NS;
    assert!(c.validate().is_err());
}
#[test]
fn snapshot_inside_the_hold_window_keeps_the_open_capture() {
    // Snapshot after the capture is confirmed (600ps) but before tHEXT.
    let mut p = Physical::new(0);
    p.load(1);
    p.at(p.t + NS, vec![d("DQ0", Logic::One)]);
    p.r = p.r.max(p.t + 3 * NS);
    let r = p.r;
    let events = cycle(r, false, None, true, false);
    let (early, late): (Vec<_>, Vec<_>) =
        events.into_iter().partition(|(at, _)| *at <= r + 600_000);
    for (at, ds) in early {
        p.at(at, ds);
    }
    p.at(r + 700_000, vec![d("DQ5", Logic::One)]);
    p.r += 20 * NS;
    let bytes = p.s.snapshot_bytes(SNAP).unwrap();
    let mut restored = Physical {
        s: ActPinSession::from_snapshot_bytes(&bytes, SNAP).unwrap(),
        r: p.r,
        t: p.t,
    };
    for q in [&mut p, &mut restored] {
        q.at(r + 800_000, vec![d("DQ0", Logic::Zero)]);
        q.at(r + HEXT, vec![d("DQ1", Logic::One)]);
        for (at, ds) in late.clone() {
            q.at(at, ds);
        }
        assert_eq!(captured(q, "DQ0"), Logic::X);
        assert_eq!(captured(q, "DQ5"), Logic::X);
        assert_eq!(captured(q, "DQ2"), Logic::X, "never driven");
    }
    assert_eq!(captured(&p, "DQ1"), captured(&restored, "DQ1"));
    assert_eq!(p.s.inspect_core(), restored.s.inspect_core());
}
#[test]
fn pending_tx_snapshot_matches_continuous_execution() {
    // Snapshot is taken after the last physical ShiftWR hold is confirmed,
    // but before tOVEXT. Both branches must produce the literal pattern.
    let mut p = Physical::new(0);
    p.release_ck();
    p.load(2);
    let data = pattern(0);
    let (last, _) = p.shift(&data);
    let bytes = p.s.snapshot_bytes(SNAP).unwrap();
    let mut restored = Physical {
        s: ActPinSession::from_snapshot_bytes(&bytes, SNAP).unwrap(),
        r: p.r,
        t: p.t,
    };
    for q in [&mut p, &mut restored] {
        q.at(last + OV - 1, vec![]);
        assert!(q.outputs(q.t).iter().all(|(_, v)| *v == Logic::X));
        q.at(last + OV, vec![]);
        assert_outputs(q, 0, &data, q.t);
    }
    assert_eq!(p.s.inspect_core(), restored.s.inspect_core());
    p.s.drain_read_pins();
    restored.s.drain_read_pins();
    p.r = p.t + 3 * NS;
    restored.r = restored.t + 3 * NS;
    for q in [&mut p, &mut restored] {
        let edge = q.cycle(false, Some(Logic::One), false, false);
        q.at(edge + OV, vec![]);
    }
    let mut expected = data[1..].to_vec();
    expected.push(Logic::One);
    assert_outputs(&p, 0, &expected, p.t);
    assert_outputs(&restored, 0, &expected, restored.t);
    assert_eq!(
        serde_json::to_value(p.s.drain_read_pins()).unwrap(),
        serde_json::to_value(restored.s.drain_read_pins()).unwrap()
    );
}

// No READ/WRITE adapters or lane repair. MRS/MBIST are retained solely as
// the profile's required initialization/reset-recovery prerequisites.
// The arbitrary aperture/delay remain synthetic.
fn extest_only(hold: u64, output_delay: u64) -> Physical {
    let mut c = config();
    c.lane_repair = None;
    c.extest.as_mut().unwrap().output_valid.value = output_delay;
    // tHEXT below every probe offset these tests use after a capture edge.
    c.extest
        .as_mut()
        .unwrap()
        .input_hold
        .as_mut()
        .unwrap()
        .value = 10_000;
    c.wsp.as_mut().unwrap().rising_hold.value = 10_000;
    c.wsp.as_mut().unwrap().falling_hold.value = 10_000;
    Physical::with_session(
        ActPinSession::with_columns(
            {
                let mut c = c;
                let ca = c.ca_input.as_mut().unwrap();
                ca.setup.value = 10_000;
                ca.hold.value = hold;
                ca.pulse_width.value = ca.setup.value + ca.hold.value;
                c
            }
            .validate()
            .unwrap(),
            SimDuration(10_000),
            SimDuration(hold),
            "synthetic EXTEST-only aperture".into(),
        )
        .unwrap(),
    )
}

#[test]
fn rx_captures_host_driven_output_bumps_including_global_pins() {
    // §13.5.2 L13225–13247 and §13.8 L16559–16565 make even output-only
    // pins bidirectional for EXTEST. Table110 indices below are literals.
    for channel in [13, 14] {
        let mut p = Physical::new(channel);
        p.load((u16::from(channel) << 8) | 1);
        let mut samples = vec![
            ("RDQS0_t", 29, Logic::One),
            ("RDQS0_c", 30, Logic::Zero),
            ("DERR0", 41, Logic::One),
            ("AERR", 71, Logic::Zero),
            ("RDQS1_t", 101, Logic::Zero),
            ("RDQS1_c", 102, Logic::One),
            ("DERR1", 113, Logic::Zero),
        ];
        if channel == 13 {
            samples.extend([("TEMP1", 120, Logic::One), ("TEMP0", 121, Logic::Zero)]);
        } else {
            samples.push(("CATTRIP", 120, Logic::One));
        }
        // Complement each vector too: an idle/default value cannot masquerade
        // as a captured controller value, including on AERR and DERR.
        for invert in [false, true] {
            let expected: Vec<_> = samples
                .iter()
                .map(|&(pin, index, value)| {
                    (
                        pin,
                        index,
                        if invert {
                            bit(value == Logic::Zero)
                        } else {
                            value
                        },
                    )
                })
                .collect();
            p.at(
                p.t + NS,
                expected
                    .iter()
                    .map(|&(pin, _, value)| d(pin, value))
                    .collect(),
            );
            p.cycle(false, None, true, false);
            let captured = p.s.inspect_core().test_port.boundary_bits().to_vec();
            for &(_, index, value) in &expected {
                assert_eq!(captured[index], value, "channel {channel}, bit {index}");
            }
            if channel == 14 {
                assert_eq!(captured[121], Logic::Zero);
            }
            let (_, serial) = p.shift(&[Logic::One; 122]);
            for &(_, index, value) in &expected {
                assert_eq!(serial[index], value, "WSO channel {channel}, bit {index}");
            }
        }
    }
}

#[test]
fn rx_capture_uses_protocol_edge_before_longer_mission_hold() {
    // §13.5.2 L13247: Capture samples the micro-bump at CaptureWR, not
    // at a later simulator confirmation. Synthetic mission hold=100ps,
    // WSP hold=10ps. Change R0 at C+20ps, strictly after the WSP window
    // and after the synthetic tHEXT=10ps.
    let mut p = extest_only(100_000, OV);
    p.load(1);
    p.at(p.t + NS, vec![d("R0", Logic::One)]);
    let capture = p.r;
    let mut events = cycle(capture, false, None, true, false);
    events.push((capture + 20_000, vec![d("R0", Logic::Zero)]));
    events.sort_by_key(|(at, _)| *at);
    for (at, drives) in events {
        p.at(at, drives);
    }
    p.r += 20 * NS;
    assert_eq!(p.s.inspect_core().test_port.boundary_bits()[63], Logic::One);
    // A later Capture must see the new level; the first value is not sticky.
    p.cycle(false, None, true, false);
    assert_eq!(
        p.s.inspect_core().test_port.boundary_bits()[63],
        Logic::Zero
    );
}

#[test]
fn extest_only_tx_wakes_and_delivers_after_last_shift_without_more_clocks() {
    // §13.5.2 L13253–13259: Shift drives after tOVEXT, without UpdateWR
    // or READ support. Table134 tOVEXT is elapsed time, not a WRCK count.
    let hold = 10_000;
    let mut p = extest_only(hold, OV);
    p.release_ck();
    p.load(2);
    let data = pattern(0);
    let (last, _) = p.shift(&data);
    let valid = last + OV;
    p.s.drain_read_pins();
    p.at(valid - 1, vec![]);
    assert!(p.outputs(p.t).iter().all(|(_, v)| *v == Logic::X));
    assert!(
        p.s.drain_read_pins()
            .iter()
            .all(|(_, sample)| sample.at.0 < valid)
    );
    // The public scheduler must advertise the completion even though the
    // host supplies no further WRCK/CK edges or UpdateWR events.
    let wake = p.s.next_completion().expect("pending tOVEXT must wake");
    assert_eq!(wake, SimTime(valid + hold));
    p.at(wake.0, vec![]);
    assert_outputs(&p, 0, &data, valid);
    let log = p.s.drain_read_pins();
    assert_eq!(log.last().unwrap().1.at, SimTime(valid));
    // Table110: PC0 DQ0=bit1, RDQS_t=29, DERR=41; PC1 DQ0=73.
    for (pc, pin, index) in [
        (0, "DQ0", 1),
        (0, "RDQS_t", 29),
        (0, "DERR", 41),
        (1, "DQ0", 73),
    ] {
        assert_eq!(device_pin(&log, pc, pin), data[index], "pc{pc}/{pin}");
    }
}

#[test]
fn exit_before_tovext_cancels_pending_tx_drives() {
    // §13.5.2 L13235: output mode lasts ONLY until WRST_n or a different
    // WIR update; §13.3.4 L12808 resets WBR only for WRST_n. An outstanding
    // Shift+tOVEXT cannot put the device back into TX after either exit,
    // nor drive after TX->RX tri-states the bumps.
    // The longer synthetic delay leaves time to serially load BYPASS.
    let delay = 1_000 * NS;
    for exit_code in [Some(0), Some(1), None] {
        let wrst = exit_code.is_none();
        let mut p = extest_only(10_000, delay);
        p.release_ck();
        p.load(2);
        let (last, _) = p.shift(&[Logic::One; 122]);
        match exit_code {
            None => {
                p.at(p.t + NS, vec![d("WRST_n", Logic::Zero)]);
                p.at(p.t + NS, vec![]);
            }
            Some(code) => {
                p.load(code);
            }
        }
        let exit = p.t;
        assert!(exit < last + delay);
        assert!(p.outputs(exit).is_empty());
        let state = p.s.inspect_core();
        assert!(state.test_port.reset_required.is_some());
        assert_eq!(
            state.test_port.boundary_bits(),
            &[if wrst { Logic::X } else { Logic::One }; 122]
        );
        p.s.drain_read_pins();
        p.at(last + delay + 10_000, vec![]);
        assert!(p.outputs(p.t).is_empty());
        // Inspect every delivered future sample, not only the final one:
        // no stale all-1 scan pattern may resurrect on either DWORD bus.
        let log = p.s.drain_read_pins();
        for (_, sample) in &log {
            for pin in ["DQ0", "DQ31", "RD0", "RD1", "ECC0"] {
                let level = sample.pins[pin]
                    .drivers
                    .get(&Driver::Device)
                    .copied()
                    .unwrap_or(Logic::Z);
                assert!(
                    matches!(level, Logic::X | Logic::Z),
                    "{exit_code:?} exit={exit}, sample={}, {pin}={level:?}",
                    sample.at.0
                );
            }
        }
        // Also advance beyond the last deadline; cancellation is permanent.
        p.at(last + delay + NS, vec![]);
        assert!(p.outputs(p.t).is_empty());
    }
}

#[test]
fn overlapping_shifts_keep_bumps_unknown_until_the_last_one_settles() {
    // §13.5.2 REF:13257-13259: each ShiftWR updates the outputs, stable
    // tOVEXT later. With tOVEXT longer than the WRCK period, an earlier
    // shift's deadline does not make its value stable while a later shift
    // is still settling; the bus and the bump query agree at every deadline.
    let delay = 50 * NS;
    let mut p = extest_only(10_000, delay);
    p.release_ck();
    p.load(2);
    let alternating: Vec<_> = (0..122).map(|i| bit(i % 2 == 1)).collect();
    let (last, _) = p.shift(&alternating);
    p.at(last + delay, vec![]);
    p.r = p.r.max(p.t + 3 * NS);
    assert_outputs(&p, 0, &alternating, p.t);
    let dq0 = names(0)
        .iter()
        .position(|n| n.as_deref() == Some("DQ0"))
        .unwrap();
    p.s.drain_read_pins();
    let (s1, _) = p.shift(&[Logic::Zero]);
    let (s2, _) = p.shift(&[Logic::One]);
    assert!(s2 < s1 + delay);
    let final_bits = p.s.inspect_core().test_port.boundary_bits().to_vec();
    for at in [s1, s1 + delay - 1, s1 + delay, s2 + delay - 1] {
        p.at(at.max(p.t + 1), vec![]);
        assert!(p.outputs(at).iter().all(|(_, v)| *v == Logic::X), "at {at}");
    }
    p.at(s2 + delay, vec![]);
    assert_outputs(&p, 0, &final_bits, s2 + delay);
    p.at(s2 + delay + 10_000, vec![]);
    let log = p.s.drain_read_pins();
    let dq = |at: u64| {
        log.iter()
            .rev()
            .find(|(pc, sample)| *pc == 0 && sample.at.0 <= at)
            .map(|(_, sample)| {
                sample.pins["DQ0"]
                    .drivers
                    .get(&Driver::Device)
                    .copied()
                    .unwrap_or(Logic::Z)
            })
            .unwrap()
    };
    // The settled alternating value left the bus at the first shift.
    assert_eq!(dq(s1), Logic::X);
    assert_eq!(dq(s1 + delay), Logic::X);
    assert_eq!(dq(s2 + delay - 1), Logic::X);
    assert_eq!(dq(s2 + delay), final_bits[dq0]);
}
#[test]
fn rx_shift_ignores_wsi_and_exhausted_capture_is_unknown() {
    // §13.3.1 L12791: read-only Shift ignores WSI. §13.5.2 L13247 and
    // Table109 classify RX as captured input. SPEC keeps exhausted bits X.
    let mut p = Physical::new(0);
    p.load(1);
    p.at(p.t + NS, vec![d("DQ0", Logic::One), d("DQ1", Logic::Zero)]);
    p.cycle(false, None, true, false);
    let mut expected = vec![Logic::X; 122];
    expected[1] = Logic::One;
    expected[2] = Logic::Zero;
    expected[53] = Logic::Zero; // CK_t
    expected[66] = Logic::One; // CK_c
    expected[120] = Logic::Zero;
    expected[121] = Logic::Zero;
    let checkpoint = p.s.snapshot_bytes(SNAP).unwrap();
    for wsi in [Logic::Zero, Logic::One] {
        let mut branch = Physical {
            s: ActPinSession::from_snapshot_bytes(&checkpoint, SNAP).unwrap(),
            r: p.r,
            t: p.t,
        };
        assert_eq!(branch.shift(&[wsi; 122]).1, expected);
        assert_eq!(
            branch.s.inspect_core().test_port.boundary_bits(),
            &[Logic::X; 122]
        );
        assert_eq!(branch.shift(&[wsi]).1, [Logic::X]);
    }
}
