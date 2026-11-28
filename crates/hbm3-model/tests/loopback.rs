//! Independent loopback tests. All profiles, apertures and timings are synthetic.
//! Source line anchors refer to ref/hbm3/JESD238B.01-HBM3.md.
//! No model MISR encoder, recurrence or compression helper supplies expectations.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{AutoPrechargeConfig, Config, Startup, TransferFailurePolicy},
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Observation, Simulator, WriteInput},
    ieee1500::PortEvent,
    lifecycle::InitAction,
    loopback::RawLanes,
    memory::{Beat, BurstAddress, Metadata},
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const SMISR: u64 = 2 * NS;
const CMISR: u64 = 2 * NS;
const MASK40: u64 = 0xff_ffff_ffff;
const MASK38: u64 = 0x3f_ffff_ffff;
fn bit(b: bool) -> Logic {
    if b { Logic::One } else { Logic::Zero }
}
fn bits(v: u64, n: usize) -> Vec<Logic> {
    (0..n).map(|i| bit(v & (1 << i) != 0)).collect()
}
fn cfg(storage: Option<&str>) -> Config {
    let mut v: serde_json::Value =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    let pins: serde_json::Value =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    v["mrs"] = pins["mrs"].clone();
    v["wsp"] = pins["wsp"].clone();
    v["features"] = serde_json::json!([
        "refresh",
        "power_down",
        "self_refresh",
        "mrs",
        "mbist",
        "read_dbi",
        "write_dbi"
    ]);
    v.as_object_mut().unwrap().remove("ca_parity");
    v.as_object_mut().unwrap().remove("refresh_accounting");
    let evidence = serde_json::json!({"kind":"Synthetic", "document":"loopback regression", "locator":"invented fixture, not certified device timing or storage"});
    v["loopback"] = serde_json::json!({
        "capture_delay":{"value":SMISR,"unit":"Fs","evidence":evidence},
        "config_delay":{"value":CMISR,"unit":"Fs","evidence":evidence}
    });
    if let Some(storage) = storage {
        v["loopback"]["register_storage"] =
            serde_json::json!({"storage":storage,"evidence":evidence});
    }
    // Even the WSP nominal period/reset duration are synthetic in this fixture.
    fn synthetic(v: &mut serde_json::Value, evidence: &serde_json::Value) {
        if let Some(m) = v.as_object_mut() {
            if m.contains_key("evidence") {
                m.insert("evidence".into(), evidence.clone());
            }
            for child in m.values_mut() {
                synthetic(child, evidence);
            }
        }
    }
    synthetic(&mut v, &evidence);
    serde_json::from_value(v).unwrap()
}
fn bank(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: 0,
    }
}
fn rising(wir: bool, capture: bool, input: Option<Logic>) -> PortEvent {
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
fn batch(at: u64, cmd: Command) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("l4-{at}"),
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
    fn new(c: Config) -> Self {
        Self {
            s: Simulator::new(c.validate().unwrap()),
            t: 0,
        }
    }
    fn fresh() -> Self {
        Self::new(cfg(Some("SecondHalf")))
    }
    fn send(&mut self, at: u64, cmd: Command) {
        self.s.enqueue_batch(batch(at, cmd)).unwrap();
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn wait(&mut self, at: u64) {
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn port(&mut self, event: PortEvent) -> Logic {
        self.send(self.t + 1, Command::TestPort { event });
        self.s.inspect().test_port.serial_out
    }
    fn load(&mut self, code: u16) {
        self.port(rising(true, false, None));
        for b in bits(u64::from(code), 13) {
            self.port(rising(true, false, Some(b)));
        }
        self.port(update(true));
        self.port(rising(false, false, None));
    }
    fn shift(&mut self, input: &[Logic]) -> Vec<Logic> {
        input
            .iter()
            .map(|&b| self.port(rising(false, false, Some(b))))
            .collect()
    }
    fn capture(&mut self, n: usize, wsi: Logic) -> Vec<Logic> {
        self.port(rising(false, true, None));
        self.shift(&vec![wsi; n])
    }
    fn program(&mut self, opcode: u16, v: u64, n: usize) -> u64 {
        self.load(opcode);
        self.shift(&bits(v, n));
        self.port(update(false));
        self.t
    }
    fn fork(&self) -> Self {
        Self {
            s: self.s.snapshot(),
            t: self.t,
        }
    }
    fn mrs(&mut self, register: u8, value: u8) {
        let at = (self.t + 40 * NS).div_ceil(NS) * NS;
        self.send(
            at,
            Command::ModeRegisterSet {
                address: register,
                value,
            },
        );
        self.wait(at + 12 * NS);
    }
    fn dword(&mut self, mode: u8, sr: bool) {
        self.mrs(0, 3); // Table 11: raw DBI input/output buffers enabled.
        self.mrs(7, 1); // Preset before selecting an advancing mode.
        self.mrs(7, 1 | (mode << 3));
        let at = (self.t + 20 * NS).div_ceil(NS) * NS;
        self.send(
            at,
            if sr {
                Command::SelfRefreshEnter
            } else {
                Command::PowerDownEnter
            },
        );
        self.wait(at + 30 * NS);
    }
    fn aword(&mut self, mode: u64) {
        self.send(20 * NS, Command::PowerDownEnter);
        self.wait(50 * NS);
        self.program(0x0d, 4, 8); // Table 119: enable, Preset.
        self.wait(self.t + CMISR);
        self.program(0x0d, 4 | mode, 8);
        self.wait(self.t + CMISR);
    }
    fn cycle(&mut self, rise: Vec<Logic>, fall: Vec<Logic>) {
        self.send(self.t + NS, Command::AwordLoopbackCycle { rise, fall });
    }
    fn zeros(&mut self) {
        self.cycle(vec![Logic::Zero; 19], vec![Logic::Zero; 19]);
    }
    fn write(&mut self, pc: u8, data: &[(Beat, RawLanes); 8], omit: Option<u8>) {
        self.write_inputs(pc, data, omit, true);
    }
    fn write_inputs(
        &mut self,
        pc: u8,
        data: &[(Beat, RawLanes); 8],
        omit: Option<u8>,
        raw_lanes: bool,
    ) {
        let at = (self.t + 40 * NS).div_ceil(NS) * NS;
        self.send(
            at,
            Command::Write {
                bank: bank(pc),
                column: 3,
            },
        );
        for (i, &(beat, raw)) in data.iter().enumerate() {
            if omit == Some(i as u8) {
                continue;
            }
            let mut b = batch(at + 4 * NS + i as u64 * NS / 4, Command::RowNop);
            b.commands.clear();
            b.writes.push(WriteInput {
                transfer: format!("l4-{at}"),
                index: i as u8,
                beat,
                raw: raw_lanes.then_some(raw),
            });
            self.s.enqueue_batch(b).unwrap();
        }
        self.wait(at + 10 * NS);
    }
    fn read(&mut self, pc: u8) -> Vec<Observation> {
        self.s.drain_observations();
        let at = (self.t + 40 * NS).div_ceil(NS) * NS;
        self.send(
            at,
            Command::Read {
                bank: bank(pc),
                column: 27,
            },
        );
        self.wait(at + 10 * NS);
        let obs: Vec<_> = self
            .s
            .drain_observations()
            .into_iter()
            .filter(|o| o.kind == "LoopbackReadBeat")
            .collect();
        assert_eq!(obs.len(), 8);
        obs
    }
    fn reject(&mut self, at: u64, cmd: Command, status: DecisionStatus, rule: &str) {
        let state = self.s.loopback().clone();
        let regs = self.s.inspect().mode_registers;
        self.s.enqueue_batch(batch(at, cmd)).unwrap();
        let err = self.s.run_until(SimTime(at + NS)).unwrap_err();
        assert!(
            self.s
                .diagnostics()
                .iter()
                .any(|d| d.decision.as_ref().is_some_and(|d| d
                    .blockers
                    .iter()
                    .any(|b| b.status == status && b.rule.rule.contains(rule)))),
            "{status:?} / {rule}: {err}"
        );
        assert_eq!(self.s.loopback(), &state);
        assert_eq!(self.s.inspect().mode_registers, regs);
    }
}
fn sample(value: u32, head: u8, dbi: u8, sev: u8) -> (Beat, RawLanes) {
    (
        Beat {
            value,
            known_mask: u32::MAX,
            metadata: Some(Metadata {
                value: head,
                known_mask: 3,
            }),
        },
        RawLanes {
            dbi,
            dbi_known: 15,
            sev,
            sev_known: 3,
        },
    )
}
fn zero_data() -> [(Beat, RawLanes); 8] {
    [sample(0, 0, 0, 0); 8]
}
fn assert_word(w: hbm3_model::loopback::Word, value: u64, known: u64) {
    assert_eq!(w.known, known);
    assert_eq!(w.value & known, value & known);
}
fn read_data(obs: &[Observation]) -> Vec<Beat> {
    obs.iter().map(|o| o.beat.unwrap()).collect()
}

#[test]
fn dword_figure68_zero_input_checkpoints_and_wdr_result() {
    // Figure 68 L5912–5920 is Galois: FF0 feeds the indicated XORs,
    // others move toward bit 0. §6.8.1.2 L5966–5974 gives taps 39,37,20,18.
    // AAAAAAAAAA even -> 5555555555; odd -> 2AAAAAAAAA xor A000140000
    // = 8AAABEAAAA. One BL8 WRITE is TWO four-UI groups (L5898/L6092).
    let mut c = Core::fresh();
    c.dword(3, false);
    assert_word(c.s.loopback().dword[0], 0xaaaaaaaaaa, MASK40);
    let at = (c.t + 40 * NS).div_ceil(NS) * NS;
    c.send(
        at,
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    );
    for i in 0..8u8 {
        let mut b = batch(at + 4 * NS + u64::from(i) * NS / 4, Command::RowNop);
        b.commands.clear();
        let (beat, raw) = sample(0, 0, 0, 0);
        b.writes.push(WriteInput {
            transfer: format!("l4-{at}"),
            index: i,
            beat,
            raw: Some(raw),
        });
        c.s.enqueue_batch(b).unwrap();
    }
    c.wait(at + 4 * NS + 3 * NS / 4);
    assert_word(c.s.loopback().dword[0], 0x5555555555, MASK40);
    c.wait(at + 10 * NS);
    for &w in &c.s.loopback().dword[..4] {
        assert_word(w, 0x8aaabeaaaa, MASK40);
    }
    c.load(0x09);
    let out = c.capture(320, Logic::One);
    let expected: Vec<_> = [0x8aaabeaaaa; 4]
        .into_iter()
        .chain([0xaaaaaaaaaa; 4])
        .flat_map(|v| bits(v, 40))
        .collect();
    assert_eq!(out, expected);
}

#[test]
fn aword_figure68_checkpoints_and_first_cycle_filter() {
    // §6.8.1.1 L5956–5962: x38+x6+x5+x+1 -> XORs at 37,5,4,0.
    // 2AAAAAAAAA >>1 =1555555555; then 0AAAAAAAAA xor2000000031
    // =2AAAAAAA9B. §6.8.2(n) L6074–6082: exactly the first CK is filtered.
    let mut c = Core::fresh();
    c.aword(3);
    c.cycle(vec![Logic::One; 19], vec![Logic::One; 19]);
    assert_word(c.s.loopback().aword, 0x2aaaaaaaaa, MASK38);
    c.zeros();
    assert_word(c.s.loopback().aword, 0x1555555555, MASK38);
    c.zeros();
    assert_word(c.s.loopback().aword, 0x2aaaaaaa9b, MASK38);
}

#[test]
fn table116_seed_roundtrip_lsb_first_and_shift_leaves_unknown() {
    // Table 116 L14253–14505, ascending WDR bits: ECC0 Q3..Q0,
    // DQ0 Q3..Q0 ... DQ7, DBI0, then bytes1/2/3 and DWORD1.
    let seeds = [
        0x8123456789,
        0x123456789a,
        0x23456789ab,
        0x3456789abc,
        0x456789abcd,
        0x56789abcde,
        0x6789abcdef,
        0x789abcdef0,
    ];
    let input: Vec<_> = seeds.into_iter().flat_map(|v| bits(v, 40)).collect();
    let mut c = Core::fresh();
    c.load(0x09);
    c.shift(&input);
    c.port(update(false));
    for (w, v) in c.s.loopback().dword.iter().zip(seeds) {
        assert_word(*w, v, MASK40);
    }
    assert_eq!(c.capture(320, Logic::One), input);
    assert_eq!(c.capture(320, Logic::Zero), vec![Logic::X; 320]); // §13.5.7 L14235.
}

#[test]
fn table117_aword_register_layout_readonly_wsi_and_recapture_unknown() {
    // Table 117 L14533–14736: 37 R1_R, 31 R0_R, 16 ARFU_F,
    // 15 C7_R, 0 C0_F. Literal positions, not the model encoder.
    let mut c = Core::fresh();
    c.aword(2);
    c.zeros();
    let mut r = vec![Logic::Zero; 19];
    let mut f = r.clone();
    r[0] = Logic::One;
    r[3] = Logic::One;
    f[10] = Logic::One;
    r[11] = Logic::One;
    f[18] = Logic::One;
    c.cycle(r, f);
    c.wait(c.t + SMISR);
    c.load(0x0a);
    let expected = bits((1 << 37) | (1 << 31) | (1 << 16) | (1 << 15) | 1, 38);
    let mut other = c.fork();
    assert_eq!(c.capture(38, Logic::Zero), expected);
    assert_eq!(other.capture(38, Logic::One), expected);
    assert_eq!(c.capture(38, Logic::One), vec![Logic::X; 38]); // §13.5.8 L14513.
}

#[test]
fn preset_reads_alternate_raw_lanes_and_writes_do_not_change_it() {
    // Table 19 L1464–1471 and §6.8.2(i) L6050–6054.
    let mut c = Core::fresh();
    c.dword(0, false);
    c.write(0, &zero_data(), None);
    for (i, o) in c.read(0).iter().enumerate() {
        let high = i % 2 == 0;
        let b = o.beat.unwrap();
        let raw: RawLanes = serde_json::from_str(&o.detail).unwrap();
        assert_eq!(
            b,
            sample(
                if high { u32::MAX } else { 0 },
                if high { 3 } else { 0 },
                0,
                0
            )
            .0
        );
        assert_eq!(
            raw,
            RawLanes {
                dbi: if high { 15 } else { 0 },
                dbi_known: 15,
                sev: if high { 3 } else { 0 },
                sev_known: 3
            }
        );
    }
    assert_word(c.s.loopback().dword[0], 0xaaaaaaaaaa, MASK40);
}

#[test]
fn register_storage_second_half_all_and_unspecified() {
    // Table 19 note 2 L1494: implementations may retain four or eight UI.
    // With no declaration SPEC preserves only bits agreeing in both readings.
    let data = std::array::from_fn(|i| {
        sample(
            if i < 4 { 0x12345678 } else { 0x12345679 },
            (i % 4) as u8,
            0,
            0,
        )
    });
    for storage in [Some("SecondHalf"), Some("All"), None] {
        let mut c = Core::new(cfg(storage));
        c.dword(2, false);
        c.write(0, &data, None);
        let out = read_data(&c.read(0));
        for i in 0..8 {
            let expected = if storage == Some("All") {
                data[i].0
            } else {
                data[i % 4 + 4].0
            };
            let known = if storage.is_none() && i < 4 {
                0xffff_fffe
            } else {
                u32::MAX
            };
            assert_eq!(out[i].known_mask, known);
            assert_eq!(out[i].value & known, expected.value & known);
            assert_eq!(out[i].metadata, expected.metadata);
        }
        c.wait(c.t + SMISR);
        c.load(0x09);
        let w = c.capture(320, Logic::Zero);
        // Byte0 DQ0=1 in every second-half UI: WDR[7:4]=1111.
        assert_eq!(&w[4..8], &[Logic::One; 4]);
    }
}

#[test]
fn lfsr_reads_current_two_groups_then_advances() {
    // §6.8.6 L6206–6228 / Table 19: two groups of the hand-calculated
    // AAAAAAAAAA and 5555555555, leaving 8AAABEAAAA after the BL8 read.
    let mut c = Core::fresh();
    c.dword(1, false);
    for (i, o) in c.read(0).iter().enumerate() {
        let high = if i < 4 { i % 2 == 0 } else { i % 2 == 1 };
        assert_eq!(o.beat.unwrap().value, if high { u32::MAX } else { 0 });
        assert_eq!(o.beat.unwrap().known_mask, u32::MAX);
    }
    for &w in &c.s.loopback().dword[..4] {
        assert_word(w, 0x8aaabeaaaa, MASK40);
    }
    // Untouched PC1 has not consumed any read group.
    for &w in &c.s.loopback().dword[4..] {
        assert_word(w, 0xaaaaaaaaaa, MASK40);
    }
}

#[test]
fn dword_compare_sticky_layout_and_op1_read_mux() {
    // Tables 116/123 L15380–15446: ECC0 bit0, DQ0 bit1, DBI0 bit9;
    // DWORD1 starts at bit59. Compare a matching preset and next state,
    // except ECC0/DQ0/DBI0 in the first UI; only those sticky bits become1.
    let mut c = Core::fresh();
    c.dword(4, false);
    let mut data = std::array::from_fn(|i| {
        let high = if i < 4 { i % 2 == 0 } else { i % 2 == 1 };
        sample(
            if high { u32::MAX } else { 0 },
            if high { 3 } else { 0 },
            if high { 15 } else { 0 },
            if high { 3 } else { 0 },
        )
    });
    data[0] = sample(u32::MAX ^ 1, 2, 14, 3);
    c.write(0, &data, None);
    assert_word(c.s.loopback().dword_sticky[0], 0x203, 0x3ff);
    for &w in &c.s.loopback().dword_sticky[1..] {
        assert_word(w, 0, 0x3ff);
    }
    // Matching all-zero seed must not clear previous sticky failures.
    c.load(0x09);
    c.shift(&vec![Logic::Zero; 320]);
    c.port(update(false));
    c.write(0, &zero_data(), None);
    assert_word(c.s.loopback().dword_sticky[0], 0x203, 0x3ff);
    c.mrs(7, 0x23); // OP1=1: sticky read; Table19 writes ignored (design decision #22).
    let before = c.s.loopback().dword;
    c.write(0, &[sample(u32::MAX, 3, 15, 3); 8], None);
    assert_eq!(c.s.loopback().dword, before);
    for o in c.read(0) {
        assert_eq!(o.beat.unwrap().value, 1);
        assert_eq!(o.beat.unwrap().metadata.unwrap().value, 1);
        let raw: RawLanes = serde_json::from_str(&o.detail).unwrap();
        assert_eq!(raw.dbi, 1);
        assert_eq!(raw.sev, 0);
    }
    c.load(0x11);
    let mut other = c.fork();
    let out = c.capture(99, Logic::Zero);
    assert_eq!(other.capture(99, Logic::One), out);
    let mut expected = vec![Logic::Zero; 99];
    for i in [0, 1, 9] {
        expected[i] = Logic::One;
    }
    expected[40..59].fill(Logic::X);
    assert_eq!(out, expected);
    assert_eq!(c.capture(99, Logic::One), vec![Logic::X; 99]);
    assert!(c.s.loopback().dword.iter().all(|w| w.known == 0));
}

#[test]
fn table123_aword_sticky_position_and_preset_domains() {
    // Table123 L15264–15380: R0 sticky is bit55, C0 is bit40.
    // §13.5.14 L15240: preset clears only its domain, other domain undefined.
    let mut c = Core::fresh();
    c.aword(1);
    c.zeros();
    let mut r = vec![Logic::One; 19];
    let f = vec![Logic::Zero; 19];
    r[3] = Logic::Zero;
    r[18] = Logic::Zero;
    c.cycle(r, f);
    // Next expected state 1555555555 has rise0/fall1; a correct cycle
    // must leave both mismatches sticky.
    c.cycle(vec![Logic::Zero; 19], vec![Logic::One; 19]);
    c.load(0x11);
    let out = c.capture(99, Logic::One);
    let mut expected = vec![Logic::X; 99];
    expected[40..59].fill(Logic::Zero);
    expected[55] = Logic::One;
    expected[40] = Logic::One;
    assert_eq!(out, expected);
    c.program(0x0d, 4, 8);
    assert_word(c.s.loopback().aword_sticky, 0, 0x7ffff);
}

#[test]
fn missing_write_beat_makes_misr_unknown() {
    // §6.8.2(o) L6090: all valid data UI contribute. Missing input cannot
    // be invented as zero. Continue policy is a project diagnostic facility.
    let mut config = cfg(Some("SecondHalf"));
    config.transfer_failure_policy = TransferFailurePolicy::InvalidateBeatAndContinue;
    let mut c = Core::new(config);
    c.dword(3, false);
    c.write(0, &zero_data(), Some(2));
    assert!(c.s.loopback().dword[..4].iter().all(|w| w.known != MASK40));
    assert!(!c.s.diagnostics().is_empty());
}

#[test]
fn disabled_wdbi_supplies_zero_instead_of_raw_pin_value() {
    // §6.8.2(f) L6034: WDBI disabled means internal DBI write data zero.
    let mut c = Core::fresh();
    c.mrs(0, 1);
    c.mrs(7, 0x11);
    c.send(c.t + 20 * NS, Command::PowerDownEnter);
    c.wait(c.t + 30 * NS);
    c.write(0, &[sample(0, 0, 15, 0); 8], None);
    for &w in &c.s.loopback().dword[..4] {
        assert_word(w, 0, MASK40);
    }
}

#[test]
fn power_down_allows_plain_reads_writes_but_not_act() {
    // §6.8.2(c) L5998–6000 permits RD/WR without an active row.
    // Auto-precharge has no specified loopback meaning (SPEC scope).
    let mut config = cfg(Some("SecondHalf"));
    config.features.push("auto_precharge".into());
    config.auto_precharge = Some(AutoPrechargeConfig {
        ras_cycles: 20,
        rtp_cycles: 4,
        wr_cycles: 20,
    });
    let mut c = Core::new(config);
    c.dword(2, false);
    c.write(0, &zero_data(), None);
    assert_eq!(read_data(&c.read(0))[0].value, 0);
    let mut act = c.fork();
    act.reject(
        act.t + 40 * NS,
        Command::Activate {
            bank: bank(0),
            row: 1,
        },
        DecisionStatus::NeedsAction,
        "loopback",
    );
}

#[test]
fn power_down_loopback_rda_is_unsupported() {
    // §6.8.2(c) L5998–6000 lists RD/WR only. SPEC §2 explicitly
    // leaves RDA/WRA Unsupported, rather than a timing/action prerequisite.
    let mut config = cfg(Some("SecondHalf"));
    config.features.push("auto_precharge".into());
    config.auto_precharge = Some(AutoPrechargeConfig {
        ras_cycles: 20,
        rtp_cycles: 4,
        wr_cycles: 20,
    });
    let mut c = Core::new(config);
    c.dword(2, false);
    c.reject(
        c.t + 40 * NS,
        Command::ReadAuto {
            bank: bank(0),
            column: 0,
        },
        DecisionStatus::Unsupported,
        "loopback",
    );
}

#[test]
fn aword_entry_requires_low_power_and_excludes_dword() {
    // §6.8.2(a,b) L5980–5988. No Ready loophole into AWORD mode.
    let mut c = Core::fresh();
    c.load(0x0d);
    c.shift(&bits(4, 8));
    c.reject(
        c.t + 1,
        Command::TestPort {
            event: update(false),
        },
        DecisionStatus::NeedsAction,
        "AWORD MISR entry state",
    );
    let mut c = Core::fresh();
    c.dword(0, false);
    c.load(0x0d);
    c.shift(&bits(4, 8));
    c.reject(
        c.t + 1,
        Command::TestPort {
            event: update(false),
        },
        DecisionStatus::NeedsAction,
        "exclusive",
    );
}

#[test]
fn tcmisr_before_boundary_is_unknown_at_and_after_are_defined() {
    // §13.5.10 L14795–14797/Table134 tCMISR: configuration valid after delay.
    for delta in [-1i64, 0, 1] {
        let mut c = Core::fresh();
        c.aword(2);
        c.zeros(); // consume startup filter
        let u = c.program(0x0d, 6, 8);
        let at = (u + CMISR).checked_add_signed(delta).unwrap();
        c.send(
            at,
            Command::AwordLoopbackCycle {
                rise: vec![Logic::One; 19],
                fall: vec![Logic::Zero; 19],
            },
        );
        if delta < 0 {
            assert_eq!(c.s.loopback().aword.known, 0);
        } else {
            assert_word(c.s.loopback().aword, 0x2aaaaaaaaa, MASK38);
        }
    }
}

#[test]
fn tsmisr_capture_boundaries_for_both_registers() {
    // §§13.5.7/8 L14245/L14521 and Table134 note11: last data capture
    // to CaptureWR, not ShiftWR or the confirmation of a physical hold.
    for aword in [true, false] {
        let mut config = cfg(Some("SecondHalf"));
        // Long synthetic tSMISR lets the normal WRITE burst settle before
        // the three independently scheduled CaptureWR boundary probes.
        config.loopback.as_mut().unwrap().capture_delay.value = 20 * NS;
        let mut base = Core::new(config);
        if aword {
            base.aword(2);
            base.zeros();
            base.zeros();
        } else {
            base.dword(3, false);
            base.write(0, &zero_data(), None);
        }
        // AWORD is captured by this cycle event; DWORD last UI occurs at
        // WRITE+WL+(BL-1)*UI = WRITE+5.75 CK; helper ends at WRITE+10 CK.
        let last = if aword { base.t } else { base.t - 17 * NS / 4 };
        let recorded = if aword {
            base.s.loopback().aword_updated
        } else {
            base.s.loopback().dword_updated
        };
        assert_eq!(recorded, Some(SimTime(last)));
        base.load(if aword { 0x0a } else { 0x09 });
        for delta in [-1i64, 0, 1] {
            let mut c = base.fork();
            let at = (last + 20 * NS).checked_add_signed(delta).unwrap();
            if delta < 0 {
                c.reject(
                    at,
                    Command::TestPort {
                        event: rising(false, true, None),
                    },
                    DecisionStatus::NeedsAction,
                    "tSMISR",
                );
            } else {
                c.send(
                    at,
                    Command::TestPort {
                        event: rising(false, true, None),
                    },
                );
                let expected = if aword {
                    vec![Logic::Zero; 38]
                } else {
                    [0x8aaabeaaaa; 4]
                        .into_iter()
                        .chain([0xaaaaaaaaaa; 4])
                        .flat_map(|v| bits(v, 40))
                        .collect()
                };
                assert_eq!(c.shift(&vec![Logic::One; expected.len()]), expected);
            }
        }
    }
}

#[test]
fn wrapper_reset_disables_aword_both_resets_forget_misrs() {
    // §13.3.4 L12804–12814: WRST_n specifically clears AWORD enable.
    // RESET_n alone supplies no WRST_n event (SPEC §2); neither reset
    // supplies a known MISR seed (SPEC §2 conservative unknown state).
    for wrapper in [true, false] {
        let mut c = Core::fresh();
        c.aword(2);
        c.zeros();
        c.zeros();
        assert_word(c.s.loopback().aword, 0, MASK38);
        if wrapper {
            c.port(PortEvent::Reset);
        } else {
            c.send(
                c.t + 1,
                Command::Initialize {
                    action: InitAction::FunctionalReset { wrst_low: false },
                },
            );
        }
        assert_eq!(c.s.loopback().aword_config.enabled, !wrapper);
        assert_eq!(c.s.loopback().aword.known, 0);
        assert!(c.s.loopback().dword.iter().all(|w| w.known == 0));
    }
}

#[test]
fn memory_is_preserved_in_self_refresh_and_unknown_otherwise() {
    // Table133 note1 L16142: *operating* loopback may lose array content
    // unless in self refresh. SPEC conservatively invalidates outside SR.
    for sr in [false, true] {
        let mut c = Core::fresh();
        c.send(
            40 * NS,
            Command::Activate {
                bank: bank(0),
                row: 7,
            },
        );
        c.write_inputs(0, &[sample(0x12345678, 0, 0, 0); 8], None, false);
        c.send(c.t + 30 * NS, Command::Precharge { bank: bank(0) });
        c.wait(c.t + 20 * NS);
        let a = BurstAddress {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            row: 7,
            column: 3,
        };
        assert!(c.s.read_memory(a).iter().all(|b| b.known_mask == u32::MAX));
        c.dword(0, sr);
        c.read(0);
        for b in c.s.read_memory(a) {
            assert_eq!(b.known_mask, if sr { u32::MAX } else { 0 });
            if sr {
                assert_eq!(b.value, 0x12345678);
            }
        }
    }
}

#[test]
fn snapshot_keeps_pending_config_filter_and_sticky_state() {
    let mut a = Core::fresh();
    a.aword(3);
    let u = a.program(0x0d, 7, 8);
    let bytes = a.s.snapshot_bytes("synthetic-l4").unwrap();
    let mut b = Core {
        s: Simulator::from_snapshot_bytes(&bytes, "synthetic-l4").unwrap(),
        t: a.t,
    };
    a.s.drain_observations();
    b.s.drain_observations();
    for c in [&mut a, &mut b] {
        c.wait(u + CMISR);
        c.zeros();
        c.zeros();
        c.zeros();
    }
    assert_word(a.s.loopback().aword, 0x2aaaaaaa9b, MASK38);
    assert_eq!(a.s.loopback(), b.s.loopback());
    assert_eq!(a.s.drain_observations(), b.s.drain_observations());
}

// Physical WSP host: controls stable 2 ns before the sampling edge, 0.6 ns
// after; WRCK period20ns. Tables106/134, no wrapper encoder is invoked.
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn drive(e: &mut Events, at: u64, p: impl Into<String>, v: Logic) {
    let p = p.into();
    let ds = e.entry(at).or_default();
    ds.retain(|d| d.pin != p);
    ds.push(PinDrive {
        pin: p,
        driver: Driver::Controller,
        value: v,
    });
}
struct Wire {
    e: Events,
    r: u64,
}
impl Wire {
    fn cycle(&mut self, wir: bool, input: Option<Logic>, capture: bool, update: bool) -> u64 {
        let r = self.r;
        for (p, v) in [
            ("SelectWIR", bit(wir)),
            ("WSI", input.unwrap_or(Logic::Zero)),
            ("ShiftWR", bit(input.is_some())),
            ("CaptureWR", bit(capture)),
        ] {
            drive(&mut self.e, r - 2 * NS, p, v);
        }
        drive(&mut self.e, r, "WRCK", Logic::One);
        drive(&mut self.e, r + 600_000, "ShiftWR", Logic::Zero);
        drive(&mut self.e, r + 600_000, "CaptureWR", Logic::Zero);
        if update {
            drive(&mut self.e, r + 8 * NS, "UpdateWR", Logic::One);
            drive(&mut self.e, r + 10 * NS + 600_000, "UpdateWR", Logic::Zero);
        }
        drive(&mut self.e, r + 10 * NS, "WRCK", Logic::Zero);
        self.r += 20 * NS;
        r + 10 * NS
    }
    fn program(&mut self, op: u16, v: u64, n: usize) -> u64 {
        self.cycle(true, None, false, false);
        for b in bits(u64::from(op), 13) {
            self.cycle(true, Some(b), false, false);
        }
        self.cycle(true, None, false, true);
        self.cycle(false, None, false, false);
        for b in bits(v, n) {
            self.cycle(false, Some(b), false, false);
        }
        self.cycle(false, None, false, true)
    }
}
#[test]
fn physical_aword_r0_repair_routes_r4_to_the_same_misr_bit() {
    // §6.8.2(e) L6026: MISR follows logical signals after lane repair.
    // Table46 row chain: physicalR4 -> logicalR0, ... RA -> R9.
    // Table124 row nibble[23:20]=0 repairsR0; other nine nibblesF.
    // Table117: R0 rise bit31, hence 1555555555 xor0080000000
    // =15D5555555. Next zero CK: 0AEAAAAAAA xor2000000031=2AEAAAAA9B.
    const EXIT: u64 = 4_200_000 * NS;
    let mut results = vec![];
    for repaired in [false, true] {
        let mut c = cfg(None);
        c.startup = Startup::Reset;
        // Exercise the physical lane-repair path with the declared CA bus.
        // CAPAR remains disabled in MR0; the receiver still instantiates
        // ARFU/APAR. The no-CAPAR-profile case is isolated below.
        let power: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json"))
                .unwrap();
        c.ca_parity = power.ca_parity;
        c.features.push("ca_parity".into());
        let evidence = serde_json::json!({"kind":"Synthetic","document":"loopback regression","locator":"invented repair delays"});
        c.lane_repair=Some(serde_json::from_value(serde_json::json!({"soft_delay":{"value":40*NS,"unit":"Fs","evidence":evidence},"hard_delay":{"value":80*NS,"unit":"Fs","evidence":evidence}})).unwrap());
        let mut s = ActPinSession::with_data_strobes(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic aperture".into(),
        )
        .unwrap();
        let mut w = Wire {
            e: Events::new(),
            r: EXIT + 110 * NS,
        };
        for p in [
            "WRCK",
            "WRST_n",
            "SelectWIR",
            "CaptureWR",
            "ShiftWR",
            "UpdateWR",
            "WSI",
            "RESET_n",
            "CK_t",
        ] {
            drive(&mut w.e, 0, p, Logic::Zero);
        }
        drive(&mut w.e, 0, "CK_c", Logic::One);
        drive(&mut w.e, 0, "ARFU", Logic::Zero);
        drive(&mut w.e, 0, "APAR", Logic::Zero);
        drive(&mut w.e, 200_000 * NS, "RESET_n", Logic::One);
        drive(&mut w.e, EXIT + 100 * NS, "WRST_n", Logic::One);
        for _ in 0..3 {
            w.cycle(false, None, false, false);
        }
        let u = w.program(0x12, if repaired { 0xffff0fffff } else { 0xffffffffff }, 40);
        // Finish the existing hand-authored power-up CA waveform before
        // exercising loopback in precharge power-down (§6.8.2 b). Its
        // mission clocks/MRS are shifted 10us to fit the physical repair.
        // Only its initialization prefix is used; no memory traffic or
        // expected result is borrowed from another test/model.
        const SHIFT: u64 = 10_000 * NS;
        for line in include_str!("../../../scenarios/pin-powerup-rw.jsonl")
            .lines()
            .skip(1)
        {
            let v: serde_json::Value = serde_json::from_str(line).unwrap();
            let old = v["at"].as_u64().unwrap();
            if old <= 200_000 * NS || old > EXIT + 260 * NS {
                continue;
            }
            let at = if old >= EXIT - 11 * NS {
                old + SHIFT
            } else {
                old
            };
            let ds: Vec<PinDrive> = serde_json::from_value(v["drives"].clone()).unwrap();
            for d in ds {
                let physical = if repaired && at > u {
                    match d.pin.as_str() {
                        "R0" => "R4",
                        "R4" => "R5",
                        "R5" => "R6",
                        "R6" => "R7",
                        "R7" => "R8",
                        "R8" => "R9",
                        "R9" => "RA",
                        p => p,
                    }
                } else {
                    d.pin.as_str()
                };
                drive(&mut w.e, at, physical, d.value);
            }
        }
        // New physical row mapping: establish valid PDE only after tSLREP.
        for p in ["R4", "R5", "R6", "R7", "R8", "R9", "RA"] {
            drive(&mut w.e, u + 40 * NS, p, Logic::Zero);
        }
        if repaired {
            drive(&mut w.e, u + 40 * NS, "R0", Logic::X);
        }
        let pde = EXIT + SHIFT + 261 * NS;
        for half in 0..24u64 {
            let at = pde + half * NS / 2;
            for i in 0..10 {
                let logical = format!("R{i}");
                let p = if repaired {
                    match i {
                        0 => "R4",
                        4 => "R5",
                        5 => "R6",
                        6 => "R7",
                        7 => "R8",
                        8 => "R9",
                        9 => "RA",
                        _ => &logical,
                    }
                } else {
                    &logical
                };
                drive(&mut w.e, at - 20_000, p, bit(i != 0 && i != 2));
            }
            for i in 0..8 {
                drive(&mut w.e, at - 20_000, format!("C{i}"), Logic::One);
            }
            drive(&mut w.e, at, "CK_t", bit(half % 2 == 0));
            drive(&mut w.e, at, "CK_c", bit(half % 2 != 0));
        }
        // Fill the one falling CK between the initialization prefix and PDE.
        drive(&mut w.e, pde - NS / 2, "CK_t", Logic::Zero);
        drive(&mut w.e, pde - NS / 2, "CK_c", Logic::One);
        w.r = pde + 100 * NS;
        w.program(0x0d, 4, 8);
        let valid = w.program(0x0d, 7, 8) + CMISR;
        let start = (valid + 20 * NS).div_ceil(NS) * NS;
        for i in 0..10 {
            drive(&mut w.e, start - 3 * NS, format!("R{i}"), Logic::Zero);
        }
        drive(&mut w.e, start - 3 * NS, "RA", Logic::Zero);
        drive(&mut w.e, start - 3 * NS, "ARFU", Logic::Zero);
        for i in 0..8 {
            drive(&mut w.e, start - 3 * NS, format!("C{i}"), Logic::Zero);
        }
        if repaired {
            drive(&mut w.e, start - 3 * NS, "R0", Logic::X);
        }
        for cycle in 0..3u64 {
            let r = start + cycle * NS;
            let p = if repaired { "R4" } else { "R0" };
            drive(&mut w.e, r - 20_000, p, bit(cycle == 1));
            drive(&mut w.e, r, "CK_t", Logic::One);
            drive(&mut w.e, r, "CK_c", Logic::Zero);
            drive(&mut w.e, r + NS / 2 - 20_000, p, Logic::Zero);
            drive(&mut w.e, r + NS / 2, "CK_t", Logic::Zero);
            drive(&mut w.e, r + NS / 2, "CK_c", Logic::One);
        }
        let mut obs = vec![];
        for (at, ds) in w.e {
            while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
                s.advance(t, &[]).unwrap_or_else(|e| {
                    panic!("physical repaired={repaired} completion {}: {e}", t.0)
                });
                obs.extend(s.drain_observations());
            }
            s.advance_with_power(SimTime(at), &ds, &[], &[], at == 0)
                .unwrap_or_else(|e| panic!("physical repaired={repaired} drive {at}: {e}"));
            obs.extend(s.drain_observations());
        }
        s.advance(SimTime(start + 3 * NS), &[]).unwrap();
        obs.extend(s.drain_observations());
        let states: Vec<hbm3_model::loopback::Word> = obs
            .iter()
            .filter(|o| o.kind == "AwordLoopbackCycle")
            .map(|o| serde_json::from_str(&o.detail).unwrap())
            .collect();
        assert_eq!(states.len(), 3);
        for (&state, value) in states
            .iter()
            .zip([0x2aaaaaaaaa, 0x15d5555555, 0x2aeaaaaa9b])
        {
            assert_word(state, value, MASK38);
        }
        results.push(states);
    }
    assert_eq!(results[0], results[1]);
}

#[test]
fn table116_raw_ui_lanes_land_in_literal_wdr_positions() {
    // Table116 L14253–14505. Four distinct UI select DQ0/Q0 (bit7),
    // DQ7/Q1 (34), DQ16/Q2 (byte2 bit5), DQ31/Q3 (byte3 bit32).
    // ECC/SEV heads occupy 3..0, DBI occupies39..36 in EACH byte.
    // Raw DBI=1 does not invert DQ (§6.8.2 f L6030–6044).
    let group = [
        sample(1, 2, 8, 0),
        sample(0x80, 0, 4, 1),
        sample(0x10000, 1, 2, 0),
        sample(0x80000000, 0, 1, 2),
    ];
    let data = std::array::from_fn(|i| group[i % 4]);
    let mut c = Core::fresh();
    c.dword(2, false);
    c.write(0, &data, None);
    let expected = [0x1400000082, 0x2000000008, 0x4000000024, 0x8100000001];
    for (&w, v) in c.s.loopback().dword[..4].iter().zip(expected) {
        assert_word(w, v, MASK40);
    }
    assert_eq!(read_data(&c.read(0)), data.map(|d| d.0));
    c.load(0x09);
    let out = c.capture(320, Logic::Zero);
    assert_eq!(
        &out[..160],
        expected
            .into_iter()
            .flat_map(|v| bits(v, 40))
            .collect::<Vec<_>>()
    );
}

#[test]
fn declaring_loopback_without_capar_preserves_ordinary_cnop() {
    // Table133 first group L16120–16130: accessing MISR registers has
    // no interaction with mission mode; mere feature declaration must not
    // change the normal eight C[7:0] lanes (Table31). Table117's ARFU is
    // an additional AWORD loopback input, not a ninth column-command bit.
    for capar_profile in [true, false] {
        let mut config = cfg(None);
        if capar_profile {
            let power: Config =
                serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json"))
                    .unwrap();
            config.ca_parity = power.ca_parity;
            config.features.push("ca_parity".into());
        }
        let mut s = ActPinSession::with_columns(
            config.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic ordinary CA".into(),
        )
        .unwrap();
        let mut e = Events::new();
        drive(&mut e, 0, "WRST_n", Logic::Zero);
        drive(&mut e, 0, "WRCK", Logic::Zero);
        drive(&mut e, 0, "CK_t", Logic::Zero);
        drive(&mut e, 0, "CK_c", Logic::One);
        drive(&mut e, 0, "ARFU", Logic::Zero);
        if capar_profile {
            drive(&mut e, 0, "APAR", Logic::Zero);
        }

        for i in 0..10 {
            drive(&mut e, 0, format!("R{i}"), Logic::One);
        }
        for i in 0..8 {
            drive(&mut e, 0, format!("C{i}"), Logic::One);
        }
        drive(&mut e, NS, "CK_t", Logic::One);
        drive(&mut e, NS, "CK_c", Logic::Zero);
        drive(&mut e, NS + NS / 2, "CK_t", Logic::Zero);
        drive(&mut e, NS + NS / 2, "CK_c", Logic::One);
        for (at, ds) in e {
            while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
                s.advance(t, &[]).unwrap();
            }
            s.advance(SimTime(at), &ds).unwrap();
        }
        s.advance(SimTime(NS + NS / 2 + 10_000), &[]).unwrap();
        assert!(s.drain_observations().iter().any(|o| {
            o.command
                .as_ref()
                .is_some_and(|r| matches!(r.command, Command::ColumnNop))
        }));
    }
}

fn wrapper_config() -> Config {
    let mut c = cfg(Some("SecondHalf"));
    c.mode_register_port = Some(
        serde_json::from_value(serde_json::json!({
            "update_delay":{"value":7*NS,"unit":"Fs","evidence":{
                "kind":"Synthetic","document":"loopback regression","locator":"invented tUPDMRS"}}
        }))
        .unwrap(),
    );
    c
}
fn prepare_modes(c: &mut Core, mr0: u8, mr7: u8) {
    // Table122 L15118–15225: MRn occupies bits8n+7:8n, LSB first.
    // Tables12–16: synthetic WL4, RL6, WR10, RAS20, RTP4; Table17
    // driver settings12h. Remaining unsupported vendor/RFU bits are zero.
    // This is a literal host image, not an image obtained from the model.
    let image = [
        mr0, 4, 6, 10, 20, 4, 0x12, mr7, 0, 0, 0, 0, 0, 0, 0x40, 0x40,
    ];
    c.load(0x10);
    c.shift(
        &image
            .into_iter()
            .flat_map(|v| bits(u64::from(v), 8))
            .collect::<Vec<_>>(),
    );
}

#[test]
fn wrapper_mr7_update_obeys_aword_dword_exclusion_atomically() {
    // §6.8.2(a) L5980–5982 forbids simultaneous AWORD/DWORD modes;
    // §13.5.13 L15105–15111 makes the WDR update simultaneous for all MRs.
    let mut c = Core::new(wrapper_config());
    c.aword(3);
    let mut allowed = c.fork();
    prepare_modes(&mut c, 3, 1);
    let before = c.s.inspect();
    c.reject(
        c.t + 1,
        Command::TestPort {
            event: update(false),
        },
        DecisionStatus::NeedsAction,
        "exclusive",
    );
    assert_eq!(c.s.inspect().test_port, before.test_port);
    assert_eq!(c.s.inspect().banks, before.banks);
    // Same literal image is accepted once AWORD has been disabled via WSP.
    allowed.program(0x0d, 0, 8);
    allowed.wait(allowed.t + CMISR);
    prepare_modes(&mut allowed, 3, 1);
    allowed.port(update(false));
    allowed.wait(allowed.t + 7 * NS);
    assert_eq!(allowed.s.mode_register(7).unwrap(), Some(1));
    for &w in &allowed.s.loopback().dword {
        assert_word(w, 0xaaaaaaaaaa, MASK40);
    }
}

#[test]
fn aword_disables_normalized_decode_until_wrapper_disable() {
    // §6.8.2(d) L6022–6024 disables command decode, including commands
    // that would otherwise exit low power. §6.8.2(b) step5 L5988 orders
    // AWORD disable BEFORE PDX/SRX. Test both low-power entry states.
    for sr in [false, true] {
        let mut c = Core::fresh();
        c.send(
            20 * NS,
            if sr {
                Command::SelfRefreshEnter
            } else {
                Command::PowerDownEnter
            },
        );
        c.wait(50 * NS);
        c.program(0x0d, 4, 8);
        c.wait(c.t + CMISR);
        let exit = if sr {
            Command::SelfRefreshExit
        } else {
            Command::PowerDownExit
        };
        for cmd in [
            exit.clone(),
            Command::Activate {
                bank: bank(0),
                row: 7,
            },
            Command::RowNop,
            Command::ColumnNop,
            Command::ModeRegisterSet {
                address: 7,
                value: 0,
            },
        ] {
            let mut rejected = c.fork();
            let before = rejected.s.inspect();
            rejected.reject(
                rejected.t.div_ceil(NS) * NS + 40 * NS,
                cmd,
                DecisionStatus::NeedsAction,
                "command decode disabled",
            );
            assert_eq!(rejected.s.inspect().banks, before.banks);
            assert_eq!(rejected.s.inspect().self_refresh, before.self_refresh);
            assert_eq!(rejected.s.inspect().power_down, before.power_down);
        }
        c.program(0x0d, 0, 8);
        c.wait(c.t + CMISR);
        let at = c.t.div_ceil(NS) * NS + 40 * NS;
        c.send(at, exit);
        c.send(
            at + 100 * NS,
            Command::Activate {
                bank: bank(0),
                row: 7,
            },
        );
    }
}

#[test]
fn lfsr_progress_and_tsmisr_are_tied_to_completed_four_ui_groups() {
    // §6.8.6 L6208 and §13.5.7 L14239: current LFSR state supplies Q0–Q3.
    // Figure68 hand calculation: AAAAAAAAAA ->5555555555 ->8AAABEAAAA.
    // §13.5.7 L14243/Table134 note11 + SPEC: tSMISR starts when each
    // four-UI output group completes, not when UI0 schedules the burst.
    const DELAY: u64 = NS / 8;
    let mut config = cfg(Some("SecondHalf"));
    config.loopback.as_mut().unwrap().capture_delay.value = DELAY;
    let mut c = Core::new(config);
    c.dword(1, false);
    c.load(0x09);
    let read = (c.t + 40 * NS).div_ceil(NS) * NS;
    c.send(
        read,
        Command::Read {
            bank: bank(0),
            column: 0,
        },
    );
    let ui0 = read + 6 * NS;
    let ui3 = ui0 + 3 * NS / 4;
    let ui7 = ui0 + 7 * NS / 4;
    for at in [ui0 + 1, ui3 - 1] {
        let mut probe = c.fork();
        probe.wait(at - 1);
        assert_eq!(probe.s.loopback().dword_updated, None);
        // Capture only, then let output finish; the WDR shift snapshot must
        // still contain the PRE-advance state when it is eventually read.
        probe.send(
            at,
            Command::TestPort {
                event: rising(false, true, None),
            },
        );
        probe.wait(read + 10 * NS);
        assert_eq!(
            probe.shift(&[Logic::One; 320]),
            [0xaaaaaaaaaa; 8]
                .into_iter()
                .flat_map(|v| bits(v, 40))
                .collect::<Vec<_>>()
        );
    }
    for (last, expected) in [(ui3, 0x5555555555), (ui7, 0x8aaabeaaaa)] {
        c.wait(last);
        assert_eq!(c.s.loopback().dword_updated, Some(SimTime(last)));
        for &w in &c.s.loopback().dword[..4] {
            assert_word(w, expected, MASK40);
        }
        for delta in [-1i64, 0, 1] {
            let mut probe = c.fork();
            let at = (last + DELAY).checked_add_signed(delta).unwrap();
            if delta < 0 {
                probe.reject(
                    at,
                    Command::TestPort {
                        event: rising(false, true, None),
                    },
                    DecisionStatus::NeedsAction,
                    "tSMISR",
                );
            } else {
                probe.send(
                    at,
                    Command::TestPort {
                        event: rising(false, true, None),
                    },
                );
                let expected_bits: Vec<_> = [expected; 4]
                    .into_iter()
                    .chain([0xaaaaaaaaaa; 4])
                    .flat_map(|v| bits(v, 40))
                    .collect();
                assert_eq!(probe.shift(&[Logic::Zero; 320]), expected_bits);
            }
        }
    }
}

fn check_missing_write_modes(cases: &[(u8, bool)]) {
    // Table19 L1464–1494 ignores writes in Preset/LFSR or whenever OP1=1.
    // Register/MISR/Compare need their UI evidence; a missing beat must not
    // invent data. §6.8.7 L6238 makes an already-set sticky bit persistent.
    for &(mode, mux) in cases {
        let mut config = cfg(Some("SecondHalf"));
        config.transfer_failure_policy = TransferFailurePolicy::InvalidateBeatAndContinue;
        let mut c = Core::new(config);
        c.dword(4, false);
        // Matching two hand-calculated groups except DQ0/UI0: only sticky1.
        let mut data = std::array::from_fn(|i| {
            let high = if i < 4 { i % 2 == 0 } else { i % 2 == 1 };
            sample(
                if high { u32::MAX } else { 0 },
                if high { 3 } else { 0 },
                if high { 15 } else { 0 },
                if high { 3 } else { 0 },
            )
        });
        data[0].0.value ^= 1;
        c.write(0, &data, None);
        assert_word(c.s.loopback().dword_sticky[0], 2, 0x3ff);
        c.mrs(7, 1 | (mode << 3) | if mux { 2 } else { 0 });
        // Re-seed via 09h without clearing sticky. Omit an interior UI of
        // either group; the burst-final missing-UI case is isolated below.
        c.load(0x09);
        c.shift(&[Logic::Zero; 320]);
        c.port(update(false));
        for omitted in [2, 6] {
            let mut probe = c.fork();
            probe.write(0, &zero_data(), Some(omitted));
            assert!(!probe.s.diagnostics().is_empty());
            let sticky = probe.s.loopback().dword_sticky[0];
            if mode == 0 {
                // Preset intentionally clears it.
                assert_word(sticky, 0, 0x3ff);
            } else {
                assert_eq!(sticky.value & sticky.known & 2, 2, "mode={mode}, mux={mux}");
            }
            // Table19 note2: Register's complete second half replaces
            // the first half even if a first-half UI was missing. MISR and
            // Compare still depend on that lost first group's history.
            if mux || mode < 2 || (mode == 2 && omitted == 2) {
                for &w in &probe.s.loopback().dword {
                    assert_word(w, 0, MASK40);
                }
            } else {
                for &w in &probe.s.loopback().dword[..4] {
                    assert_ne!(w.known, MASK40, "mode={mode}, mux={mux}, omitted={omitted}");
                }
                for &w in &probe.s.loopback().dword[4..] {
                    assert_word(w, 0, MASK40);
                }
            }
        }
    }
}

#[test]
fn missing_write_respects_ignored_modes_and_preserves_set_sticky_bits() {
    check_missing_write_modes(&[
        (0, false),
        (1, false),
        (2, false),
        (3, false),
        (0, true),
        (1, true),
        (2, true),
        (3, true),
        (4, true),
    ]);
}

#[test]
fn missing_compare_write_invalidates_misr_but_preserves_set_sticky() {
    check_missing_write_modes(&[(4, false)]);
}

fn initializing_loopback_host() -> Core {
    let mut base = Core::new(wrapper_config());
    base.send(
        1,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: true },
        },
    );
    base.send(
        10 * NS,
        Command::Initialize {
            action: InitAction::ClockStatic,
        },
    );
    base.send(
        2_000 * NS,
        Command::Initialize {
            action: InitAction::ReleaseReset,
        },
    );
    base.wait(4_002_000 * NS);
    base.port(PortEvent::ReleaseReset);
    base
}

#[test]
fn initialization_aword_is_explicitly_unsupported_after_tinit3() {
    // §6.8.2(a–c) L5980/L5986/L5988/L6002 admits initialization training,
    // but conflicts on tINIT3 vs tINIT4. SPEC §2 currently excludes BOTH
    // initialization loopback paths: Unsupported is a project scope limit,
    // not a claim that JEDEC prohibits these operations.
    let base = initializing_loopback_host();
    let mut aw = base.fork();
    aw.load(0x0d);
    aw.shift(&bits(4, 8));
    aw.reject(
        aw.t + 1,
        Command::TestPort {
            event: update(false),
        },
        DecisionStatus::Unsupported,
        "AWORD MISR during initialization",
    );
}

#[test]
fn initialization_dword_is_explicitly_unsupported_after_tinit3() {
    // §6.8.2(c) L6002–6012 describes this training sequence; SPEC §2
    // excludes its data path. This is a support limit, not a JEDEC ban.
    let mut base = initializing_loopback_host();
    // L6004: start CK with PDE/CNOP before the wrapper DWORD setup.
    base.send(
        base.t + NS,
        Command::Initialize {
            action: InitAction::DrivePdeCnop,
        },
    );
    base.send(
        base.t + 2 * NS,
        Command::Initialize {
            action: InitAction::StartClock,
        },
    );
    base.wait(base.t + 12 * NS);
    // L6002 uses the wrapper, not CA MRS, to set MR7 before tINIT5.
    // Register programming is distinct from the unsupported READ/WRITE path.
    prepare_modes(&mut base, 3, 1);
    base.port(update(false));
    base.wait(base.t + 7 * NS);
    for cmd in [
        Command::Read {
            bank: bank(0),
            column: 0,
        },
        Command::Write {
            bank: bank(0),
            column: 0,
        },
    ] {
        let mut dw = base.fork();
        dw.reject(
            dw.t.div_ceil(NS) * NS + 20 * NS,
            cmd,
            DecisionStatus::Unsupported,
            "DWORD loopback during initialization",
        );
    }
}

fn parity_wrapper_config() -> Config {
    let mut config = wrapper_config();
    let power: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    config.ca_parity = power.ca_parity;
    config.features.push("ca_parity".into());
    config
}

#[test]
fn aword_with_ca_parity_enabled_first_is_accepted() {
    // §6.8.2(h) REF:6054: the parity evaluation stays active in the AWORD
    // MISR modes when MR0 enables it (formerly an Unsupported support
    // limit; the pin-level check is in tests/pin_loopback.rs).
    let mut base = Core::new(parity_wrapper_config());
    base.mrs(0, 0x43);
    base.send(base.t + 20 * NS, Command::PowerDownEnter);
    base.wait(base.t + 30 * NS);
    base.program(0x0d, 4, 8);
    base.wait(base.t + CMISR);
    assert!(base.s.loopback().aword_config.enabled);
    assert_eq!(base.s.mode_register(0).unwrap(), Some(0x43));
}

#[test]
fn wrapper_may_enable_capar_while_aword_is_enabled() {
    // Reverse order: enable AWORD with CAPAR=0, then CAPAR=1 by WSP
    // (ordinary MRS cannot be decoded while AWORD is enabled).
    let mut base = Core::new(parity_wrapper_config());
    base.mrs(0, 3);
    base.send(base.t + 20 * NS, Command::PowerDownEnter);
    base.wait(base.t + 30 * NS);
    prepare_modes(&mut base, 3, 0);
    base.port(update(false));
    base.wait(base.t + 7 * NS);
    base.program(0x0d, 4, 8);
    base.wait(base.t + CMISR);
    prepare_modes(&mut base, 0x43, 0);
    base.port(update(false));
    base.wait(base.t + 20 * NS);
    assert!(base.s.loopback().aword_config.enabled);
    assert_eq!(base.s.mode_register(0).unwrap(), Some(0x43));
}

#[test]
fn missing_final_write_ui_cannot_leave_register_misr_fully_known() {
    // Table19 note2 L1494: WDR contains the LAST four UI; §6.8.2(o)
    // L6090 includes every valid UI. Without UI7, the previous complete
    // group is not evidence for the missing second-half data. SPEC §2
    // uses unknown MISR data under the synthetic continue-on-failure policy.
    let mut config = cfg(Some("SecondHalf"));
    config.transfer_failure_policy = TransferFailurePolicy::InvalidateBeatAndContinue;
    let mut c = Core::new(config);
    c.dword(2, false);
    c.write(0, &zero_data(), Some(7));
    assert!(!c.s.diagnostics().is_empty());
    for &w in &c.s.loopback().dword[..4] {
        assert_ne!(w.known, MASK40);
    }
}

/// Table 93 note 17: tCCDR does not apply to DWORD MISR operations when DWORD
/// loopback is enabled in MR7. Loopback READs to different SIDs are spaced by
/// tCCDS only; the same pair as array READs still needs tCCDR.
#[test]
fn tccdr_applies_to_array_reads_but_not_to_dword_loopback_reads() {
    let mut config = cfg(Some("SecondHalf"));
    config.density_code = "0010".into(); // Table 4: 8-High, SID bit.
    let mut ccdr = config.timings[&hbm3_model::config::Timing::CcdShort].clone();
    ccdr.value = 4; // tCCDS (2 nCK) + 2 nCK, within note 17's range.
    config
        .timings
        .insert(hbm3_model::config::Timing::CcdReadSid, ccdr);
    let sid = |sid: u8| BankKey {
        pc: 0,
        sid,
        bank: 0,
    };
    let read = |sid_: u8| Command::Read {
        bank: sid(sid_),
        column: 27,
    };
    let violated = |s: &Simulator, at: u64, cmd: Command| {
        s.evaluate(
            SimTime(at),
            &CommandInput {
                id: "probe".into(),
                command: cmd,
            },
        )
        .unwrap()
        .decision
        .timing
        .violations
        .iter()
        .any(|v| v.rule == "CcdReadSid")
    };
    // DWORD loopback (LFSR, read direction) in power-down: no ACT needed.
    let mut c = Core::new(config.clone());
    c.dword(1, false);
    let first = (c.t + 40 * NS).div_ceil(NS) * NS;
    c.send(first, read(0));
    c.wait(first + NS);
    assert!(!violated(&c.s, first + 2 * NS, read(1)));
    c.send(first + 2 * NS, read(1));
    c.wait(first + 20 * NS);
    let beats =
        c.s.drain_observations()
            .into_iter()
            .filter(|o| o.kind == "LoopbackReadBeat")
            .count();
    assert_eq!(beats, 16, "both loopback READs execute at tCCDS");
    // Array READs to two SIDs: tCCDS is too early, tCCDR is enough.
    let mut s = Simulator::new(config.validate().unwrap());
    for (n, at) in [(0u8, 2 * NS), (1, 4 * NS)] {
        s.enqueue_batch(batch(
            at,
            Command::Activate {
                bank: sid(n),
                row: 1,
            },
        ))
        .unwrap();
    }
    let first = 30 * NS;
    s.enqueue_batch(batch(first, read(0))).unwrap();
    // The READ decodes on its second edge.
    s.run_until(SimTime(first + NS)).unwrap();
    assert!(violated(&s, first + 2 * NS, read(1)));
    assert!(violated(&s, first + 3 * NS, read(1)));
    assert!(!violated(&s, first + 4 * NS, read(1)));
}

/// Section 6.8.2 h (REF:6054): in DWORD Register, MISR and LFSR Compare
/// modes the WRITE parity logic stays active over the received lanes; in
/// Preset and LFSR modes the write data is ignored (Table 19) and the
/// result is not defined (X). WPAR on, PL 0, WDBI off, MD off: the parity
/// covers DQ only (Table 43), ECC enters the MISR alone.
#[test]
fn loopback_write_parity_is_evaluated_only_in_modes_that_use_the_data() {
    use hbm3_model::data_parity::WriteParityInput;
    let expected_of = |mode: u8, flip: bool| -> Vec<String> {
        let mut c = cfg(Some("SecondHalf"));
        let parity: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json"))
                .unwrap();
        c.features.push("data_parity".into());
        c.data_parity = parity.data_parity.clone();
        c.data_parity.as_mut().unwrap().latency.value = 0;
        let mut core = Core::new(c);
        core.mrs(0, 0x21); // WPAR, RDBI; WDBI off.
        core.mrs(7, 1);
        core.mrs(7, 1 | (mode << 3));
        let at = (core.t + 20 * NS).div_ceil(NS) * NS;
        core.send(at, Command::PowerDownEnter);
        core.wait(at + 30 * NS);
        core.s.drain_observations();
        let at = (core.t + 40 * NS).div_ceil(NS) * NS;
        core.send(
            at,
            Command::Write {
                bank: bank(0),
                column: 3,
            },
        );
        for i in 0..8u8 {
            let value = 0x0101_0101u32 * u32::from(i + 1);
            let t = at + 4 * NS + u64::from(i) * NS / 4;
            let mut b = batch(t, Command::RowNop);
            b.commands.clear();
            b.writes.push(WriteInput {
                transfer: format!("l4-{at}"),
                index: i,
                // ECC carries one set bit: with MD off it enters the MISR
                // but not the parity (Table 43).
                beat: Beat {
                    value,
                    known_mask: u32::MAX,
                    metadata: Some(Metadata {
                        value: 1,
                        known_mask: 3,
                    }),
                },
                raw: Some(RawLanes::default()),
            });
            let odd = value.count_ones() % 2 == 1;
            b.parities.push(WriteParityInput {
                transfer: format!("l4-{at}"),
                index: i,
                value: bit(odd ^ (flip && i == 0)),
                dbi: None,
            });
            core.s.enqueue_batch(b).unwrap();
        }
        core.wait(at + 20 * NS);
        core.s
            .drain_observations()
            .into_iter()
            .filter(|o| o.kind == "WriteParityChecked")
            .map(|o| {
                let v: serde_json::Value = serde_json::from_str(&o.detail).unwrap();
                format!(
                    "{}/{}",
                    v[1].as_str().unwrap_or("?"),
                    v[2].as_str().unwrap_or("?")
                )
            })
            .collect()
    };
    // MISR mode (3): expected parity known and equal to the sent value.
    let misr = expected_of(3, false);
    assert_eq!(misr.len(), 8);
    assert!(
        misr.iter().all(|e| e == "One/One" || e == "Zero/Zero"),
        "{misr:?}"
    );
    // A flipped parity bit is a known mismatch.
    let flipped = expected_of(3, true);
    let parts: Vec<&str> = flipped[0].split('/').collect();
    assert_ne!(parts[0], parts[1]);
    assert!(!parts[0].contains('X'));
    // LFSR mode (1): write data ignored, the result is not defined.
    let lfsr = expected_of(1, false);
    assert!(lfsr.iter().all(|e| e.starts_with("X/")), "{lfsr:?}");
}
