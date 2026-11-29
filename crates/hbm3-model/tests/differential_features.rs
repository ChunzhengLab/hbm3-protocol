//! Feature differential, extending the independent approach in differential.rs.
//! Sources: JESD238B.01 Tables 30/31 (CA), §6.2/Table 29 (DBI),
//! §6.4.2/Table 43/Figures 61–65 (DPAR/DERR), §6.9.2/Table 21
//! (metadata and externally supplied ECC results), Tables 59/60 (SEV).
//! docs/standards-and-limits.md feature contracts, §4.6, §8, §10, §13.1: agreement alone is
//! insufficient, so input commands/data and physical outputs have independent
//! expectations. No Catalog encoder, DBI/parity helper, plan compiler or
//! evaluate/checker is used as an oracle. Synthetic nominal CK/setup/hold and
//! tPARDQ only; no vendor ECC algorithm or complete PHY compliance is claimed.
//! Table 43 note 1's MR0 OP3 conflicts with its heading, §6.4.2 and Table 21;
//! follow MR9 OP0 as explicitly resolved in docs/standards-and-limits.md, without changing ref/.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    contracts::{Dependency, Fact, FactKey, Status},
    data_parity::{DerrOutput, WriteParityInput},
    data_trust::{DataEvidence, UnknownBits, UnknownCause},
    device::{
        BankKey, BankState, Command, CommandInput, InputBatch, Observation, Simulator, WriteInput,
    },
    ecc::{DataOrigin, EccEvidence, ReadOutcome, Severity},
    memory::{Beat, BurstAddress, Metadata},
    pins::{Driver, Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    response::{Cause, DeviceConsequence, Diagnostic, DiagnosticKind, HostAction},
    types::{SimDuration, SimTime},
};
use std::collections::{BTreeMap, BTreeSet};

const CK: u64 = 1_000_000;
const UI: u64 = CK / 4;
const LEAD: u64 = 20_000;
const HOLD: u64 = 10_000;
const END: u64 = 400 * CK;
fn horizon(trace: &[Step]) -> u64 {
    trace.iter().map(|s| s.at).max().unwrap() + 30 * CK
}
const WL: u64 = 4;
const RL: u64 = 6;
const PARDQ: u64 = 2 * CK;

#[derive(Clone, Debug)]
struct Step {
    at: u64,
    command: Command,
    data: Option<[Beat; 8]>,
    ecc: Option<ReadOutcome>,
}
fn step(ck: u64, command: Command) -> Step {
    Step {
        at: ck * CK,
        command,
        data: None,
        ecc: None,
    }
}
fn bit(high: bool) -> Logic {
    if high { Logic::One } else { Logic::Zero }
}
/// Deterministic xorshift for fixed-seed traces and V levels.
#[derive(Clone)]
struct Rng(u64);
impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }
    fn next(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 % n
    }
    fn bit(&mut self) -> bool {
        self.next(2) == 1
    }
}

/// A level from the truth table: fixed, or V (any valid level).
#[derive(Clone, Copy)]
enum L {
    H,
    Lo,
    V,
    B(bool),
}
fn b(v: u32, i: u32) -> L {
    L::B(v >> i & 1 != 0)
}

/// Table 30, density 0000: 16 banks, RA[12:0], no SID.
fn row_edges(command: &Command) -> Vec<[L; 10]> {
    use L::*;
    let pc = |p: u8| B(p != 0);
    match *command {
        Command::Activate { bank, row } => {
            let (ba, ra) = (u32::from(bank.bank), row);
            vec![
                [
                    Lo,
                    H,
                    H,
                    pc(bank.pc),
                    V,
                    V,
                    b(ba, 0),
                    b(ba, 1),
                    b(ba, 2),
                    b(ba, 3),
                ],
                [
                    H,
                    H,
                    b(ra, 8),
                    b(ra, 9),
                    b(ra, 10),
                    b(ra, 11),
                    b(ra, 12),
                    V,
                    V,
                    V,
                ],
                [
                    H,
                    H,
                    b(ra, 0),
                    b(ra, 1),
                    b(ra, 2),
                    b(ra, 3),
                    b(ra, 4),
                    b(ra, 5),
                    b(ra, 6),
                    b(ra, 7),
                ],
            ]
        }
        _ => vec![],
    }
}
/// Table 31 column-bus levels (rising at `at`, falling at `at + CK/2`).
fn column_edges(command: &Command) -> Vec<[L; 8]> {
    use L::*;
    if let Command::ModeRegisterSet { address, value } = *command {
        let (ma, op) = (u32::from(address), u32::from(value));
        return vec![
            [Lo, Lo, Lo, b(ma, 4), b(op, 5), b(op, 6), b(op, 7), b(ma, 0)],
            [
                b(ma, 1),
                b(ma, 2),
                b(ma, 3),
                b(op, 0),
                b(op, 1),
                b(op, 2),
                b(op, 3),
                b(op, 4),
            ],
        ];
    }
    let (bank, column, read, ap) = match *command {
        Command::Read { bank, column } => (bank, column, true, false),
        Command::ReadAuto { bank, column } => (bank, column, true, true),
        Command::Write { bank, column } => (bank, column, false, false),
        Command::WriteAuto { bank, column } => (bank, column, false, true),
        _ => return vec![],
    };
    let (ba, ca) = (u32::from(bank.bank), u32::from(column));
    vec![
        [H, Lo, B(read), B(ap), B(bank.pc != 0), V, V, b(ba, 0)],
        [
            b(ba, 1),
            b(ba, 2),
            b(ba, 3),
            b(ca, 0),
            b(ca, 1),
            b(ca, 2),
            b(ca, 3),
            b(ca, 4),
        ],
    ]
}
/// RNOP (R0-R3 HIGH) and CNOP (C0-C2 HIGH on the rising edge; any valid
/// level on the falling edge), Tables 30/31.
fn rnop() -> [L; 10] {
    use L::*;
    [H, H, H, H, V, V, V, V, V, V]
}
fn cnop(rising: bool) -> [L; 8] {
    use L::*;
    if rising {
        [H, H, H, V, V, V, V, V]
    } else {
        [V; 8]
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Mode {
    wdbi: bool,
    rdbi: bool,
    md: bool,
    wpar: bool,
    rpar: bool,
    pl: u64,
    corrupt: bool,
    ecc: bool,
    sevr: bool,
    capar: bool,
}
impl Mode {
    fn mr0(self) -> u8 {
        // Table 11: preserve TCSR (OP2); independent RDBI/WDBI/RPAR/WPAR.
        4 | u8::from(self.rdbi)
            | (u8::from(self.wdbi) << 1)
            | (u8::from(self.rpar) << 4)
            | (u8::from(self.wpar) << 5)
            | (u8::from(self.capar) << 6)
    }
    fn mr9(self) -> u8 {
        u8::from(self.md) | (u8::from(self.sevr) << 1)
    }
    fn config(self) -> Config {
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecc-read.json"))
                .unwrap();
        if !self.ecc {
            c.features.retain(|f| f != "on_die_ecc");
        }
        assert_eq!(format!("{:?}", c.violation_policy), "StrictStop");
        if self.capar {
            let ca: Config =
                serde_json::from_str(include_str!("../../../profiles/synthetic-ca-parity.json"))
                    .unwrap();
            c.features.push("ca_parity".into());
            c.ca_parity = ca.ca_parity;
        }
        c.data_parity.as_mut().unwrap().latency.value = self.pl;
        // Guard fixture timing assumptions, not infer expectations from plans.
        assert_eq!(c.ck_period_fs, CK);
        assert_eq!(c.write_latency.value, WL);
        assert_eq!(c.read_latency.value, RL);
        assert_eq!(c.data_parity.as_ref().unwrap().report_delay.value, PARDQ);
        c
    }
    fn bad(self, pc: u8, index: usize) -> bool {
        self.corrupt && matches!((pc, index), (0, 1 | 6) | (1, 2 | 5))
    }
}
/// This suite's bank on `pc`: 9 on PC0, 6 on PC1.
fn feature_bank(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: if pc == 0 { 9 } else { 6 },
    }
}
fn address(pc: u8) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc,
        sid: 0,
        bank: feature_bank(pc).bank,
        row: 0x1234 + u32::from(pc),
        column: 19 + pc,
    }
}
fn payload(seed: u64, md: bool) -> [Beat; 8] {
    let mut rng = Rng::new(seed);
    // Deliberate four Table 29 classes in every byte, then random suffix.
    // From LOW: >4 (ff -> wire 00/H), =4/H (0f -> f0/H),
    // <4 (f0 -> f0/L), =4/L (ff -> ff/L).
    std::array::from_fn(|i| Beat {
        value: match i {
            0 => u32::MAX,
            1 => 0x0f0f0f0f,
            2 => 0xf0f0f0f0,
            3 => u32::MAX,
            _ => rng.next(1 << 32) as u32,
        },
        known_mask: u32::MAX,
        metadata: md.then_some(Metadata {
            value: (i % 4) as u8,
            known_mask: 3,
        }),
    })
}
/// Fixed-seed action generator. Each PC has two independently addressed
/// columns; choose only initialized addresses for READ, allow overwrites.
/// 20 CK action spacing covers synthetic turnarounds even at PL=4.
/// Consecutive READ actions deliberately preserve history (nonseamless,
/// §6.2.1.2); both PCs run overlapping trains one CK apart.
fn trace(mode: Mode, seed: u64) -> Vec<Step> {
    let mut rng = Rng::new(seed);
    let mut out = vec![
        step(
            2,
            Command::ModeRegisterSet {
                address: 0,
                value: mode.mr0(),
            },
        ),
        step(
            6,
            Command::ModeRegisterSet {
                address: 9,
                value: mode.mr9(),
            },
        ),
        step(
            10,
            Command::ModeRegisterSet {
                address: 1,
                value: WL as u8 | ((mode.pl as u8) << 5),
            },
        ),
    ];
    for pc in 0..2 {
        out.push(step(
            20 + 2 * u64::from(pc),
            Command::Activate {
                bank: feature_bank(pc),
                row: address(pc).row,
            },
        ));
        let mut initialized = BTreeSet::new();
        for slot in 0..10 {
            let column = address(pc).column
                + if slot < 2 {
                    slot as u8
                } else {
                    rng.next(2) as u8
                };
            let write = !initialized.contains(&column)
                || (slot == 4 || (slot > 4 && slot < 8 && rng.next(4) == 0));
            let mut action = step(
                36 + slot * 20 + u64::from(pc),
                if write {
                    Command::Write {
                        bank: feature_bank(pc),
                        column,
                    }
                } else {
                    Command::Read {
                        bank: feature_bank(pc),
                        column,
                    }
                },
            );
            if write {
                action.data = Some(payload(rng.next(u64::MAX), mode.md));
                initialized.insert(column);
            }
            out.push(action);
        }
        // Exercise AP and its logical dependencies after all data traffic.
        out.push(step(
            260 + u64::from(pc),
            Command::ReadAuto {
                bank: feature_bank(pc),
                column: address(pc).column,
            },
        ));
    }
    out.sort_by_key(|s| s.at);
    out
}

fn addresses(trace: &[Step]) -> BTreeMap<usize, BurstAddress> {
    let mut rows = BTreeMap::new();
    let mut out = BTreeMap::new();
    for (n, s) in trace.iter().enumerate() {
        match s.command {
            Command::Activate { bank, row } => {
                rows.insert((bank.pc, bank.sid, bank.bank), row);
            }
            Command::Read { bank, column }
            | Command::ReadAuto { bank, column }
            | Command::Write { bank, column }
            | Command::WriteAuto { bank, column } => {
                out.insert(
                    n,
                    BurstAddress {
                        channel: 0,
                        pc: bank.pc,
                        sid: bank.sid,
                        bank: bank.bank,
                        row: rows[&(bank.pc, bank.sid, bank.bank)],
                        column,
                    },
                );
            }
            _ => {}
        }
    }
    out
}
fn stored_before(trace: &[Step], before: u64) -> BTreeMap<BurstAddress, [Beat; 8]> {
    let addresses = addresses(trace);
    let mut memory = BTreeMap::new();
    for (n, s) in trace.iter().enumerate().filter(|(_, s)| s.at < before) {
        if let Some(data) = s.data {
            memory.insert(addresses[&n], data);
        }
    }
    memory
}
fn all_banks() -> impl Iterator<Item = BankKey> {
    (0..2).flat_map(|pc| (0..16).map(move |bank| BankKey { pc, sid: 0, bank }))
}

/// Independent byte DBI(ac) transcription of §6.2/Table 29. The history is
/// the previous *wire* DQ and DBI, not previous logical data. Controller seed
/// is explicitly LOW; the DRAM decodes HIGH by complementing that byte.
#[derive(Default)]
struct WireHistory {
    dq: u32,
    dbi: [bool; 4],
}
impl WireHistory {
    fn encode(&mut self, value: u32, enabled: bool) -> (u32, [bool; 4]) {
        let mut dq = value;
        let dbi = std::array::from_fn(|byte| {
            let transitions = (((value ^ self.dq) >> (8 * byte)) & 255).count_ones();
            let invert = enabled && (transitions > 4 || (transitions == 4 && self.dbi[byte]));
            if invert {
                dq ^= 255 << (8 * byte);
            }
            invert
        });
        self.dq = dq;
        self.dbi = dbi;
        (dq, dbi)
    }
}
/// Table 43: even parity over transmitted DQ plus enabled DBI/ECC.
/// SEV and DPAR itself are not in this sum; DPAR makes the total even.
fn parity(dq: u32, dbi: [bool; 4], metadata: Option<Metadata>) -> bool {
    let ones = dq.count_ones()
        + dbi.into_iter().filter(|v| *v).count() as u32
        + metadata.map_or(0, |m| m.value.count_ones());
    ones % 2 == 1
}
fn write_wire(step: &Step, mode: Mode) -> Vec<(u32, [bool; 4], bool)> {
    let mut history = WireHistory::default();
    step.data
        .unwrap()
        .into_iter()
        .map(|beat| {
            let (dq, dbi) = history.encode(beat.value, mode.wdbi);
            (dq, dbi, parity(dq, dbi, beat.metadata))
        })
        .collect()
}
fn pc_of(command: &Command) -> u8 {
    match command {
        Command::Write { bank, .. }
        | Command::Read { bank, .. }
        | Command::WriteAuto { bank, .. }
        | Command::ReadAuto { bank, .. } => bank.pc,
        _ => panic!("not a data command"),
    }
}
type Drives = BTreeMap<u64, Vec<PinDrive>>;
fn encode(trace: &[Step], mode: Mode, seed: u64) -> Drives {
    let mut pins: BTreeMap<u64, BTreeMap<String, Logic>> = BTreeMap::new();
    let mut put = |at: u64, pin: String, value: Logic| {
        pins.entry(at).or_default().insert(pin, value);
    };
    put(0, "CK_t".into(), Logic::Zero);
    put(0, "CK_c".into(), Logic::One);
    for pc in 0..2 {
        put(0, format!("WDQS{pc}_t"), Logic::Zero);
        put(0, format!("WDQS{pc}_c"), Logic::One);
    }
    let mut rows = BTreeMap::new();
    let mut columns = BTreeMap::new();
    for step in trace {
        for (i, levels) in row_edges(&step.command).into_iter().enumerate() {
            assert!(rows.insert(step.at + i as u64 * CK / 2, levels).is_none());
        }
        for (i, levels) in column_edges(&step.command).into_iter().enumerate() {
            assert!(
                columns
                    .insert(step.at + i as u64 * CK / 2, levels)
                    .is_none()
            );
        }
        let (first, edges) = match step.command {
            Command::Write { .. } | Command::WriteAuto { .. } => (
                step.at + (WL - 1) * CK,
                16 + if mode.wpar { 4 * mode.pl } else { 0 },
            ),
            Command::Read { .. } | Command::ReadAuto { .. } => (
                step.at + (RL - 2) * CK,
                20 + if mode.rpar { 4 * mode.pl } else { 0 },
            ),
            _ => continue,
        };
        let pc = pc_of(&step.command);
        // §6.3.3.2/.3 and Figures 62–65: continuous WDQS including PL tail.
        for i in 0..edges {
            put(first + i * UI, format!("WDQS{pc}_t"), bit(i % 2 == 0));
            put(first + i * UI, format!("WDQS{pc}_c"), bit(i % 2 != 0));
        }
        if let Some(beats) = step.data {
            for (i, (dq, dbi, par)) in write_wire(step, mode).into_iter().enumerate() {
                let at = step.at + WL * CK + i as u64 * UI - LEAD;
                for lane in 0..32 {
                    put(
                        at,
                        format!("DQ{}", u32::from(pc) * 32 + lane),
                        bit(dq >> lane & 1 != 0),
                    );
                }
                for (lane, inv) in dbi.into_iter().enumerate() {
                    // Disabled receivers must ignore even unknown DBI inputs.
                    put(
                        at,
                        format!("DBI{}", usize::from(pc) * 4 + lane),
                        if mode.wdbi { bit(inv) } else { Logic::X },
                    );
                }
                for lane in 0..2 {
                    put(
                        at,
                        format!("ECC{}", pc * 2 + lane),
                        beats[i]
                            .metadata
                            .map_or(Logic::X, |m| bit(m.value >> lane & 1 != 0)),
                    );
                }
                if mode.wpar {
                    put(
                        at + mode.pl * CK,
                        format!("DPAR{pc}"),
                        bit(par ^ mode.bad(pc, i)),
                    );
                }
            }
            let release = step.at + (WL + 2) * CK - LEAD;
            for lane in 0..32 {
                put(
                    release,
                    format!("DQ{}", u32::from(pc) * 32 + lane),
                    Logic::Z,
                );
            }
            for lane in 0..4 {
                put(release, format!("DBI{}", pc * 4 + lane), Logic::Z);
            }
            for lane in 0..2 {
                put(release, format!("ECC{}", pc * 2 + lane), Logic::Z);
            }
            if mode.wpar {
                put(release + mode.pl * CK, format!("DPAR{pc}"), Logic::Z);
            }
        }
    }
    let mut rng = Rng::new(seed);
    for half in 2..=2 * (horizon(trace) + 2 * CK) / CK {
        let at = half * CK / 2;
        let rising = half % 2 == 0;
        let mut level = |l| match l {
            L::H => Logic::One,
            L::Lo => Logic::Zero,
            L::B(b) => bit(b),
            L::V => bit(rng.bit()),
        };
        let mut odd = false;
        for (i, l) in rows
            .get(&at)
            .copied()
            .unwrap_or_else(rnop)
            .into_iter()
            .enumerate()
        {
            let value = level(l);
            odd ^= value == Logic::One;
            put(at - LEAD, format!("R{i}"), value);
        }
        for (i, l) in columns
            .get(&at)
            .copied()
            .unwrap_or_else(|| cnop(rising))
            .into_iter()
            .enumerate()
        {
            let value = level(l);
            odd ^= value == Logic::One;
            put(at - LEAD, format!("C{i}"), value);
        }
        let arfu = rng.bit();
        put(at - LEAD, "ARFU".into(), bit(arfu));
        put(at - LEAD, "APAR".into(), bit(odd ^ arfu));
        put(at, "CK_t".into(), bit(rising));
        put(at, "CK_c".into(), bit(!rising));
    }
    pins.into_iter()
        .map(|(at, pins)| {
            (
                at,
                pins.into_iter()
                    .map(|(pin, value)| PinDrive {
                        pin,
                        driver: Driver::Controller,
                        value,
                    })
                    .collect(),
            )
        })
        .collect()
}

/// Substitute operation identity recursively, including rule programming
/// references and diagnostic causes. No logical dependency is discarded.
fn normalized(value: &serde_json::Value, ids: &BTreeMap<String, usize>) -> String {
    fn visit(v: &mut serde_json::Value, ids: &BTreeMap<String, usize>) {
        match v {
            serde_json::Value::String(s) => {
                if let Some(n) = ids.get(s) {
                    *s = format!("input:{n}");
                }
            }
            serde_json::Value::Array(a) => a.iter_mut().for_each(|v| visit(v, ids)),
            serde_json::Value::Object(o) => o.values_mut().for_each(|v| visit(v, ids)),
            _ => {}
        }
    }
    let mut v = value.clone();
    visit(&mut v, ids);
    v.to_string()
}
fn evidence(e: &DataEvidence, ids: &BTreeMap<String, usize>) -> String {
    let mut e = e.clone();
    // Successful analog sampling has no logical-input counterpart. Check it
    // separately before removing it; never remove failed/unknown evidence.
    for sample in &e.metadata_samples {
        assert!(sample.value.is_some() && sample.faults.is_empty());
    }
    e.metadata_samples.clear();
    normalized(&serde_json::to_value(e).unwrap(), ids)
}
fn expected_ecc(outcome: Option<&ReadOutcome>) -> EccEvidence {
    EccEvidence {
        severity: outcome.map_or(Severity::Unknown, |e| e.severity),
        source: outcome.map_or_else(
            || "vendor ECC outcome not supplied".into(),
            |e| e.source.clone(),
        ),
        ces_above_threshold: outcome.and_then(|e| e.ces_above_threshold),
        returned_data: match outcome {
            Some(e) if e.severity == Severity::Ne => DataOrigin::Array,
            Some(e) if e.output.is_some() => DataOrigin::VendorOutcome,
            _ => DataOrigin::Unknown,
        },
    }
}
/// Tables 59/60: intersect all possible vendor severity encodings per bit.
fn severity_pins(outcome: Option<&ReadOutcome>, enabled: bool, index: usize) -> [Logic; 2] {
    if !enabled {
        return [Logic::Z; 2];
    }
    if index < 4 {
        return [Logic::Zero; 2];
    }
    let possibilities: &[u8] = match outcome.map(|e| (e.severity, e.ces_above_threshold)) {
        Some((Severity::Ne, _) | (Severity::Ces, Some(false))) => &[0],
        Some((Severity::Ces, Some(true))) => &[1],
        Some((Severity::Ces, None)) => &[0, 1],
        Some((Severity::Cem, _)) => &[3],
        Some((Severity::Ue, _)) => &[2],
        _ => &[0, 1, 2, 3],
    };
    std::array::from_fn(|lane| {
        let first = possibilities[0] >> lane & 1;
        if possibilities.iter().all(|v| v >> lane & 1 == first) {
            bit(first != 0)
        } else {
            Logic::X
        }
    })
}

/// Normalize only transport IDs/evidence. Preserve command start, operation
/// identity, fact name, physical protocol timestamp, beat index/value/mask/MD,
/// and DERR/parity report content. Same-time ordering is not logical content.
#[derive(Debug, PartialEq)]
struct Projection {
    events: Vec<(SimTime, String, Option<usize>, String)>,
    reports: Vec<(SimTime, usize, u8, Logic, Logic)>,
    banks: Vec<BankState>,
    registers: Vec<Option<u8>>,
    memory: BTreeMap<BurstAddress, ([Beat; 8], Vec<String>)>,
    diagnostics: Vec<String>,
}
fn identities(observations: &[Observation], trace: &[Step]) -> BTreeMap<String, usize> {
    observations
        .iter()
        .filter(|o| o.kind == "CommandCommitted")
        .filter_map(|o| {
            let c = o.command.as_ref().unwrap();
            if matches!(c.command, Command::RowNop | Command::ColumnNop) {
                return None;
            }
            let index = trace
                .iter()
                .position(|s| s.at == c.start.0 && s.command == c.command)
                .unwrap_or_else(|| panic!("unexpected committed command: {c:?}"));
            Some((o.id.clone(), index))
        })
        .collect()
}
fn project(
    observations: &[Observation],
    diagnostics: &[Diagnostic],
    trace: &[Step],
    banks: Vec<BankState>,
    registers: Vec<Option<u8>>,
    memory: BTreeMap<BurstAddress, ([Beat; 8], Vec<String>)>,
) -> Projection {
    let ids = identities(observations, trace);
    let mut counts = vec![0; trace.len()];
    for o in observations.iter().filter(|o| o.kind == "CommandCommitted") {
        if let Some(&n) = ids.get(&o.id) {
            counts[n] += 1;
        }
    }
    assert_eq!(
        counts,
        vec![1; trace.len()],
        "each input must commit exactly once"
    );
    let mut events = vec![];
    for o in observations {
        let content = match o.kind.as_str() {
            "CommandCommitted" if ids.contains_key(&o.id) => format!("{:?}", o.command),
            "FactConfirmed" => {
                let (key, mut fact): (FactKey, Fact) = serde_json::from_str(&o.detail).unwrap();
                // Only physical strobe prerequisites have no command-level
                // counterpart; retain all logical obligations, facts, status,
                // bound time and rule/parameter programming dependencies.
                fact.dependencies
                    .retain(|d| !matches!(d, Dependency::PhysicalEdges { .. }));
                normalized(&serde_json::to_value((key, fact)).unwrap(), &ids)
            }
            "ReadBeatProduced" | "WriteBeatCommitted" => format!(
                "{:?} {:?} {}",
                o.index,
                o.beat,
                evidence(o.data_evidence.as_ref().unwrap(), &ids)
            ),
            "WriteParityChecked"
            | "ReadParityProduced"
            | "DerrChanged"
            | "ReadSeverityProduced" => o.detail.clone(),
            "AutoPrechargeStarted"
            | "BackgroundStarted"
            | "BackgroundCompleted"
            | "RefreshEpochStarted"
            | "PowerStateChanged"
            | "PowerStateHeld" => match serde_json::from_str::<serde_json::Value>(&o.detail) {
                Ok(v) => normalized(&v, &ids),
                Err(_) => o.detail.clone(),
            },
            _ => continue,
        };
        let owner = ids.get(&o.id).copied();
        if matches!(
            o.kind.as_str(),
            "FactConfirmed" | "ReadBeatProduced" | "WriteBeatCommitted" | "AutoPrechargeStarted"
        ) {
            assert!(owner.is_some(), "unbound logical observation: {o:?}");
        }
        events.push((o.at, o.kind.clone(), owner, content));
    }
    events.sort();
    let mut reports = vec![];
    for d in diagnostics {
        match &d.consequence {
            DeviceConsequence::ParityReported {
                obligation,
                expected,
                received,
            } => {
                assert_eq!(d.kind, DiagnosticKind::DataParity);
                reports.push((
                    d.at,
                    ids[&obligation.operation],
                    obligation.index,
                    *expected,
                    *received,
                ));
            }
            // Explicitly retained below, never silently ignored. This suite
            // supplies known writes: ECC READ uncertainty is in data_evidence,
            // not a WRITE DataCommitted diagnostic (docs/standards-and-limits.md and docs/architecture.md).
            DeviceConsequence::DataCommitted { .. }
            | DeviceConsequence::MetadataCommitted { .. } => {
                assert_eq!(d.kind, DiagnosticKind::DataUncertainty);
            }
            DeviceConsequence::CaParityReported { .. } => {
                assert_eq!(d.kind, DiagnosticKind::CaParity);
            }
            _ => panic!("unexpected diagnostic: {d:?}"),
        }
    }
    reports.sort_by_key(|r| (r.0, r.1, r.2));
    let diagnostics = diagnostics
        .iter()
        .map(|d| {
            let mut d = d.clone();
            d.causes.retain(|cause| {
                if let Cause::Sampling(sample) = cause {
                    assert!(sample.value.is_some() && sample.faults.is_empty());
                    false // successful physical DPAR sample; no logical counterpart
                } else {
                    true
                }
            });
            let mut value = serde_json::to_value(d).unwrap();
            value.as_object_mut().unwrap().remove("id");
            normalized(&value, &ids)
        })
        .collect();
    Projection {
        diagnostics,
        events,
        reports,
        banks,
        registers,
        memory,
    }
}
fn batch(batches: &mut BTreeMap<u64, InputBatch>, at: u64) -> &mut InputBatch {
    batches.entry(at).or_insert_with(|| InputBatch {
        at: SimTime(at),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })
}
fn command_path(config: Config, trace: &[Step], mode: Mode) -> (Projection, Vec<Observation>) {
    let mut s = Simulator::new(config.validate().unwrap());
    let mut batches = BTreeMap::new();
    for (n, step) in trace.iter().enumerate() {
        let id = format!("c{n}");
        batch(&mut batches, step.at).commands.push(CommandInput {
            id: id.clone(),
            command: step.command.clone(),
        });
        if let Some(beats) = step.data {
            let wire = write_wire(step, mode);
            for (i, beat) in beats.into_iter().enumerate() {
                let at = step.at + WL * CK + i as u64 * UI;
                batch(&mut batches, at).writes.push(WriteInput {
                    transfer: id.clone(),
                    index: i as u8,
                    beat,
                    raw: None,
                });
                if mode.wpar {
                    let (_, dbi, par) = wire[i];
                    batch(&mut batches, at + mode.pl * CK)
                        .parities
                        .push(WriteParityInput {
                            transfer: id.clone(),
                            index: i as u8,
                            value: bit(par ^ mode.bad(pc_of(&step.command), i)),
                            dbi: mode.wdbi.then_some(dbi.map(bit)),
                        });
                }
            }
        }
        if let Some(mut outcome) = step.ecc.clone() {
            outcome.transfer = id;
            batch(&mut batches, step.at + (RL - 1) * CK)
                .ecc_reads
                .push(outcome);
        }
    }
    for (_, b) in batches {
        s.enqueue_batch(b).unwrap();
    }
    s.run_until(SimTime(horizon(trace))).unwrap();
    let observations = s.drain_observations();
    let result = project(
        &observations,
        &s.inspect().diagnostics,
        trace,
        all_banks().map(|b| s.bank(b)).collect(),
        (0..16).map(|a| s.mode_register(a).unwrap()).collect(),
        stored_before(trace, END)
            .keys()
            .map(|&a| {
                (
                    a,
                    (
                        s.read_memory(a),
                        s.read_memory_evidence(a)
                            .iter()
                            .map(|e| evidence(e, &identities(&observations, trace)))
                            .collect(),
                    ),
                )
            })
            .collect(),
    );
    (result, observations)
}
type EdgeHistory = BTreeMap<(u8, u64), Status>;
type PinResult = (
    Projection,
    Vec<Observation>,
    Vec<(u8, ReadPinSnapshot)>,
    ActPinSession,
    EdgeHistory,
);
fn pin_path(config: Config, trace: &[Step], mode: Mode, seed: u64) -> PinResult {
    pin_path_flips(config, trace, mode, seed, &BTreeSet::new())
}
fn pin_path_flips(
    config: Config,
    trace: &[Step],
    mode: Mode,
    seed: u64,
    flips: &BTreeSet<u64>,
) -> PinResult {
    let mut s = ActPinSession::with_data_strobes(
        {
            let mut c = config;
            let ca = c.ca_input.as_mut().unwrap();
            ca.setup.value = HOLD;
            ca.hold.value = HOLD;
            ca.pulse_width.value = ca.setup.value + ca.hold.value;
            c
        }
        .validate()
        .unwrap(),
        SimDuration(HOLD),
        SimDuration(HOLD),
        "synthetic feature differential; independent Tables 30/31/43".into(),
    )
    .unwrap();
    let mut drives = encode(trace, mode, seed);
    for edge in flips {
        let apar = drives
            .get_mut(&(edge - LEAD))
            .unwrap()
            .iter_mut()
            .find(|p| p.pin == "APAR")
            .unwrap();
        apar.value = bit(!apar.value.known().unwrap());
    }
    for step in trace.iter().filter(|s| s.ecc.is_some()) {
        drives.entry(step.at + (RL - 1) * CK).or_default();
    }
    // Inspect completed trains before bounded core retention removes them.
    let inspection_times: BTreeSet<_> = trace
        .iter()
        .filter(|s| {
            matches!(
                s.command,
                Command::Write { .. }
                    | Command::WriteAuto { .. }
                    | Command::Read { .. }
                    | Command::ReadAuto { .. }
            )
        })
        .map(|s| s.at + (RL + mode.pl + 5) * CK + HOLD)
        .collect();
    for at in &inspection_times {
        drives.entry(*at).or_default();
    }
    let mut edges = BTreeMap::new();
    // Explicit end ensures all pending hold confirmations have been observed.
    drives.entry(horizon(trace)).or_default();
    let mut observations = vec![];
    for (at, d) in drives.into_iter().filter(|(t, _)| *t <= horizon(trace)) {
        let ids = if trace
            .iter()
            .any(|s| s.ecc.is_some() && at == s.at + (RL - 1) * CK)
        {
            identities(&observations, trace)
        } else {
            BTreeMap::new()
        };
        let outcomes: Vec<_> = trace
            .iter()
            .enumerate()
            .filter_map(|(i, step)| {
                let mut outcome = step.ecc.clone()?;
                if at != step.at + (RL - 1) * CK {
                    return None;
                }
                // Bind external evidence using observed committed command IDs,
                // never inspect a compiled plan to compute an expected result.
                outcome.transfer.clone_from(
                    ids.iter()
                        .find(|(_, n)| **n == i)
                        .expect("READ committed before ECC evidence")
                        .0,
                );
                Some(outcome)
            })
            .collect();
        s.advance_with_ecc(SimTime(at), &d, &outcomes)
            .unwrap_or_else(|e| panic!("{mode:?}, V seed {seed}, at {at}: {e}"));
        observations.extend(s.drain_observations());
        if inspection_times.contains(&at) || at == horizon(trace) {
            for edge in s.inspect_core().physical_edges {
                edges.insert((edge.pc, edge.at.0), edge.status);
            }
        }
    }
    assert!(!observations.iter().any(|o| o.kind == "DataBusContention"));
    let snapshots = s.drain_read_pins();
    assert!(
        snapshots
            .iter()
            .all(|(_, s)| s.pins.values().all(|p| !p.contention))
    );
    let result = project(
        &observations,
        &s.inspect_core().diagnostics,
        trace,
        all_banks().map(|b| s.bank(b)).collect(),
        (0..16).map(|a| s.mode_register(a).unwrap()).collect(),
        stored_before(trace, END)
            .keys()
            .map(|&a| {
                (
                    a,
                    (
                        s.read_memory(a),
                        s.read_memory_evidence(a)
                            .iter()
                            .map(|e| evidence(e, &identities(&observations, trace)))
                            .collect(),
                    ),
                )
            })
            .collect(),
    );
    (result, observations, snapshots, s, edges)
}

fn expected_read(trace: &[Step], step: &Step, mode: Mode) -> [Beat; 8] {
    let n = trace.iter().position(|s| std::ptr::eq(s, step)).unwrap();
    let stored = stored_before(trace, step.at)[&addresses(trace)[&n]];
    let mut output = if mode.ecc {
        match &step.ecc {
            Some(e) if e.severity == Severity::Ne => stored,
            Some(e) => e.output.unwrap_or([Beat::default(); 8]),
            None => [Beat::default(); 8],
        }
    } else {
        stored
    };
    for beat in &mut output {
        beat.metadata = if mode.md {
            Some(beat.metadata.unwrap_or_default())
        } else {
            None
        };
    }
    output
}
fn check_logical(result: &Projection, obs: &[Observation], trace: &[Step], mode: Mode) {
    let ids = identities(obs, trace);
    let mut expected_beats = vec![];
    for (n, step) in trace.iter().enumerate() {
        let (kind, latency, data) = match step.command {
            Command::Write { .. } | Command::WriteAuto { .. } => {
                ("WriteBeatCommitted", WL, step.data.unwrap())
            }
            Command::Read { .. } | Command::ReadAuto { .. } => {
                ("ReadBeatProduced", RL, expected_read(trace, step, mode))
            }
            _ => continue,
        };
        for (i, beat) in data.into_iter().enumerate() {
            expected_beats.push((
                step.at + latency * CK + i as u64 * UI,
                kind.to_owned(),
                n,
                i as u8,
                beat,
            ));
        }
    }
    let mut actual: Vec<_> = obs
        .iter()
        .filter(|o| matches!(o.kind.as_str(), "ReadBeatProduced" | "WriteBeatCommitted"))
        .map(|o| {
            (
                o.at.0,
                o.kind.clone(),
                ids[&o.id],
                o.index.unwrap(),
                o.beat.unwrap(),
            )
        })
        .collect();
    actual.sort_by_key(|r| (r.0, r.2, r.3));
    expected_beats.sort_by_key(|r| (r.0, r.2, r.3));
    assert_eq!(actual, expected_beats, "logical beat oracle: {mode:?}");
    for o in obs
        .iter()
        .filter(|o| matches!(o.kind.as_str(), "ReadBeatProduced" | "WriteBeatCommitted"))
    {
        let n = ids[&o.id];
        let step = &trace[n];
        let mut expected = DataEvidence::default();
        if o.kind == "ReadBeatProduced" && mode.ecc {
            let e = expected_ecc(step.ecc.as_ref());
            let cause = UnknownCause::OnDieEcc {
                operation: o.id.clone(),
                outcome: e.clone(),
            };
            if e.returned_data == DataOrigin::Unknown {
                expected.unknown.push(UnknownBits {
                    mask: u32::MAX,
                    cause: cause.clone(),
                });
                if mode.md {
                    expected
                        .metadata_unknown
                        .push(UnknownBits { mask: 3, cause });
                }
            }
            expected.ecc = Some(e);
        }
        assert_eq!(
            evidence(o.data_evidence.as_ref().unwrap(), &ids),
            evidence(&expected, &ids),
            "independent trust oracle input {n} UI {:?}",
            o.index
        );
    }

    let expected_memory = stored_before(trace, END);
    assert_eq!(
        result.memory.keys().collect::<Vec<_>>(),
        expected_memory.keys().collect::<Vec<_>>()
    );
    for (a, stored) in expected_memory {
        assert_eq!(
            result.memory[&a].0, stored,
            "WRITE/overwrite and READ must not write back: {a:?}"
        );
        let mut trust = DataEvidence::default();
        if !mode.md {
            trust.metadata_unknown.push(UnknownBits {
                mask: 3,
                cause: UnknownCause::MetadataDisabled,
            });
        }
        assert_eq!(result.memory[&a].1, vec![evidence(&trust, &ids); 8]);
    }
    // No diagnostic may disappear in the projection. Exact parity reports
    // below account for every expected diagnostic; all unknown WRITE reports
    // (operation/UI/mask/causes included) are unexpected for these inputs.
    assert_eq!(result.diagnostics.len(), result.reports.len());
    for diagnostic in &result.diagnostics {
        let d: serde_json::Value = serde_json::from_str(diagnostic).unwrap();
        assert_eq!(d["kind"], "DataParity");
        assert_eq!(d["host_action"], "Continue");
        assert_eq!(d["evidence_complete"], true);
        let p = &d["consequence"]["ParityReported"];
        let operation = p["obligation"]["operation"].as_str().unwrap();
        let n: usize = operation.strip_prefix("input:").unwrap().parse().unwrap();
        let index = p["obligation"]["index"].as_u64().unwrap();
        assert!(mode.wpar && mode.bad(pc_of(&trace[n].command), index as usize - 8));
        assert_eq!(
            d["at"].as_u64().unwrap(),
            trace[n].at + (WL + mode.pl) * CK + (index - 8) * UI
        );
        assert_eq!(
            d["causes"],
            serde_json::json!([
                {"Obligation": {"operation": operation, "index": index}},
                {"InputBeat": {"operation": operation, "index": index}}
            ])
        );
    }

    assert_eq!(result.registers[0], Some(mode.mr0()));
    assert_eq!(result.registers[9], Some(mode.mr9()));
    assert_eq!(result.registers[1], Some(WL as u8 | ((mode.pl as u8) << 5)));
    let expected_reports: Vec<_> = trace
        .iter()
        .enumerate()
        .filter(|(_, s)| s.data.is_some())
        .flat_map(|(n, s)| {
            write_wire(s, mode)
                .into_iter()
                .enumerate()
                .filter_map(move |(i, (_, _, par))| {
                    (mode.wpar && mode.bad(pc_of(&s.command), i)).then_some((
                        SimTime(s.at + (WL + mode.pl) * CK + i as u64 * UI),
                        n,
                        i as u8 + 8,
                        bit(par),
                        bit(!par),
                    ))
                })
        })
        .collect();
    assert_eq!(result.reports, expected_reports);
    if mode.corrupt {
        assert_eq!(
            result.reports.len(),
            trace.iter().filter(|s| s.data.is_some()).count() * 2,
            "every injected UI must be reported"
        );
    }
    let derr: Vec<_> = obs
        .iter()
        .filter(|o| o.kind == "DerrChanged")
        .map(|o| {
            let d: DerrOutput = serde_json::from_str(&o.detail).unwrap();
            (o.at.0, d.pc, d.value)
        })
        .collect();
    let mut expected_derr = Vec::new();
    for s in trace
        .iter()
        .filter(|s| s.data.is_some() && mode.corrupt && mode.wpar)
    {
        let start = s.at + (WL + mode.pl) * CK + PARDQ;
        expected_derr.extend([
            (start, pc_of(&s.command), Logic::One),
            (start + 2 * CK, pc_of(&s.command), Logic::Zero),
        ]);
    }
    expected_derr.sort_by_key(|r| (r.0, r.1));
    assert_eq!(
        derr, expected_derr,
        "§6.4.2: adjacent erroneous CK groups merge"
    );
}

fn pins_at(
    snapshots: &[(u8, ReadPinSnapshot)],
    pc: u8,
    at: u64,
) -> &BTreeMap<String, hbm3_model::pins::ResolvedPin> {
    &snapshots
        .iter()
        .rev()
        .find(|(p, s)| *p == pc && s.at.0 <= at)
        .unwrap_or_else(|| panic!("missing PC{pc} pins at {at}"))
        .1
        .pins
}
fn check_physical(
    trace: &[Step],
    mode: Mode,
    snapshots: &[(u8, ReadPinSnapshot)],
    edges: &EdgeHistory,
) {
    let mut owed = BTreeSet::new();
    let mut rdqs_owed = BTreeSet::new();
    let mut histories = [WireHistory::default(), WireHistory::default()];
    let mut write_inversions = 0;
    let mut read_inversions = 0;
    let mut md_nonzero = 0;
    let mut par_high = 0;
    let mut par_low = 0;
    for step in trace {
        let (first, n) = match step.command {
            Command::Write { .. } | Command::WriteAuto { .. } => (
                step.at + (WL - 1) * CK,
                16 + if mode.wpar { 4 * mode.pl } else { 0 },
            ),
            Command::Read { .. } | Command::ReadAuto { .. } => (
                step.at + (RL - 2) * CK,
                20 + if mode.rpar { 4 * mode.pl } else { 0 },
            ),
            _ => continue,
        };
        let pc = pc_of(&step.command);
        owed.extend((0..n).map(|i| (pc, first + i * UI)));
        if step.data.is_some() {
            histories[usize::from(pc)] = WireHistory::default();
            write_inversions += write_wire(step, mode)
                .iter()
                .filter(|(_, dbi, _)| dbi.iter().any(|b| *b))
                .count();
            continue;
        }
        rdqs_owed.extend(
            (0..16 + if mode.rpar { 4 * mode.pl } else { 0 })
                .map(|i| (pc, step.at + (RL - 1) * CK + i * UI, i % 2 == 0)),
        );
        let data_at = step.at + RL * CK;
        for (i, beat) in expected_read(trace, step, mode).into_iter().enumerate() {
            let at = data_at + i as u64 * UI;
            let pins = pins_at(snapshots, pc, at);
            let par = if beat.known_mask == u32::MAX {
                let (dq, dbi) = histories[usize::from(pc)].encode(beat.value, mode.rdbi);
                read_inversions += usize::from(dbi.iter().any(|b| *b));
                for lane in 0..32 {
                    assert_eq!(
                        pins[&format!("DQ{lane}")].value,
                        bit(dq >> lane & 1 != 0),
                        "DBI DQ PC{pc} UI{i} at {at}"
                    );
                }
                for (lane, inv) in dbi.into_iter().enumerate() {
                    assert_eq!(
                        pins[&format!("DBI{lane}")].value,
                        if mode.rdbi { bit(inv) } else { Logic::Z },
                        "Table 29 DBI PC{pc} UI{i}"
                    );
                }
                let p = parity(dq, dbi, beat.metadata);
                par_high += usize::from(p);
                par_low += usize::from(!p);
                bit(p)
            } else {
                // docs/standards-and-limits.md ECC contract: no vendor returned data means unknown,
                // including the resulting DBI decision and parity.
                assert_eq!(beat.known_mask, 0);
                for lane in 0..32 {
                    assert_eq!(pins[&format!("DQ{lane}")].value, Logic::X);
                }
                for lane in 0..4 {
                    assert_eq!(
                        pins[&format!("DBI{lane}")].value,
                        if mode.rdbi { Logic::X } else { Logic::Z }
                    );
                }
                Logic::X
            };
            for lane in 0..2 {
                let md = beat.metadata.map_or(Logic::Z, |m| {
                    if m.known_mask & (1 << lane) == 0 {
                        Logic::X
                    } else {
                        bit(m.value >> lane & 1 != 0)
                    }
                });
                assert_eq!(
                    pins[&format!("ECC{lane}")].value,
                    md,
                    "metadata never inverted by DBI"
                );
            }
            md_nonzero += usize::from(
                beat.metadata
                    .is_some_and(|m| m.known_mask == 3 && m.value != 0),
            );
            let sev = severity_pins(step.ecc.as_ref(), mode.sevr, i);
            assert_eq!(
                [pins["SEV0"].value, pins["SEV1"].value],
                sev,
                "Tables 59/60"
            );
            assert_eq!(
                pins_at(snapshots, pc, at + mode.pl * CK)["DPAR"].value,
                if mode.rpar { par } else { Logic::Z },
                "delayed Table 43 DPAR PC{pc} UI{i}"
            );
        }
        // Data and DPAR have separate release times (Figures 64/65).
        for pin in ["DQ0", "DBI0", "ECC0", "SEV0"] {
            assert_eq!(
                pins_at(snapshots, pc, data_at + 2 * CK)[pin].value,
                Logic::Z
            );
        }
        if mode.rpar {
            assert_eq!(
                pins_at(snapshots, pc, data_at + (mode.pl + 2) * CK)["DPAR"].value,
                Logic::Z
            );
        }
    }
    if mode.wdbi {
        assert!(write_inversions > 0, "no WRITE inversion exercised");
    }
    if mode.rdbi
        && trace
            .iter()
            .filter(|s| matches!(s.command, Command::Read { .. } | Command::ReadAuto { .. }))
            .any(|s| {
                expected_read(trace, s, mode)
                    .iter()
                    .any(|b| b.known_mask == u32::MAX)
            })
    {
        assert!(read_inversions > 0, "no READ inversion exercised");
    }
    if mode.md && !mode.ecc {
        assert!(md_nonzero > 0, "metadata coverage vacuous");
    }
    if mode.rpar && !mode.ecc {
        assert!(par_high > 0 && par_low > 0, "DPAR output lacks both levels");
    }
    assert!(!owed.is_empty());
    assert_eq!(edges.keys().copied().collect::<BTreeSet<_>>(), owed);
    assert!(edges.values().all(|s| *s == Status::Confirmed));
    // Check actual RDQS transitions from resolved pins, not core plans.
    let mut rdqs = BTreeSet::new();
    for pc in 0..2 {
        let mut previous = Logic::Zero;
        let by_time: BTreeMap<_, _> = snapshots
            .iter()
            .filter(|(p, _)| *p == pc)
            .map(|(_, p)| (p.at.0, p))
            .collect();
        for (at, snap) in by_time {
            let current = snap.pins["RDQS_t"].value;
            assert_eq!(snap.pins["RDQS_c"].value, bit(!current.known().unwrap()));
            if current != previous {
                rdqs.insert((pc, at, current.known().unwrap()));
            }
            previous = current;
            // Full waveform check: any extra/late/spurious DERR transition,
            // including on the unaffected PC, fails independently of projection.
            let high = mode.corrupt
                && mode.wpar
                && trace.iter().any(|s| {
                    let start = s.at + (WL + mode.pl) * CK + PARDQ;
                    s.data.is_some()
                        && pc_of(&s.command) == pc
                        && (start..start + 2 * CK).contains(&at)
                });
            assert_eq!(
                snap.pins["DERR"].value,
                bit(high),
                "physical DERR at {at} PC{pc}"
            );
        }
    }
    assert_eq!(rdqs, rdqs_owed, "physical RDQS preamble/data/PL/postamble");
}
#[derive(Default)]
struct Coverage {
    modes: BTreeSet<(bool, bool, bool, bool, bool, bool, u64)>,
    transitions: BTreeSet<(bool, u8, usize, u8)>,
    ecc: BTreeSet<(bool, bool, String, Option<bool>, bool)>,
    metadata: BTreeSet<(u8, u8)>,
    parity: BTreeSet<(bool, u8, u64)>,
}
impl Coverage {
    fn observe(&mut self, trace: &[Step], obs: &[Observation], mode: Mode) {
        let ids = identities(obs, trace);
        let mr0 = obs
            .iter()
            .find_map(|o| match o.command.as_ref().map(|c| &c.command) {
                Some(Command::ModeRegisterSet { address: 0, value })
                    if o.kind == "CommandCommitted" =>
                {
                    Some(*value)
                }
                _ => None,
            })
            .unwrap();
        let mr9 = obs
            .iter()
            .find_map(|o| match o.command.as_ref().map(|c| &c.command) {
                Some(Command::ModeRegisterSet { address: 9, value })
                    if o.kind == "CommandCommitted" =>
                {
                    Some(*value)
                }
                _ => None,
            })
            .unwrap();
        let pl = obs
            .iter()
            .find_map(|o| match o.command.as_ref().map(|c| &c.command) {
                Some(Command::ModeRegisterSet { address: 1, value })
                    if o.kind == "CommandCommitted" =>
                {
                    Some(u64::from(*value >> 5))
                }
                _ => None,
            })
            .unwrap();
        // Modes from actually committed MRS; parity delay independently
        // counted from observed UI timestamps below.
        self.modes.insert((
            mr0 & 2 != 0,
            mr0 & 1 != 0,
            mr9 & 1 != 0,
            mr9 & 2 != 0,
            mr0 & 32 != 0,
            mr0 & 16 != 0,
            pl,
        ));
        let mut histories = [WireHistory::default(), WireHistory::default()];
        let mut seen = BTreeSet::new();
        let mut overwrites = 0;
        let mut consecutive = [false; 2];
        let mut last_read = [false; 2];
        let addresses = addresses(trace);
        for (n, step) in trace.iter().enumerate() {
            if !addresses.contains_key(&n) {
                continue;
            }
            let pc = pc_of(&step.command);
            let write = step.data.is_some();
            if write {
                overwrites += usize::from(!seen.insert(addresses[&n]));
                histories[usize::from(pc)] = WireHistory::default();
            } else {
                consecutive[usize::from(pc)] |= last_read[usize::from(pc)];
                if mode.ecc {
                    self.ecc.insert((
                        mr9 & 1 != 0,
                        mr9 & 2 != 0,
                        step.ecc
                            .as_ref()
                            .map_or("Missing".into(), |e| format!("{:?}", e.severity)),
                        step.ecc.as_ref().and_then(|e| e.ces_above_threshold),
                        step.ecc.as_ref().is_some_and(|e| e.output.is_some()),
                    ));
                }
            }
            last_read[usize::from(pc)] = !write;
            let mut wh = WireHistory::default();
            let history = if write {
                &mut wh
            } else {
                &mut histories[usize::from(pc)]
            };
            let beats = if write {
                step.data.unwrap()
            } else {
                expected_read(trace, step, mode)
            };
            for (i, beat) in beats.into_iter().enumerate() {
                assert!(obs.iter().any(|o| ids.get(&o.id) == Some(&n)
                    && o.index == Some(i as u8)
                    && o.kind
                        == if write {
                            "WriteBeatCommitted"
                        } else {
                            "ReadBeatProduced"
                        }));
                if let Some(m) = beat.metadata.filter(|m| m.known_mask == 3) {
                    self.metadata.insert((pc, m.value));
                }
                if beat.known_mask != u32::MAX {
                    continue;
                }
                let enabled = if write { mode.wdbi } else { mode.rdbi };
                for byte in 0..4 {
                    let transitions = ((beat.value ^ history.dq) >> (byte * 8) & 255).count_ones();
                    let class = match transitions {
                        0..=3 => 0,
                        4 if !history.dbi[byte] => 1,
                        4 => 2,
                        _ => 3,
                    };
                    if enabled {
                        self.transitions.insert((write, pc, byte, class));
                    }
                }
                history.encode(beat.value, enabled);
            }
        }
        assert!(
            seen.len() >= 4 && overwrites >= 2 && consecutive == [true; 2],
            "action coverage"
        );
        for o in obs
            .iter()
            .filter(|o| matches!(o.kind.as_str(), "WriteParityChecked" | "ReadParityProduced"))
        {
            let n = ids[&o.id];
            let step = &trace[n];
            let write = step.data.is_some();
            let latency = if write { WL } else { RL };
            let ui = o.index.unwrap() % 8;
            let actual_pl = (o.at.0 - step.at - latency * CK - u64::from(ui) * UI) / CK;
            self.parity.insert((write, pc_of(&step.command), actual_pl));
        }
    }
    fn assert_transitions(&self) {
        for write in [false, true] {
            if !self.modes.iter().any(|m| if write { m.0 } else { m.1 }) {
                continue;
            }
            for pc in 0..2 {
                for byte in 0..4 {
                    for class in 0..4 {
                        assert!(
                            self.transitions.contains(&(write, pc, byte, class)),
                            "Table 29 write={write} PC{pc} byte{byte} class{class}"
                        );
                    }
                }
            }
        }
    }
}
fn assert_same(mode: Mode, trace: &[Step]) -> Coverage {
    let mut coverage = Coverage::default();
    let config = mode.config();
    let (logical, observations) = command_path(config.clone(), trace, mode);
    check_logical(&logical, &observations, trace, mode);
    for v_seed in [7, 1009] {
        let (physical, observations, snapshots, _session, edges) =
            pin_path(config.clone(), trace, mode, v_seed);
        check_logical(&physical, &observations, trace, mode);
        assert_eq!(
            logical, physical,
            "feature differential {mode:?}, V seed {v_seed}"
        );
        check_physical(trace, mode, &snapshots, &edges);
        coverage.observe(trace, &observations, mode);
    }
    coverage
}

/// §6.2/Table 29 and §6.2.1.1/.2; both PCs, every byte and all four
/// transitions, independent enables, write turnaround and consecutive reads.
#[test]
fn dbi_read_and_write_independent_enables_agree() {
    let mut modes = BTreeSet::new();
    for wdbi in [false, true] {
        for rdbi in [false, true] {
            let mode = Mode {
                wdbi,
                rdbi,
                ..Mode::default()
            };
            let c = assert_same(mode, &trace(mode, 0xdb10));
            if wdbi || rdbi {
                c.assert_transitions();
            }
            modes.extend(c.modes.into_iter().map(|m| (m.0, m.1)));
        }
    }
    assert_eq!(modes.len(), 4);
}

/// Table 21/§6.9.2: all four two-bit metadata values on each PC, separate
/// full-address arrays, readback after overwrite, DBI never inverts metadata.
#[test]
fn metadata_round_trips_with_and_without_dbi() {
    for dbi in [false, true] {
        let mode = Mode {
            wdbi: dbi,
            rdbi: dbi,
            md: true,
            ..Mode::default()
        };
        let c = assert_same(mode, &trace(mode, 0x4d44));
        assert_eq!(
            c.metadata,
            (0..2).flat_map(|pc| (0..4).map(move |m| (pc, m))).collect()
        );
    }
}

/// §6.4.2/Table 43/Figures 61–65: PL=0/2/4 × WPAR/RPAR independent,
/// DBI and MD inclusion, wrong parity reports without swallowing WRITE.
/// Full PL x WPAR x RPAR product (the parity coupling). DBI/MD inclusion is
/// chosen so that, for every PL, WPAR=1 meets both DBI settings and RPAR=1
/// both MD settings (Table 43: enabled DBI/MD join parity), and every pair
/// of the five factors occurs. The full 48-way product is too slow for the
/// regular debug suite.
const PARITY_SCHEDULE: [(u64, bool, bool, bool, bool); 12] = [
    // (pl, wpar, rpar, dbi, md)
    (0, false, false, false, false),
    (0, false, true, false, false),
    (0, true, false, false, false),
    (0, true, true, true, true),
    (2, false, false, false, false),
    (2, false, true, false, false),
    (2, true, false, false, false),
    (2, true, true, true, true),
    (4, false, false, false, true),
    (4, false, true, true, false),
    (4, true, false, true, false),
    (4, true, true, false, true),
];
fn parity_modes() -> Vec<Mode> {
    PARITY_SCHEDULE
        .iter()
        .map(|&(pl, wpar, rpar, dbi, md)| Mode {
            wdbi: dbi,
            rdbi: dbi,
            md,
            wpar,
            rpar,
            pl,
            corrupt: wpar,
            ..Mode::default()
        })
        .collect()
}
#[test]
fn data_parity_mode_schedule_covers_every_factor_pair() {
    let factors: Vec<[u64; 5]> = parity_modes()
        .iter()
        .map(|m| {
            [
                u64::from(m.wdbi),
                u64::from(m.md),
                u64::from(m.wpar),
                u64::from(m.rpar),
                m.pl,
            ]
        })
        .collect();
    assert_eq!(factors.iter().collect::<BTreeSet<_>>().len(), 12);
    for a in 0..5 {
        for b in a + 1..5 {
            let domain = |i: usize| {
                if i == 4 {
                    vec![0u64, 2, 4]
                } else {
                    vec![0u64, 1]
                }
            };
            let seen: BTreeSet<_> = factors.iter().map(|f| (f[a], f[b])).collect();
            for x in domain(a) {
                for y in domain(b) {
                    assert!(seen.contains(&(x, y)), "pair {a}/{b} = {x}/{y} not covered");
                }
            }
        }
    }
}
/// §6.4.2, Table 43, Figures 61-65: one PL per test (run in parallel).
fn data_parity_agree_at(pl: u64) {
    let mut modes = BTreeSet::new();
    let mut events = BTreeSet::new();
    for mode in parity_modes().into_iter().filter(|m| m.pl == pl) {
        let c = assert_same(mode, &trace(mode, 0xd0a4));
        modes.extend(c.modes.into_iter().map(|m| (m.0, m.2, m.4, m.5, m.6)));
        events.extend(c.parity);
    }
    assert_eq!(modes.len(), 4);
    // Observed (not generated) modes: enabled parity meets both inclusion
    // settings of its direction at this PL.
    let dbi_with_wpar: BTreeSet<_> = modes.iter().filter(|m| m.2).map(|m| m.0).collect();
    let md_with_rpar: BTreeSet<_> = modes.iter().filter(|m| m.3).map(|m| m.1).collect();
    assert_eq!(dbi_with_wpar, [false, true].into());
    assert_eq!(md_with_rpar, [false, true].into());
    assert_eq!(
        events,
        [false, true]
            .into_iter()
            .flat_map(|w| (0..2).map(move |pc| (w, pc, pl)))
            .collect()
    );
}
#[test]
fn data_parity_pl0_inclusion_and_report_without_lost_writes_agree() {
    data_parity_agree_at(0);
}
#[test]
fn data_parity_pl2_inclusion_and_report_without_lost_writes_agree() {
    data_parity_agree_at(2);
}
#[test]
fn data_parity_pl4_inclusion_and_report_without_lost_writes_agree() {
    data_parity_agree_at(4);
}

/// §6.9.2, Tables 21/59/60 and docs/standards-and-limits.md: explicit external outcomes,
/// no inferred vendor algorithm/threshold; missing result/data stays unknown.
#[test]
fn ecc_outcomes_metadata_dbi_and_parity_agree_without_array_writeback() {
    let cases = [
        (Some(Severity::Ne), None, false),
        (Some(Severity::Ces), Some(false), true),
        (Some(Severity::Ces), Some(true), true),
        (Some(Severity::Ces), None, true),
        (Some(Severity::Ces), None, false),
        (Some(Severity::Cem), None, true),
        (Some(Severity::Cem), None, false),
        (Some(Severity::Ue), None, true),
        (Some(Severity::Ue), None, false),
        (Some(Severity::Unknown), None, false),
        (None, None, false),
    ];
    let mut cells = BTreeSet::new();
    for md in [false, true] {
        for sevr in [false, true] {
            let mode = Mode {
                wdbi: true,
                rdbi: true,
                md,
                wpar: true,
                rpar: true,
                pl: 4,
                ecc: true,
                sevr,
                ..Mode::default()
            };
            let mut steps = trace(mode, 0xecc0);
            // Pack the eleven distinct outcomes into a mixed action sequence,
            // rather than repeating the entire sequence for each outcome.
            // Keep all WRITE/overwrite actions through slot 4; later actions
            // are consecutive reads from the independently initialized map.
            for s in &mut steps {
                if s.at >= 136 * CK
                    && let Command::Write { bank, column } = s.command
                {
                    s.command = Command::Read { bank, column };
                    s.data = None;
                }
            }
            let schedule = [[0, 1, 2, 3, 5, 7, 9, 10], [0, 1, 4, 6, 8, 9, 10, 10]];
            let mut next = [0; 2];
            for s in steps
                .iter_mut()
                .filter(|s| matches!(s.command, Command::Read { .. } | Command::ReadAuto { .. }))
            {
                let pc = usize::from(pc_of(&s.command));
                let (severity, threshold, returned) = cases[schedule[pc][next[pc]]];
                next[pc] += 1;
                s.ecc = severity.map(|severity| ReadOutcome {
                    transfer: String::new(),
                    severity,
                    output: returned.then(|| payload(0xce00 + pc as u64, true)),
                    ces_above_threshold: threshold,
                    source:
                        "synthetic external result; §6.9.2/Tables 59/60; vendor algorithm unknown"
                            .into(),
                });
            }
            assert_eq!(next, [8, 8]);
            // Unknown returns form a suffix after the final WRITE on each PC:
            // no assumption about DBI recovery from an unknown history.
            cells.extend(assert_same(mode, &steps).ecc);
        }
    }
    assert_eq!(cells.len(), 44, "MD×SEVR×11 observed outcome cells");
}

/// §6.4.1/Table 42/Figures 58–60: APAR changes reports, never commands.
/// Physical CA frames/confirmation and AERR have no command-level equivalent;
/// their exact cycle/edge/pulse sets are independently checked here.
#[test]
fn ca_parity_reports_only_and_preserves_every_logical_effect() {
    let mode = Mode {
        capar: true,
        wdbi: true,
        rdbi: true,
        md: true,
        ..Mode::default()
    };
    // Short reproducible CA trace, all data checks and AP remain enabled.
    let mut steps = trace(mode, 0xca42);
    steps.retain(|s| s.at < 80 * CK);
    for pc in 0..2 {
        steps.push(step(
            100 + u64::from(pc),
            Command::ReadAuto {
                bank: feature_bank(pc),
                column: address(pc).column,
            },
        ));
    }
    let (logical, obs) = command_path(mode.config(), &steps, mode);
    check_logical(&logical, &obs, &steps, mode);
    let mut cells = BTreeSet::new();
    let mut levels = BTreeSet::new();
    let mut rng = Rng::new(0xca42);
    let rotation = rng.next(3);
    for (seed_index, seed) in [7, 1009, 0xca42].into_iter().enumerate() {
        let (correct, correct_obs, snapshots, mut correct_session, edges) =
            pin_path(mode.config(), &steps, mode, seed);
        assert_eq!(correct, logical);
        check_logical(&correct, &correct_obs, &steps, mode);
        check_physical(&steps, mode, &snapshots, &edges);
        assert!(correct_session.drain_ca_reports().is_empty());
        let act = steps
            .iter()
            .find(|s| matches!(s.command, Command::Activate { .. }))
            .unwrap()
            .at;
        let column = steps.iter().find(|s| s.data.is_some()).unwrap().at;
        let nop = 16 * CK;
        let encoded = encode(&steps, mode, seed);
        for drives in encoded.values() {
            for p in drives.iter().filter(|p| p.pin == "ARFU" || p.pin == "R4") {
                levels.insert((p.pin.clone(), p.value.known().unwrap()));
            }
        }
        let phase = (rotation + seed_index as u64) % 3;
        for (class, base) in [("ACT", act), ("column", column), ("NOP", nop)] {
            for pattern in 0..3 {
                // Each run contains exactly one error group, so "single" means
                // exactly one erroneous CK cycle in the entire run. Seeds rotate
                // through rising/falling/both for every class/spacing cell.
                let mask = 1 + (phase + pattern) % 3;
                let groups = [(
                    class,
                    match pattern {
                        0 => vec![base],
                        1 => vec![base, base + CK],
                        _ => vec![base, base + 3 * CK],
                    },
                )];
                let cycles: BTreeSet<_> =
                    groups.iter().flat_map(|(_, c)| c.iter().copied()).collect();
                let flips: BTreeSet<_> = cycles
                    .iter()
                    .flat_map(|cycle| {
                        (0..2).filter_map(move |edge| {
                            (mask & (1 << edge) != 0).then_some(cycle + edge * CK / 2)
                        })
                    })
                    .collect();
                let (mut actual, actual_obs, snapshots, mut session, edges) =
                    pin_path_flips(mode.config(), &steps, mode, seed, &flips);
                let reports = session.drain_ca_reports();
                assert_eq!(reports.len(), cycles.len());
                assert_eq!(
                    reports.iter().map(|r| r.cycle.0).collect::<BTreeSet<_>>(),
                    cycles
                );
                for report in &reports {
                    assert!(report.checked && !report.invalid_apar && report.commands_execute);
                    assert_eq!(report.value, Logic::One);
                    assert_eq!(report.confirmed_at.0, report.cycle.0 + CK / 2 + HOLD);
                    assert_eq!(
                        report.output_from,
                        Some(SimTime(report.cycle.0 + 2_125_000))
                    );
                    assert_eq!(
                        report.output_until,
                        Some(SimTime(report.cycle.0 + 2_125_000 + CK))
                    );
                    assert_eq!(report.frames.len(), 2);
                    let mut observed_mask = 0;
                    for (edge, frame) in report.frames.iter().enumerate() {
                        assert_eq!(frame.at.0, report.cycle.0 + edge as u64 * CK / 2);
                        assert_eq!(frame.lanes.len(), 20);
                        let odd = frame.lanes.iter().fold(false, |odd, lane| {
                            assert!(lane.faults.is_empty());
                            odd ^ lane.value.unwrap()
                        });
                        assert_eq!(odd, flips.contains(&frame.at.0));
                        if odd {
                            observed_mask |= 1 << edge;
                        }
                    }
                    assert_eq!(observed_mask, mask);
                    for (class, group) in &groups {
                        if group[0] == report.cycle.0 {
                            let observed_group: Vec<_> = reports
                                .iter()
                                .filter(|r| group.contains(&r.cycle.0))
                                .map(|r| r.cycle.0)
                                .collect();
                            let observed_pattern = match observed_group.as_slice() {
                                [_] => 0,
                                [a, b] if b - a == CK => 1,
                                [a, b] if b - a > CK => 2,
                                _ => panic!("unexpected error pattern"),
                            };
                            cells.insert((*class, observed_pattern, observed_mask));
                        }
                    }
                }
                let diagnostics = &session.inspect_core().diagnostics;
                assert_eq!(diagnostics.len(), cycles.len());
                for (d, cycle) in diagnostics.iter().zip(&cycles) {
                    assert_eq!(d.kind, DiagnosticKind::CaParity);
                    assert_eq!(d.at, SimTime(cycle + CK / 2 + HOLD));
                    assert_eq!(d.host_action, HostAction::Continue);
                    assert!(d.evidence_complete && d.evidence_limit.is_none());
                    assert_eq!(
                        d.causes,
                        vec![Cause::CaCycle {
                            cycle: SimTime(*cycle),
                            confirmed_at: d.at
                        }]
                    );
                    assert_eq!(
                        d.consequence,
                        DeviceConsequence::CaParityReported {
                            cycle: SimTime(*cycle),
                            value: Logic::One,
                            checked: true,
                            invalid_apar: false,
                            output: Some((
                                SimTime(cycle + 2_125_000),
                                SimTime(cycle + 2_125_000 + CK)
                            )),
                        }
                    );
                    assert!(d.rules.iter().all(|r| r.source.contains("6.4.1")));
                }
                assert_eq!(actual.diagnostics.len(), diagnostics.len());
                actual.diagnostics.clear(); // exactly the verified physical CA report set
                assert_eq!(actual, correct);
                assert_eq!(actual, logical);
                check_logical(&actual, &actual_obs, &steps, mode);
                check_physical(&steps, mode, &snapshots, &edges);
                let mut boundaries: BTreeMap<u64, i32> = BTreeMap::new();
                for cycle in &cycles {
                    *boundaries.entry(cycle + 2_125_000).or_default() += 1;
                    *boundaries.entry(cycle + 2_125_000 + CK).or_default() -= 1;
                }
                let mut expected = vec![(0, Logic::Zero)];
                let mut active = 0;
                for (at, delta) in boundaries {
                    let before = active > 0;
                    active += delta;
                    if before != (active > 0) {
                        expected.push((at, bit(active > 0)));
                    }
                }
                assert_eq!(
                    session
                        .drain_ca_outputs()
                        .into_iter()
                        .map(|o| (o.at.0, o.value))
                        .collect::<Vec<_>>(),
                    expected
                );
            }
        }
    }
    assert_eq!(
        cells.len(),
        27,
        "3 command classes × 3 edge masks × 3 spacing patterns"
    );
    assert_eq!(
        levels.len(),
        4,
        "actual randomized ARFU/V must include both levels"
    );
}
