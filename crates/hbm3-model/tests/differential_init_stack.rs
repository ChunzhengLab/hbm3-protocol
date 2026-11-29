//! Synthetic initialization/stack differential tests. Source oracle: JESD238B.01
//! §§3/3.1, 4.1/4.3, Table 7, Tables 30/31, §5, §6.6.2 and docs/standards-and-limits.md and docs/architecture.md.
//! Encoding below is transcribed from differential.rs, never from Catalog.
//! Physical setup/hold, CK/WDQS and initial PDX drive qualification have no
//! normalized-command equivalent. Logical protocol timestamps remain unshifted.
//! No core planner, evaluate/query, checker or encoder is used as an oracle.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup},
    device::Observation,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    lifecycle::{InitAction, InitState},
    memory::{Beat, BurstAddress},
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    stack::{Stack, StackBatch, StackEvent, StackFact, StackInput},
    types::{SimDuration, SimTime},
};
use std::collections::{BTreeMap, BTreeSet};

const CK: u64 = 1_000_000;
const UI: u64 = CK / 4;
/// Synthetic tWDQS2DQ_I (Table 92): the pin path latches a WRITE beat this
/// long after its WDQS edge, where the command path receives it at the edge.
/// Resets are placed outside (edge, latch), where only the pin path has
/// not yet seen the beat.
const LATCH: u64 = 150_000;
/// CA and DQ are driven this long before their sampling edge (setup 10 ps).
const LEAD: u64 = 20_000;
/// Density code 0000 (Table 4): 16 banks, 13 row bits, no SID; 5 column bits.
const BANKS: u64 = 16;

fn profile(text: &str) -> Config {
    serde_json::from_str(text).unwrap()
}

/// One logical command at a CK edge; WRITE carries its eight beats.
#[derive(Clone, Debug)]
struct Step {
    at: u64,
    command: Command,
    data: Option<[u32; 8]>,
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

/// Table 30 row-bus levels per edge (rising at `at`, then falling, rising).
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
        Command::Precharge { bank } => {
            let ba = u32::from(bank.bank);
            vec![[
                H,
                Lo,
                Lo,
                pc(bank.pc),
                V,
                V,
                b(ba, 0),
                b(ba, 1),
                b(ba, 2),
                b(ba, 3),
            ]]
        }
        Command::PrechargeAll { pc: p } => vec![[H, Lo, H, pc(p), V, V, V, V, V, V]],
        Command::RefreshAll { pc: p } => vec![[H, H, Lo, pc(p), V, V, V, V, Lo, V]],
        Command::RefreshManagementAll { pc: p } => vec![[H, H, Lo, pc(p), V, V, V, V, H, V]],
        Command::RefreshBank { bank } | Command::RefreshManagementBank { bank } => {
            let ba = u32::from(bank.bank);
            let rfm = B(matches!(command, Command::RefreshManagementBank { .. }));
            vec![[
                Lo,
                Lo,
                rfm,
                pc(bank.pc),
                V,
                V,
                b(ba, 0),
                b(ba, 1),
                b(ba, 2),
                b(ba, 3),
            ]]
        }
        // PDE (and its hold, decoded as the SR hold inside self refresh) and
        // SRE occupy a rising and the following falling edge.
        Command::PowerDownEnter | Command::SelfRefreshHold => {
            vec![[Lo, H, Lo, H, V, V, V, V, V, V]; 2]
        }
        Command::SelfRefreshEnter => vec![[Lo, H, Lo, Lo, V, V, V, V, V, V]; 2],
        Command::PowerDownExit | Command::SelfRefreshExit => {
            vec![[H, H, H, H, V, V, V, V, V, V]]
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

/// Low-power stays: after tCPDED (10 cycles with the synthetic profiles) the
/// AWORD keeps valid levels with R0 LOW until tCKPDE/tCKSRE (11 cycles);
/// from then to the exit only R0 is an active receiver (Tables 40/41) and
/// the other AWORD inputs are X.
fn low_power(trace: &[Step]) -> Vec<(u64, u64)> {
    let mut out = vec![];
    let mut entry = None;
    for step in trace {
        match step.command {
            Command::PowerDownEnter | Command::SelfRefreshEnter if entry.is_none() => {
                entry = Some(step.at);
            }
            Command::PowerDownExit | Command::SelfRefreshExit => {
                if let Some(at) = entry.take() {
                    out.push((at + 10 * CK, step.at));
                }
            }
            _ => {}
        }
    }
    out
}

type Drives = BTreeMap<u64, Vec<PinDrive>>;
/// Pin drives for a trace: CK from `CK` to `end`; CA at every edge (NOP
/// unless a command; V positions random, APAR and ARFU valid LOW); WDQS
/// trains and DQ beats for WRITE (first WDQS edge at T + (WL-1) tCK, data on
/// edges 4..11, section 6.3.3.3) with the DQ released after the last beat's
/// hold, and the controller WDQS train for READ (20 edges from
/// T + (RL-2) tCK, section 6.3.3.2).
fn encode(trace: &[Step], wl: u64, rl: u64, end: u64, v_seed: u64) -> Drives {
    let mut rng = Rng::new(v_seed);
    let mut e: BTreeMap<u64, BTreeMap<String, Logic>> = BTreeMap::new();
    let mut put = |at: u64, pin: String, v: Logic| {
        e.entry(at).or_default().insert(pin, v);
    };
    let level = |b: bool| if b { Logic::One } else { Logic::Zero };
    put(0, "CK_t".into(), Logic::Zero);
    put(0, "CK_c".into(), Logic::One);
    for pc in 0..2 {
        put(0, format!("WDQS{pc}_t"), Logic::Zero);
        put(0, format!("WDQS{pc}_c"), Logic::One);
    }
    let mut rows: BTreeMap<u64, [L; 10]> = BTreeMap::new();
    let mut columns: BTreeMap<u64, [L; 8]> = BTreeMap::new();
    for step in trace {
        for (i, levels) in row_edges(&step.command).into_iter().enumerate() {
            rows.insert(step.at + i as u64 * CK / 2, levels);
        }
        for (i, levels) in column_edges(&step.command).into_iter().enumerate() {
            columns.insert(step.at + i as u64 * CK / 2, levels);
        }
        let (pc, first, edges, data) = match step.command {
            Command::Write { bank, .. } | Command::WriteAuto { bank, .. } => {
                (bank.pc, step.at + (wl - 1) * CK, 16, step.data)
            }
            Command::Read { bank, .. } | Command::ReadAuto { bank, .. } => {
                (bank.pc, step.at + (rl - 2) * CK, 20, None)
            }
            _ => continue,
        };
        for i in 0..edges {
            let at = first + i * UI;
            put(at, format!("WDQS{pc}_t"), level(i % 2 == 0));
            put(at, format!("WDQS{pc}_c"), level(i % 2 != 0));
        }
        put(first + edges * UI, format!("WDQS{pc}_t"), Logic::Zero);
        put(first + edges * UI, format!("WDQS{pc}_c"), Logic::One);
        if let Some(beats) = data {
            // Release after the last beat's hold (direction handover); a
            // following seamless WRITE's first beat overrides it.
            for bit in 0..32 {
                put(
                    first + 12 * UI - LEAD,
                    format!("DQ{}", u32::from(pc) * 32 + bit),
                    Logic::Z,
                );
            }
            for (i, value) in beats.iter().enumerate() {
                let at = first + (i as u64 + 4) * UI - LEAD;
                for bit in 0..32 {
                    put(
                        at,
                        format!("DQ{}", u32::from(pc) * 32 + bit),
                        level(value >> bit & 1 != 0),
                    );
                }
            }
        }
    }
    let stays = low_power(trace);
    for half in 2..=2 * end / CK {
        let at = half * CK / 2;
        let rising = half % 2 == 0;
        let row = rows.get(&at).copied().unwrap_or_else(rnop);
        let column = columns.get(&at).copied().unwrap_or_else(|| cnop(rising));
        let stay = stays.iter().find(|(from, to)| at >= *from && at < *to);
        let asleep = stay.is_some_and(|(from, _)| at >= from + CK);
        let row = if stay.is_some() {
            [L::Lo, L::H, L::Lo, L::H, L::V, L::V, L::V, L::V, L::V, L::V]
        } else {
            row
        };
        let mut resolve = |l: L| match l {
            L::H => Logic::One,
            L::Lo => Logic::Zero,
            L::B(v) => level(v),
            L::V => level(rng.bit()),
        };
        for (i, l) in row.into_iter().enumerate() {
            let v = if asleep && i != 0 {
                Logic::X
            } else {
                resolve(l)
            };
            put(at - LEAD, format!("R{i}"), v);
        }
        for (i, l) in column.into_iter().enumerate() {
            let v = if asleep { Logic::X } else { resolve(l) };
            put(at - LEAD, format!("C{i}"), v);
        }
        for pin in ["APAR", "ARFU"] {
            put(
                at - LEAD,
                pin.into(),
                if asleep { Logic::X } else { Logic::Zero },
            );
        }
        put(at, "CK_t".into(), level(rising));
        put(at, "CK_c".into(), level(!rising));
    }
    e.into_iter()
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

const INIT3: u64 = 4_000_000 * CK;
const MRS: [(u8, u8); 13] = [
    (0, 0),
    (1, 4),
    (2, 6),
    (3, 10),
    (4, 20),
    (5, 4),
    (6, 0x12),
    (7, 0),
    (8, 0),
    (9, 0),
    (11, 0),
    (14, 0),
    (15, 0),
];
fn config(reset: bool) -> Config {
    let mut c = profile(include_str!("../../../profiles/synthetic-pin-powerup.json"));
    c.wsp = None;
    c.features.retain(|f| f != "mbist");
    c.features.push("auto_precharge".into());
    c.auto_precharge = profile(include_str!("../../../profiles/synthetic-ap.json")).auto_precharge;
    c.startup = if reset {
        Startup::Reset
    } else {
        Startup::Preinitialized
    };
    assert_eq!(format!("{:?}", c.violation_policy), "StrictStop");
    c
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic; Table 7 / Tables 30,31".into(),
    )
    .unwrap()
}
fn drive(e: &mut Drives, at: u64, pin: impl Into<String>, value: Logic) {
    let pin = pin.into();
    let ds = e.entry(at).or_default();
    ds.retain(|d| d.pin != pin);
    ds.push(PinDrive {
        pin,
        driver: Driver::Controller,
        value,
    });
}
fn step(at: u64, command: Command) -> Step {
    Step {
        at,
        command,
        data: None,
    }
}
fn init(at: u64, action: InitAction) -> Step {
    step(at, Command::Initialize { action })
}
fn batch(at: u64) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
/// Every normalized input has a stable index. Resets cancel future data inputs
/// in this stimulus too: supplying a beat to a cancelled transfer is a different test.
fn batches(trace: &[Step], reset_at: Option<u64>) -> BTreeMap<u64, InputBatch> {
    let mut out = BTreeMap::new();
    for (n, s) in trace.iter().enumerate() {
        let id = format!("input{n}");
        out.entry(s.at)
            .or_insert_with(|| batch(s.at))
            .commands
            .push(CommandInput {
                id: id.clone(),
                command: s.command.clone(),
            });
        if let Some(beats) = s.data {
            for (i, value) in beats.into_iter().enumerate() {
                let at = s.at + 4 * CK + i as u64 * UI;
                if reset_at.is_some_and(|r| s.at < r && at >= r) {
                    continue;
                }
                out.entry(at)
                    .or_insert_with(|| batch(at))
                    .writes
                    .push(WriteInput {
                        transfer: id.clone(),
                        index: i as u8,
                        beat: Beat {
                            value,
                            known_mask: u32::MAX,
                            ..Default::default()
                        },
                        raw: None,
                    });
            }
        }
    }
    out
}
fn run_command(
    c: &Config,
    trace: &[Step],
    until: u64,
    reset: Option<u64>,
) -> (Simulator, Vec<Observation>, Result<(), String>) {
    let mut s = Simulator::new(c.clone().validate().unwrap());
    for b in batches(trace, reset).into_values() {
        s.enqueue_batch(b).unwrap();
    }
    let result = s.run_until(SimTime(until));
    let log = s.drain_observations();
    (s, log, result)
}
fn run_pins(
    c: &Config,
    drives: &Drives,
    until: u64,
    power: bool,
) -> (ActPinSession, Vec<Observation>, Result<(), String>) {
    let mut s = session(c.clone());
    let mut log = vec![];
    let mut result = Ok(());
    for (&at, ds) in drives.range(..=until) {
        let mut previous = None;
        let mut spins = 0;
        while let Some(next) = s.next_completion().filter(|n| n.0 < at) {
            assert!(
                previous.is_none_or(|p| next > p),
                "repeated completion {next:?} before {at}"
            );
            previous = Some(next);
            spins += 1;
            assert!(spins < 1000, "completion loop {next:?} before input {at}");
            result = s.advance(next, &[]);
            log.extend(s.drain_observations());
            if result.is_err() {
                return (s, log, result);
            }
        }
        result = s.advance_with_power(SimTime(at), ds, &[], &[], power && at == 0);
        log.extend(s.drain_observations());
        if result.is_err() {
            return (s, log, result);
        }
    }
    if drives
        .range(..=until)
        .next_back()
        .is_none_or(|(at, _)| *at < until)
    {
        result = s.advance(SimTime(until), &[]);
        log.extend(s.drain_observations());
    }
    (s, log, result)
}
/// Actual state changes only; ClockStatic/PDE/StartClock emit redundant state
/// notifications, which are separately checked by input-index acceptance below.
fn transitions(log: &[Observation], initial: InitState) -> Vec<(u64, String)> {
    let mut previous = format!("{initial:?}");
    let mut out = vec![];
    for o in log
        .iter()
        .filter(|o| o.kind == "InitializationStateChanged")
    {
        if o.detail != previous {
            previous.clone_from(&o.detail);
            out.push((o.at.0, previous.clone()));
        }
    }
    out
}
/// Match each input by (first protocol time, command), never deduplicate IDs.
/// InitAction is the initialization API's acceptance receipt (it does not emit
/// CommandCommitted). Extra mission commits are forbidden as well.
fn receipts(trace: &[Step], log: &[Observation], command_path: bool) {
    let mut used = BTreeSet::new();
    for (n, input) in trace.iter().enumerate() {
        let matches: Vec<_> = log
            .iter()
            .enumerate()
            .filter(|(_, o)| {
                if let Command::Initialize { action } = &input.command {
                    o.kind == "InitializationAction"
                        && o.at.0 == input.at
                        && serde_json::from_str::<InitAction>(&o.detail).is_ok_and(|a| a == *action)
                } else {
                    o.kind == "CommandCommitted"
                        && o.command
                            .as_ref()
                            .is_some_and(|r| r.start.0 == input.at && r.command == input.command)
                }
            })
            .collect();
        assert_eq!(
            matches.len(),
            1,
            "input {n}: {input:?}; matching receipts {matches:?}"
        );
        let (index, receipt) = matches[0];
        assert!(used.insert(index), "receipt reused by input {n}");
        if command_path {
            assert_eq!(receipt.id, format!("input{n}"));
        }
    }
    for (index, o) in log
        .iter()
        .enumerate()
        .filter(|(_, o)| o.kind == "CommandCommitted")
    {
        if o.command
            .as_ref()
            .is_some_and(|r| matches!(r.command, Command::RowNop | Command::ColumnNop))
        {
            continue;
        }
        assert!(used.contains(&index), "extra commit {o:?}");
    }
}
/// Operation identity retained in every logical observation. The only omitted
/// fact dependency is PhysicalEdges: normalized input has no pin-edge receipts.
fn logical(log: &[Observation]) -> Vec<(u64, String, String, String)> {
    let ids: BTreeMap<_, _> = log
        .iter()
        .filter(|o| o.kind == "CommandCommitted")
        .filter_map(|o| {
            o.command
                .as_ref()
                .map(|r| (o.id.clone(), format!("{}:{:?}", r.start.0, r.command)))
        })
        .collect();
    let mut out = vec![];
    for o in log {
        if o.command
            .as_ref()
            .is_some_and(|r| matches!(r.command, Command::RowNop | Command::ColumnNop))
        {
            continue;
        }
        let detail = match o.kind.as_str() {
            "CommandCommitted" => format!("{:?}", o.command),
            "FactConfirmed" => {
                let (key, mut fact): (hbm3_model::contracts::FactKey, hbm3_model::contracts::Fact) =
                    serde_json::from_str(&o.detail).unwrap();
                fact.dependencies.retain(|d| {
                    !matches!(d, hbm3_model::contracts::Dependency::PhysicalEdges { .. })
                });
                {
                    let mut value = serde_json::to_value((key, fact)).unwrap();
                    normalize_references(&mut value, &ids);
                    value.to_string()
                }
            }
            "ReadBeatProduced" | "WriteBeatCommitted" => format!("{:?}:{:?}", o.index, o.beat),
            "AutoPrechargeStarted"
            | "ModeRegisterChanged"
            | "FunctionalResetStarted"
            | "OperationCancelled" => o.detail.clone(),
            _ => continue,
        };
        // CommandRecord includes its path-specific id. Keep all its timing and
        // command fields by replacing just that id in the serialized value.
        let detail = if o.kind == "CommandCommitted" {
            let mut record = serde_json::to_value(o.command.as_ref().unwrap()).unwrap();
            record.as_object_mut().unwrap().remove("id");
            record.to_string()
        } else {
            detail
        };
        out.push((
            o.at.0,
            o.kind.clone(),
            ids.get(&o.id).cloned().unwrap_or_default(),
            detail,
        ));
    }
    out.sort();
    out
}
fn normalize_references(value: &mut serde_json::Value, ids: &BTreeMap<String, String>) {
    match value {
        serde_json::Value::Object(o) => {
            for (k, v) in o {
                if k == "operation"
                    && let Some(id) = v.as_str().and_then(|s| ids.get(s))
                {
                    *v = serde_json::Value::String(id.clone());
                }
                normalize_references(v, ids);
            }
        }
        serde_json::Value::Array(a) => {
            for v in a {
                normalize_references(v, ids);
            }
        }
        _ => {}
    }
}
fn compare_logs(a: &[Observation], b: &[Observation]) {
    let a_projection = logical(a);
    let b_projection = logical(b);
    for (i, (x, y)) in a_projection.iter().zip(&b_projection).enumerate() {
        assert_eq!(x, y, "projection item {i}");
    }
    assert_eq!(a_projection.len(), b_projection.len());
    for log in [a, b] {
        assert!(
            !log.iter().any(|o| matches!(
                o.kind.as_str(),
                "DataBusContention" | "Violation" | "Diagnostic"
            )),
            "unexpected diagnostic"
        );
    }
}
fn compare_state(a: &Simulator, b: &ActPinSession, addresses: &[BurstAddress]) {
    assert_eq!(a.inspect().initialization, b.inspect_core().initialization);
    for pc in 0..2 {
        for bank in 0..BANKS as u8 {
            let key = BankKey { pc, sid: 0, bank };
            assert_eq!(a.bank(key), b.bank(key), "{key:?}");
        }
    }
    for mr in 0..16 {
        assert_eq!(a.mode_register(mr), b.mode_register(mr), "MR{mr}");
    }
    for address in addresses {
        assert_eq!(
            a.read_memory(*address),
            b.read_memory(*address),
            "{address:?}"
        );
    }
    assert!(a.inspect().diagnostics.is_empty());
    assert!(b.inspect_core().diagnostics.is_empty());
}
#[derive(Clone)]
struct Initialization {
    trace: Vec<Step>,
    drives: Drives,
    release: u64,
    exit: u64,
    ready: u64,
    end: u64,
}
/// Sparse waiting is intentional: elapsed 4 ms is not fabricated CK evidence.
/// MR order and payload vary with a fixed seed. All 13 supported registers are
/// explicitly programmed, followed by another MR to test postponement of Ready.
fn initialization(cold: bool, reset: u64, seed: u64) -> Initialization {
    let release = (reset + if cold { 200_000 * CK } else { 1000 * CK }).div_ceil(CK) * CK;
    let exit = release + INIT3;
    let origin = exit - 12 * CK;
    let mut rng = Rng::new(seed);
    let mut registers = MRS.to_vec();
    for i in (1..registers.len()).rev() {
        let j = rng.next((i + 1) as u64) as usize;
        registers.swap(i, j);
    }
    let mut mission: Vec<_> = registers
        .into_iter()
        .enumerate()
        .map(|(i, (address, value))| {
            step(
                200 * CK + 12 * CK + i as u64 * 4 * CK,
                Command::ModeRegisterSet { address, value },
            )
        })
        .collect();
    mission.push(step(
        264 * CK,
        Command::ModeRegisterSet {
            address: 6,
            value: 0x12,
        },
    ));
    // Last MRS 252 ns after PDX, tMOD=10 ns; independent from observed Ready.
    let ready = exit + 262 * CK;
    let end = ready + 100 * CK;
    let local_end = end - origin;
    let mut drives: Drives = encode(&mission, 4, 6, local_end, seed)
        .into_iter()
        .map(|(at, ds)| (origin + at, ds))
        .collect();
    // The encoder's zero-time idle setup belongs to the earlier static/reset
    // input; it cannot introduce an extra static-clock event just before start.
    drives.remove(&origin);
    for (&at, ds) in drives.iter_mut().filter(|(at, _)| **at < exit + CK - LEAD) {
        for d in ds {
            if let Some(i) = d
                .pin
                .strip_prefix('R')
                .and_then(|x| x.parse::<usize>().ok())
                && i < 4
            {
                d.value = if at < exit - LEAD && i % 2 == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                };
            }
            if matches!(d.pin.as_str(), "C0" | "C1" | "C2") {
                d.value = Logic::One;
            }
        }
    }
    drive(&mut drives, reset, "RESET_n", Logic::Zero);
    drive(&mut drives, reset, "WRST_n", Logic::Zero);
    drive(&mut drives, reset, "CK_t", Logic::X);
    drive(&mut drives, reset, "CK_c", Logic::X);
    for pc in 0..2 {
        drive(&mut drives, reset, format!("WDQS{pc}_t"), Logic::Zero);
        drive(&mut drives, reset, format!("WDQS{pc}_c"), Logic::One);
    }
    drive(&mut drives, release - 10 * CK, "CK_t", Logic::Zero);
    drive(&mut drives, release - 10 * CK, "CK_c", Logic::One);
    drive(&mut drives, release, "RESET_n", Logic::One);
    for (i, v) in [Logic::Zero, Logic::One, Logic::Zero, Logic::One]
        .into_iter()
        .enumerate()
    {
        drive(&mut drives, release + CK, format!("R{i}"), v);
    }
    for i in 0..3 {
        drive(&mut drives, release + CK, format!("C{i}"), Logic::One);
    }
    let mut trace = vec![
        init(
            reset,
            if cold {
                InitAction::PowerStable {
                    reset_low: true,
                    wrst_low: true,
                }
            } else {
                InitAction::FunctionalReset { wrst_low: true }
            },
        ),
        init(release - 10 * CK, InitAction::ClockStatic),
        init(release, InitAction::ReleaseReset),
        init(release + CK, InitAction::DrivePdeCnop),
        init(exit - 11 * CK, InitAction::StartClock),
        init(exit, InitAction::ExitPowerDown { wdqs_static: true }),
    ];
    trace.extend(mission.drain(..).map(|mut s| {
        s.at += origin;
        s
    }));
    trace.push(init(ready, InitAction::Complete));
    Initialization {
        trace,
        drives,
        release,
        exit,
        ready,
        end,
    }
}
/// Generate two PC-local WRITE->READ loops. Wide time margins are deliberate;
/// initialization/reset boundaries are covered in dedicated tests below.
fn rw(at: u64, seed: u64) -> (Vec<Step>, Vec<BurstAddress>) {
    let mut rng = Rng::new(seed);
    let mut trace = vec![];
    let mut addresses = vec![];
    for pc in 0..2 {
        let bank = BankKey {
            pc,
            sid: 0,
            bank: rng.next(16) as u8,
        };
        let row = rng.next(8192) as u32;
        let column = rng.next(32) as u8;
        let t = at + u64::from(pc) * 2 * CK;
        trace.push(step(t, Command::Activate { bank, row }));
        trace.push(Step {
            at: t + 12 * CK,
            command: Command::Write { bank, column },
            data: Some(std::array::from_fn(|_| rng.next(1 << 32) as u32)),
        });
        trace.push(step(t + 36 * CK, Command::ReadAuto { bank, column }));
        addresses.push(BurstAddress {
            channel: 0,
            pc,
            sid: 0,
            bank: bank.bank,
            row,
            column,
        });
    }
    trace.sort_by_key(|s| s.at);
    (trace, addresses)
}
fn add_mission(f: &mut Initialization, trace: &[Step], seed: u64) {
    let origin = f.exit - 12 * CK;
    let local: Vec<_> = f
        .trace
        .iter()
        .chain(trace)
        .filter(|s| !matches!(s.command, Command::Initialize { .. }))
        .map(|s| Step {
            at: s.at - origin,
            command: s.command.clone(),
            data: s.data,
        })
        .collect();
    let replacement = encode(&local, 4, 6, f.end - origin + 2 * CK, seed);
    f.drives.retain(|at, _| *at < f.exit + CK);
    f.drives.extend(
        replacement
            .into_iter()
            .filter(|(at, _)| origin + at >= f.exit + CK)
            .map(|(at, ds)| (at + origin, ds)),
    );
    f.trace.extend_from_slice(trace);
    f.trace.sort_by_key(|s| s.at);
}
fn assert_reads(trace: &[Step], log: &[Observation]) -> usize {
    let mut count = 0;
    for read in trace
        .iter()
        .filter(|s| matches!(s.command, Command::Read { .. } | Command::ReadAuto { .. }))
    {
        let (Command::Read { bank, column } | Command::ReadAuto { bank, column }) = read.command
        else {
            unreachable!()
        };
        let write = trace.iter().rev().find(|s| s.at < read.at && matches!(s.command,
            Command::Write { bank:b,column:c } | Command::WriteAuto { bank:b,column:c } if b==bank && c==column)).unwrap();
        let id = log
            .iter()
            .find(|o| {
                o.kind == "CommandCommitted"
                    && o.command
                        .as_ref()
                        .is_some_and(|r| r.start.0 == read.at && r.command == read.command)
            })
            .unwrap()
            .id
            .clone();
        let beats: Vec<_> = log
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced" && o.id == id)
            .collect();
        assert_eq!(beats.len(), 8);
        for (i, o) in beats.iter().enumerate() {
            assert_eq!(o.at.0, read.at + 6 * CK + i as u64 * UI);
            assert_eq!(o.index, Some(i as u8));
            assert_eq!(o.beat.unwrap().value, write.data.unwrap()[i]);
            assert_eq!(o.beat.unwrap().known_mask, u32::MAX);
            count += 1;
        }
    }
    count
}
#[test]
fn cold_start_full_mrs_postpones_ready_and_generated_dual_pc_write_read() {
    let mut coverage = BTreeSet::new();
    let mut read_count = 0;
    for seed in [7, 19] {
        let mut f = initialization(true, 0, seed);
        let (rw, addresses) = rw(f.ready + 2 * CK, seed);
        add_mission(&mut f, &rw, seed);
        let c = config(true);
        let (a, al, ar) = run_command(&c, &f.trace, f.end, None);
        ar.unwrap();
        let (b, bl, br) = run_pins(&c, &f.drives, f.end, true);
        br.unwrap();
        receipts(&f.trace, &al, true);
        receipts(&f.trace, &bl, false);
        compare_logs(&al, &bl);
        compare_state(&a, &b, &addresses);
        let expected = vec![
            (0, "ResetHeld".into()),
            (f.release, "PrechargedPowerDown".into()),
            (f.exit, "AwaitMrs".into()),
            (f.ready, "Ready".into()),
        ];
        assert_eq!(transitions(&al, InitState::Unpowered), expected);
        assert_eq!(transitions(&bl, InitState::Unpowered), expected);
        for s in &f.trace {
            if let Command::ModeRegisterSet { address, value } = s.command {
                assert_eq!(a.mode_register(address).unwrap(), Some(value));
                coverage.insert(format!("mr{address}"));
            }
        }
        for o in bl.iter().filter(|o| o.kind == "ReadBeatProduced") {
            let committed = bl
                .iter()
                .find(|c| c.kind == "CommandCommitted" && c.id == o.id)
                .unwrap();
            if let Command::ReadAuto { bank, .. } = committed.command.as_ref().unwrap().command {
                coverage.insert(format!("pc{}", bank.pc));
            }
        }
        read_count += assert_reads(&rw, &al);
        assert_reads(&rw, &bl);
    }
    assert_eq!(coverage.len(), 15);
    assert_eq!(read_count, 32);
}
#[test]
fn functional_reset_cancels_read_write_ap_then_reinitializes_and_reads_new_data() {
    // Offsets from beat 3's WDQS edge: before it (neither path has the
    // beat), 1 fs after its latch (within the hold; both retain it), and
    // 1 fs after beat 4's latch (beat 3 confirmed; its confirmation, 250 ps
    // after its edge, coincides with beat 4's edge).
    for offset in [-1i64, LATCH as i64 + 1, (UI + LATCH) as i64 + 1] {
        let c = config(false);
        let (mut before, mut addresses) = rw(2 * CK, 31);
        // PC1 READ with AP is in flight, PC0 WRITE with AP starts two CK
        // later. Both first data beats occur at 46 ns. Reset around UI3.
        before.retain(|s| !matches!(s.command,Command::ReadAuto {bank,..} if bank.pc==0));
        let pc0 = addresses[0];
        before.push(Step {
            at: 42 * CK,
            command: Command::WriteAuto {
                bank: BankKey {
                    pc: 0,
                    sid: 0,
                    bank: pc0.bank,
                },
                column: pc0.column,
            },
            data: Some([0x1234; 8]),
        });
        before.sort_by_key(|s| s.at);
        let reset = (46 * CK + 3 * UI).checked_add_signed(offset).unwrap();
        let mut f = initialization(false, reset, 31);
        let (after, aa) = rw(f.ready + 2 * CK, 43);
        addresses.extend(aa);
        add_mission(&mut f, &after, 43);
        let mut ds = encode(&before, 4, 6, 50 * CK, 17);
        ds.retain(|at, _| *at < reset);
        drive(&mut ds, 0, "RESET_n", Logic::One);
        drive(&mut ds, 0, "WRST_n", Logic::Zero);
        // Controller releases DQ after cancellation; no abandoned transfer
        // is allowed to contend with post-initialization data.
        for bit in 0..64 {
            drive(&mut f.drives, reset, format!("DQ{bit}"), Logic::Z);
        }
        ds.extend(f.drives.clone());
        let mut trace = before.clone();
        trace.extend(f.trace.clone());
        let (a, al, ar) = run_command(&c, &trace, f.end, Some(reset));
        ar.unwrap();
        let (b, bl, br) = run_pins(&c, &ds, f.end, false);
        br.unwrap();
        receipts(&trace, &al, true);
        receipts(&trace, &bl, false);
        compare_logs(&al, &bl);
        compare_state(&a, &b, &addresses);
        let expected = vec![
            (reset, "ResetHeld".into()),
            (f.release, "PrechargedPowerDown".into()),
            (f.exit, "AwaitMrs".into()),
            (f.ready, "Ready".into()),
        ];
        assert_eq!(transitions(&al, InitState::Ready), expected);
        assert_eq!(transitions(&bl, InitState::Ready), expected);
        for log in [&al, &bl] {
            for input in before.iter().filter(|s| s.at >= 40 * CK) {
                let id = &log
                    .iter()
                    .find(|o| {
                        o.kind == "CommandCommitted"
                            && o.command.as_ref().is_some_and(|r| {
                                r.start.0 == input.at && r.command == input.command
                            })
                    })
                    .unwrap()
                    .id;
                assert_eq!(
                    log.iter()
                        .filter(|o| &o.id == id
                            && o.kind == "OperationCancelled"
                            && o.at.0 == reset)
                        .count(),
                    1
                );
                assert!(
                    !log.iter().any(|o| &o.id == id
                        && o.at.0 >= reset
                        && matches!(
                            o.kind.as_str(),
                            "ReadBeatProduced"
                                | "WriteBeatCommitted"
                                | "AutoPrechargeStarted"
                                | "FactConfirmed"
                        )),
                    "cancelled operation resurrected"
                );
            }
            let old_read: Vec<_> = log
                .iter()
                .filter(|o| o.kind == "ReadBeatProduced" && o.at.0 < f.ready)
                .collect();
            // PC1's READ beats come every UI from 46 ns; those before the
            // reset are delivered.
            let delivered = (0..8u64).filter(|k| 46 * CK + k * UI < reset).count();
            assert_eq!(old_read.len(), delivered);
            assert!(old_read.iter().all(|o| o.at.0 < reset));
            assert_eq!(assert_reads(&after, log), 16);
        }
    }
}
/// Boundary mutations retain the SAME logical schedule on both interfaces.
/// tINIT4 actual-drive qualification and explicit Complete have separate tests
/// because only one interface can express those particular inputs.
#[test]
fn initialization_boundaries_before_at_after() {
    let mut covered = BTreeSet::new();
    for cold in [true, false] {
        for boundary in ["reset", "static", "pde", "exit", "mrs"] {
            for delta in [-1i64, 0, 1] {
                let reset = 0;
                let mut f = initialization(cold, reset, 7);
                let (old, new, action, rule, until) = match boundary {
                    "reset" => {
                        let old = f.release;
                        let new = old.checked_add_signed(delta).unwrap();
                        (
                            old,
                            new,
                            Some(InitAction::ReleaseReset),
                            "tINIT1/tPW_RESET",
                            new + CK / 4,
                        )
                    }
                    "static" => {
                        let old = f.release - 10 * CK;
                        let new = old.checked_add_signed(-delta).unwrap();
                        (
                            old,
                            new,
                            Some(InitAction::ClockStatic),
                            "tINIT2",
                            f.release + CK / 4,
                        )
                    }
                    "pde" => {
                        let old = f.release + CK;
                        let new = (f.exit - 13 * CK).checked_add_signed(-delta).unwrap();
                        (
                            old,
                            new,
                            Some(InitAction::DrivePdeCnop),
                            "tINIT7",
                            f.exit - 11 * CK + CK / 4,
                        )
                    }
                    "exit" => {
                        let old = f.release;
                        let new = old.checked_add_signed(-delta * CK as i64).unwrap();
                        (
                            old,
                            new,
                            Some(InitAction::ReleaseReset),
                            "tINIT3",
                            f.exit + CK / 4,
                        )
                    }
                    _ => {
                        let old = f.exit + 200 * CK;
                        let new = old.checked_add_signed(delta * CK as i64).unwrap();
                        (old, new, None, "initialization", f.exit + 202 * CK)
                    }
                };
                // For tINIT3, avoid an unrelated reset/static minimum when release
                // moves one cycle earlier. Both bounds have a large independent margin.
                if boundary == "exit" {
                    let static_at = f.release - 10 * CK;
                    let ds = f.drives.remove(&static_at).unwrap();
                    f.drives.insert(static_at - 2 * CK, ds);
                    f.trace
                        .iter_mut()
                        .find(|s| {
                            matches!(
                                s.command,
                                Command::Initialize {
                                    action: InitAction::ClockStatic
                                }
                            )
                        })
                        .unwrap()
                        .at -= 2 * CK;
                    {
                        // Give release an independent reset-width margin
                        // Reset minimum is met by extending the base release/exit wait,
                        // while retaining the requested relative tINIT3 offset.
                        for s in &mut f.trace {
                            if s.at > 0 {
                                s.at += 2 * CK;
                            }
                        }
                        f.drives = f
                            .drives
                            .into_iter()
                            .map(|(t, d)| (if t > 0 { t + 2 * CK } else { t }, d))
                            .collect();
                    }
                }
                let shift = if boundary == "exit" { 2 * CK } else { 0 };
                if let Some(action) = action {
                    f.trace
                        .iter_mut()
                        .find(|s| matches!(&s.command,Command::Initialize {action:a} if *a==action))
                        .unwrap()
                        .at = new + shift;
                    let ds = f.drives.remove(&(old + shift)).unwrap();
                    for d in ds {
                        drive(&mut f.drives, new + shift, d.pin, d.value);
                    }
                } else {
                    f.trace
                        .iter_mut()
                        .find(|s| {
                            s.at == old && matches!(s.command, Command::ModeRegisterSet { .. })
                        })
                        .unwrap()
                        .at = new;
                    for half in [0, CK / 2] {
                        let ds = f.drives.get_mut(&(old + half - LEAD)).unwrap();
                        let moved: Vec<_> = ds
                            .iter()
                            .filter(|d| d.pin.starts_with('C') && !d.pin.starts_with("CK"))
                            .cloned()
                            .collect();
                        ds.retain(|d| !moved.iter().any(|m| m.pin == d.pin));
                        for i in 0..8 {
                            drive(
                                &mut f.drives,
                                old + half - LEAD,
                                format!("C{i}"),
                                Logic::One,
                            );
                        }
                        for d in moved {
                            drive(&mut f.drives, new + half - LEAD, d.pin, d.value);
                        }
                    }
                }
                f.trace.sort_by_key(|s| s.at);
                let until = until + shift;
                f.trace.retain(|s| s.at <= until);
                let c = config(cold);
                let (_, al, ar) = run_command(&c, &f.trace, until, None);
                let (_, bl, br) = run_pins(&c, &f.drives, until, cold);
                if delta < 0 {
                    let a = ar.unwrap_err();
                    let b = br.unwrap_err();
                    assert!(a.contains(rule), "{cold} {boundary}: {a}");
                    assert!(b.contains(rule), "{cold} {boundary}: {b}");
                    // All earlier inputs accepted exactly once; failing action must
                    // have neither an acceptance receipt nor later state transition.
                    let rejected = f.trace.last().unwrap();
                    let prior = &f.trace[..f.trace.len() - 1];
                    receipts(prior, &al, true);
                    receipts(prior, &bl, false);
                    assert!(!al.iter().chain(&bl).any(|o| {
                        o.at.0 == rejected.at
                            && (o.kind == "InitializationAction"
                                || o.kind == "CommandCommitted"
                                    && o.command
                                        .as_ref()
                                        .is_some_and(|r| r.command == rejected.command))
                    }));
                    covered.insert((cold, boundary, "rejected"));
                } else {
                    ar.unwrap_or_else(|e| panic!("{cold} {boundary} {delta}: command {e}"));
                    br.unwrap_or_else(|e| panic!("{cold} {boundary} {delta}: pins {e}"));
                    receipts(&f.trace, &al, true);
                    receipts(&f.trace, &bl, false);
                    assert_eq!(
                        transitions(
                            &al,
                            if cold {
                                InitState::Unpowered
                            } else {
                                InitState::Ready
                            }
                        ),
                        transitions(
                            &bl,
                            if cold {
                                InitState::Unpowered
                            } else {
                                InitState::Ready
                            }
                        )
                    );
                    covered.insert((cold, boundary, if delta == 0 { "at" } else { "after" }));
                }
            }
        }
    }
    assert_eq!(covered.len(), 30);
}
#[test]
fn physical_initial_pdx_drive_boundary_is_not_the_later_sample_boundary() {
    for delta in [-1i64, 0, 1] {
        let mut f = initialization(true, 0, 7);
        // Keep the legal CK grid. Remove the first cycle so the ten-cycle
        // minimum ends at the PDX sampling edge. This test observes only the
        // raw-drive qualification; setup/hold is independently physical.
        for at in [f.exit - 11 * CK, f.exit - 11 * CK + CK / 2] {
            f.drives
                .get_mut(&at)
                .unwrap()
                .retain(|d| !d.pin.starts_with("CK"));
        }
        let old = f.exit - LEAD;
        let drive_at = f.exit.checked_add_signed(delta).unwrap();
        let ds = f.drives.get_mut(&old).unwrap();
        let row: Vec<_> = ds
            .iter()
            .filter(|d| matches!(d.pin.as_str(), "R0" | "R1" | "R2" | "R3"))
            .cloned()
            .collect();
        ds.retain(|d| !row.iter().any(|r| r.pin == d.pin));
        for d in row {
            drive(&mut f.drives, drive_at, d.pin, d.value);
        }
        let (_, _, result) = run_pins(&config(true), &f.drives, drive_at, true);
        if delta < 0 {
            let e = result.unwrap_err();
            assert!(e.contains("tINIT4"), "{e}");
        } else {
            result.unwrap();
        }
    }
}
#[test]
fn explicit_complete_boundary_and_automatic_ready_time() {
    let mut f = initialization(true, 0, 7);
    f.trace.retain(|s| {
        !matches!(
            s.command,
            Command::Initialize {
                action: InitAction::Complete
            }
        )
    });
    for delta in [-1i64, 0, 1] {
        let at = f.ready.checked_add_signed(delta).unwrap();
        let mut trace = f.trace.clone();
        trace.push(init(at, InitAction::Complete));
        let (a, al, result) = run_command(&config(true), &trace, at, None);
        if delta < 0 {
            assert!(result.unwrap_err().contains("tMOD"));
            assert_eq!(a.inspect().initialization, InitState::AwaitMrs);
            receipts(&trace[..trace.len() - 1], &al, true);
        } else {
            result.unwrap();
            receipts(&trace, &al, true);
            assert_eq!(a.inspect().initialization, InitState::Ready);
        }
        // Pin observation time is after hold, but the protocol transition must
        // stay exactly ready, never at the observation frontier.
        let (_, bl, result) = run_pins(&config(true), &f.drives, f.ready + CK, true);
        result.unwrap();
        assert_eq!(
            transitions(&bl, InitState::Unpowered).last(),
            Some(&(f.ready, "Ready".into()))
        );
    }
}
/// Preserve device fact event, time, scope and channel/source fact keys; only
/// path-generated operation names are mapped to their input protocol identity.
fn device_facts(facts: &[StackFact], logs: &[(u8, Observation)]) -> Vec<String> {
    let ids: BTreeMap<_, _> = logs
        .iter()
        .filter_map(|(c, o)| {
            if o.kind == "CommandCommitted" {
                o.command
                    .as_ref()
                    .map(|r| ((*c, o.id.clone()), format!("{}:{:?}", r.start.0, r.command)))
            } else if o.kind == "InitializationAction" {
                Some(((*c, o.id.clone()), format!("{}:{}", o.at.0, o.detail)))
            } else {
                None
            }
        })
        .collect();
    facts
        .iter()
        .map(|f| {
            let sources: Vec<_> = f
                .sources
                .iter()
                .map(|(c, r)| {
                    (
                        *c,
                        ids.get(&(*c, r.operation.clone()))
                            .cloned()
                            .unwrap_or_else(|| {
                                // Configuration and shared reset producers have no CA identity.
                                if r.operation.starts_with('$') {
                                    format!("{:?}", r.fact)
                                } else {
                                    r.operation.clone()
                                }
                            }),
                        &r.fact,
                    )
                })
                .collect();
            format!("{:?}:{:?}:{:?}:{sources:?}", f.at, f.scope, f.event)
        })
        .collect()
}
#[test]
fn stack_two_channels_concurrent_local_storage_modes_and_shared_reset() {
    let mut generated = BTreeSet::new();
    let mut observed = BTreeSet::new();
    for seed in [11, 29] {
        let c = config(false);
        let mut a = Stack::new(BTreeMap::from([(0, c.clone()), (2, c.clone())])).unwrap();
        let mut b =
            PinStack::new(BTreeMap::from([(0, session(c.clone())), (2, session(c))])).unwrap();
        let mut inputs: BTreeMap<u64, StackBatch> = BTreeMap::new();
        let mut pins: BTreeMap<u64, PinStackStep> = BTreeMap::new();
        let mut traces = BTreeMap::new();
        let mut addresses = BTreeMap::new();
        for channel in [0, 2] {
            // Same seed selects exactly the same local address in both
            // channels; only data differs. This catches accidental aliasing.
            let (mut trace, mut aa) = rw(30 * CK, seed);
            for s in &mut trace {
                if let Some(data) = &mut s.data {
                    for v in data {
                        *v ^= u32::from(channel) << 24;
                    }
                }
            }
            trace.insert(
                0,
                step(
                    2 * CK,
                    Command::ModeRegisterSet {
                        address: 7,
                        value: 0,
                    },
                ),
            );
            trace.insert(
                1,
                step(
                    6 * CK,
                    Command::ModeRegisterSet {
                        address: 8,
                        value: 0,
                    },
                ),
            );
            for s in &trace {
                generated.insert((channel, format!("{:?}", std::mem::discriminant(&s.command))));
            }
            for (at, ib) in batches(&trace, None) {
                inputs
                    .entry(at)
                    .or_insert_with(|| StackBatch {
                        at: SimTime(at),
                        stack: vec![],
                        channels: BTreeMap::new(),
                    })
                    .channels
                    .insert(channel, ib);
            }
            for (at, ds) in encode(&trace, 4, 6, 100 * CK, seed + u64::from(channel)) {
                pins.entry(at)
                    .or_insert_with(|| PinStackStep {
                        at: SimTime(at),
                        ..Default::default()
                    })
                    .channels
                    .insert(channel, ds);
            }
            for address in &mut aa {
                address.channel = u16::from(channel);
            }
            traces.insert(channel, trace);
            addresses.insert(channel, aa);
        }
        pins.get_mut(&0).unwrap().shared.extend([
            PinDrive {
                pin: "RESET_n".into(),
                driver: Driver::Controller,
                value: Logic::One,
            },
            PinDrive {
                pin: "WRST_n".into(),
                driver: Driver::Controller,
                value: Logic::Zero,
            },
        ]);
        for batch in inputs.into_values() {
            a.enqueue(batch).unwrap();
        }
        a.run_until(SimTime(90 * CK)).unwrap();
        for (_, s) in pins.into_iter().filter(|(at, _)| *at <= 90 * CK) {
            b.advance(s).unwrap();
        }
        let mut al = a.drain_observations();
        let mut bl = b.drain_observations();
        for channel in [0, 2] {
            let ca: Vec<_> = al
                .iter()
                .filter(|(c, _)| *c == channel)
                .map(|(_, o)| o.clone())
                .collect();
            let cb: Vec<_> = bl
                .iter()
                .filter(|(c, _)| *c == channel)
                .map(|(_, o)| o.clone())
                .collect();
            receipts(&traces[&channel], &ca, true);
            receipts(&traces[&channel], &cb, false);
            compare_logs(&ca, &cb);
            compare_state(
                a.channel(channel).unwrap(),
                b.channel(channel).unwrap(),
                &addresses[&channel],
            );
            assert_eq!(assert_reads(&traces[&channel], &ca), 16);
            assert_reads(&traces[&channel], &cb);
            for o in &cb {
                if o.kind == "ReadBeatProduced" {
                    observed.insert((channel, o.index.unwrap()));
                }
            }
        }
        // Count concurrent WRITE commits from the observed protocol times,
        // and independently assert the generated local addresses really alias.
        for logs in [&al, &bl] {
            let writes: Vec<_> = logs
                .iter()
                .filter(|(_, o)| {
                    o.kind == "CommandCommitted"
                        && o.command
                            .as_ref()
                            .is_some_and(|r| matches!(r.command, Command::Write { .. }))
                })
                .collect();
            assert_eq!(writes.len(), 4);
            for (channel, o) in &writes {
                assert_eq!(
                    writes
                        .iter()
                        .filter(|(peer, p)| peer != channel && p.at == o.at)
                        .count(),
                    1
                );
            }
        }
        for (address0, address2) in addresses[&0].iter().zip(&addresses[&2]) {
            let mut local = *address2;
            local.channel = address0.channel;
            assert_eq!(*address0, local);
            assert_ne!(
                a.channel(0).unwrap().read_memory(*address0),
                a.channel(2).unwrap().read_memory(*address2)
            );
        }
        assert_eq!(a.cattrip(), Logic::Zero);
        assert_eq!(a.cattrip(), b.cattrip());
        assert_eq!(
            a.arfm_agreement(),
            hbm3_model::stack::ArfmAgreement::Consistent(0)
        );
        assert_eq!(a.arfm_agreement(), b.arfm_agreement());
        assert_eq!(device_facts(a.facts(), &al), device_facts(b.facts(), &bl));
        // The single shared input has one acceptance in each channel, and a
        // single device-level fact (not two independently issued local resets).
        let reset = 90 * CK + CK / 4;
        a.enqueue(StackBatch {
            at: SimTime(reset),
            stack: vec![StackInput {
                id: "shared-reset".into(),
                event: StackEvent::ResetN { low: true },
            }],
            channels: BTreeMap::new(),
        })
        .unwrap();
        a.run_until(SimTime(reset + CK)).unwrap();
        b.advance(PinStackStep {
            at: SimTime(reset),
            shared: vec![PinDrive {
                pin: "RESET_n".into(),
                driver: Driver::Controller,
                value: Logic::Zero,
            }],
            ..Default::default()
        })
        .unwrap();
        b.advance(PinStackStep {
            at: SimTime(reset + CK),
            ..Default::default()
        })
        .unwrap();
        al.extend(a.drain_observations());
        bl.extend(b.drain_observations());
        for channel in [0, 2] {
            let ca: Vec<_> = al
                .iter()
                .filter(|(c, _)| *c == channel)
                .map(|(_, o)| o.clone())
                .collect();
            let cb: Vec<_> = bl
                .iter()
                .filter(|(c, _)| *c == channel)
                .map(|(_, o)| o.clone())
                .collect();
            compare_logs(&ca, &cb);
            compare_state(
                a.channel(channel).unwrap(),
                b.channel(channel).unwrap(),
                &addresses[&channel],
            );
            assert_eq!(
                a.channel(channel).unwrap().inspect().initialization,
                InitState::ResetHeld
            );
            for log in [&ca, &cb] {
                assert_eq!(
                    log.iter()
                        .filter(|o| o.kind == "FunctionalResetStarted" && o.at.0 == reset)
                        .count(),
                    1
                );
            }
        }
        assert_eq!(a.cattrip(), Logic::Zero);
        assert_eq!(a.cattrip(), b.cattrip());
        assert_eq!(a.arfm_agreement(), b.arfm_agreement());
        // The exact reset-derived device fact timestamps have a separately
        // retained failing assertion in device_reset_fact_timestamp_minimal_divergence.

        for facts in [a.facts(), b.facts()] {
            assert_eq!(
                facts
                    .iter()
                    .filter(|f| f.at.0 == reset
                        && matches!(
                            f.event,
                            hbm3_model::stack::StackFactEvent::ResetN { low: true }
                        ))
                    .count(),
                1
            );
        }
        assert!(a.diagnostics().is_empty());
        assert!(b.diagnostics().is_empty());
    }
    assert_eq!(generated.len(), 8); // two channels x MRS/ACT/WRITE/RDA
    assert_eq!(observed.len(), 16); // two channels x all eight actual read UI
}
/// Minimal reproduction: two preinitialized channels; only channel 2 programs
/// MR7.OP7 at 2 ns. Both MRS commits are at 2.5 ns, but the device fact is
/// 2.5 ns (Stack) versus 2.51 ns (PinStack). §6.6.2/Table 18 bind CATTRIP to
/// the channel's force bit; docs/architecture.md derives the device fact from that MRS
/// fact, while §6 distinguishes protocol time from later hold confirmation.
/// No common-time offset is applied to hide this suspected core divergence.
#[test]
fn device_cattrip_fact_timestamp_minimal_divergence() {
    let c = config(false);
    let mut a = Stack::new(BTreeMap::from([(0, c.clone()), (2, c.clone())])).unwrap();
    let mut b = PinStack::new(BTreeMap::from([(0, session(c.clone())), (2, session(c))])).unwrap();
    let trace = vec![step(
        2 * CK,
        Command::ModeRegisterSet {
            address: 7,
            value: 0x80,
        },
    )];
    for (at, ib) in batches(&trace, None) {
        a.enqueue(StackBatch {
            at: SimTime(at),
            stack: vec![],
            channels: BTreeMap::from([(2, ib)]),
        })
        .unwrap();
    }
    a.run_until(SimTime(4 * CK)).unwrap();
    let idle = encode(&[], 4, 6, 4 * CK, 7);
    for (at, ds) in encode(&trace, 4, 6, 4 * CK, 7) {
        b.advance(PinStackStep {
            at: SimTime(at),
            channels: BTreeMap::from([(0, idle[&at].clone()), (2, ds)]),
            ..Default::default()
        })
        .unwrap();
    }
    let al = a.drain_observations();
    let bl = b.drain_observations();
    let ca: Vec<_> = al
        .iter()
        .filter(|(c, _)| *c == 2)
        .map(|(_, o)| o.clone())
        .collect();
    let cb: Vec<_> = bl
        .iter()
        .filter(|(c, _)| *c == 2)
        .map(|(_, o)| o.clone())
        .collect();
    receipts(&trace, &ca, true);
    receipts(&trace, &cb, false);
    compare_logs(&ca, &cb);
    assert_eq!(a.cattrip(), Logic::One);
    assert_eq!(a.cattrip(), b.cattrip());
    assert_eq!(device_facts(a.facts(), &al), device_facts(b.facts(), &bl));
}
/// §4.3 resets the whole device; docs/architecture.md derives force/ARFM facts from
/// each channel's lifecycle fact. RESET_n and both lifecycle transitions
/// happen at 2 ns, but PinStack dates the derived device facts at 2.01 ns.
#[test]
fn device_reset_fact_timestamp_minimal_divergence() {
    let c = config(false);
    let mut a = Stack::new(BTreeMap::from([(0, c.clone()), (2, c.clone())])).unwrap();
    let mut b = PinStack::new(BTreeMap::from([(0, session(c.clone())), (2, session(c))])).unwrap();
    a.enqueue(StackBatch {
        at: SimTime(2 * CK),
        stack: vec![StackInput {
            id: "reset".into(),
            event: StackEvent::ResetN { low: true },
        }],
        channels: BTreeMap::new(),
    })
    .unwrap();
    a.run_until(SimTime(3 * CK)).unwrap();
    let ds = vec![
        PinDrive {
            pin: "CK_t".into(),
            driver: Driver::Controller,
            value: Logic::Zero,
        },
        PinDrive {
            pin: "CK_c".into(),
            driver: Driver::Controller,
            value: Logic::One,
        },
    ];
    b.advance(PinStackStep {
        at: SimTime(0),
        channels: BTreeMap::from([(0, ds.clone()), (2, ds)]),
        shared: vec![
            PinDrive {
                pin: "RESET_n".into(),
                driver: Driver::Controller,
                value: Logic::One,
            },
            PinDrive {
                pin: "WRST_n".into(),
                driver: Driver::Controller,
                value: Logic::One,
            },
        ],
        ..Default::default()
    })
    .unwrap();
    let invalid_ck = vec![
        PinDrive {
            pin: "CK_t".into(),
            driver: Driver::Controller,
            value: Logic::X,
        },
        PinDrive {
            pin: "CK_c".into(),
            driver: Driver::Controller,
            value: Logic::X,
        },
    ];
    b.advance(PinStackStep {
        channels: BTreeMap::from([(0, invalid_ck.clone()), (2, invalid_ck)]),
        at: SimTime(2 * CK),
        shared: vec![PinDrive {
            pin: "RESET_n".into(),
            driver: Driver::Controller,
            value: Logic::Zero,
        }],
        ..Default::default()
    })
    .unwrap();
    b.advance(PinStackStep {
        at: SimTime(3 * CK),
        ..Default::default()
    })
    .unwrap();
    let al = a.drain_observations();
    let bl = b.drain_observations();
    for channel in [0, 2] {
        assert_eq!(
            a.channel(channel).unwrap().inspect().initialization,
            InitState::ResetHeld
        );
        assert_eq!(
            b.channel(channel).unwrap().inspect_core().initialization,
            InitState::ResetHeld
        );
        for log in [&al, &bl] {
            assert_eq!(
                log.iter()
                    .filter(|(c, o)| *c == channel
                        && o.kind == "FunctionalResetStarted"
                        && o.at == SimTime(2 * CK))
                    .count(),
                1
            );
        }
    }
    assert_eq!(device_facts(a.facts(), &al), device_facts(b.facts(), &bl));
}
/// Minimal cancellation/hold overlap: ACT at 2 ns, WRA at 14 ns, beat3
/// sampled at 18.75 ns, RESET_n at 18.750001 ns (hold ends 18.76 ns).
/// docs/standards-and-limits.md physical reset contract / §6 reset-before-unfinished-effects and
/// §10 cancellation require a reset to cancel unfinished sampling work;
/// JESD238B.01 §4.3 permits RESET_n anytime, other mission inputs undefined.
/// Command mode accepts four beats then resets; pins raise an internal
/// "physical WRITE sample receipt missing" error instead of completing reset.
#[test]
fn reset_during_write_hold_minimal_divergence() {
    let c = config(false);
    let bank = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    // 1 fs after beat 3's latch, inside its hold window.
    let reset = 18 * CK + 3 * UI + LATCH + 1;
    let mut trace = vec![
        step(2 * CK, Command::Activate { bank, row: 0 }),
        Step {
            at: 14 * CK,
            command: Command::WriteAuto { bank, column: 0 },
            data: Some([0x1234; 8]),
        },
    ];
    let mut drives = encode(&trace, 4, 6, 21 * CK, 7);
    drives.retain(|at, _| *at < reset);
    drive(&mut drives, 0, "RESET_n", Logic::One);
    drive(&mut drives, 0, "WRST_n", Logic::Zero);
    drive(&mut drives, reset, "RESET_n", Logic::Zero);
    drive(&mut drives, reset, "CK_t", Logic::X);
    drive(&mut drives, reset, "CK_c", Logic::X);
    for bit in 0..64 {
        drive(&mut drives, reset, format!("DQ{bit}"), Logic::Z);
    }
    trace.push(init(reset, InitAction::FunctionalReset { wrst_low: true }));
    let (a, al, ar) = run_command(&c, &trace, reset + CK, Some(reset));
    ar.unwrap();
    assert_eq!(a.inspect().initialization, InitState::ResetHeld);
    assert_eq!(
        al.iter().filter(|o| o.kind == "WriteBeatCommitted").count(),
        4
    );
    receipts(&trace, &al, true);
    let (b, bl, br) = run_pins(&c, &drives, reset + CK, false);
    br.unwrap(); // Deliberately retained: currently an internal missing-receipt error.
    receipts(&trace, &bl, false);
    compare_logs(&al, &bl);
    assert_eq!(b.inspect_core().initialization, InitState::ResetHeld);
}
