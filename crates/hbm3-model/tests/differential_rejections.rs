//! Rejection differential, JESD238B.01 §§6.3.2–6.3.4, Tables 30/31/33/93;
//! docs/architecture.md. All timings are synthetic, not device compliance.
//! Only public execution/observation APIs are used. The Tables 30/31 encoder
//! below is copied from differential.rs; no Catalog, checker or query oracle.
//! A case ends at its rejected input: StrictStop does not process a suffix.
//! Physical-only inputs (X/Z CA, setup/hold, bad CK/WDQS, contention) and
//! command-only inputs (duplicate IDs, out-of-width addresses, competing
//! commands in one slot) have no identical input in the other API and are
//! deliberately outside this matrix. Missing WriteInput is NOT undriven DQ.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::{Beat, BurstAddress},
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use std::collections::{BTreeMap, BTreeSet};

const CK: u64 = 1_000_000;
const UI: u64 = CK / 4;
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

use hbm3_model::{
    config::{Timing, ViolationPolicy},
    device::{Inspection, Observation},
    response::{DeviceConsequence, Diagnostic, DiagnosticKind, HostAction},
};
use serde_json::Value;

fn key(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn step(at: u64, command: Command) -> Step {
    let data = matches!(command, Command::Write { .. } | Command::WriteAuto { .. })
        .then_some([0x1234_abcd; 8]);
    Step {
        at: at * CK,
        command,
        data,
    }
}
fn act(at: u64, bank: BankKey) -> Step {
    step(at, Command::Activate { bank, row: 0x123 })
}
fn rd(at: u64, bank: BankKey) -> Step {
    step(at, Command::Read { bank, column: 3 })
}
fn wr(at: u64, bank: BankKey) -> Step {
    step(at, Command::Write { bank, column: 3 })
}
fn pre(at: u64, bank: BankKey) -> Step {
    step(at, Command::Precharge { bank })
}
fn mrs(at: u64) -> Step {
    step(
        at,
        Command::ModeRegisterSet {
            address: 0,
            value: 4,
        },
    )
}
fn semantic(s: &Step) -> u64 {
    s.at + match s.command {
        Command::Activate { .. } => CK,
        Command::Read { .. }
        | Command::Write { .. }
        | Command::ReadAuto { .. }
        | Command::WriteAuto { .. }
        | Command::ModeRegisterSet { .. } => CK / 2,
        // PDE/SRE decode at their second edge, but entry eligibility is
        // judged at the first (Table 30 R/F; docs/standards-and-limits.md, docs/standards-and-limits.md
        // R.1 #14), on both paths.
        _ => 0,
    }
}
fn config() -> Config {
    let mut c = profile(include_str!("../../../profiles/synthetic-ap.json"));
    let m = profile(include_str!("../../../profiles/synthetic-mrs.json"));
    let r = profile(include_str!(
        "../../../profiles/synthetic-self-refresh.json"
    ));
    let p = profile(include_str!("../../../profiles/synthetic-power-down.json"));
    c.mrs = m.mrs;
    c.refresh = r.refresh;
    c.refresh_accounting = r.refresh_accounting;
    c.self_refresh = r.self_refresh;
    c.power_down = p.power_down;
    c.features
        .extend(["mrs", "refresh", "self_refresh", "power_down"].map(String::from));
    assert_eq!(c.violation_policy, ViolationPolicy::StrictStop);
    c
}

struct Run {
    observations: Vec<Observation>,
    state: Inspection,
    memory: Vec<(BurstAddress, [Beat; 8])>,
    error: Option<String>,
}
fn addresses(trace: &[Step]) -> Vec<BurstAddress> {
    // Read all touched banks at the fixture's row and column, including a
    // rejected WRITE to an idle bank (there is no accepted row to look up).
    let mut out = BTreeSet::new();
    for s in trace {
        if let Command::Activate { bank, .. }
        | Command::Read { bank, .. }
        | Command::Write { bank, .. }
        | Command::ReadAuto { bank, .. }
        | Command::WriteAuto { bank, .. }
        | Command::Precharge { bank } = s.command
        {
            out.insert(BurstAddress {
                channel: 0,
                pc: bank.pc,
                sid: bank.sid,
                bank: bank.bank,
                row: 0x123,
                column: 3,
            });
        }
    }
    out.into_iter().collect()
}
fn command_run(c: &Config, trace: &[Step], through: u64, memory: &[BurstAddress]) -> Run {
    let mut s = Simulator::new(c.clone().validate().unwrap());
    let mut batches = BTreeMap::new();
    let empty = |at| InputBatch {
        at: SimTime(at),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    };
    for (i, st) in trace.iter().enumerate() {
        let id = format!("input-{i}");
        batches
            .entry(st.at)
            .or_insert_with(|| empty(st.at))
            .commands
            .push(CommandInput {
                id: id.clone(),
                command: st.command.clone(),
            });
        if let Some(data) = st.data {
            for (j, value) in data.into_iter().enumerate() {
                let at = st.at + c.write_latency.value * CK + j as u64 * UI;
                batches
                    .entry(at)
                    .or_insert_with(|| empty(at))
                    .writes
                    .push(WriteInput {
                        transfer: id.clone(),
                        index: j as u8,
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
    for b in batches.into_values() {
        s.enqueue_batch(b).unwrap();
    }
    let error = s.run_until(SimTime(through)).err();
    let observations = s.drain_observations();
    let state = s.inspect();
    if error.is_some() {
        assert!(state.stopped);
        assert!(s.run_until(SimTime(through + 100 * CK)).is_err());
        assert!(
            s.drain_observations().is_empty(),
            "stopped command path emitted future effects"
        );
        assert_eq!(s.inspect(), state);
    }
    Run {
        observations,
        state,
        memory: memory.iter().map(|&a| (a, s.read_memory(a))).collect(),
        error,
    }
}
fn pin_run(c: &Config, trace: &[Step], through: u64, memory: &[BurstAddress]) -> Run {
    let mut s = ActPinSession::with_data_strobes(
        c.clone().validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic Tables 30/31 rejection fixture".into(),
    )
    .unwrap();
    let mut observations = vec![];
    let mut error = None;
    let drives = encode(
        trace,
        c.write_latency.value,
        c.read_latency.value,
        through + 2 * CK,
        37,
    );
    for (at, d) in drives.into_iter().filter(|(at, _)| *at <= through + 10_000) {
        let result = s.advance(SimTime(at), &d);
        observations.extend(s.drain_observations());
        if let Err(e) = result {
            error = Some(e);
            break;
        }
    }
    if error.is_none() {
        error = s.advance(SimTime(through + 10_000), &[]).err();
        observations.extend(s.drain_observations());
    }
    let state = s.inspect_core();
    if error.is_some() {
        assert!(s.stopped());
        assert!(s.advance(SimTime(through + 100 * CK), &[]).is_err());
        assert!(
            s.drain_observations().is_empty(),
            "stopped pin path emitted future effects"
        );
        assert_eq!(s.inspect_core(), state);
    }
    Run {
        observations,
        state,
        memory: memory.iter().map(|&a| (a, s.read_memory(a))).collect(),
        error,
    }
}

fn identity(record: &hbm3_model::device::CommandRecord, trace: &[Step]) -> usize {
    let hits: Vec<_> = trace
        .iter()
        .enumerate()
        .filter(|(_, s)| s.at == record.start.0 && s.command == record.command)
        .map(|(i, _)| i)
        .collect();
    assert_eq!(hits.len(), 1, "unknown/ambiguous input {record:?}");
    hits[0]
}
fn ids(run: &Run, trace: &[Step]) -> BTreeMap<String, usize> {
    let mut map: BTreeMap<_, _> = run
        .observations
        .iter()
        .filter_map(|o| o.command.as_ref().map(|r| (o, r)))
        .filter(|(_, r)| !matches!(r.command, Command::RowNop | Command::ColumnNop))
        .map(|(o, r)| (o.id.clone(), identity(r, trace)))
        .collect();
    for fact in run.state.control_facts.iter().chain(
        run.state
            .diagnostics
            .iter()
            .filter_map(|d| d.decision.as_ref().and_then(|d| d.request.as_ref())),
    ) {
        if let hbm3_model::contracts::ControlEvent::Input {
            requested_at,
            command,
        } = &fact.event
        {
            if matches!(command, Command::RowNop | Command::ColumnNop) {
                continue;
            }
            let hits: Vec<_> = trace
                .iter()
                .enumerate()
                .filter(|(_, s)| s.at == requested_at.0 && s.command == *command)
                .map(|(i, _)| i)
                .collect();
            assert_eq!(hits.len(), 1, "unknown input receipt {fact:?}");
            map.insert(fact.reference.operation.clone(), hits[0]);
        }
    }
    map
}
fn normalize(v: &mut Value, ids: &BTreeMap<String, usize>) {
    match v {
        Value::String(s) => {
            if let Some(i) = ids.get(s) {
                *s = format!("input-{i}");
            }
        }
        Value::Array(xs) => {
            // Extra dependencies on physical strobe evidence have no command
            // counterpart. All logical Fact/Obligation dependencies remain.
            xs.retain(|x| x.get("PhysicalEdges").is_none());
            for x in xs {
                normalize(x, ids);
            }
        }
        Value::Object(m) => {
            for x in m.values_mut() {
                normalize(x, ids);
            }
        }
        _ => {}
    }
}
fn effects(run: &Run, trace: &[Step]) -> Vec<(u64, String, Option<usize>, Value)> {
    let ids = ids(run, trace);
    let mut out = vec![];
    for o in &run.observations {
        if ![
            "CommandCommitted",
            "FactConfirmed",
            "AutoPrechargeStarted",
            "BackgroundStarted",
            "BackgroundCompleted",
            "RefreshEpochStarted",
            "PowerStateChanged",
            "PowerStateHeld",
            "ReadBeatProduced",
            "WriteBeatCommitted",
        ]
        .contains(&o.kind.as_str())
        {
            continue;
        }
        if o.command
            .as_ref()
            .is_some_and(|r| matches!(r.command, Command::RowNop | Command::ColumnNop))
        {
            continue;
        }
        let owner = ids.get(&o.id).copied();
        let mut v = if o.kind == "CommandCommitted" {
            serde_json::to_value(&o.command.as_ref().unwrap().command).unwrap()
        } else if o.beat.is_some() {
            serde_json::json!({"index":o.index,"beat":o.beat})
        } else {
            serde_json::from_str(&o.detail).unwrap_or(Value::String(o.detail.clone()))
        };
        normalize(&mut v, &ids);
        out.push((o.at.0, o.kind.clone(), owner, v));
    }
    out.sort_by_key(|x| (x.0, x.1.clone(), x.2, x.3.to_string()));
    out
}
fn same(a: &Run, b: &Run, trace: &[Step], label: &str) {
    let (ae, be) = (effects(a, trace), effects(b, trace));
    let first = ae
        .iter()
        .zip(&be)
        .position(|(a, b)| a != b)
        .unwrap_or(ae.len().min(be.len()));
    assert_eq!(
        ae.get(first),
        be.get(first),
        "{label}: first differing effect {first} ({} vs {})",
        ae.len(),
        be.len()
    );
    for pc in 0..2 {
        for bank in 0..BANKS as u8 {
            let k = key(pc, bank);
            let get = |r: &Run| {
                r.state
                    .banks
                    .iter()
                    .find(|(b, _)| *b == k)
                    .map(|(_, s)| s.clone())
                    .unwrap_or(BankState::Idle)
            };
            assert_eq!(get(a), get(b), "{label}: bank {k:?}");
        }
    }
    assert_eq!(
        a.state.mode_registers, b.state.mode_registers,
        "{label}: MR"
    );
    assert_eq!(
        a.state.initialization, b.state.initialization,
        "{label}: initialization"
    );
    assert_eq!(
        (a.state.power_down, a.state.self_refresh),
        (b.state.power_down, b.state.self_refresh),
        "{label}: power"
    );
    assert_eq!(a.memory, b.memory, "{label}: memory");
    // Future logical facts retain times, states, and logical dependencies.
    let facts = |r: &Run| {
        let map = ids(r, trace);
        let mut facts = r
            .state
            .operations
            .iter()
            .map(|p| {
                let mut v = serde_json::to_value((
                    &p.facts,
                    &p.resources,
                    &p.scheduled_close,
                    &p.cancellation,
                ))
                .unwrap();
                normalize(&mut v, &map);
                (map[&p.id], p.address, v)
            })
            .collect::<Vec<_>>();
        facts.sort_by_key(|x| x.0);
        facts
    };
    assert_eq!(facts(a), facts(b), "{label}: future facts/resources/AP");
}
fn accounting(run: &Run, trace: &[Step], rejected: Option<usize>) {
    let mut counts = vec![0; trace.len()];
    for o in &run.observations {
        if o.kind == "CommandCommitted" {
            let r = o.command.as_ref().unwrap();
            if !matches!(r.command, Command::RowNop | Command::ColumnNop) {
                counts[identity(r, trace)] += 1;
            }
        }
    }
    for (i, count) in counts.into_iter().enumerate() {
        assert_eq!(
            count,
            usize::from(rejected != Some(i)),
            "input {i}: commits"
        );
    }
}

#[derive(Clone)]
struct Case {
    name: &'static str,
    rule: &'static str,
    source: &'static str,
    c: Config,
    bad: Vec<Step>,
    good: Vec<Step>,
}
fn pair(
    name: &'static str,
    rule: &'static str,
    source: &'static str,
    c: &Config,
    prefix: Vec<Step>,
    bad: Step,
    good: Step,
) -> Case {
    let mut a = prefix.clone();
    a.push(bad);
    let mut b = prefix;
    b.push(good);
    Case {
        name,
        rule,
        source,
        c: c.clone(),
        bad: a,
        good: b,
    }
}
fn rules(d: &Diagnostic) -> BTreeSet<(String, String)> {
    let mut out: BTreeSet<_> = d
        .rules
        .iter()
        .map(|r| (r.rule.clone(), r.source.clone()))
        .collect();
    out.extend(d.timing.iter().map(|r| (r.rule.clone(), r.source.clone())));
    if let Some(x) = &d.decision {
        out.extend(
            x.blockers
                .iter()
                .map(|b| (b.rule.rule.clone(), b.rule.source.clone())),
        );
        out.extend(
            x.timing
                .violations
                .iter()
                .map(|r| (r.rule.clone(), r.source.clone())),
        );
    }
    out.retain(|(r, _)| r != "model.failure-policy");
    out
}
fn core_rejection(run: &Run, case: &Case) -> (usize, u64, BTreeSet<(String, String)>) {
    assert!(run.error.is_some(), "{}: accepted illegal input", case.name);
    let i = case.bad.len() - 1;
    let map = ids(run, &case.bad);
    let rejected: Vec<_> = run
        .state
        .diagnostics
        .iter()
        .filter(|d| d.kind == DiagnosticKind::CandidateRejected)
        .collect();
    assert_eq!(
        rejected.len(),
        1,
        "{}: expected candidate rejection, got {:?} / {:?}",
        case.name,
        run.error,
        run.state.diagnostics
    );
    let d = rejected[0];
    assert_eq!(d.host_action, HostAction::Stop);
    let DeviceConsequence::CandidatesRejected { operations } = &d.consequence else {
        panic!("wrong consequence: {d:?}")
    };
    let user_operations: Vec<_> = operations
        .iter()
        .filter(|id| map.contains_key(*id))
        .collect();
    // Pin sessions also reject the same-slot RNOP peer. Every extra owner
    // must resolve to that explicit NOP receipt, never another user input.
    for id in operations.iter().filter(|id| !map.contains_key(*id)) {
        assert!(
            run.state
                .control_facts
                .iter()
                .any(|f| f.reference.operation == *id
                    && matches!(
                        f.event,
                        hbm3_model::contracts::ControlEvent::Input {
                            command: Command::RowNop | Command::ColumnNop,
                            ..
                        }
                    ))
        );
    }
    assert_eq!(user_operations.len(), 1);
    let operation = user_operations[0];
    assert_eq!(
        map.get(operation),
        Some(&i),
        "{}: wrong rejected identity",
        case.name
    );
    assert_eq!(
        d.at.0,
        semantic(&case.bad[i]),
        "{}: semantic rejection time",
        case.name
    );
    let found = rules(d);
    assert!(
        found
            .iter()
            .any(|(r, s)| r == case.rule && s.contains(case.source)),
        "{}: target {} / {} absent: {:?}",
        case.name,
        case.rule,
        case.source,
        found
    );
    assert!(
        !run.state
            .control_facts
            .iter()
            .any(|f| f.reference.operation == *operation
                && matches!(
                    f.event,
                    hbm3_model::contracts::ControlEvent::CommandExecution { .. }
                ))
    );
    assert!(!run.state.transfers.contains(operation));
    assert!(!run.state.operations.iter().any(|p| p.id == *operation));
    assert!(
        !run.state
            .background_facts
            .iter()
            .any(|p| p.operation == *operation)
    );
    (i, d.at.0, found)
}
/// Pin-only front-end mapping (Tables 30/31; sections 6.3.4.1/.2):
/// `low-power entry rejected at its first edge: {decision}` -> the embedded
/// request's exact input and only its actual blocking RuleRefs. No evaluate
/// call is made here: this is an observation emitted by advance(). Public
/// Diagnostic/consequence/operation ID are missing on this front-end path.
/// Explicit source mapping rows (the embedded RuleRefs must ALSO agree):
/// - PDE read: tRDPDE, Table 93 / 6.3.4.1 (RDQS tail included).
/// - PDE write: tWRPDE, Table 93 notes 20/21 / 6.3.4.1 (write recovery).
/// - SRE idle: SRE requires both PCs fully precharged and data complete,
///   6.3.4.2. No other PinViolation text is accepted by this adapter.
fn rejection(run: &Run, case: &Case) -> (usize, u64, BTreeSet<(String, String)>) {
    if run
        .state
        .diagnostics
        .iter()
        .any(|d| d.kind == DiagnosticKind::CandidateRejected)
    {
        return core_rejection(run, case);
    }
    let prefix = "low-power entry rejected at its first edge: ";
    let pins: Vec<_> = run
        .observations
        .iter()
        .filter(|o| o.kind == "PinViolation")
        .collect();
    assert_eq!(pins.len(), 1, "{}: {:?}", case.name, run.error);
    let encoded = pins[0]
        .detail
        .strip_prefix(prefix)
        .unwrap_or_else(|| panic!("unmapped PinViolation: {}", pins[0].detail));
    let decision: hbm3_model::decision::CommandDecision = serde_json::from_str(encoded).unwrap();
    let request = decision.request.as_ref().unwrap();
    let hbm3_model::contracts::ControlEvent::Input {
        requested_at,
        command,
    } = &request.event
    else {
        panic!("missing sampled request")
    };
    let hits: Vec<_> = case
        .bad
        .iter()
        .enumerate()
        .filter(|(_, s)| s.at == requested_at.0 && s.command == *command)
        .map(|(i, _)| i)
        .collect();
    assert_eq!(hits, vec![case.bad.len() - 1]);
    assert!(matches!(
        command,
        Command::PowerDownEnter | Command::SelfRefreshEnter
    ));
    let mut found = BTreeSet::new();
    for b in &decision.blockers {
        found.insert((b.rule.rule.clone(), b.rule.source.clone()));
    }
    for b in &decision.data.blockers {
        for r in [&b.rule, &b.producer_rule] {
            found.insert((r.rule.clone(), r.source.clone()));
        }
    }
    for v in &decision.timing.violations {
        found.insert((v.rule.clone(), v.source.clone()));
    }
    assert!(
        found
            .iter()
            .any(|(r, s)| r == case.rule && s.contains(case.source)),
        "missing mapped target: {found:?}"
    );
    (hits[0], requested_at.0, found)
}
fn legal(case: &Case) -> usize {
    let end = semantic(case.good.last().unwrap()) + 60 * CK;
    let mem = addresses(&case.good);
    let a = command_run(&case.c, &case.good, end, &mem);
    let b = pin_run(&case.c, &case.good, end, &mem);
    assert!(
        a.error.is_none() && b.error.is_none(),
        "{}: legal counterpart failed: {:?} / {:?}",
        case.name,
        a.error,
        b.error
    );
    accounting(&a, &case.good, None);
    accounting(&b, &case.good, None);
    for run in [&a, &b] {
        assert!(
            !run.observations
                .iter()
                .any(|o| o.kind == "DataBusContention")
        );
        assert!(
            run.state
                .diagnostics
                .iter()
                .all(|d| d.kind == DiagnosticKind::DataUncertainty),
            "unexpected diagnostic in legal counterpart: {:?}",
            run.state.diagnostics
        );
    }
    same(&a, &b, &case.good, case.name);
    a.observations
        .iter()
        .filter(|o| {
            o.kind == "CommandCommitted"
                && o.command
                    .as_ref()
                    .is_some_and(|r| !matches!(r.command, Command::RowNop | Command::ColumnNop))
        })
        .count()
}
fn check(case: &Case) -> (String, usize) {
    let committed = legal(case);
    let i = case.bad.len() - 1;
    let end = semantic(&case.bad[i]);
    let mem = addresses(&case.bad);
    let a = command_run(&case.c, &case.bad, end + CK, &mem);
    let b = pin_run(&case.c, &case.bad, end + CK, &mem);
    let ar = rejection(&a, case);
    let br = rejection(&b, case);
    accounting(&a, &case.bad, Some(i));
    accounting(&b, &case.bad, Some(i));
    same(&a, &b, &case.bad, case.name);
    assert_eq!(ar, br, "{}: rejection projection", case.name);
    // A rejected operation cannot change anything relative to accepting only
    // its prefix through the same semantic frontier (including future facts).
    let prefix = &case.bad[..i];
    let pa = command_run(&case.c, prefix, end, &mem);
    let pb = pin_run(&case.c, prefix, end, &mem);
    assert!(
        pa.error.is_none() && pb.error.is_none(),
        "prefix failed: {:?} / {:?}",
        pa.error,
        pb.error
    );
    same(&a, &pa, &case.bad, "command prefix preservation");
    same(&b, &pb, &case.bad, "pin prefix preservation");
    let hit =
        ar.2.iter()
            .find(|(r, source)| r == case.rule && source.contains(case.source))
            .unwrap()
            .0
            .clone();
    (hit, committed)
}

/// Explicit near-boundary matrix. Numbers below are in CK; with this profile
/// ACT(2) opens at 3, tRCD=10, tRAS=20, tRP=10, WL=4, RL=6.
/// Table 5: banks 0/1 share a group, banks 0/4 do not.
fn cases() -> Vec<Case> {
    let c = config();
    let a = key(0, 0);
    let b = key(0, 1);
    let g = key(0, 4);
    let p = key(1, 0);
    let mut out = vec![
        pair(
            "active_act",
            "ACT requires idle bank",
            "6.3.2.2",
            &c,
            vec![act(2, a)],
            act(40, a),
            act(40, p),
        ),
        pair(
            "idle_rd",
            "READ/WRITE requires active bank",
            "6.3.2.2",
            &c,
            vec![act(2, p)],
            rd(40, a),
            rd(40, p),
        ),
        pair(
            "idle_wr",
            "READ/WRITE requires active bank",
            "6.3.2.2",
            &c,
            vec![act(2, p)],
            wr(40, a),
            wr(40, p),
        ),
        pair(
            "rcdrd",
            "RcdRead",
            "Table 93",
            &c,
            vec![act(2, a)],
            rd(12, a),
            rd(13, a),
        ),
        pair(
            "rcdwr",
            "RcdWrite",
            "Table 93",
            &c,
            vec![act(2, a)],
            wr(12, a),
            wr(13, a),
        ),
        pair(
            "rp",
            "Rp",
            "Table 93",
            &c,
            vec![act(2, a), pre(40, a)],
            act(48, a),
            act(49, a),
        ),
        pair(
            "rrdl",
            "RrdLong",
            "Table 93",
            &c,
            vec![act(2, a)],
            act(5, b),
            act(6, b),
        ),
        pair(
            "faw",
            "tFAW",
            "Table 93 note 10",
            &c,
            vec![act(2, a), act(4, g), act(6, key(0, 8)), act(8, key(0, 12))],
            act(10, b),
            act(18, b),
        ),
        pair(
            "ras",
            "Ras",
            "Table 93",
            &c,
            vec![act(2, a)],
            pre(22, a),
            pre(23, a),
        ),
        pair(
            "rtp",
            "Rtp",
            "Table 33",
            &c,
            vec![act(2, a), rd(30, a)],
            pre(33, a),
            pre(34, a),
        ),
        pair(
            "write_recovery",
            "Wr",
            "Table 33",
            &c,
            vec![act(2, a), wr(30, a)],
            pre(45, a),
            pre(46, a),
        ),
        pair(
            "ccdl",
            "CcdLong",
            "Table 93",
            &c,
            vec![act(2, a), rd(30, a)],
            rd(33, a),
            rd(34, a),
        ),
        pair(
            "wtrl",
            "WtrLong",
            "Table 33",
            &c,
            vec![act(2, a), wr(30, a)],
            rd(43, a),
            rd(44, a),
        ),
        pair(
            "wtrs",
            "WtrShort",
            "Table 33",
            &c,
            vec![act(2, a), act(6, g), wr(30, a)],
            rd(39, g),
            rd(40, g),
        ),
        pair(
            "rtw",
            "Rtw",
            "Table 93",
            &c,
            vec![act(2, a), rd(30, a)],
            wr(39, a),
            wr(40, a),
        ),
        pair(
            "ref_active",
            "refresh requires precharged idle banks",
            "6.3.2.5",
            &c,
            vec![act(2, a)],
            step(40, Command::RefreshAll { pc: 0 }),
            step(40, Command::RefreshAll { pc: 1 }),
        ),
        pair(
            "ref_precharging",
            "refresh requires precharged idle banks",
            "6.3.2.5",
            &c,
            vec![act(2, a), pre(30, a)],
            step(39, Command::RefreshBank { bank: a }),
            step(40, Command::RefreshBank { bank: a }),
        ),
        pair(
            "rfc_ab",
            "tRFCab",
            "6.3.2.5",
            &c,
            vec![step(2, Command::RefreshAll { pc: 0 })],
            act(40, a),
            act(41, a),
        ),
        pair(
            "rfc_pb",
            "tRFCpb",
            "6.3.2.6",
            &c,
            vec![step(2, Command::RefreshBank { bank: a })],
            act(10, a),
            act(11, a),
        ),
        pair(
            "mrs_idle",
            "MRS requires idle banks and completed data on both PCs",
            "6.3.3.4",
            &c,
            vec![act(2, p), pre(30, p)],
            mrs(39),
            mrs(40),
        ),
        pair(
            "mrd",
            "MRS timing violation (tMRD)",
            "6.3.3.4",
            &c,
            vec![mrs(2)],
            mrs(5),
            mrs(6),
        ),
        pair(
            "mode_delay",
            "MRS timing violation (tMOD)",
            "6.3.3.4",
            &c,
            vec![mrs(2)],
            act(10, a),
            act(11, a),
        ),
        pair(
            "mrs_reserved",
            "mode register encoding/range",
            "Tables 10-27",
            &c,
            vec![],
            step(
                2,
                Command::ModeRegisterSet {
                    address: 1,
                    value: 0,
                },
            ),
            step(
                2,
                Command::ModeRegisterSet {
                    address: 1,
                    value: 4,
                },
            ),
        ),
    ];
    // To isolate tRC, increase it above tRAS+tRP (all synthetic).
    let mut rc = c.clone();
    rc.timings.get_mut(&Timing::Rc).unwrap().value = 40 * CK;
    out.push(pair(
        "rc",
        "Rc",
        "Table 93",
        &rc,
        vec![act(2, a), pre(23, a)],
        act(41, a),
        act(42, a),
    ));
    // A one-cycle ACT spacing would overlap the 1.5-cycle CA encoding.
    // Raising tRRDS to 3 CK exposes an expressible, isolated 2 CK violation.
    let mut rr = c.clone();
    rr.timings.get_mut(&Timing::RrdShort).unwrap().value = 3 * CK;
    out.push(pair(
        "rrds",
        "RrdShort",
        "Table 93",
        &rr,
        vec![act(2, a)],
        act(4, g),
        act(5, g),
    ));
    // Likewise tCCDS=3 leaves a physically valid 2 CK strobe spacing.
    let mut cc = c.clone();
    cc.timings.get_mut(&Timing::CcdShort).unwrap().value = 3;
    out.push(pair(
        "ccds",
        "CcdShort",
        "Table 93",
        &cc,
        vec![act(2, a), act(6, g), rd(30, a)],
        rd(32, g),
        rd(33, g),
    ));
    // Table 33: WL+2+max(WR-RTP,WTRL) = 4+2+max(20-4,8)=22.
    // 51 is after ordinary WTRL (44), but before the RDA boundary (52).
    let mut ap = c.clone();
    ap.timings.get_mut(&Timing::Wr).unwrap().value = 20 * CK;
    ap.auto_precharge.as_mut().unwrap().wr_cycles = 20;
    out.push(pair(
        "write_rda",
        "Table33.WRITE_RDA",
        "Table 33",
        &ap,
        vec![act(2, a), wr(30, a)],
        step(51, Command::ReadAuto { bank: a, column: 3 }),
        step(52, Command::ReadAuto { bank: a, column: 3 }),
    ));
    // RDA(30): AP at 34, idle at 44; ACT's reference must reach 44.
    out.push(pair(
        "ap_busy",
        "ACT requires idle bank",
        "6.3.2.2",
        &c,
        vec![
            act(2, a),
            step(30, Command::ReadAuto { bank: a, column: 3 }),
        ],
        act(42, a),
        act(43, a),
    ));
    // Isolate MRS data intervals from bank-idle constraints by widening the
    // MRS intervals beyond PRE+tRP; legal values of MR0 are held constant.
    let mut m = c.clone();
    m.mrs.as_mut().unwrap().read_to_mrs.value = 30 * CK;
    m.mrs.as_mut().unwrap().write_to_mrs.value = 40 * CK;
    out.push(pair(
        "rdmrs",
        "MRS timing violation (tRDMRS)",
        "6.3.3.4",
        &m,
        vec![act(2, a), rd(30, a), pre(34, a)],
        mrs(59),
        mrs(60),
    ));
    out.push(pair(
        "wrmrs",
        "MRS timing violation (tWRMRS)",
        "6.3.3.4",
        &m,
        vec![act(2, a), wr(30, a), pre(46, a)],
        mrs(69),
        mrs(70),
    ));
    // Power pairs add their mandatory hold and exit only to the legal trace;
    // the rejected entry has no accepted suffix under StrictStop.
    let mut pdw = pair(
        "pde_write",
        "tWRPDE",
        "Table 93",
        &c,
        vec![act(2, a), wr(30, a)],
        step(46, Command::PowerDownEnter),
        step(47, Command::PowerDownEnter),
    );
    power_suffix(&mut pdw.good, 47, false);
    out.push(pdw);
    let mut pdr = pair(
        "pde_read",
        "tRDPDE",
        "Table 93",
        &c,
        vec![act(2, a), rd(30, a)],
        step(39, Command::PowerDownEnter),
        step(40, Command::PowerDownEnter),
    );
    power_suffix(&mut pdr.good, 40, false);
    out.push(pdr);
    let mut sr = pair(
        "sre_idle",
        "SRE requires both PCs fully precharged and data complete",
        "6.3.4.2",
        &c,
        vec![act(2, p), pre(30, p)],
        step(39, Command::SelfRefreshEnter),
        step(40, Command::SelfRefreshEnter),
    );
    power_suffix(&mut sr.good, 40, true);
    out.push(sr);
    out
}
fn power_suffix(trace: &mut Vec<Step>, at: u64, sr: bool) {
    trace.extend((at + 1..at + 10).map(|t| {
        step(
            t,
            if sr {
                Command::SelfRefreshHold
            } else {
                Command::PowerDownEnter
            },
        )
    }));
    trace.push(step(
        at + 20,
        if sr {
            Command::SelfRefreshExit
        } else {
            Command::PowerDownExit
        },
    ));
}
fn named(name: &str) {
    check(&cases().into_iter().find(|c| c.name == name).unwrap());
}
macro_rules! tests { ($($name:ident),* $(,)?) => { $(#[test] fn $name() { named(stringify!($name)); })* }; }
tests!(
    active_act,
    idle_rd,
    idle_wr,
    rcdrd,
    rcdwr,
    rp,
    rc,
    rrds,
    rrdl,
    faw,
    ras,
    rtp,
    write_recovery,
    write_rda,
    ap_busy,
    ccds,
    ccdl,
    wtrs,
    wtrl,
    rtw,
    ref_active,
    ref_precharging,
    rfc_ab,
    rfc_pb,
    mrs_idle,
    mrd,
    mode_delay,
    rdmrs,
    wrmrs,
    mrs_reserved
);

/// Fixed-seed variants permute PC and low bank bits without changing Table 5
/// group relations. Coverage is counted from generated commands and checked
/// observed rejections/legal commits, never from seed or loop indices.
#[test]
fn seeded_rejections_have_observed_rule_and_input_coverage() {
    let targets = ["rcdrd", "rcdwr", "rrdl", "wtrl"];
    let mut covered: BTreeMap<(String, u8), (usize, usize)> = BTreeMap::new();
    let mut pcs = BTreeSet::new();
    let mut rng = Rng::new(0x238b01);
    for _ in 0..4 {
        let pc_xor = rng.next(2) as u8;
        let bank_xor = rng.next(4) as u8;
        for mut case in cases().into_iter().filter(|c| targets.contains(&c.name)) {
            for trace in [&mut case.bad, &mut case.good] {
                for s in trace.iter_mut() {
                    let (Command::Activate { bank, .. }
                    | Command::Read { bank, .. }
                    | Command::Write { bank, .. }) = &mut s.command
                    else {
                        panic!("unexpected generator command")
                    };
                    bank.pc ^= pc_xor;
                    bank.bank ^= bank_xor;
                }
            }
            let result = check(&case);
            let last = &case.bad.last().unwrap().command;
            let pc = match last {
                Command::Activate { bank, .. }
                | Command::Read { bank, .. }
                | Command::Write { bank, .. } => bank.pc,
                _ => unreachable!(),
            };
            pcs.insert(pc);
            let counts = covered.entry((result.0, pc)).or_default();
            counts.0 += 1; // check returned only after both observed rejections
            counts.1 += result.1; // actual accepted non-NOP observations
        }
    }
    assert_eq!(pcs, BTreeSet::from([0, 1]));
    for rule in ["RcdRead", "RcdWrite", "RrdLong", "WtrLong"] {
        for pc in [0, 1] {
            let (rejects, commits) = covered.get(&(rule.into(), pc)).copied().unwrap_or_default();
            assert!(
                rejects > 0 && commits > 0,
                "uncovered observed rule/PC/legal cell: {rule}/{pc}: {covered:?}"
            );
        }
    }
    assert_eq!(covered.len(), 8);
}

/// Minimal boundary reproducer: ACT@2, WR@30 (WL=4, WR=10), PDE@46.
/// Command rejection at 46.5 confirms RowCloseFallingReady@46.5; pin first-edge
/// precheck stops at 46 and leaves it Planned. Both reject tWRPDE (47), but
/// the accepted prefix differs. docs/architecture.md require retained prior
/// work; JESD238B.01 6.3.4.1 and Table 93 notes 20/21 define the entry bound.
#[test]
fn pde_write_boundary_prefix_diverges() {
    named("pde_write");
}

#[test]
fn pde_read() {
    named("pde_read");
}

#[test]
fn sre_idle() {
    named("sre_idle");
}

/// Keep all three legal counterparts in the default suite as well. The
/// ignored tests still run these first, then assert strict rejection equality.
#[test]
fn low_power_legal_boundaries() {
    for c in cases()
        .into_iter()
        .filter(|c| ["pde_write", "pde_read", "sre_idle"].contains(&c.name))
    {
        assert!(legal(&c) > 0);
    }
}
