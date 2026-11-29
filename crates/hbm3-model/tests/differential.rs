//! Command-level versus pin-level differential consistency (project acceptance property
//! M3 threshold). One logical command trace drives the normalized command
//! path and, encoded to pins by an independent transcription of JESD238B.01
//! Tables 30/31 and the WDQS/DQ timing of sections 6.3.3.2/6.3.3.3, the
//! pin path. The logical projection must be identical: every committed
//! command with its first edge, every confirmed fact (data, recovery, AP,
//! refresh, power state) with its time, every READ/WRITE beat with its index
//! and value, final bank states, mode registers and stored data. Physical
//! obligations are checked on the pin path separately: no bus contention,
//! every owed strobe edge registered and confirmed. Fixed seeds generate the
//! traces and the Valid (V) levels; parameters are synthetic, not device
//! timing. The differential only finds divergence between the two paths; it
//! does not replace source anchors for either.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    contracts::Status,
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
const ROW_BITS: u32 = 13;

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
/// The profile's tDQSS (Table 93), or the figures' nominal zero.
fn dqss(config: &Config) -> i64 {
    config.pin_timing.as_ref().map_or(0, |p| p.dqss_fs)
}
fn encode(trace: &[Step], wl: u64, rl: u64, dqss: i64, end: u64, v_seed: u64) -> Drives {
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
        // The controller drives WDQS tDQSS after the nominal edge; write
        // data stays centred on those WDQS edges.
        let (pc, first, edges, data) = match step.command {
            Command::Write { bank, .. } | Command::WriteAuto { bank, .. } => {
                (bank.pc, step.at + (wl - 1) * CK, 16, step.data)
            }
            Command::Read { bank, .. } | Command::ReadAuto { bank, .. } => {
                (bank.pc, step.at + (rl - 2) * CK, 20, None)
            }
            _ => continue,
        };
        let first = first.checked_add_signed(dqss).unwrap();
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

/// One logical observation, without path-specific identifiers.
type Logical = (SimTime, String, String);
/// The logical projection both paths must agree on.
#[derive(Debug, PartialEq)]
struct Projection {
    observations: Vec<Logical>,
    banks: Vec<(BankKey, BankState)>,
    registers: Vec<Option<u8>>,
    memory: Vec<(BurstAddress, [Beat; 8])>,
}
const LOGICAL: [&str; 10] = [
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
];
fn logical(observations: &[hbm3_model::device::Observation]) -> Vec<Logical> {
    let mut out: Vec<Logical> = observations
        .iter()
        .filter(|o| LOGICAL.contains(&o.kind.as_str()))
        .filter(|o| {
            !o.command
                .as_ref()
                .is_some_and(|r| matches!(r.command, Command::RowNop | Command::ColumnNop))
        })
        .map(|o| {
            let content = match o.kind.as_str() {
                "CommandCommitted" => format!("{:?}", o.command.as_ref().map(|r| &r.command)),
                // The fact name; the pin path adds physical-edge dependencies.
                "FactConfirmed" => serde_json::from_str::<(String, serde_json::Value)>(&o.detail)
                    .map(|(name, _)| name)
                    .unwrap_or_else(|_| o.detail.clone()),
                "ReadBeatProduced" | "WriteBeatCommitted" => {
                    format!("{:?} {:?}", o.index, o.beat)
                }
                // The background fact without its path-specific operation id
                // and evidence references.
                "BackgroundStarted" | "BackgroundCompleted" => {
                    match serde_json::from_str::<serde_json::Value>(&o.detail) {
                        Ok(serde_json::Value::Object(mut fact)) => {
                            for field in ["operation", "evidence", "ended_by", "ecs"] {
                                fact.remove(field);
                            }
                            serde_json::Value::Object(fact).to_string()
                        }
                        _ => o.detail.clone(),
                    }
                }
                _ => o.detail.clone(),
            };
            (o.at, o.kind.clone(), content)
        })
        .collect();
    // Same-time order is not logical content (docs/architecture.md).
    out.sort();
    out
}
fn banks() -> Vec<BankKey> {
    (0..2)
        .flat_map(|pc| (0..BANKS as u8).map(move |bank| BankKey { pc, sid: 0, bank }))
        .collect()
}
fn written(trace: &[Step]) -> Vec<BurstAddress> {
    let mut rows = BTreeMap::new();
    let mut out = BTreeSet::new();
    for step in trace {
        match step.command {
            Command::Activate { bank, row } => {
                rows.insert((bank.pc, bank.bank), row);
            }
            Command::Write { bank, column } | Command::WriteAuto { bank, column } => {
                out.insert(BurstAddress {
                    channel: 0,
                    pc: bank.pc,
                    sid: 0,
                    bank: bank.bank,
                    row: rows[&(bank.pc, bank.bank)],
                    column,
                });
            }
            _ => {}
        }
    }
    out.into_iter().collect()
}
fn project(
    observations: &[hbm3_model::device::Observation],
    trace: &[Step],
    bank: impl Fn(BankKey) -> BankState,
    register: impl Fn(u8) -> Option<u8>,
    memory: impl Fn(BurstAddress) -> [Beat; 8],
) -> Projection {
    Projection {
        observations: logical(observations),
        banks: banks().into_iter().map(|k| (k, bank(k))).collect(),
        registers: (0..16).map(register).collect(),
        memory: written(trace).into_iter().map(|a| (a, memory(a))).collect(),
    }
}

fn command_path(config: &Config, trace: &[Step], end: u64) -> Result<Projection, String> {
    let mut s = Simulator::new(config.clone().validate().unwrap());
    let wl = config.write_latency.value;
    let mut batches: BTreeMap<u64, InputBatch> = BTreeMap::new();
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
    for (n, step) in trace.iter().enumerate() {
        let id = format!("c{n}");
        batch(&mut batches, step.at).commands.push(CommandInput {
            id: id.clone(),
            command: step.command.clone(),
        });
        if let Some(beats) = step.data {
            for (i, value) in beats.iter().enumerate() {
                // Samples are referenced to T + WL x tCK + tDQSS (Figure 40).
                batch(
                    &mut batches,
                    (step.at + wl * CK + i as u64 * UI)
                        .checked_add_signed(dqss(config))
                        .unwrap(),
                )
                .writes
                .push(WriteInput {
                    transfer: id.clone(),
                    index: i as u8,
                    beat: Beat {
                        value: *value,
                        known_mask: u32::MAX,
                        ..Default::default()
                    },
                    raw: None,
                });
            }
        }
    }
    for (_, b) in batches {
        s.enqueue_batch(b)?;
    }
    s.run_until(SimTime(end + 2 * CK))?;
    let observations = s.drain_observations();
    Ok(project(
        &observations,
        trace,
        |k| s.bank(k),
        |a| s.mode_register(a).ok().flatten(),
        |a| s.read_memory(a),
    ))
}

fn pin_path(
    config: &Config,
    trace: &[Step],
    end: u64,
    v_seed: u64,
) -> Result<(Projection, ActPinSession, usize), String> {
    let mut s = ActPinSession::with_data_strobes(
        config.clone().validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic differential fixture; Tables 30/31".into(),
    )
    .unwrap();
    let drives = encode(
        trace,
        config.write_latency.value,
        config.read_latency.value,
        dqss(config),
        end + 4 * CK,
        v_seed,
    );
    let mut observations = vec![];
    for (at, d) in drives.into_iter().filter(|(at, _)| *at <= end + 2 * CK) {
        s.advance(SimTime(at), &d)
            .map_err(|e| format!("pin path at {at}: {e}"))?;
        observations.extend(s.drain_observations());
    }
    while let Some(next) = s.next_completion().filter(|n| n.0 <= end + 2 * CK) {
        s.advance(next, &[])
            .map_err(|e| format!("pin path at {next:?}: {e}"))?;
    }
    observations.extend(s.drain_observations());
    let contention = observations
        .iter()
        .filter(|o| o.kind == "DataBusContention")
        .count();
    let projection = project(
        &observations,
        trace,
        |k| s.bank(k),
        |a| s.mode_register(a).ok().flatten(),
        |a| s.read_memory(a),
    );
    Ok((projection, s, contention))
}

/// Strobe edges the trace owes (sections 6.3.3.2/6.3.3.3, PL = 0): WRITE
/// 16, READ 20, per PC; overlapping trains on one PC share edges.
fn owed_edges(trace: &[Step], wl: u64, rl: u64, dqss: i64) -> BTreeSet<(u8, u64)> {
    let mut out = BTreeSet::new();
    for step in trace {
        let (pc, first, n) = match step.command {
            Command::Write { bank, .. } | Command::WriteAuto { bank, .. } => {
                (bank.pc, step.at + (wl - 1) * CK, 16)
            }
            Command::Read { bank, .. } | Command::ReadAuto { bank, .. } => {
                (bank.pc, step.at + (rl - 2) * CK, 20)
            }
            _ => continue,
        };
        let first = first.checked_add_signed(dqss).unwrap();
        out.extend((0..n).map(|i| (pc, first + i * UI)));
    }
    out
}

fn assert_same(config: &Config, trace: &[Step], end: u64, label: &str) {
    let logical = command_path(config, trace, end)
        .unwrap_or_else(|e| panic!("{label}: command path rejected a legal trace: {e}"));
    let (physical, session, contention) = pin_path(config, trace, end, 7)
        .unwrap_or_else(|e| panic!("{label}: pin path rejected a legal trace: {e}"));
    assert_eq!(contention, 0, "{label}: DQ contention in a legal trace");
    let first = logical
        .observations
        .iter()
        .zip(&physical.observations)
        .position(|(x, y)| x != y)
        .unwrap_or(logical.observations.len().min(physical.observations.len()));
    assert_eq!(
        logical.observations.get(first),
        physical.observations.get(first),
        "{label}: logical observation {first} differs ({} vs {})",
        logical.observations.len(),
        physical.observations.len()
    );
    assert_eq!(logical.banks, physical.banks, "{label}: bank states");
    assert_eq!(
        logical.registers, physical.registers,
        "{label}: mode registers"
    );
    assert_eq!(logical.memory, physical.memory, "{label}: stored data");
    // Physical-only obligations: every owed strobe edge was registered and
    // confirmed.
    let state = session.inspect_core();
    let owed = owed_edges(
        trace,
        config.write_latency.value,
        config.read_latency.value,
        dqss(config),
    );
    let registered: BTreeSet<(u8, u64)> = state
        .physical_edges
        .iter()
        .map(|e| (e.pc, e.at.0))
        .collect();
    assert_eq!(registered, owed, "{label}: owed strobe edges");
    assert!(
        state
            .physical_edges
            .iter()
            .all(|e| e.status == Status::Confirmed),
        "{label}: unconfirmed physical edge"
    );
    // Different V levels encode the same logical trace.
    let (other, _, _) = pin_path(config, trace, end, 1009)
        .unwrap_or_else(|e| panic!("{label}: other V levels rejected: {e}"));
    assert_eq!(other, physical, "{label}: V levels changed the result");
}

#[derive(Default, Clone)]
struct BankPlan {
    row: Option<u32>,
    column_at: u64,
    precharge_at: u64,
    activate_at: u64,
    written: Vec<u8>,
}
/// A legal trace from enumerated legal actions, one action per 16 tCK slot
/// (no overlapping data or strobe trains); per-bank readiness uses the
/// synthetic tRCD/tRAS/tRP/tRC/tWR and RL/WL with margin. READs prefer
/// columns written in the open row so data round-trips.
fn generate(seed: u64, slots: u64, ap: bool) -> (Vec<Step>, u64) {
    let mut rng = Rng::new(seed);
    let mut trace = vec![];
    let mut state: BTreeMap<(u8, u8), BankPlan> = BTreeMap::new();
    // Six random banks per trace, so banks are reopened after PRE; across
    // seeds every bank address bit is exercised.
    let mut banks = BTreeSet::new();
    while banks.len() < 6 {
        banks.insert((rng.next(2) as u8, rng.next(BANKS) as u8));
    }
    let mut at = 2 * CK;
    for _ in 0..slots {
        let mut actions = vec![];
        for &(pc, ba) in &banks {
            {
                let s = state.entry((pc, ba)).or_default().clone();
                match s.row {
                    None if at >= s.activate_at => actions.push((pc, ba, 0)),
                    Some(_) => {
                        if at >= s.column_at {
                            actions.push((pc, ba, 1));
                            actions.push((pc, ba, 2));
                        }
                        if at >= s.precharge_at {
                            actions.push((pc, ba, 3));
                        }
                    }
                    _ => {}
                }
            }
        }
        // Weight column and precharge actions so open banks are used.
        let open: Vec<_> = actions.iter().copied().filter(|a| a.2 != 0).collect();
        let precharge: Vec<_> = actions.iter().copied().filter(|a| a.2 == 3).collect();
        let pool = if !precharge.is_empty() && rng.next(3) == 0 {
            precharge
        } else if !open.is_empty() && rng.next(4) != 0 {
            open
        } else {
            actions
        };
        let (pc, ba, kind) = pool[rng.next(pool.len() as u64) as usize];
        let bank = BankKey {
            pc,
            sid: 0,
            bank: ba,
        };
        let entry = state.get_mut(&(pc, ba)).unwrap();
        let auto = ap && (kind == 1 || kind == 2) && rng.next(3) == 0;
        let (command, data) = match kind {
            0 => {
                let row = rng.next(1 << ROW_BITS) as u32;
                *entry = BankPlan {
                    row: Some(row),
                    column_at: at + 12 * CK,
                    precharge_at: at + 24 * CK,
                    ..BankPlan::default()
                };
                (Command::Activate { bank, row }, None)
            }
            1 => {
                let column = rng.next(32) as u8;
                entry.written.push(column);
                let beats = std::array::from_fn(|_| rng.next(1 << 32) as u32);
                let command = if auto {
                    Command::WriteAuto { bank, column }
                } else {
                    Command::Write { bank, column }
                };
                (command, Some(beats))
            }
            2 => {
                let column = if !entry.written.is_empty() && rng.next(3) != 0 {
                    entry.written[rng.next(entry.written.len() as u64) as usize]
                } else {
                    rng.next(32) as u8
                };
                let command = if auto {
                    Command::ReadAuto { bank, column }
                } else {
                    Command::Read { bank, column }
                };
                (command, None)
            }
            _ => {
                *entry = BankPlan {
                    activate_at: at + 12 * CK,
                    ..BankPlan::default()
                };
                (Command::Precharge { bank }, None)
            }
        };
        if kind == 1 || kind == 2 {
            // Column-to-PRE: WL + 2 + tWR (or RL + tRTP) with margin.
            entry.precharge_at = entry.precharge_at.max(at + 20 * CK);
            entry.column_at = at + 16 * CK;
            if auto {
                *entry = BankPlan {
                    activate_at: at + 40 * CK,
                    ..BankPlan::default()
                };
            }
        }
        trace.push(Step { at, command, data });
        at += 16 * CK;
    }
    (trace, at + 16 * CK)
}
/// What a set of traces exercised, so the generator cannot silently decay.
fn coverage(traces: &[&[Step]]) -> BTreeMap<&'static str, usize> {
    let mut out = BTreeMap::new();
    for trace in traces {
        let mut written = BTreeSet::new();
        let mut rows = BTreeMap::new();
        let mut activated = BTreeSet::new();
        for step in trace.iter() {
            let name = match step.command {
                Command::Activate { bank, row } => {
                    if !activated.insert((bank.pc, bank.bank)) {
                        *out.entry("re-activate").or_default() += 1;
                    }
                    if bank.bank >= 8 {
                        *out.entry("bank-bit-3").or_default() += 1;
                    }
                    if row >= 1 << 8 {
                        *out.entry("row-bits-8-12").or_default() += 1;
                    }
                    rows.insert((bank.pc, bank.bank), row);
                    "activate"
                }
                Command::Write { bank, column } | Command::WriteAuto { bank, column } => {
                    written.insert((bank.pc, bank.bank, rows[&(bank.pc, bank.bank)], column));
                    "write"
                }
                Command::Read { bank, column } | Command::ReadAuto { bank, column } => {
                    if written.contains(&(bank.pc, bank.bank, rows[&(bank.pc, bank.bank)], column))
                    {
                        *out.entry("read-back").or_default() += 1;
                    }
                    "read"
                }
                Command::Precharge { .. } => "precharge",
                _ => "other",
            };
            *out.entry(name).or_default() += 1;
            if matches!(
                step.command,
                Command::ReadAuto { .. } | Command::WriteAuto { .. }
            ) {
                *out.entry("auto-precharge").or_default() += 1;
            }
        }
    }
    out
}

/// ACT, PREpb, READ and WRITE on both pseudo channels, all 16 banks and the
/// full row/column range.
#[test]
fn seeded_traces_agree_between_command_and_pin_paths() {
    let config = profile(include_str!("../../../profiles/synthetic.json"));
    let traces: Vec<_> = (1..=4).map(|seed| generate(seed, 16, false)).collect();
    let covered = coverage(&traces.iter().map(|(t, _)| t.as_slice()).collect::<Vec<_>>());
    for kind in [
        "activate",
        "write",
        "read",
        "precharge",
        "read-back",
        "re-activate",
        "bank-bit-3",
        "row-bits-8-12",
    ] {
        assert!(
            covered.get(kind).copied().unwrap_or(0) > 0,
            "no {kind}: {covered:?}"
        );
    }
    for (seed, (trace, end)) in (1..).zip(traces) {
        assert_same(&config, &trace, end, &format!("seed {seed}"));
    }
}

/// READ/WRITE with auto-precharge (Table 31 RDA/WRA) and PREab.
#[test]
fn auto_precharge_and_precharge_all_agree() {
    let config = profile(include_str!("../../../profiles/synthetic-ap.json"));
    let traces: Vec<_> = (101..=102).map(|seed| generate(seed, 16, true)).collect();
    let covered = coverage(&traces.iter().map(|(t, _)| t.as_slice()).collect::<Vec<_>>());
    assert!(
        covered.get("auto-precharge").copied().unwrap_or(0) > 0,
        "{covered:?}"
    );
    for (seed, (mut trace, end)) in (101..).zip(traces) {
        // One row bus: the two PREab commands take separate edges.
        for pc in 0..2u8 {
            trace.push(Step {
                at: end + u64::from(pc) * CK,
                command: Command::PrechargeAll { pc },
                data: None,
            });
        }
        assert_same(&config, &trace, end + 20 * CK, &format!("seed {seed}"));
    }
}

fn step(at: u64, command: Command) -> Step {
    Step {
        at: at * CK,
        command,
        data: None,
    }
}
fn write(at: u64, bank: BankKey, column: u8, seed: u32) -> Step {
    Step {
        at: at * CK,
        command: Command::Write { bank, column },
        data: Some(std::array::from_fn(|i| {
            seed.wrapping_mul(2654435761).rotate_left(i as u32)
        })),
    }
}
fn key(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}

/// Dense legal combinations the slot generator never produces (Table 32,
/// Figure 2, Figures 41/43): row and column commands at the same edge on
/// different PCs, data of the two PCs overlapping, WRITEs tCCDS apart to
/// different bank groups (seamless WDQS), READs on both PCs one CK apart,
/// a READ-to-WRITE turnaround after tRTW and a PREpb on a falling edge.
#[test]
fn dense_legal_combinations_agree() {
    let config = profile(include_str!("../../../profiles/synthetic.json"));
    assert_same(&config, &dense_trace(), 80 * CK, "dense");
}

/// Nonzero Table 93 / Table 92 offsets: the controller's tDQSS at both signed limits
/// MAX(-200 ps, -0.2 tCK) / MIN(200 ps, 0.2 tCK) (and inside), and a device
/// tWDQS2DQ_O of 2.3 ns, more than two tCK. The logical result equals the
/// command path, every owed WDQS edge is confirmed, the READ-to-WRITE
/// turnaround at tRTW has no DQ contention, and RDQS/DQ leave the device
/// WDQS + tWDQS2DQ_O after the WDQS edges that the controller drove.
#[test]
fn nonzero_strobe_offsets_keep_logical_results_and_move_read_outputs() {
    for dqss in [200_000i64, 150_000, -200_000] {
        let mut config = profile(include_str!("../../../profiles/synthetic.json"));
        let evidence = |locator: &str| hbm3_model::config::Evidence {
            kind: hbm3_model::config::EvidenceKind::Synthetic,
            document: "mechanism-test".into(),
            locator: locator.into(),
        };
        let fs = |value, locator: &str| hbm3_model::config::Parameter {
            value,
            unit: hbm3_model::config::Unit::Fs,
            evidence: evidence(locator),
        };
        let od = 2_300_000;
        config.pin_timing = Some(hbm3_model::config::PinTimingConfig {
            dqss_fs: dqss,
            dqss_evidence: evidence("controller tDQSS placement"),
            read_output: fs(od, "tWDQS2DQ_O actual"),
            read_output_min: fs(1_000_000, "tWDQS2DQ_O min"),
            read_output_max: fs(2_400_000, "tWDQS2DQ_O max"),
            read_lane_offsets: Default::default(),
            read_offsets_evidence: None,
        });
        let trace = dense_trace();
        let label = format!("tDQSS {dqss} fs");
        assert_same(&config, &trace, 80 * CK, &label);
        let (_, mut session, contention) = pin_path(&config, &trace, 80 * CK, 7).unwrap();
        assert_eq!(contention, 0, "{label}");
        let outputs = session.drain_read_pins();
        // READ on PC0 at 30 ns (RL 6): WDQS starts at 30 + 4 tCK + tDQSS;
        // RDQS toggles from its fifth edge, data from its ninth (Figure 31).
        let wdqs = (34 * CK).checked_add_signed(dqss).unwrap();
        let rdqs_first = wdqs + 4 * UI + od;
        let rising: Vec<u64> = outputs
            .iter()
            .filter(|(pc, v)| {
                *pc == 0
                    && v.at.0 > 30 * CK
                    && v.pins["RDQS_t"].value == Logic::One
                    && v.pins["RDQS_t"].changed_at == Some(v.at)
            })
            .map(|(_, v)| v.at.0)
            .collect();
        assert_eq!(rising.first(), Some(&rdqs_first), "{label}");
        let data_first = wdqs + 8 * UI + od;
        let first_beat = outputs
            .iter()
            .find(|(pc, v)| *pc == 0 && v.at.0 == data_first)
            .unwrap_or_else(|| panic!("{label}: no output at {data_first}"));
        // Column 1 of bank (0,0) holds write(16, .., seed 1); its beat 0.
        let expected = trace
            .iter()
            .find(|s| s.at == 16 * CK && s.data.is_some())
            .unwrap()
            .data
            .unwrap()[0];
        for bit in 0..32 {
            let pin = &first_beat.1.pins[&format!("DQ{bit}")];
            assert!(pin.drivers.contains_key(&Driver::Device), "{label}");
            assert_eq!(
                pin.value,
                if expected >> bit & 1 != 0 {
                    Logic::One
                } else {
                    Logic::Zero
                },
                "{label} DQ{bit}"
            );
        }
        // Before the offset nothing of this READ is on DQ yet.
        assert!(
            !outputs.iter().any(|(pc, v)| *pc == 0
                && v.at.0 > 30 * CK + 6 * CK - CK
                && v.at.0 < rdqs_first
                && v.pins["RDQS_t"].changed_at == Some(v.at)),
            "{label}"
        );
    }
}
/// Table 93 note 18 on the pins: a WRITE may start its WDQS train while the
/// device still drives the previous READ's RDQS and data (tWDQS2DQ_O 2.3 ns
/// later); only the READ's own owed WDQS edges exclude it. System tRTW 7
/// tCK = RU((RL + BL/4 - WL + 0.5) tCK + tWDQS2DQ_O(max)) at RL 6, WL 4.
#[test]
fn a_write_train_may_start_during_the_read_output_tail() {
    let mut config = profile(include_str!("../../../profiles/synthetic.json"));
    let evidence = |locator: &str| hbm3_model::config::Evidence {
        kind: hbm3_model::config::EvidenceKind::Synthetic,
        document: "mechanism-test".into(),
        locator: locator.into(),
    };
    let fs = |value, locator: &str| hbm3_model::config::Parameter {
        value,
        unit: hbm3_model::config::Unit::Fs,
        evidence: evidence(locator),
    };
    let od = 2_300_000;
    config.pin_timing = Some(hbm3_model::config::PinTimingConfig {
        dqss_fs: 0,
        dqss_evidence: evidence("controller tDQSS placement"),
        read_output: fs(od, "tWDQS2DQ_O actual"),
        read_output_min: fs(1_000_000, "tWDQS2DQ_O min"),
        read_output_max: fs(2_400_000, "tWDQS2DQ_O max"),
        read_lane_offsets: Default::default(),
        read_offsets_evidence: None,
    });
    config
        .timings
        .get_mut(&hbm3_model::config::Timing::Rtw)
        .unwrap()
        .value = 7 * CK;
    let trace = vec![
        step(
            2,
            Command::Activate {
                bank: key(0, 0),
                row: 1,
            },
        ),
        step(
            6,
            Command::Activate {
                bank: key(0, 8),
                row: 3,
            },
        ),
        write(16, key(0, 0), 1, 1),
        step(
            30,
            Command::Read {
                bank: key(0, 0),
                column: 1,
            },
        ),
        write(37, key(0, 8), 3, 3),
    ];
    assert_same(&config, &trace, 60 * CK, "WRITE in READ output tail");
    let (_, mut session, contention) = pin_path(&config, &trace, 60 * CK, 7).unwrap();
    assert_eq!(contention, 0);
    // The READ's WDQS edges end at 34 + 19 x 0.25 = 38.75 ns; the WRITE's
    // train starts at 37 + 3 = 40 ns while RDQS still toggles (until
    // 38.75 + 2.3 ns).
    let outputs = session.drain_read_pins();
    assert!(
        outputs.iter().any(|(pc, v)| *pc == 0
            && v.at.0 > 40 * CK
            && v.pins["RDQS_t"].changed_at == Some(v.at))
    );
}
fn dense_trace() -> Vec<Step> {
    vec![
        step(
            2,
            Command::Activate {
                bank: key(0, 0),
                row: 1,
            },
        ),
        step(
            4,
            Command::Activate {
                bank: key(1, 4),
                row: 2,
            },
        ),
        step(
            6,
            Command::Activate {
                bank: key(0, 8),
                row: 3,
            },
        ),
        write(16, key(0, 0), 1, 1),
        step(
            16,
            Command::Activate {
                bank: key(1, 9),
                row: 4,
            },
        ),
        step(
            17,
            Command::Read {
                bank: key(1, 4),
                column: 0,
            },
        ),
        write(18, key(0, 8), 2, 2),
        step(
            28,
            Command::Read {
                bank: key(1, 9),
                column: 5,
            },
        ),
        // tWTR(long) after the same-group WRITE's data: exactly 30 ns.
        step(
            30,
            Command::Read {
                bank: key(0, 0),
                column: 1,
            },
        ),
        // tRTW after the READ: exactly 40 ns.
        write(40, key(0, 8), 3, 3),
        step(60, Command::Precharge { bank: key(0, 0) }),
        Step {
            at: 61 * CK + CK / 2,
            command: Command::Precharge { bank: key(1, 4) },
            data: None,
        },
    ]
}

/// REFab, REFpb, RFMab and RFMpb (Table 30) between data traffic, with
/// activations first so RFM has activity counts to service (6.3.2.7).
#[test]
fn refresh_and_refresh_management_agree() {
    let mut config = profile(include_str!("../../../profiles/synthetic-rfm.json"));
    config.features.retain(|f| f != "mbist");
    let trace = vec![
        step(
            2,
            Command::Activate {
                bank: key(0, 0),
                row: 5,
            },
        ),
        step(
            4,
            Command::Activate {
                bank: key(1, 1),
                row: 6,
            },
        ),
        step(
            6,
            Command::Activate {
                bank: key(0, 2),
                row: 7,
            },
        ),
        write(14, key(0, 0), 3, 7),
        step(34, Command::Precharge { bank: key(0, 0) }),
        step(35, Command::Precharge { bank: key(1, 1) }),
        step(36, Command::Precharge { bank: key(0, 2) }),
        step(50, Command::RefreshAll { pc: 0 }),
        step(52, Command::RefreshBank { bank: key(1, 1) }),
        step(100, Command::RefreshManagementAll { pc: 1 }),
        step(102, Command::RefreshManagementBank { bank: key(0, 2) }),
        step(
            150,
            Command::Activate {
                bank: key(0, 0),
                row: 5,
            },
        ),
        step(
            162,
            Command::Read {
                bank: key(0, 0),
                column: 3,
            },
        ),
    ];
    assert_same(&config, &trace, 190 * CK, "refresh");
}

/// MRS (Table 31) programming a new value, then a write/read; the mode
/// registers are part of the projection.
#[test]
fn mode_register_set_agrees() {
    let config = profile(include_str!("../../../profiles/synthetic-mrs.json"));
    let sim = Simulator::new(config.clone().validate().unwrap());
    // A register write the command path accepts with a changed value that
    // leaves RL/WL (MR1/MR2) alone, since the encoder's latencies are fixed.
    let (address, value) = (0..16u8)
        .filter(|a| !matches!(a, 1 | 2))
        .flat_map(|a| (0..8).map(move |bit| (a, bit)))
        .filter_map(|(a, bit)| {
            let old = sim.mode_register(a).ok().flatten()?;
            let new = old ^ (1 << bit);
            let decision = sim
                .evaluate(
                    SimTime(2 * CK),
                    &CommandInput {
                        id: "probe".into(),
                        command: Command::ModeRegisterSet {
                            address: a,
                            value: new,
                        },
                    },
                )
                .ok()?
                .decision;
            (decision.status == hbm3_model::decision::DecisionStatus::Allowed).then_some((a, new))
        })
        .next()
        .expect("an accepted MRS that changes a register");
    let trace = vec![
        step(2, Command::ModeRegisterSet { address, value }),
        step(
            40,
            Command::Activate {
                bank: key(1, 3),
                row: 9,
            },
        ),
        write(52, key(1, 3), 1, 3),
        step(
            68,
            Command::Read {
                bank: key(1, 3),
                column: 1,
            },
        ),
    ];
    assert_same(
        &config,
        &trace,
        100 * CK,
        &format!("mrs MR{address}={value:#x}"),
    );
}

/// PDE with its tCPDED hold, PDX and recovery (section 6.3.4.1); the bank
/// opened before the entry stays open and serves data afterwards.
#[test]
fn power_down_entry_hold_and_exit_agree() {
    let config = profile(include_str!("../../../profiles/synthetic-power-down.json"));
    let mut trace = vec![step(
        2,
        Command::Activate {
            bank: key(0, 1),
            row: 4,
        },
    )];
    trace.push(step(6, Command::PowerDownEnter));
    // PDE/CNOP held for tCPDED = 10 cycles: rising edges 7..15 (Figure 48).
    trace.extend((7..=15).map(|t| step(t, Command::PowerDownEnter)));
    trace.push(step(22, Command::PowerDownExit));
    trace.push(write(34, key(0, 1), 6, 11));
    trace.push(step(
        50,
        Command::Read {
            bank: key(0, 1),
            column: 6,
        },
    ));
    assert_same(&config, &trace, 80 * CK, "power-down");
}

/// SRE with its hold, SRX after tCKSR, and traffic after tXS (6.3.4.2).
#[test]
fn self_refresh_entry_hold_and_exit_agree() {
    let config = profile(include_str!(
        "../../../profiles/synthetic-self-refresh.json"
    ));
    let mut trace = vec![step(2, Command::SelfRefreshEnter)];
    // PDE/CNOP held for tCPDED after SRE: rising edges 3..11 (Figure 56).
    trace.extend((3..=11).map(|t| step(t, Command::SelfRefreshHold)));
    trace.push(step(20, Command::SelfRefreshExit));
    trace.push(step(
        72,
        Command::Activate {
            bank: key(1, 0),
            row: 2,
        },
    ));
    trace.push(write(84, key(1, 0), 4, 5));
    trace.push(step(
        100,
        Command::Read {
            bank: key(1, 0),
            column: 4,
        },
    ));
    assert_same(&config, &trace, 130 * CK, "self refresh");
}
