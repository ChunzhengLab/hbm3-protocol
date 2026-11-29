//! Generated command combinations (project acceptance property). Fixed seeds drive the real
//! Simulator with ACT/READ/WRITE/RDA/WRA/PRE/PDE/PDX/MRS sequences on two PCs.
//!
//! Expectations never come from the plan compiler or the checker:
//! - legality direction, final bank state and data come from `Tracker`, a
//!   transcription of JESD238B.01 Table 33 and §6.3.2.3/§6.3.2.3.1 over bank
//!   open/close state (tRCD/tRAS/tRP/tRC are the bank-row timings it consumes);
//! - every other expectation is a metamorphic relation between real runs:
//!   reordering same-time independent inputs, renaming addresses while keeping
//!   geometry and same/different bank-group relations, partitioned `run_until`,
//!   snapshot/restore at arbitrary points, lazily submitted input, and mode
//!   updates that only bind later plans.
//!
//! Relations outside the transcribed rules (bus slots, tCCD/tRTW/tWTR across
//! banks, tRRD/tFAW, power-down and MRS delays) are met with conservative
//! spacing. A sequence that breaks that spacing is out of scope for the
//! direction check only; metamorphic relations still apply. Failures are shrunk
//! to a minimal counterexample and reported with their seed. Parameters are
//! synthetic mechanism values, not device timing.
use hbm3_model::{
    config::{Config, Timing},
    device::{
        BankKey, BankState, Command, CommandInput, InputBatch, Observation, Simulator, WriteInput,
    },
    memory::{Beat, BurstAddress},
    response::{Cause, DeviceConsequence, Diagnostic, DiagnosticKind},
    stack::{Stack, StackBatch},
    types::SimTime,
};
use std::collections::BTreeMap;

const CK: u64 = 1_000_000;
// Synthetic parameters in nCK, written into the profile by `config`.
const WL: u64 = 4;
const RCD: u64 = 10;
const RAS: u64 = 20;
const RP: u64 = 10;
const RC: u64 = 30;
const RTP: u64 = 4;
const TWR: u64 = 20; // tWR, used by explicit PRE and WRITE->RDA (Table 33)
const WR: u64 = 20; // MR3 WR, used by WRITE with AP (§6.3.2.3.1)
const WTR_L: u64 = 8;
// Conservative spacing for relations the tracker does not transcribe.
const ROW_GAP: u64 = 4;
const ACT_GAP: u64 = 5;
const READ_TO_WRITE: u64 = 10;
const SAME_DIRECTION: u64 = 4;
const COLUMN_TO_QUIET: u64 = 40;
const PD_STAY: u64 = 17;
const EXIT_GAP: u64 = 11;
const MRS_GAP: u64 = 5;
const BANKS: [u8; 4] = [0, 1, 5, 10];

fn config() -> Config {
    config_ck(CK)
}
/// The same nCK behaviour on another clock: CK-derived values scale with it.
fn config_ck(ck: u64) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    // Every fs-valued parameter keeps its nCK value on the new clock.
    let scale = |p: &mut hbm3_model::config::Parameter| {
        if p.unit == hbm3_model::config::Unit::Fs {
            p.value = p.value / CK * ck;
        }
    };
    c.timings.values_mut().for_each(scale);
    for (timing, value) in [
        (Timing::RcdRead, RCD * ck),
        (Timing::RcdWrite, RCD * ck),
        (Timing::Ras, RAS * ck),
        (Timing::Rp, RP * ck),
        (Timing::Rc, RC * ck),
        (Timing::Wr, TWR * ck),
        (Timing::Rtp, RTP),
        (Timing::WtrLong, WTR_L),
        (Timing::WtrShort, 4),
    ] {
        c.timings.get_mut(&timing).unwrap().value = value;
    }
    c.ck_period_fs = ck;
    c.write_latency.value = WL;
    let ap = c.auto_precharge.as_mut().unwrap();
    (ap.ras_cycles, ap.rtp_cycles, ap.wr_cycles) = (RAS, RTP, WR);
    let pd: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap();
    c.power_down = pd.power_down;
    let p = c.power_down.as_mut().unwrap();
    for p in [
        &mut p.command_disable,
        &mut p.minimum_stay,
        &mut p.exit_delay,
    ] {
        scale(p);
    }
    c.features.push("power_down".into());
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.mrs = mrs.mrs;
    let m = c.mrs.as_mut().unwrap();
    for p in [
        &mut m.mrd,
        &mut m.mode_delay,
        &mut m.read_to_mrs,
        &mut m.write_to_mrs,
    ] {
        scale(p);
    }
    c.features.push("mrs".into());
    c
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        // xorshift64*
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Op {
    Act,
    Read,
    Write,
    ReadAp,
    WriteAp,
    Pre,
    Pde,
    Pdx,
    Mrs(u8, u8),
}
impl Op {
    fn row_bus(self) -> bool {
        matches!(self, Op::Act | Op::Pre | Op::Pde | Op::Pdx | Op::Mrs(..))
    }
    fn write(self) -> bool {
        matches!(self, Op::Write | Op::WriteAp)
    }
    fn read(self) -> bool {
        matches!(self, Op::Read | Op::ReadAp)
    }
    fn banked(self) -> bool {
        !matches!(self, Op::Pde | Op::Pdx | Op::Mrs(..))
    }
}
/// `row` is the ACT row, or for a column command the row it was generated
/// against (only used to address memory).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Cmd {
    at: u64,
    pc: u8,
    bank: u8,
    row: u32,
    column: u8,
    op: Op,
    name: u32,
}
type Scenario = Vec<Cmd>;

fn bank_key(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn command(c: &Cmd) -> Command {
    let (bank, column) = (bank_key(c.pc, c.bank), c.column);
    match c.op {
        Op::Act => Command::Activate { bank, row: c.row },
        Op::Read => Command::Read { bank, column },
        Op::Write => Command::Write { bank, column },
        Op::ReadAp => Command::ReadAuto { bank, column },
        Op::WriteAp => Command::WriteAuto { bank, column },
        Op::Pre => Command::Precharge { bank },
        Op::Pde => Command::PowerDownEnter,
        Op::Pdx => Command::PowerDownExit,
        Op::Mrs(address, value) => Command::ModeRegisterSet { address, value },
    }
}
/// WL in effect for a command: MR1 OP carries WL in the synthetic MRS fixture.
fn wl_at(s: &Scenario, at: u64) -> u64 {
    s.iter().filter(|c| c.at < at).fold(WL, |wl, c| match c.op {
        Op::Mrs(1, v) => u64::from(v),
        _ => wl,
    })
}
fn wr_at(s: &Scenario, at: u64) -> u64 {
    s.iter().filter(|c| c.at < at).fold(WR, |wr, c| match c.op {
        Op::Mrs(3, v) => u64::from(v),
        _ => wr,
    })
}
fn beat_value(writer: u32, index: u8) -> u32 {
    writer * 16 + u32::from(index) + 1
}

// ---------------------------------------------------------------------------
// Independent tracker: Table 33 and bank row timing, plus conservative spacing.

#[derive(Clone, Copy, Debug, Default)]
struct BankModel {
    open: Option<u32>,
    /// §6.3.2.2: activation, and every timing parameter of an ACT, refers to
    /// its second rising CK edge, one cycle after the command start.
    act: Option<u64>,
    ready: u64,
    last_read: Option<u64>,
    last_write: Option<u64>,
    /// Start of a pending auto precharge (§6.3.2.3.1).
    ap: Option<u64>,
}
#[derive(Clone, Debug, Default)]
struct Tracker {
    banks: BTreeMap<(u8, u8), BankModel>,
    last_row: Option<u64>,
    last_act: Option<u64>,
    last_column: Option<u64>,
    /// Per PC: last READ and last WRITE command times.
    pc_read: [Option<u64>; 2],
    pc_write: [Option<u64>; 2],
    power_down: Option<u64>,
    exit: Option<u64>,
    last_mrs: Option<u64>,
    wl: u64,
    wr: u64,
}
fn after(t: Option<u64>, gap: u64) -> u64 {
    t.map_or(0, |t| t + gap)
}
impl Tracker {
    fn new() -> Self {
        Tracker {
            wl: WL,
            wr: WR,
            ..Default::default()
        }
    }
    fn bank(&self, c: &Cmd) -> BankModel {
        self.banks.get(&(c.pc, c.bank)).copied().unwrap_or_default()
    }
    /// Earliest time allowed by the conservative spacing, or None when the
    /// command is outside the modelled scope in this state.
    fn spacing(&self, c: &Cmd) -> Option<u64> {
        if self.power_down.is_some() != (c.op == Op::Pdx) {
            return None;
        }
        let mut t = after(self.exit, EXIT_GAP).max(after(self.last_mrs, EXIT_GAP));
        if c.op.row_bus() {
            t = t.max(after(self.last_row, ROW_GAP));
        }
        let pc = usize::from(c.pc);
        match c.op {
            Op::Act => t = t.max(after(self.last_act, ACT_GAP)),
            Op::Read | Op::ReadAp => {
                t = t
                    .max(after(self.last_column, 1))
                    .max(after(self.pc_read[pc], SAME_DIRECTION))
                    .max(after(self.pc_write[pc], self.wl + 2 + WTR_L));
            }
            Op::Write | Op::WriteAp => {
                t = t
                    .max(after(self.last_column, 1))
                    .max(after(self.pc_write[pc], SAME_DIRECTION))
                    .max(after(self.pc_read[pc], READ_TO_WRITE));
            }
            Op::Pde | Op::Mrs(..) => {
                t = t.max(after(self.last_column, COLUMN_TO_QUIET));
                if let Op::Mrs(..) = c.op {
                    if self.banks.values().any(|b| b.open.is_some()) {
                        return None;
                    }
                    let ready = self.banks.values().map(|b| b.ready).max().unwrap_or(0);
                    t = t.max(ready).max(after(self.last_mrs, MRS_GAP));
                }
            }
            Op::Pdx => t = t.max(after(self.power_down, PD_STAY)),
            Op::Pre => {
                let b = self.bank(c);
                // A PRE racing a pending auto precharge is not transcribed.
                if b.ap.is_some_and(|ap| c.at < ap) {
                    return None;
                }
            }
        }
        Some(t)
    }
    /// Earliest time allowed by the transcribed rules, or the violated rule
    /// when the bank state forbids the command outright.
    fn rule(&self, c: &Cmd) -> Result<(u64, &'static str), &'static str> {
        if !c.op.banked() {
            return Ok((0, "not banked"));
        }
        let b = self.bank(c);
        let wl = self.wl;
        let candidates: Vec<(u64, &'static str)> = match c.op {
            Op::Act => {
                if b.open.is_some() {
                    return Err("§6.3.2.2 ACT to a bank with an open row");
                }
                // Bounds apply to the ACT's own second rising edge.
                vec![
                    (
                        b.ready.saturating_sub(1),
                        "tRP after PRE / auto precharge (Table 33 note 8)",
                    ),
                    (after(b.act, RC).saturating_sub(1), "tRC"),
                ]
            }
            Op::Read | Op::ReadAp | Op::Write | Op::WriteAp => {
                if b.open.is_none() {
                    return Err(
                        "§6.3.2.3 READ/WRITE needs an activated row (Table 33: after AP illegal)",
                    );
                }
                let mut v = vec![(after(b.act, RCD), "tRCD")];
                if c.op.read() {
                    v.push((
                        after(b.last_write, wl + 2 + WTR_L),
                        "Table 33 WRITE->READ WL+2+tWTR",
                    ));
                }
                if c.op == Op::ReadAp {
                    v.push((
                        after(b.last_write, wl + 2 + TWR.saturating_sub(RTP).max(WTR_L)),
                        "Table 33 WRITE->READ w/ AP WL+2+MAX[RU(tWR/tCK)-tRTP,tWTR]",
                    ));
                }
                v
            }
            Op::Pre => match b.open {
                Some(_) => vec![
                    (after(b.act, RAS), "tRAS"),
                    (after(b.last_read, RTP), "Table 33 READ->PRE tRTP"),
                    (
                        after(b.last_write, wl + 2 + TWR),
                        "Table 33 WRITE->PRE WL+2+RU(tWR/tCK)",
                    ),
                ],
                None => vec![],
            },
            _ => unreachable!(),
        };
        Ok(candidates
            .into_iter()
            .max_by_key(|(t, _)| *t)
            .unwrap_or((0, "none")))
    }
    fn apply(&mut self, c: &Cmd) {
        if c.op.row_bus() {
            self.last_row = Some(c.at);
        }
        let pc = usize::from(c.pc);
        // Pending auto precharges whose start has passed close their banks.
        for b in self.banks.values_mut() {
            if b.ap.is_some_and(|ap| ap <= c.at) {
                b.ap = None;
            }
        }
        let wl = self.wl;
        let wr = self.wr;
        let b = self.banks.entry((c.pc, c.bank)).or_default();
        match c.op {
            Op::Act => {
                *b = BankModel {
                    open: Some(c.row),
                    act: Some(c.at + 1),
                    ready: b.ready,
                    ..Default::default()
                };
                self.last_act = Some(c.at);
            }
            Op::Read | Op::ReadAp => {
                b.last_read = Some(c.at);
                self.last_column = Some(c.at);
                self.pc_read[pc] = Some(c.at);
            }
            Op::Write | Op::WriteAp => {
                b.last_write = Some(c.at);
                self.last_column = Some(c.at);
                self.pc_write[pc] = Some(c.at);
            }
            Op::Pre => {
                b.open = None;
                b.ready = b.ready.max(c.at + RP);
            }
            Op::Pde => self.power_down = Some(c.at),
            Op::Pdx => {
                self.power_down = None;
                self.exit = Some(c.at);
            }
            Op::Mrs(address, value) => {
                self.last_mrs = Some(c.at);
                match address {
                    1 => self.wl = u64::from(value),
                    3 => self.wr = u64::from(value),
                    _ => {}
                }
            }
        }
        // §6.3.2.3.1: RDA starts AP RTP after the READ or once RAS is met; WRA
        // starts it WL+2+WR after the WRITE or once RAS is met.
        let start = match c.op {
            Op::ReadAp => Some(c.at + RTP),
            Op::WriteAp => Some(c.at + wl + 2 + wr),
            _ => None,
        };
        if let Some(start) = start {
            let start = start.max(after(b.act, RAS));
            b.open = None;
            b.ap = Some(start);
            b.ready = start + RP;
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Verdict {
    Legal(Expect),
    /// First illegal time and the commands violating a transcribed rule there.
    Illegal(u64, Vec<u32>),
    OutOfScope(u32),
}
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct Expect {
    open: BTreeMap<(u8, u8), Option<u32>>,
    /// (pc, bank, row, column) -> writer
    memory: BTreeMap<(u8, u8, u32, u8), u32>,
    /// read name -> writer, if the burst was written in this scenario
    reads: BTreeMap<u32, Option<u32>>,
}
fn reference(s: &Scenario) -> Verdict {
    let mut tracker = Tracker::new();
    let mut expect = Expect::default();
    let mut illegal: Option<(u64, Vec<u32>)> = None;
    for c in s {
        if let Some((at, names)) = &mut illegal {
            if c.at > *at {
                break;
            }
            // Same-time peers are judged against the same prior state.
            if let Ok((bound, _)) = tracker.rule(c)
                && c.at >= bound
            {
                continue;
            }
            names.push(c.name);
            continue;
        }
        let Some(spacing) = tracker.spacing(c) else {
            return Verdict::OutOfScope(c.name);
        };
        if c.at < spacing {
            return Verdict::OutOfScope(c.name);
        }
        match tracker.rule(c) {
            Ok((bound, _)) if c.at >= bound => {}
            _ => {
                illegal = Some((c.at, vec![c.name]));
                continue;
            }
        }
        let b = tracker.bank(c);
        // Column commands address the open row; a shrunk sequence may detach
        // the recorded row from it, which leaves memory expectations undefined.
        if (c.op.read() || c.op.write()) && b.open != Some(c.row) {
            return Verdict::OutOfScope(c.name);
        }
        if c.op.write() {
            expect
                .memory
                .insert((c.pc, c.bank, b.open.unwrap(), c.column), c.name);
        }
        if c.op.read() {
            let address = (c.pc, c.bank, b.open.unwrap(), c.column);
            expect
                .reads
                .insert(c.name, expect.memory.get(&address).copied());
        }
        tracker.apply(c);
    }
    if let Some((at, names)) = illegal {
        return Verdict::Illegal(at, names);
    }
    for (key, b) in &tracker.banks {
        expect.open.insert(*key, b.open);
    }
    Verdict::Legal(expect)
}

// ---------------------------------------------------------------------------
// Generation.

/// Returns the scenario and the commands placed exactly on a transcribed bound
/// that is strictly later than every conservative spacing bound.
fn generate(seed: u64, count: u32) -> (Scenario, Vec<u32>) {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let mut tracker = Tracker::new();
    let mut s = vec![];
    let mut boundary = vec![];
    let mut now = 70;
    for name in 0..count {
        let mut c = Cmd {
            at: 0,
            pc: rng.below(2) as u8,
            bank: BANKS[rng.below(BANKS.len() as u64) as usize],
            row: 0,
            column: rng.below(4) as u8,
            op: Op::Act,
            name,
        };
        if tracker.power_down.is_some() {
            c.op = Op::Pdx;
        } else if rng.below(16) == 0 {
            c.op = Op::Pde;
        } else {
            let b = tracker.bank(&c);
            c.op = match (b.open, rng.below(10)) {
                (None, _) => Op::Act,
                (Some(_), 0..=2) => Op::Read,
                (Some(_), 3..=5) => Op::Write,
                (Some(_), 6) => Op::ReadAp,
                (Some(_), 7) => Op::WriteAp,
                _ => Op::Pre,
            };
            c.row = b.open.unwrap_or(rng.below(16) as u32);
        }
        c.at = now;
        let spacing = tracker.spacing(&c).expect("generator stays in scope");
        let (rule, _) = tracker.rule(&c).expect("generator follows bank state");
        let floor = now.max(spacing);
        let slack = match rng.below(4) {
            0 | 1 => 0,
            2 => 1 + rng.below(3),
            _ => 4 + rng.below(12),
        };
        c.at = floor.max(rule) + slack;
        if slack == 0 && rule > floor && c.op.banked() {
            boundary.push(name);
        }
        now = c.at;
        tracker.apply(&c);
        s.push(c);
    }
    (s, boundary)
}
fn inject(s: &Scenario, name: u32) -> Scenario {
    let mut s = s.clone();
    s.iter_mut().find(|c| c.name == name).unwrap().at -= 1;
    s.sort_by_key(|c| c.at);
    s
}

// ---------------------------------------------------------------------------
// Execution and canonical outcome.

#[derive(Clone, Copy, Debug)]
struct Rename {
    swap_pc: bool,
    groups: [u8; 4],
    within: [u8; 4],
    row_xor: u32,
    column_xor: u8,
}
impl Rename {
    fn identity() -> Self {
        Rename {
            swap_pc: false,
            groups: [0, 1, 2, 3],
            within: [0, 1, 2, 3],
            row_xor: 0,
            column_xor: 0,
        }
    }
    /// Table 5: banks 4g..4g+3 form group g for a 16-bank PC. Group and
    /// in-group indices are permuted independently, so same/different group
    /// relations are preserved.
    fn bank(&self, pc: u8, bank: u8) -> (u8, u8) {
        let pc = if self.swap_pc { 1 - pc } else { pc };
        let bank = self.groups[usize::from(bank / 4)] * 4 + self.within[usize::from(bank % 4)];
        (pc, bank)
    }
    fn apply(&self, s: &Scenario) -> Scenario {
        s.iter()
            .map(|c| {
                let (pc, bank) = self.bank(c.pc, c.bank);
                Cmd {
                    pc,
                    bank,
                    row: c.row ^ self.row_xor,
                    column: c.column ^ self.column_xor,
                    ..*c
                }
            })
            .collect()
    }
}
#[derive(Clone, Debug, Default)]
struct Run {
    flip: bool,
    rename: Option<Rename>,
    cuts: Vec<u64>,
    restore: bool,
    lazy: bool,
}
/// (pc, bank, row, column) of a written burst.
type MemoryKey = (u8, u8, u32, u8);
#[derive(Debug, Clone, PartialEq, Eq)]
struct Outcome {
    failure: Option<(u64, String, Vec<u32>)>,
    committed: Vec<(u64, u32)>,
    reads: Vec<(u32, u8, u32, u32)>,
    banks: Vec<((u8, u8), BankState)>,
    memory: Vec<(MemoryKey, Vec<(u32, u32)>)>,
    /// A8: every diagnostic is complete with resolvable fact causes or names a
    /// typed limit, and every rejection here is complete.
    explained: bool,
}
fn id(name: u32, flip: bool) -> String {
    format!("c{:05}", if flip { 99_999 - name } else { name })
}
fn name_of(id: &str, flip: bool) -> Option<u32> {
    let n: u32 = id.strip_prefix('c')?.parse().ok()?;
    Some(if flip { 99_999 - n } else { n })
}
fn batches(s: &Scenario, flip: bool) -> Vec<InputBatch> {
    batches_ck(s, flip, CK)
}
fn batches_ck(s: &Scenario, flip: bool, ck: u64) -> Vec<InputBatch> {
    let mut map: BTreeMap<u64, InputBatch> = BTreeMap::new();
    fn entry(map: &mut BTreeMap<u64, InputBatch>, at: u64) -> &mut InputBatch {
        map.entry(at).or_insert_with(|| InputBatch {
            at: SimTime(at),
            commands: vec![],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
    }
    for c in s {
        entry(&mut map, c.at * ck).commands.push(CommandInput {
            id: id(c.name, flip),
            command: command(c),
        });
        if c.op.write() {
            let first = (c.at + wl_at(s, c.at)) * ck;
            for index in 0..8u8 {
                entry(&mut map, first + u64::from(index) * ck / 4)
                    .writes
                    .push(WriteInput {
                        transfer: id(c.name, flip),
                        index,
                        beat: Beat {
                            value: beat_value(c.name, index),
                            known_mask: u32::MAX,
                            ..Default::default()
                        },
                        raw: None,
                    });
            }
        }
    }
    let mut out: Vec<_> = map.into_values().collect();
    if flip {
        for b in &mut out {
            b.commands.reverse();
            b.writes.reverse();
        }
    }
    out
}
fn horizon(s: &Scenario) -> u64 {
    (s.last().map_or(0, |c| c.at) + 120) * CK
}
fn execute(s: &Scenario, run: &Run) -> (Outcome, Vec<u8>) {
    let (outcome, bytes, _) = execute_explained(s, run);
    (outcome, bytes)
}
/// Also returns the stop message, which names renamed IDs and so stays out of
/// the compared outcome.
fn execute_explained(s: &Scenario, run: &Run) -> (Outcome, Vec<u8>, String) {
    let rename = run.rename.unwrap_or_else(Rename::identity);
    let renamed = rename.apply(s);
    let end = horizon(s);
    let mut sim = Simulator::new(config().validate().unwrap());
    let mut pending = batches(&renamed, run.flip).into_iter().peekable();
    if !run.lazy {
        for b in pending.by_ref() {
            sim.enqueue_batch(b).unwrap();
        }
    }
    let mut stops: Vec<u64> = run.cuts.iter().copied().filter(|t| *t < end).collect();
    stops.sort_unstable();
    stops.dedup();
    stops.push(end);
    let mut observations = vec![];
    let mut failed = false;
    for stop in stops {
        while let Some(b) = pending.next_if(|b| b.at.0 <= stop) {
            sim.enqueue_batch(b).unwrap();
        }
        let result = sim.run_until(SimTime(stop));
        observations.extend(sim.drain_observations());
        if result.is_err() {
            failed = true;
            break;
        }
        if run.restore {
            sim = Simulator::from_snapshot_bytes(
                &sim.snapshot_bytes("generated").unwrap(),
                "generated",
            )
            .unwrap();
        }
    }
    let stop = failed.then(|| {
        sim.diagnostics()
            .last()
            .cloned()
            .expect("a stop carries a diagnostic")
    });
    let outcome = project(&sim, s, &observations, stop.as_ref(), run.flip, rename);
    let bytes = sim.snapshot_bytes("generated").unwrap();
    let message = sim
        .diagnostics()
        .last()
        .map(|d| d.message.clone())
        .unwrap_or_default();
    (outcome, bytes, message)
}
/// The canonical, ID- and address-independent projection of one channel.
fn project(
    sim: &Simulator,
    s: &Scenario,
    observations: &[Observation],
    stop: Option<&Diagnostic>,
    flip: bool,
    rename: Rename,
) -> Outcome {
    let failure = stop.map(|d| {
        let names = match &d.consequence {
            DeviceConsequence::CandidatesRejected { operations } => {
                let mut v: Vec<_> = operations.iter().filter_map(|o| name_of(o, flip)).collect();
                v.sort_unstable();
                v
            }
            _ => vec![],
        };
        (d.at.0, format!("{:?}", d.kind), names)
    });
    let mut committed: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "CommandCommitted")
        .filter_map(|o| Some((o.at.0, name_of(&o.id, flip)?)))
        .collect();
    committed.sort_unstable();
    let mut reads: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .filter_map(|o| {
            let beat = o.beat?;
            Some((
                name_of(&o.id, flip)?,
                o.index?,
                beat.value & beat.known_mask,
                beat.known_mask,
            ))
        })
        .collect();
    reads.sort_unstable();
    let mut banks = vec![];
    let mut memory = vec![];
    for c in s {
        if !c.op.banked() {
            continue;
        }
        let (pc, bank) = rename.bank(c.pc, c.bank);
        let state = match sim.bank(bank_key(pc, bank)) {
            BankState::Active { row } => BankState::Active {
                row: row ^ rename.row_xor,
            },
            other => other,
        };
        banks.push(((c.pc, c.bank), state));
        if c.op.write() {
            let beats = sim.read_memory(BurstAddress {
                channel: 0,
                pc,
                sid: 0,
                bank,
                row: c.row ^ rename.row_xor,
                column: c.column ^ rename.column_xor,
            });
            memory.push((
                (c.pc, c.bank, c.row, c.column),
                beats
                    .iter()
                    .map(|b| (b.value & b.known_mask, b.known_mask))
                    .collect(),
            ));
        }
    }
    banks.sort_by_key(|(k, _)| *k);
    banks.dedup();
    memory.sort();
    memory.dedup();
    let state = sim.inspect();
    let explained = sim.diagnostics().iter().all(|d| {
        let resolved = d.causes.iter().all(|c| match c {
            // A rejected candidate's request is published in its decision.
            Cause::Fact(r) => {
                d.decision
                    .as_ref()
                    .and_then(|x| x.request.as_ref())
                    .is_some_and(|f| &f.reference == r)
                    || state.control_facts.iter().any(|f| &f.reference == r)
                    || state
                        .operations
                        .iter()
                        .any(|p| p.id == r.operation && p.facts.contains_key(&r.fact))
            }
            _ => true,
        });
        d.evidence_complete == d.evidence_limit.is_none()
            && (!d.evidence_complete || resolved && d.rules.iter().all(|r| !r.source.is_empty()))
            && (d.kind != DiagnosticKind::CandidateRejected || d.evidence_complete)
    });
    Outcome {
        failure,
        committed,
        reads,
        banks,
        memory,
        explained,
    }
}

// ---------------------------------------------------------------------------
// Properties.

/// Checks one scenario; returns the first violated relation.
fn check(s: &Scenario, seed: u64) -> Result<(), String> {
    let (base, bytes, message) = execute_explained(s, &Run::default());
    if !base.explained {
        return Err(format!(
            "evidence: incomplete or unresolved diagnostic: {message}"
        ));
    }
    match reference(s) {
        Verdict::Legal(expect) => {
            if let Some(f) = &base.failure {
                return Err(format!(
                    "direction: reference legal, core failed {f:?}: {message}"
                ));
            }
            for c in s {
                if !base.committed.iter().any(|(_, n)| *n == c.name) {
                    return Err(format!("direction: legal command {} not committed", c.name));
                }
            }
            for ((pc, bank), state) in &base.banks {
                let open = expect.open.get(&(*pc, *bank)).copied().flatten();
                let ok = match (open, state) {
                    (Some(row), BankState::Active { row: r }) => row == *r,
                    (None, BankState::Idle) => true,
                    _ => false,
                };
                if !ok {
                    return Err(format!(
                        "state: bank {pc}/{bank} expected {open:?}, got {state:?}"
                    ));
                }
            }
            for ((pc, bank, row, column), beats) in &base.memory {
                let writer = expect.memory[&(*pc, *bank, *row, *column)];
                let want: Vec<_> = (0..8).map(|i| (beat_value(writer, i), u32::MAX)).collect();
                if *beats != want {
                    return Err(format!(
                        "data: {pc}/{bank}/{row}/{column} expected writer {writer}"
                    ));
                }
            }
            for (read, writer) in &expect.reads {
                let got: Vec<_> = base.reads.iter().filter(|r| r.0 == *read).collect();
                let ok = got.len() == 8
                    && got.iter().all(|(_, i, v, m)| match writer {
                        Some(w) => *m == u32::MAX && *v == beat_value(*w, *i),
                        None => *m == 0,
                    });
                if !ok {
                    return Err(format!(
                        "data: read {read} expected writer {writer:?}, got {got:?}"
                    ));
                }
            }
        }
        Verdict::Illegal(at, names) => {
            let Some((_, _, rejected)) = &base.failure else {
                return Err(format!(
                    "direction: reference illegal {names:?} at {at}, core accepted"
                ));
            };
            if !names.iter().any(|n| rejected.contains(n)) {
                return Err(format!(
                    "direction: reference rejects {names:?} at {at}, core rejected {rejected:?}"
                ));
            }
            for c in s.iter().filter(|c| c.at < at) {
                if !base.committed.iter().any(|(_, n)| *n == c.name) {
                    return Err(format!("atomicity: earlier legal command {} lost", c.name));
                }
            }
            if let Some(c) = s
                .iter()
                .find(|c| c.at > at && base.committed.iter().any(|(_, n)| *n == c.name))
            {
                return Err(format!("strict stop: later command {} committed", c.name));
            }
        }
        Verdict::OutOfScope(_) => {}
    }
    let mut rng = Rng(seed ^ 0xA5A5_5A5A_DEAD_BEEF | 1);
    let flipped = execute(
        s,
        &Run {
            flip: true,
            ..Default::default()
        },
    )
    .0;
    if flipped != base {
        return Err(format!(
            "reorder: {:?} vs {:?}",
            base.failure, flipped.failure
        ));
    }
    let mut groups = [0u8, 1, 2, 3];
    let mut within = [0u8, 1, 2, 3];
    for i in (1..4).rev() {
        groups.swap(i, rng.below(i as u64 + 1) as usize);
        within.swap(i, rng.below(i as u64 + 1) as usize);
    }
    let rename = Rename {
        swap_pc: rng.below(2) == 1,
        groups,
        within,
        row_xor: rng.below(16) as u32,
        column_xor: rng.below(4) as u8,
    };
    let renamed = execute(
        s,
        &Run {
            rename: Some(rename),
            ..Default::default()
        },
    )
    .0;
    if renamed != base {
        return Err(format!(
            "rename {rename:?}: {:?} vs {:?}",
            base.failure, renamed.failure
        ));
    }
    // Cut points depend on the seed and command identities only, so a
    // shrunk sequence keeps the cuts of the commands it retains.
    let mut cuts: Vec<u64> = (0..6)
        .map(|_| (70 + rng.below(400)) * CK + rng.below(4) * CK / 4)
        .collect();
    // Also cut at decode times, where same-time groups meet.
    cuts.extend(
        s.iter()
            .filter(|c| ((u64::from(c.name) * 0x9E37_79B9) ^ seed).is_multiple_of(4))
            .map(|c| c.at * CK + CK / 2),
    );
    let (partitioned, partitioned_bytes) = execute(
        s,
        &Run {
            cuts: cuts.clone(),
            ..Default::default()
        },
    );
    // After a stop, `closed` records the caller's last completed boundary,
    // which legitimately depends on the partition; the outcome may not.
    let comparable = base.failure.is_none();
    if partitioned != base || (comparable && partitioned_bytes != bytes) {
        return Err(format!("partitioned run_until differs at cuts {cuts:?}"));
    }
    let (restored, restored_bytes) = execute(
        s,
        &Run {
            cuts: cuts.clone(),
            restore: true,
            ..Default::default()
        },
    );
    if restored != base || (comparable && restored_bytes != bytes) {
        return Err(format!("snapshot/restore differs at cuts {cuts:?}"));
    }
    let lazy = execute(
        s,
        &Run {
            cuts,
            lazy: true,
            ..Default::default()
        },
    )
    .0;
    if lazy != base {
        return Err(format!(
            "lazily submitted input: {:?} vs {:?}",
            base.failure, lazy.failure
        ));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Shrinking.

/// Greedy delta debugging: drop chunks and single commands, fold PC1 onto
/// PC0, merge banks, and close time gaps, keeping each step that still fails.
fn shrink(mut s: Scenario, fails: &dyn Fn(&Scenario) -> bool) -> Scenario {
    loop {
        let before = s.clone();
        let mut chunk = s.len() / 2;
        while chunk >= 1 {
            let mut i = 0;
            while i < s.len() {
                let mut t = s.clone();
                t.drain(i..(i + chunk).min(t.len()));
                if !t.is_empty() && fails(&t) {
                    s = t;
                } else {
                    i += chunk;
                }
            }
            chunk /= 2;
        }
        let t: Scenario = s.iter().map(|c| Cmd { pc: 0, ..*c }).collect();
        if t != s && fails(&t) {
            s = t;
        }
        let mut keys: Vec<(u8, u8)> = s.iter().map(|c| (c.pc, c.bank)).collect();
        keys.sort_unstable();
        keys.dedup();
        for &(pc, bank) in &keys {
            for &(to_pc, to_bank) in &keys {
                if (to_pc, to_bank) >= (pc, bank) {
                    continue;
                }
                let t: Scenario = s
                    .iter()
                    .map(|c| match (c.pc, c.bank) == (pc, bank) {
                        true => Cmd {
                            pc: to_pc,
                            bank: to_bank,
                            ..*c
                        },
                        false => *c,
                    })
                    .collect();
                if fails(&t) {
                    s = t;
                    break;
                }
            }
        }
        for i in 0..s.len() {
            // Keep the first command after the preinitialized start-up window.
            let gap = if i == 0 {
                s[0].at.saturating_sub(70)
            } else {
                s[i].at - s[i - 1].at
            };
            let mut step = gap / 2;
            while step >= 1 {
                let mut t = s.clone();
                for c in &mut t[i..] {
                    c.at -= step;
                }
                if fails(&t) {
                    s = t;
                    break;
                }
                step /= 2;
            }
        }
        if s == before {
            return s;
        }
    }
}
fn report(seed: u64, s: &Scenario, error: &str) -> ! {
    let category = |e: &str| e.split(':').next().unwrap_or_default().to_string();
    let wanted = category(error);
    let small = shrink(s.clone(), &|t| {
        check(t, seed).is_err_and(|e| category(&e) == wanted)
    });
    let detail = check(&small, seed).err().unwrap_or_default();
    let lines: Vec<String> = small
        .iter()
        .map(|c| {
            format!(
                "  {:>5} nCK pc{} b{:<2} r{} c{} {:?} #{}",
                c.at, c.pc, c.bank, c.row, c.column, c.op, c.name
            )
        })
        .collect();
    panic!(
        "seed {seed}: {error}\nminimal counterexample ({} of {} commands): {detail}\n{}",
        small.len(),
        s.len(),
        lines.join("\n")
    );
}

#[derive(Default, Debug)]
struct Coverage {
    legal: usize,
    illegal: usize,
    out_of_scope: usize,
    same_time: usize,
    auto_precharge: usize,
    power_down: usize,
    rules: BTreeMap<&'static str, usize>,
}

/// The clean sequence of a seed plus, when one exists, a copy with one
/// command moved a cycle before the transcribed bound it was placed on.
fn cases(seed: u64) -> Vec<(Scenario, Option<&'static str>)> {
    let (s, boundary) = generate(seed, 36);
    let mut out = vec![(s.clone(), None)];
    if !boundary.is_empty() {
        let mut rng = Rng(seed + 7);
        let name = boundary[rng.below(boundary.len() as u64) as usize];
        let mut tracker = Tracker::new();
        for c in s.iter().take_while(|c| c.name != name) {
            tracker.apply(c);
        }
        let rule = tracker
            .rule(s.iter().find(|c| c.name == name).unwrap())
            .unwrap()
            .1;
        out.push((inject(&s, name), Some(rule)));
    }
    out
}
const SEEDS: u64 = 32;
fn run_seeds(part: u64) {
    for seed in (part * SEEDS / 4)..((part + 1) * SEEDS / 4) {
        for (case, _) in cases(seed) {
            if let Err(error) = check(&case, seed) {
                report(seed, &case, &error);
            }
        }
    }
}
#[test]
fn generated_sequences_hold_reference_direction_and_relations_part_0() {
    run_seeds(0);
}
#[test]
fn generated_sequences_hold_reference_direction_and_relations_part_1() {
    run_seeds(1);
}
#[test]
fn generated_sequences_hold_reference_direction_and_relations_part_2() {
    run_seeds(2);
}
#[test]
fn generated_sequences_hold_reference_direction_and_relations_part_3() {
    run_seeds(3);
}

/// Guards against a degenerate generator: the seeds must exercise legal and
/// illegal directions, same-time inputs, auto precharge, power-down and
/// several distinct transcribed bounds.
#[test]
fn generated_sequences_cover_the_intended_relations() {
    let mut coverage = Coverage::default();
    for seed in 0..SEEDS {
        for (case, rule) in cases(seed) {
            match reference(&case) {
                Verdict::Legal(_) => coverage.legal += 1,
                Verdict::Illegal(..) => coverage.illegal += 1,
                Verdict::OutOfScope(_) => coverage.out_of_scope += 1,
            }
            if let Some(rule) = rule {
                *coverage.rules.entry(rule).or_default() += 1;
                continue;
            }
            coverage.same_time += case.windows(2).filter(|w| w[0].at == w[1].at).count();
            coverage.auto_precharge += case
                .iter()
                .filter(|c| matches!(c.op, Op::ReadAp | Op::WriteAp))
                .count();
            coverage.power_down += case.iter().filter(|c| c.op == Op::Pde).count();
        }
    }
    assert_eq!(coverage.out_of_scope, 0, "{coverage:?}");
    assert!(
        coverage.legal == SEEDS as usize && coverage.illegal >= 24,
        "{coverage:?}"
    );
    assert!(
        coverage.same_time >= 60 && coverage.auto_precharge >= 60,
        "{coverage:?}"
    );
    assert!(
        coverage.power_down >= 20 && coverage.rules.len() >= 5,
        "{coverage:?}"
    );
    assert!(
        coverage.rules.keys().any(|r| r.contains("READ w/ AP")),
        "the WRITE->RDA composite bound must be injected: {coverage:?}"
    );
}

/// MR updates bind only plans after their effective time: the prefix trace is
/// unchanged by an MRS that follows it, and later plans honour the new WL/WR
/// exactly at the transcribed bounds.
#[test]
fn generated_mode_updates_change_only_later_plans() {
    for seed in 0..8u64 {
        let (prefix, _) = generate(seed, 16);
        let mut rng = Rng(seed + 99);
        // Quiesce: close every open bank, then program MR1 (WL) and MR3 (WR).
        let mut tracker = Tracker::new();
        for c in &prefix {
            tracker.apply(c);
        }
        let mut s = prefix.clone();
        let mut now = s.last().unwrap().at;
        let mut name = 1000;
        if tracker.power_down.is_some() {
            now = now.max(
                tracker
                    .spacing(&Cmd {
                        at: now,
                        pc: 0,
                        bank: 0,
                        row: 0,
                        column: 0,
                        op: Op::Pdx,
                        name,
                    })
                    .unwrap(),
            );
            let c = Cmd {
                at: now,
                pc: 0,
                bank: 0,
                row: 0,
                column: 0,
                op: Op::Pdx,
                name,
            };
            tracker.apply(&c);
            s.push(c);
            name += 1;
        }
        let open: Vec<_> = tracker
            .banks
            .iter()
            .filter(|(_, b)| b.open.is_some())
            .map(|(k, _)| *k)
            .collect();
        for (pc, bank) in open {
            let mut c = Cmd {
                at: now,
                pc,
                bank,
                row: 0,
                column: 0,
                op: Op::Pre,
                name,
            };
            c.at = now
                .max(tracker.spacing(&c).unwrap())
                .max(tracker.rule(&c).unwrap().0);
            now = c.at;
            tracker.apply(&c);
            s.push(c);
            name += 1;
        }
        let wl = 5 + rng.below(4) as u8;
        // MR3 WR may not go below tWR (AC minimum).
        let wr = TWR as u8 + rng.below(11) as u8;
        for op in [Op::Mrs(1, wl), Op::Mrs(3, wr)] {
            let mut c = Cmd {
                at: now,
                pc: 0,
                bank: 0,
                row: 0,
                column: 0,
                op,
                name,
            };
            c.at = now.max(tracker.spacing(&c).unwrap());
            now = c.at;
            tracker.apply(&c);
            s.push(c);
            name += 1;
        }
        let mrs_at = now;
        // Suffix: per bank ACT -> WRITE with AP -> ACT at the new AP bound.
        for (i, &(pc, bank)) in [(0u8, 0u8), (1, 5)].iter().enumerate() {
            for op in [Op::Act, Op::WriteAp, Op::Act] {
                let mut c = Cmd {
                    at: now,
                    pc,
                    bank,
                    row: i as u32 + 3,
                    column: 1,
                    op,
                    name,
                };
                c.row = tracker.bank(&c).open.unwrap_or(c.row);
                c.at = now
                    .max(tracker.spacing(&c).unwrap())
                    .max(tracker.rule(&c).unwrap().0);
                now = c.at;
                tracker.apply(&c);
                s.push(c);
                name += 1;
            }
        }
        assert_eq!(wl_at(&s, mrs_at + 1), u64::from(wl));
        assert_eq!(wr_at(&s, mrs_at + 1), u64::from(wr));
        if let Err(error) = check(&s, seed) {
            report(seed, &s, &error);
        }
        // The ACT placed on the new WRA bound is rejected one cycle earlier.
        let last = s.last().unwrap().name;
        let early = inject(&s, last);
        assert!(matches!(reference(&early), Verdict::Illegal(_, ref n) if n == &vec![last]));
        if let Err(error) = check(&early, seed) {
            report(seed, &early, &error);
        }
        // Earlier facts are identical with and without the MRS and the
        // commands after it: same trace before the MRS (receipts of the later
        // inputs aside) and the same earlier plans at the same time.
        let earlier: Vec<String> = s
            .iter()
            .filter(|c| c.at < mrs_at)
            .map(|c| id(c.name, false))
            .collect();
        let facts = |t: &Scenario| {
            let mut sim = Simulator::new(config().validate().unwrap());
            for b in batches(t, false) {
                sim.enqueue_batch(b).unwrap();
            }
            sim.run_until(SimTime(horizon(&s))).unwrap();
            let trace: Vec<_> = sim
                .drain_observations()
                .into_iter()
                .filter(|o| o.at.0 < mrs_at * CK && (o.id.is_empty() || earlier.contains(&o.id)))
                .collect();
            let plans: Vec<_> = sim
                .inspect()
                .operations
                .into_iter()
                .filter(|p| earlier.contains(&p.id))
                .collect();
            (trace, plans)
        };
        let without: Scenario = s.iter().copied().filter(|c| c.at < mrs_at).collect();
        // Later commands may retire superseded earlier plans; every plan both
        // runs still retain must be unchanged.
        let ((trace, plans), (bare_trace, bare_plans)) = (facts(&s), facts(&without));
        assert!(trace == bare_trace, "seed {seed}: earlier trace changed");
        let mut shared = 0;
        for plan in &plans {
            if let Some(bare) = bare_plans.iter().find(|p| p.id == plan.id) {
                assert!(plan == bare, "seed {seed}: plan {} changed", plan.id);
                shared += 1;
            }
        }
        assert!(shared > 0, "seed {seed}: no earlier plan left to compare");
    }
}

/// The shrinker must reduce a large failing input to its essential commands
/// (checked against a predicate that does not involve the simulator).
#[test]
fn shrinker_reduces_to_a_minimal_counterexample() {
    for seed in 0..8u64 {
        let (s, _) = generate(seed, 40);
        // Failure: some WRITE with AP followed later by an ACT to the same bank.
        let fails = |t: &Scenario| {
            t.iter().any(|w| {
                w.op == Op::WriteAp
                    && t.iter()
                        .any(|a| a.op == Op::Act && a.at > w.at && (a.pc, a.bank) == (w.pc, w.bank))
            })
        };
        if !fails(&s) {
            continue;
        }
        let small = shrink(s, &fails);
        assert!(fails(&small));
        assert_eq!(small.len(), 2, "seed {seed}: {small:?}");
        assert_eq!(small[0].pc, 0, "PC folding");
        assert_eq!(small[1].at - small[0].at, 1, "time gaps close");
        return;
    }
    panic!("no generated scenario exercised the shrinker");
}

// ---------------------------------------------------------------------------
// Stack (docs/architecture.md): channels share no timing and no state. Each channel of a
// stack must behave exactly like the same sequence on a lone Simulator, also
// on a different CK, whichever channel index (and so processing order) it has.

/// A second clock with no integer relation to CK: same-time events across
/// channels still occur at common multiples.
const CK2: u64 = 1_250_000;
type Lane<'a> = (u8, &'a Scenario, u64);
fn lone(s: &Scenario, ck: u64) -> Outcome {
    let mut sim = Simulator::new(config_ck(ck).validate().unwrap());
    for b in batches_ck(s, false, ck) {
        sim.enqueue_batch(b).unwrap();
    }
    let failed = sim
        .run_until(SimTime((s.last().map_or(0, |c| c.at) + 120) * ck))
        .is_err();
    let observations = sim.drain_observations();
    let stop = failed.then(|| sim.diagnostics().last().cloned().unwrap());
    project(
        &sim,
        s,
        &observations,
        stop.as_ref(),
        false,
        Rename::identity(),
    )
}
fn run_stack(lanes: &[Lane<'_>], cuts: &[u64], restore: bool) -> (Stack, BTreeMap<u8, Outcome>) {
    let mut stack = Stack::new(
        lanes
            .iter()
            .map(|(c, _, ck)| (*c, config_ck(*ck)))
            .collect(),
    )
    .unwrap();
    let mut plan: BTreeMap<u64, StackBatch> = BTreeMap::new();
    for (channel, s, ck) in lanes {
        for b in batches_ck(s, false, *ck) {
            plan.entry(b.at.0)
                .or_insert_with(|| StackBatch {
                    at: b.at,
                    stack: vec![],
                    channels: BTreeMap::new(),
                })
                .channels
                .insert(*channel, b);
        }
    }
    for b in plan.into_values() {
        stack.enqueue(b).unwrap();
    }
    let end = lanes
        .iter()
        .map(|(_, s, ck)| (s.last().map_or(0, |c| c.at) + 120) * ck)
        .max()
        .unwrap();
    let mut stops: Vec<u64> = cuts.iter().copied().filter(|t| *t < end).collect();
    stops.sort_unstable();
    stops.dedup();
    stops.push(end);
    let mut observations: BTreeMap<u8, Vec<Observation>> = BTreeMap::new();
    for stop in stops {
        let result = stack.run_until(SimTime(stop));
        for (channel, o) in stack.drain_observations() {
            observations.entry(channel).or_default().push(o);
        }
        if result.is_err() {
            break;
        }
        if restore {
            stack = Stack::from_snapshot_bytes(&stack.snapshot_bytes("stack").unwrap(), "stack")
                .unwrap();
        }
    }
    let outcomes = lanes
        .iter()
        .map(|(channel, s, _)| {
            let stop = stack
                .diagnostics()
                .iter()
                .rev()
                .find(|d| d.channel == Some(*channel))
                .map(|d| d.diagnostic.clone());
            let empty = vec![];
            let outcome = project(
                stack.channel(*channel).unwrap(),
                s,
                observations.get(channel).unwrap_or(&empty),
                stop.as_ref(),
                false,
                Rename::identity(),
            );
            (*channel, outcome)
        })
        .collect();
    (stack, outcomes)
}

#[test]
fn stack_channels_match_lone_runs_on_any_clock_index_and_partition_part_0() {
    stack_seeds(0..4);
}
#[test]
fn stack_channels_match_lone_runs_on_any_clock_index_and_partition_part_1() {
    stack_seeds(4..8);
}
fn stack_seeds(seeds: std::ops::Range<u64>) {
    for seed in seeds {
        let (a, boundary) = generate(seed, 30);
        let (b, _) = generate(seed + 1000, 30);
        let (lone_a, lone_b) = (lone(&a, CK), lone(&b, CK2));
        // Independence, and the processing order of channels is irrelevant.
        for lanes in [[(0, &a, CK), (1, &b, CK2)], [(1, &a, CK), (0, &b, CK2)]] {
            let (stack, outcomes) = run_stack(&lanes, &[], false);
            let (ia, ib) = (lanes[0].0, lanes[1].0);
            assert_eq!(outcomes[&ia], lone_a, "seed {seed}: channel {ia}");
            assert_eq!(outcomes[&ib], lone_b, "seed {seed}: channel {ib}");
            assert!(stack.diagnostics().is_empty() && !stack.stopped());
        }
        // Partitioned run_until and snapshot/restore at arbitrary points.
        let lanes = [(0, &a, CK), (1, &b, CK2)];
        let (whole, _) = run_stack(&lanes, &[], false);
        let bytes = whole.snapshot_bytes("stack").unwrap();
        let mut rng = Rng(seed | 1);
        let cuts: Vec<u64> = (0..8)
            .map(|_| (70 + rng.below(300)) * CK + rng.below(8) * CK / 8)
            .collect();
        for restore in [false, true] {
            let (parts, _) = run_stack(&lanes, &cuts, restore);
            assert!(
                parts.snapshot_bytes("stack").unwrap() == bytes,
                "seed {seed}: restore {restore} cuts {cuts:?}"
            );
        }
        // A violation in one channel: that channel matches its lone run; the
        // stack stops there and the other channel keeps exactly its own
        // commits up to that time (no cross-channel effect, no rollback).
        if let Some(&name) = boundary.first() {
            let bad = inject(&a, name);
            let lone_bad = lone(&bad, CK);
            let at = lone_bad.failure.as_ref().unwrap().0;
            let (stack, outcomes) = run_stack(&[(0, &bad, CK), (1, &b, CK2)], &[], false);
            assert!(stack.stopped());
            assert_eq!(outcomes[&0], lone_bad, "seed {seed}");
            let kept: Vec<_> = lone_b.committed.iter().filter(|(t, _)| *t <= at).collect();
            let got: Vec<_> = outcomes[&1].committed.iter().collect();
            assert_eq!(got, kept, "seed {seed}");
        }
    }
}
