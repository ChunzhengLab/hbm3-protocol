//! Independent row repair regressions; all timings, groups and resource counts synthetic.
//! Line anchors below refer to ref/hbm3/JESD238B.01-HBM3.md (not model code).
//! Tables 108/114/115/130/131/132 are transcribed below. No core encoder,
//! repair evaluator, resource-code helper or plan is used as an oracle.
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::{Config, Startup, Timing, TransferFailurePolicy},
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::{Instruction, PortEvent},
    lifecycle::{InitAction, InitState},
    memory::{Beat, BurstAddress},
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    row_repair::{RowRepairState, SelfRepairRun},
    stack::{Stack, StackBatch, StackEvent, StackInput},
    types::{SimDuration, SimTime},
    wsp::WspPinSession,
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const S: u64 = 2_000 * NS;
const H: u64 = 3_000 * NS;
const TEST: u64 = 20_000 * NS;
const REPAIR: u64 = 30_000 * NS;
const HEAL: u64 = 40_000 * NS;
const CANCEL: u64 = 1_000 * NS;
const INIT3: u64 = 4_000_000 * NS;
const SNAP: &str = "synthetic-l3-row-regressions";
fn bit(b: bool) -> Logic {
    if b { Logic::One } else { Logic::Zero }
}
fn bits(value: u32, width: usize) -> Vec<Logic> {
    (0..width).map(|i| bit(value & (1 << i) != 0)).collect()
}
fn cfg() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    c.startup = Startup::Preinitialized;
    let identity: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-device-id.json")).unwrap();
    c.device_identity = identity.device_identity;
    // PPR ignores RA0 and RA2: rows 0x120/121/124/125 are one group.
    c.device_identity.as_mut().unwrap().ppr_ignored_row_bits = Some(5);
    c.device_identity.as_mut().unwrap().shared_repair_resources = Some(false);
    let evidence = serde_json::json!({"kind":"Synthetic","document":"row repair regression","locator":"invented counts, groups and fs timings; not vendor certification"});
    let parameter = |value| serde_json::json!({"value":value,"unit":"Fs","evidence":evidence});
    c.row_repair = Some(
        serde_json::from_value(serde_json::json!({
            "soft_delay":parameter(S), "hard_delay":parameter(H),
            "resources_per_bank":{"count":2,"evidence":evidence},
            "self_repair":{"group_1c":[0,1,2,3,4,5,6,7],"group_1d":[8,9,10,11,12,13,14,15],
              "groups_evidence":evidence,"heal_max":parameter(HEAL),"repair_max":parameter(REPAIR),
              "test_max":parameter(TEST),"cancel_max":parameter(CANCEL)}
        }))
        .unwrap(),
    );
    c
}
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn address(row: u32) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row,
        column: 3,
    }
}
// Tables 114/115 L14107–14146/L14189–14220: [0] START,
// [16:1] ROW, [20:17] BANK, [22:21] SID, [23] PC, [24] UNDO,
// [25] LOCK (hard [25:24] reserved). This is a literal host encoding.
fn row_word(b: BankKey, row: u32, undo: bool, lock: bool) -> u32 {
    1 | (row << 1)
        | (u32::from(b.bank) << 17)
        | (u32::from(b.sid) << 21)
        | (u32::from(b.pc) << 23)
        | (u32::from(undo) << 24)
        | (u32::from(lock) << 25)
}
// Table 131 L16036–16066: override[8], rate[7:6], SID[5:4], type[3:2].
// SR_PROGRESS[1:0] is read-only; deliberately set to 11 in host input.
fn self_word(kind: u32, sid: u32, rate: u32, over: bool) -> u32 {
    3 | (kind << 2) | (sid << 4) | (rate << 6) | (u32::from(over) << 8)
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
fn wir(code: u16) -> Vec<PortEvent> {
    std::iter::once(rising(true, false, None))
        .chain(
            bits(u32::from(code), 13)
                .into_iter()
                .map(|b| rising(true, false, Some(b))),
        )
        .chain([update(true)])
        .collect()
}
fn batch(at: u64, cmd: Command) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("l3-{at}"),
            command: cmd,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
/// Enqueues `command` at `at` fs and runs the simulator (`issue` elsewhere only enqueues).
fn issue_and_run(s: &mut Simulator, at: u64, cmd: Command) -> Result<(), String> {
    s.enqueue_batch(batch(at, cmd))?;
    s.run_until(SimTime(at))
}
struct Core {
    s: Simulator,
    t: u64,
    inputs: Vec<InputBatch>,
}
impl Core {
    fn new(c: Config) -> Self {
        Self {
            s: Simulator::new(c.validate().unwrap()),
            t: 0,
            inputs: vec![],
        }
    }
    fn fresh() -> Self {
        Self::new(cfg())
    }
    fn send(&mut self, at: u64, cmd: Command) {
        let b = batch(at, cmd);
        self.inputs.push(b.clone());
        self.s.enqueue_batch(b).unwrap();
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn port(&mut self, e: PortEvent) -> Logic {
        self.send(self.t + 1, Command::TestPort { event: e });
        self.s.inspect().test_port.serial_out
    }
    fn load(&mut self, code: u16) {
        for e in wir(code) {
            self.port(e);
        }
        self.port(rising(false, false, None));
    }
    fn prepare_load(&mut self, code: u16) {
        for e in wir(code).into_iter().take(14) {
            self.port(e);
        }
    }
    fn shift(&mut self, data: &[Logic]) -> Vec<Logic> {
        data.iter()
            .map(|&b| self.port(rising(false, false, Some(b))))
            .collect()
    }
    fn query_capacity(&mut self, channel: u16) {
        // §13.5.20 L15939/L15947 requires reading before programming.
        // SPEC §2 chooses Capture since chip reset as project evidence policy;
        // JEDEC does not prescribe that epoch or equate Capture with reading.
        self.load((channel << 8) | 0x19);
        self.capture(2, Logic::Zero);
    }
    fn program(&mut self, code: u16, word: u32, width: usize) -> u64 {
        // Positive programming fixture. Negative prerequisite tests below
        // explicitly load/shift/update without this preceding query.
        if matches!(code & 0xff, 7 | 8) {
            self.query_capacity(code >> 8);
        }
        self.load(code);
        self.shift(&bits(word, width));
        self.port(update(false));
        self.t
    }
    fn wait(&mut self, at: u64) {
        self.s.run_until(SimTime(at)).unwrap();
        self.t = at;
    }
    fn capture(&mut self, n: usize, input: Logic) -> Vec<Logic> {
        self.port(rising(false, true, None));
        self.shift(&vec![input; n])
    }
    fn fork(&self) -> Self {
        Self {
            s: self.s.snapshot(),
            t: self.t,
            inputs: self.inputs.clone(),
        }
    }
    fn reject(&mut self, at: u64, cmd: Command, status: DecisionStatus, rule: &str) {
        let before = self.s.inspect();
        let rows = self.s.row_repair().clone();
        let err = issue_and_run(&mut self.s, at, cmd)
            .and_then(|()| self.s.run_until(SimTime(at + NS)))
            .unwrap_err();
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
        assert_eq!(self.s.row_repair(), &rows);
        assert_eq!(self.s.inspect().test_port, before.test_port);
        assert_eq!(self.s.inspect().banks, before.banks);
        assert_eq!(self.s.inspect().mode_registers, before.mode_registers);
    }
    fn store(&mut self, row: u32) {
        let at = (self.t + 100 * NS).div_ceil(NS) * NS;
        self.send(at, Command::Activate { bank: bank(), row });
        self.send(
            at + 20 * NS,
            Command::Write {
                bank: bank(),
                column: 3,
            },
        );
        for i in 0..8u8 {
            let mut b = batch(at + 24 * NS + u64::from(i) * NS / 4, Command::RowNop);
            b.commands.clear();
            b.writes.push(WriteInput {
                transfer: format!("l3-{}", at + 20 * NS),
                index: i,
                beat: Beat {
                    value: row + u32::from(i),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            });
            self.inputs.push(b.clone());
            self.s.enqueue_batch(b).unwrap();
        }
        self.wait(at + 30 * NS);
        self.send(at + 50 * NS, Command::Precharge { bank: bank() });
        self.wait(at + 70 * NS);
        assert!(
            self.s
                .read_memory(address(row))
                .iter()
                .all(|b| b.known_mask == u32::MAX)
        );
    }
    fn read(&mut self, row: u32, known: bool) {
        let at = (self.t + 100 * NS).div_ceil(NS) * NS;
        self.send(at, Command::Activate { bank: bank(), row });
        self.send(
            at + 20 * NS,
            Command::Read {
                bank: bank(),
                column: 3,
            },
        );
        self.wait(at + 40 * NS);
        let out: Vec<_> = self
            .s
            .drain_observations()
            .into_iter()
            .filter(|o| o.kind == "ReadBeatProduced" && o.at.0 >= at)
            .collect();
        assert_eq!(out.len(), 8);
        for o in out {
            let beat = o.beat.unwrap();
            assert_eq!(beat.known_mask, if known { u32::MAX } else { 0 });
        }
        self.send(at + 50 * NS, Command::Precharge { bank: bank() });
        self.wait(at + 70 * NS);
    }
}
fn replay(c: &Core) -> Stack {
    let mut s = Stack::new(BTreeMap::from([(0, cfg())])).unwrap();
    for b in &c.inputs {
        s.enqueue(StackBatch {
            at: b.at,
            stack: vec![],
            channels: BTreeMap::from([(0, b.clone())]),
        })
        .unwrap();
    }
    s.run_until(SimTime(c.t)).unwrap();
    s
}
fn stack_step(
    s: &mut Stack,
    at: u64,
    event: Option<StackEvent>,
    channels: BTreeMap<u8, InputBatch>,
) -> Result<(), String> {
    s.enqueue(StackBatch {
        at: SimTime(at),
        stack: event
            .into_iter()
            .map(|event| StackInput {
                id: format!("stack-{at}"),
                event,
            })
            .collect(),
        channels,
    })?;
    s.run_until(SimTime(at))
}

#[test]
fn tables_114_115_fields_lsb_first_capture_noop_and_start_gate() {
    // L14091/L14171 Capture has no effect; Table 108 note 3 L13180 LSB first.
    for opcode in [7, 8] {
        let mut c = Core::fresh();
        let target = BankKey {
            pc: 1,
            sid: 0,
            bank: 13,
        };
        let word = row_word(target, 0x1234, false, false);
        assert_eq!(word, (1 << 23) | (13 << 17) | (0x1234 << 1) | 1);
        c.query_capacity(0);
        c.load(opcode);
        assert_eq!(c.shift(&bits(word & !1, 26)), vec![Logic::X; 26]);
        c.port(update(false));
        assert!(c.s.row_repair().pending.is_none());
        c.shift(&bits(word, 26));
        c.port(rising(false, true, None));
        c.port(update(false));
        let u = c.t;
        c.wait(u + if opcode == 7 { S } else { H });
        let group = if opcode == 7 {
            &c.s.row_repair().soft[0].group
        } else {
            &c.s.row_repair().hard[0]
        };
        assert_eq!(group.bank, target);
        assert_eq!(group.row, 0x1230);
        assert_eq!(group.ignored, 5);
        assert_eq!(
            c.s.row_repair().capacity[&29],
            if opcode == 7 { 2 } else { 1 }
        );
        assert_eq!(c.s.row_repair().capacity[&13], 2);
    }
}
#[test]
fn table_130_capacity_gray_unknown_and_read_only_shift() {
    // L15937–15951, Table 130 L15963–15992; no vendor count => X.
    for count in [None, Some(0), Some(1), Some(2), Some(3)] {
        let mut config = cfg();
        config.row_repair.as_mut().unwrap().resources_per_bank = count.map(|count| {
            let mut r = cfg().row_repair.unwrap().resources_per_bank.unwrap();
            r.count = count;
            r
        });
        for input in [Logic::Zero, Logic::One, Logic::X] {
            let mut c = Core::new(config.clone());
            c.load(0x19);
            let out = c.capture(256, input);
            let pair = match count {
                None => [Logic::X; 2],
                Some(0) => [Logic::Zero; 2],
                Some(1) => [Logic::One, Logic::Zero],
                _ => [Logic::One; 2],
            };
            for i in 0..32 {
                assert_eq!(&out[2 * i..2 * i + 2], &pair);
            }
            // Table 130 gives no unsupported-SID value (unlike Table 132).
            assert_eq!(&out[64..], &[Logic::X; 192]);
            c.port(update(false));
            assert_eq!(c.shift(&vec![input; 256]), vec![Logic::X; 256]);
            assert_eq!(c.capture(256, input), out);
        }
    }
}
#[test]
fn table_132_not_run_and_unsupported_sids_are_zero_independent_of_wsi() {
    // Table 132 L16082–16106: SID0 first, unsupported SID fields=00.
    for input in [Logic::Zero, Logic::One, Logic::X] {
        let mut c = Core::fresh();
        c.load(0x1c1b);
        assert_eq!(c.capture(8, input), vec![Logic::Zero; 8]);
        c.port(update(false));
        assert_eq!(c.shift(&[input; 8]), vec![Logic::X; 8]);
        assert_eq!(c.capture(8, input), vec![Logic::Zero; 8]);
    }
}
#[test]
fn channel_selection_reserved_encodings_and_missing_configuration_are_atomic() {
    // Table 108 L12979–12995/L13140–13180; note 2 ignores unselected WDR.
    for op in [7u16, 8, 0x19, 0x1a, 0x1b] {
        let bad: &[u16] = if op < 0x1a {
            &[0x10, 0x1c, 0x1d, 0x1f]
        } else {
            &[0, 15, 0x10, 0x1e, 0x1f]
        };
        for &channel in bad {
            let mut c = Core::fresh();
            c.prepare_load((channel << 8) | op);
            c.reject(
                c.t + 1,
                Command::TestPort {
                    event: update(true),
                },
                DecisionStatus::NeedsAction,
                "channel selection",
            );
        }
        let mut config = cfg();
        config.row_repair = None;
        let mut c = Core::new(config);
        c.prepare_load(op | if op >= 0x1a { 0x1c00 } else { 0 });
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(true),
            },
            DecisionStatus::Unsupported,
            "",
        );
    }
    for op in [7u16, 8, 0x19, 0x1a, 0x1b] {
        let channels: Vec<u16> = if op < 0x1a {
            (0..16).collect()
        } else {
            vec![0x1c, 0x1d]
        };
        for ch in channels {
            let mut c = Core::fresh();
            c.load((ch << 8) | op);
            let selected = if op < 0x1a { ch == 0 } else { ch == 0x1c };
            if !selected {
                let before = c.s.row_repair().clone();
                c.port(rising(false, true, None));
                c.shift(&[Logic::One; 26]);
                c.port(update(false));
                assert_eq!(c.s.row_repair(), &before);
                assert!(c.s.inspect().test_port.reset_required.is_none());
            }
        }
    }
}
#[test]
fn soft_group_write_read_undo_and_capacity_retention() {
    // L14067/14069/14071/14075 + SPEC: a spare has no supplied data;
    // after Undo the unrefreshed mapped-out original is conservatively X.
    let mut c = Core::fresh();
    for r in [0x120, 0x121, 0x124, 0x125, 0x122] {
        c.store(r);
    }
    let u = c.program(7, row_word(bank(), 0x125, false, false), 26);
    c.wait(u + S);
    c.load(0);
    for r in [0x120, 0x121, 0x124, 0x125] {
        c.read(r, false);
    }
    c.read(0x122, true);
    c.load(0x19);
    assert_eq!(c.capture(2, Logic::One), vec![Logic::One; 2]);
    let u = c.program(7, row_word(bank(), 0x120, true, false), 26);
    c.wait(u + S);
    assert!(c.s.row_repair().soft.is_empty());
    c.load(0);
    c.read(0x120, false);
    c.read(0x122, true);
}
#[test]
fn soft_no_resource_is_ignored_without_corrupting_data() {
    // L14067 expressly says ignore programming when no resources remain.
    let mut config = cfg();
    config
        .row_repair
        .as_mut()
        .unwrap()
        .resources_per_bank
        .as_mut()
        .unwrap()
        .count = 0;
    let mut c = Core::new(config);
    c.store(0x120);
    let u = c.program(7, row_word(bank(), 0x120, false, false), 26);
    c.wait(u + S);
    assert!(c.s.row_repair().soft.is_empty());
    c.load(0);
    c.read(0x120, true);
}

#[test]
fn soft_occupied_last_resource_ignores_a_different_row_without_data_loss() {
    // §13.5.5 L14067: soft use does not decrement HS_REP_CAP, but consumes
    // an available spare; programming with none left is ignored. A=0x120
    // and B=0x140 differ in RA5, outside the synthetic ignored bits RA0/RA2
    // (L14069). This tests exhaustion by occupancy, not an initial count=0.
    let mut config = cfg();
    config
        .row_repair
        .as_mut()
        .unwrap()
        .resources_per_bank
        .as_mut()
        .unwrap()
        .count = 1;
    let mut c = Core::new(config);
    c.store(0x120);
    c.store(0x140);
    let expected_b: Vec<_> = (0..8)
        .map(|i| Beat {
            value: 0x140 + i,
            known_mask: u32::MAX,
            ..Default::default()
        })
        .collect();
    assert_eq!(c.s.read_memory(address(0x140)).as_slice(), expected_b);
    let u = c.program(7, row_word(bank(), 0x120, false, false), 26);
    c.wait(u + S);
    assert_eq!(c.s.row_repair().soft.len(), 1);
    assert_eq!(c.s.row_repair().soft[0].group.row, 0x120);
    assert_eq!(c.s.row_repair().soft[0].group.bank, bank());
    let occupied = c.s.row_repair().soft.clone();
    c.load(0x19);
    assert_eq!(c.capture(2, Logic::Zero), vec![Logic::One, Logic::Zero]);
    // A fresh reported 01 is not a new free spare: A already occupies it.
    let u = c.program(7, row_word(bank(), 0x140, false, false), 26);
    c.wait(u + S);
    assert_eq!(c.s.row_repair().soft, occupied);
    assert_eq!(c.s.row_repair().capacity[&0], 1);
    assert_eq!(c.s.read_memory(address(0x140)).as_slice(), expected_b);
    c.load(0x19);
    assert_eq!(c.capture(2, Logic::One), vec![Logic::One, Logic::Zero]);
    c.load(0);
    c.read(0x120, false);
    c.read(0x140, true);
    assert_eq!(c.s.read_memory(address(0x140)).as_slice(), expected_b);
}

#[test]
fn soft_lock_undo_wrstr_and_two_reset_interpretations() {
    // L14073/L14077, WRST_n L12810. Design decision #20: HBM_RESET functionally
    // equals RESET_n (§13.5.3), but the lock paragraph specifically names
    // RESET_n LOW. SPEC retains locked repairs under HBM_RESET; a complete
    // equivalence interpretation would clear and unlock them instead.
    let mut c = Core::fresh();
    let u = c.program(7, row_word(bank(), 0x120, false, false), 26);
    c.wait(u + S);
    let u = c.program(7, row_word(bank(), 0x120, false, true), 26);
    c.wait(u + S);
    let u = c.program(7, row_word(bank(), 0x120, true, false), 26);
    c.wait(u + S);
    assert_eq!(c.s.row_repair().soft.len(), 1);
    assert!(c.s.row_repair().soft[0].locked);
    let u = c.program(7, row_word(bank(), 0x140, false, false), 26);
    c.wait(u + S);
    let before = c.s.row_repair().soft.clone();
    c.port(PortEvent::Reset);
    c.port(PortEvent::ReleaseReset);
    assert_eq!(c.s.row_repair().soft, before);
    let mut external = c.fork();
    external.send(
        external.t + 1,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: true },
        },
    );
    assert!(external.s.row_repair().soft.is_empty());
    c.program(5, 1, 1);
    assert_eq!(c.s.row_repair().soft.len(), 1);
    assert!(c.s.row_repair().soft[0].locked);
    assert_eq!(c.s.row_repair().soft[0].group.row, 0x120);
}
#[test]
fn soft_invalid_controls_and_vendor_dependent_repeat_reject_atomically() {
    // L14073 vendor-specific repeated repair; L14077 mutually exclusive.
    let mut base = Core::fresh();
    let u = base.program(7, row_word(bank(), 0x120, false, false), 26);
    base.wait(u + S);
    for (word, status) in [
        (
            row_word(bank(), 0x120, true, true),
            DecisionStatus::NeedsAction,
        ),
        (
            row_word(bank(), 0x125, false, false),
            DecisionStatus::Unsupported,
        ),
    ] {
        let mut c = base.fork();
        c.shift(&bits(word, 26));
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(false),
            },
            status,
            "",
        );
    }
}
#[test]
fn repair_invalidation_timing_minus_one_exact_plus_one_fs() {
    // Table 134 notes 9/10 L16483: UpdateWR falling edge -> invalidation.
    for (op, delay) in [(7, S), (8, H)] {
        for reset in [false, true] {
            for delta in [-1i64, 0, 1] {
                let mut c = Core::fresh();
                let u = c.program(op, row_word(bank(), 0x120, false, false), 26);
                if !reset {
                    c.prepare_load(0);
                }
                let at = (u + delay).checked_add_signed(delta).unwrap();
                let event = if reset {
                    PortEvent::Reset
                } else {
                    update(true)
                };
                if delta < 0 && reset {
                    // WRST_n is asynchronous (Table 106 L12684): it resets
                    // the port, and the repair's outcome is unknown.
                    c.s.enqueue_batch(batch(at, Command::TestPort { event }))
                        .unwrap();
                    assert!(c.s.run_until(SimTime(at)).is_err());
                    assert!(c.s.inspect().test_port.reset_asserted);
                    let rows = c.s.row_repair();
                    assert!(rows.pending.is_none());
                    let unknown = if op == 8 {
                        &rows.hard_unknown
                    } else {
                        &rows.soft_unknown
                    };
                    assert_eq!(unknown.len(), 1);
                    assert!(rows.hard.is_empty() && rows.soft.is_empty());
                } else if delta < 0 {
                    c.reject(
                        at,
                        Command::TestPort { event },
                        DecisionStatus::NeedsAction,
                        "row repair minimum time",
                    );
                } else {
                    c.send(at, Command::TestPort { event });
                    assert!(c.s.row_repair().pending.is_none());
                    let rows = c.s.row_repair();
                    assert!(rows.hard_unknown.is_empty() && rows.soft_unknown.is_empty());
                }
            }
        }
    }
}
#[test]
fn hard_time_alone_stack_matches_core_and_poweroff_retains_fuses() {
    // L14159/L14175–14177; HS_REP_CAP only changes on completion L15939.
    let mut c = Core::fresh();
    let u = c.program(8, row_word(bank(), 0x125, false, false), 26);
    let mut stack = replay(&c);
    for at in [u + H - 1, u + H, u + H + 1] {
        c.wait(at);
        stack.run_until(SimTime(at)).unwrap();
        for rows in [c.s.row_repair(), stack.channel(0).unwrap().row_repair()] {
            assert_eq!(rows.hard.len(), usize::from(at >= u + H));
            assert_eq!(rows.pending.is_some(), at < u + H);
            assert_eq!(rows.capacity[&0], if at < u + H { 2 } else { 1 });
            if at >= u + H {
                assert_eq!(rows.hard[0].row, 0x120);
                assert_eq!(rows.hard[0].bank, bank());
            }
        }
        assert_eq!(stack.channel(0).unwrap().row_repair(), c.s.row_repair());
    }
    stack_step(
        &mut stack,
        u + H + 2,
        Some(StackEvent::PowerOff),
        BTreeMap::new(),
    )
    .unwrap();
    let rows = stack.channel(0).unwrap().row_repair();
    assert_eq!(rows.hard.len(), 1);
    assert_eq!(rows.capacity[&0], 1);
    assert_eq!(
        stack.channel(0).unwrap().initialization_state(),
        InitState::Unpowered
    );
}
#[test]
fn early_hard_reset_or_poweroff_is_unsupported_and_wholly_withdrawn() {
    // tHREP completion L14177 + SPEC: fuse outcome before completion is
    // unknown; reject interruption without pretending a partial fuse state.
    for poweroff in [false, true] {
        let mut c = Core::fresh();
        let u = c.program(8, row_word(bank(), 0x120, false, false), 26);
        let mut stack = replay(&c);
        let before = stack.channel(0).unwrap().inspect();
        let rows = stack.channel(0).unwrap().row_repair().clone();
        let e = if poweroff {
            StackEvent::PowerOff
        } else {
            StackEvent::ResetN { low: true }
        };
        let err = stack_step(&mut stack, u + H - 1, Some(e), BTreeMap::new()).unwrap_err();
        assert!(
            (poweroff && err.contains("unsupported"))
                || stack
                    .diagnostics()
                    .iter()
                    .any(|d| d.diagnostic.decision.as_ref().is_some_and(|v| v
                        .blockers
                        .iter()
                        .any(|b| b.status == DecisionStatus::Unsupported))),
            "{err}"
        );
        assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
        assert_eq!(stack.channel(0).unwrap().inspect(), before);
        assert_eq!(stack.channel(0).unwrap().row_repair(), &rows);
    }
}

#[test]
fn bank_busy_blocks_instruction_loading_for_each_required_scope() {
    // L14079 soft selected; L14161 hard all channels; L7226 self group.
    for code in [7, 8, 0x0108, 0x1c1a] {
        let mut c = Core::fresh();
        c.send(
            10 * NS,
            Command::Activate {
                bank: bank(),
                row: 0x120,
            },
        );
        c.wait(20 * NS);
        c.prepare_load(code);
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(true),
            },
            DecisionStatus::NeedsAction,
            "bank idle",
        );
    }
    for code in [0x0107, 0x1d1a] {
        let mut c = Core::fresh();
        c.send(
            10 * NS,
            Command::Activate {
                bank: bank(),
                row: 0x120,
            },
        );
        c.wait(20 * NS);
        c.load(code);
        assert!(c.s.row_repair().reset_required.is_none());
    }
}
fn refresh_cfg() -> Config {
    let mut c = cfg();
    let r: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-rfm.json")).unwrap();
    let sr: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-self-refresh.json"
    ))
    .unwrap();
    c.features
        .extend(["refresh".into(), "rfm".into(), "self_refresh".into()]);
    c.refresh = r.refresh;
    c.rfm = r.rfm;
    c.rfm.as_mut().unwrap().self_refresh_reset =
        Some(c.row_repair.as_ref().unwrap().soft_delay.clone());
    c.self_refresh = sr.self_refresh;
    c
}
#[test]
fn soft_loaded_keeps_banks_idle_and_unloading_restores_commands() {
    // Table 133 note 5 L16142 + §6.3.2.5 L2869/L2915: REF banks
    // return to idle only on completion, so REF is not an idle-preserving
    // exception. RFM and SRE likewise leave idle (SPEC §2).
    for command in [
        Command::Activate {
            bank: bank(),
            row: 0x120,
        },
        Command::RefreshAll { pc: 0 },
        Command::RefreshBank { bank: bank() },
        Command::RefreshManagementAll { pc: 0 },
        Command::RefreshManagementBank { bank: bank() },
        Command::SelfRefreshEnter,
    ] {
        let mut c = Core::new(refresh_cfg());
        c.load(7);
        let mut rejected = c.fork();
        rejected.reject(
            10 * NS,
            command.clone(),
            DecisionStatus::NeedsAction,
            "bank idle",
        );
        c.load(0);
        c.send(10 * NS, command);
        c.wait(11 * NS); // Include the command's falling CA slot.
    }
}
fn check_hard_load_busy_other_channel(broadcast: bool) {
    // L14161 says ALL channels, irrespective of host API/broadcast shape.
    {
        let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (1, cfg())])).unwrap();
        stack_step(
            &mut stack,
            10 * NS,
            None,
            BTreeMap::from([(
                1,
                batch(
                    10 * NS,
                    Command::Activate {
                        bank: bank(),
                        row: 0x120,
                    },
                ),
            )]),
        )
        .unwrap();
        let mut t = 20 * NS;
        for event in wir(8).into_iter().take(14) {
            t += 1;
            if broadcast {
                stack_step(
                    &mut stack,
                    t,
                    Some(StackEvent::Port(event)),
                    BTreeMap::new(),
                )
                .unwrap();
            } else {
                stack_step(
                    &mut stack,
                    t,
                    None,
                    BTreeMap::from([(0, batch(t, Command::TestPort { event }))]),
                )
                .unwrap();
            }
        }
        let before: [_; 2] = std::array::from_fn(|ch| stack.channel(ch as u8).unwrap().inspect());
        t += 1;
        let result = if broadcast {
            stack_step(
                &mut stack,
                t,
                Some(StackEvent::Port(update(true))),
                BTreeMap::new(),
            )
        } else {
            stack_step(
                &mut stack,
                t,
                None,
                BTreeMap::from([(
                    0,
                    batch(
                        t,
                        Command::TestPort {
                            event: update(true),
                        },
                    ),
                )]),
            )
        };
        assert!(
            result.is_err(),
            "busy channel 1 must prevent HARD_REPAIR loading on channel 0; broadcast={broadcast}"
        );
        assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
        for ch in 0..2 {
            assert_eq!(stack.channel(ch).unwrap().inspect(), before[ch as usize]);
        }
    }
}
#[test]
fn hard_broadcast_load_checks_busy_other_channel() {
    check_hard_load_busy_other_channel(true);
}
#[test]
fn hard_local_load_checks_busy_other_channel() {
    check_hard_load_busy_other_channel(false);
}
fn populated_stack() -> (Stack, u64) {
    let mut c = Core::fresh();
    c.store(0x120);
    let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
    for b in c.inputs {
        stack
            .enqueue(StackBatch {
                at: b.at,
                stack: vec![],
                channels: BTreeMap::from([(0, b.clone()), (8, b)]),
            })
            .unwrap();
    }
    stack.run_until(SimTime(c.t)).unwrap();
    (stack, c.t)
}
fn stack_load(stack: &mut Stack, t: &mut u64, code: u16) {
    for e in wir(code).into_iter().chain([rising(false, false, None)]) {
        *t += 1;
        stack_step(stack, *t, Some(StackEvent::Port(e)), BTreeMap::new()).unwrap();
    }
}
#[test]
fn note4_next_step_lock_is_device_wide_but_destruction_is_selected_only() {
    // Table 133 L16137–16142: undefined data/interface only on selected
    // channels; normal operation on ANY channel requires external RESET_n.
    for code in [8, 0x1c1a] {
        let (mut stack, mut t) = populated_stack();
        stack_load(&mut stack, &mut t, code);
        assert!(
            stack
                .channel(0)
                .unwrap()
                .read_memory(address(0x120))
                .iter()
                .all(|b| b.known_mask == 0)
        );
        assert!(
            stack
                .channel(8)
                .unwrap()
                .read_memory(address(0x120))
                .iter()
                .all(|b| b.known_mask == u32::MAX)
        );
        assert!(
            stack
                .channel(0)
                .unwrap()
                .inspect()
                .test_port
                .reset_required
                .is_some()
        );
        assert!(
            stack
                .channel(8)
                .unwrap()
                .inspect()
                .test_port
                .reset_required
                .is_none()
        );
        let bytes = stack.snapshot_bytes(SNAP).unwrap();
        for ch in [0, 8] {
            let mut rejected = Stack::from_snapshot_bytes(&bytes, SNAP).unwrap();
            let at = (t + 10 * NS).div_ceil(NS) * NS;
            let err = stack_step(
                &mut rejected,
                at,
                None,
                BTreeMap::from([(
                    ch,
                    batch(
                        at,
                        Command::Activate {
                            bank: bank(),
                            row: 0x120,
                        },
                    ),
                )]),
            )
            .and_then(|()| rejected.run_until(SimTime(at + NS)))
            .unwrap_err();
            assert!(err.contains("reset") || err.contains("RESET_n"), "{err}");
            assert!(!matches!(
                rejected.channel(ch).unwrap().bank(bank()),
                hbm3_model::device::BankState::Active { .. }
            ));
        }
        // Unloading and HBM_RESET cannot discharge the explicit RESET_n
        // requirement. Use BYPASS so the instruction's idle gate is gone.
        stack_load(&mut stack, &mut t, 0);
        let mut rejected =
            Stack::from_snapshot_bytes(&stack.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
        let at = (t + 10 * NS).div_ceil(NS) * NS;
        let err = stack_step(
            &mut rejected,
            at,
            None,
            BTreeMap::from([(
                8,
                batch(
                    at,
                    Command::Activate {
                        bank: bank(),
                        row: 0x120,
                    },
                ),
            )]),
        )
        .and_then(|()| rejected.run_until(SimTime(at + NS)))
        .unwrap_err();
        assert!(err.contains("RESET_n"), "{err}");
        stack_step(
            &mut stack,
            t + 1,
            Some(StackEvent::ResetN { low: true }),
            BTreeMap::new(),
        )
        .unwrap();
        for ch in [0, 8] {
            assert!(
                stack
                    .channel(ch)
                    .unwrap()
                    .row_repair()
                    .reset_required
                    .is_none()
            );
            assert!(
                stack
                    .channel(ch)
                    .unwrap()
                    .inspect()
                    .test_port
                    .reset_required
                    .is_none()
            );
        }
    }
}
fn check_same_step_mission_withdrawal(command: Command) {
    // Table 133 note 4 L16142 + SPEC §2: normal operation cannot
    // coincide with creating the device restriction, even via a local input.
    for code in [8, 0x1c1a] {
        {
            let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
            let mut t = 0;
            for event in wir(code).into_iter().take(14) {
                t += 1;
                stack_step(
                    &mut stack,
                    t,
                    Some(StackEvent::Port(event)),
                    BTreeMap::new(),
                )
                .unwrap();
            }
            // Commands span physical CA slots: MRS finishes half a CK after
            // its start, ACT one CK after. Coincide WIR Update with actual
            // command acceptance, not with the first incomplete input slot.
            let end = 10 * NS
                + if matches!(command, Command::ModeRegisterSet { .. }) {
                    NS / 2
                } else {
                    NS
                };
            stack_step(
                &mut stack,
                10 * NS,
                None,
                BTreeMap::from([(8, batch(10 * NS, command.clone()))]),
            )
            .unwrap();
            let before = [
                stack.channel(0).unwrap().inspect(),
                stack.channel(8).unwrap().inspect(),
            ];
            let rows = [
                stack.channel(0).unwrap().row_repair().clone(),
                stack.channel(8).unwrap().row_repair().clone(),
            ];
            stack.drain_observations();
            let error = stack_step(
                &mut stack,
                end,
                Some(StackEvent::Port(update(true))),
                BTreeMap::new(),
            )
            .expect_err(&format!(
                "code={code:#x}, command={command:?}: the input step must be withdrawn"
            ));
            assert!(error.contains("operated normally at or after"), "{error}");
            assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
            assert!(stack.drain_observations().is_empty());
            for (i, ch) in [0, 8].into_iter().enumerate() {
                assert_eq!(stack.channel(ch).unwrap().inspect(), before[i]);
                assert_eq!(stack.channel(ch).unwrap().row_repair(), &rows[i]);
            }
        }
    }
}
#[test]
fn note4_same_step_mrs_and_act_are_wholly_withdrawn() {
    for command in [
        Command::ModeRegisterSet {
            address: 1,
            value: 5,
        },
        Command::Activate {
            bank: bank(),
            row: 0x120,
        },
    ] {
        check_same_step_mission_withdrawal(command);
    }
}
fn check_nop_allowance(channel: u8) {
    // §6.3.2.1 L2508 / §6.3.3.1 L3508: NOP prevents unwanted commands
    // during idle/wait and does not affect ongoing operations. Thus Table
    // 133 note 4's normal-operation restriction does not prohibit NOP.
    for code in [8, 0x1c1a] {
        for command in [Command::RowNop, Command::ColumnNop] {
            let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
            let mut t = 0;
            for event in wir(code).into_iter().take(14) {
                t += 1;
                stack_step(
                    &mut stack,
                    t,
                    Some(StackEvent::Port(event)),
                    BTreeMap::new(),
                )
                .unwrap();
            }
            let mrs = stack.channel(8).unwrap().inspect().mode_registers;
            for at in [10 * NS, 12 * NS] {
                stack_step(
                    &mut stack,
                    at,
                    (at == 10 * NS).then(|| StackEvent::Port(update(true))),
                    BTreeMap::from([(channel, batch(at, command.clone()))]),
                )
                .unwrap();
                stack.run_until(SimTime(at + NS)).unwrap();
                assert!(
                    stack
                        .channel(0)
                        .unwrap()
                        .row_repair()
                        .reset_required
                        .is_some()
                );
                assert!(
                    stack
                        .channel(8)
                        .unwrap()
                        .row_repair()
                        .reset_required
                        .is_none()
                );
                assert_eq!(stack.channel(8).unwrap().inspect().mode_registers, mrs);
            }
            assert!(stack.diagnostics().is_empty());
        }
    }
}

#[test]
fn note4_same_step_and_next_step_rnop_cnop_remain_allowed() {
    check_nop_allowance(8);
}
#[test]
fn selected_channel_rnop_cnop_require_functional_reset() {
    // Table 133 third group L16135–16142: the selected channel's interface
    // is undefined until Reset, as for MBIST/CHANNEL_ID. This is distinct
    // from note 4's device restriction, which allows NOP on other channels.
    // Issue NOP after WIR loading has completed, before any functional reset.
    for code in [8, 0x1c1a] {
        for command in [Command::RowNop, Command::ColumnNop] {
            let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
            let mut t = 0;
            stack_load(&mut stack, &mut t, code);
            let error = stack_step(
                &mut stack,
                10 * NS,
                None,
                BTreeMap::from([(0, batch(10 * NS, command.clone()))]),
            )
            .and_then(|()| stack.run_until(SimTime(11 * NS)))
            .expect_err(&format!("code={code:#x}, command={command:?}"));
            assert!(error.contains("requires functional reset"), "{error}");
            assert!(stack.diagnostics().iter().any(|d| {
                d.diagnostic.decision.as_ref().is_some_and(|decision| {
                    decision
                        .blockers
                        .iter()
                        .any(|b| b.rule.rule.contains("requires functional reset"))
                })
            }));
        }
    }
    // Same-time and next-step RNOP/CNOP on channel 8 are legal controls.
    check_nop_allowance(8);
}

#[test]
fn note4_next_step_mrs_and_act_are_rejected_on_the_other_channel() {
    // Table 133 note 4 L16142: both operations change normal core state;
    // unlike RNOP/CNOP, neither may proceed under the device reset duty.
    for code in [8, 0x1c1a] {
        for command in [
            Command::ModeRegisterSet {
                address: 1,
                value: 5,
            },
            Command::Activate {
                bank: bank(),
                row: 0x120,
            },
        ] {
            let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
            let mut t = 0;
            local_load(&mut stack, &mut t, 0, code);
            let before = stack.channel(8).unwrap().inspect();
            let rows = stack.channel(0).unwrap().row_repair().clone();
            let error = stack_step(
                &mut stack,
                10 * NS,
                None,
                BTreeMap::from([(8, batch(10 * NS, command))]),
            )
            .and_then(|()| stack.run_until(SimTime(11 * NS)))
            .unwrap_err();
            assert!(error.contains("RESET_n"), "{error}");
            let after = stack.channel(8).unwrap().inspect();
            assert_eq!(after.mode_registers, before.mode_registers);
            assert_eq!(after.banks, before.banks);
            assert_eq!(stack.channel(0).unwrap().row_repair(), &rows);
        }
    }
}

#[test]
fn complete_on_repairing_channel_requires_external_reset() {
    // Table 133 note 4 L16142 also forbids transitioning to Ready.
    for code in [8, 0x1c1a] {
        let mut c = Core::fresh();
        c.load(code);
        c.reject(
            c.t + 1,
            Command::Initialize {
                action: InitAction::Complete,
            },
            DecisionStatus::NeedsAction,
            "chip reset after hard or self repair",
        );
    }
}
#[test]
fn self_rep_table_131_progress_and_table_132_results_at_maximum() {
    // Tables 66/67 L7192–7286; progress L16060–16066, no invented phase.
    // 12H density 0010 supports SID0/1/2 (Table 4 L450–565); SID3 is absent.
    for (kind, delay) in [(1, TEST), (2, REPAIR), (3, HEAL)] {
        let mut config = cfg();
        config.density_code = "0010".into();
        config.timings.insert(Timing::CcdReadSid, {
            // Table 93 note 17: tCCDS + 1 nCK.
            let mut p = config.timings[&Timing::CcdShort].clone();
            p.value += 1;
            p
        });
        let mut c = Core::new(config);
        c.load(0x1c1a);
        assert_eq!(c.capture(2, Logic::One), vec![Logic::Zero; 2]);
        c.shift(&bits(self_word(kind, 2, 2, true), 9));
        c.port(update(false));
        let u = c.t;
        assert!(
            matches!(c.s.row_repair().self_repair.run,SelfRepairRun::Running {rep_type,sid:2,at,until,..}
            if rep_type==kind as u8 && at==SimTime(u) && until==SimTime(u+delay))
        );
        assert_eq!(c.capture(2, Logic::Zero), vec![Logic::X; 2]);
        c.wait(u + delay + 1);
        assert_eq!(c.capture(2, Logic::One), vec![Logic::One; 2]);
        c.load(0x1c1b);
        for input in [Logic::Zero, Logic::One, Logic::X] {
            let out = c.capture(8, input);
            assert_eq!(&out[..4], &[Logic::Zero; 4]);
            assert_eq!(
                &out[4..6],
                &if kind == 2 {
                    [Logic::Zero; 2]
                } else {
                    [Logic::X; 2]
                }
            );
            assert_eq!(&out[6..], &[Logic::Zero; 2]); // Unsupported SID3, L16106.
        }
    }
}
#[test]
fn self_test_cancel_enforces_cancel_time_and_does_not_revive_old_run() {
    // L7246, Table 131 note 1 L16066: only self-test can cancel;
    // progress becomes 00 and the next self repair waits tSELF_CANCEL.
    let mut base = Core::fresh();
    let old = base.program(0x1c1a, self_word(1, 0, 0, false), 9);
    base.shift(&bits(self_word(0, 0, 0, false), 9));
    base.port(update(false));
    let cancel = base.t;
    assert_eq!(base.capture(2, Logic::X), vec![Logic::Zero; 2]);
    for delta in [-1i64, 0, 1] {
        let mut c = base.fork();
        c.shift(&bits(self_word(1, 0, 1, false), 9));
        let at = (cancel + CANCEL).checked_add_signed(delta).unwrap();
        if delta < 0 {
            c.reject(
                at,
                Command::TestPort {
                    event: update(false),
                },
                DecisionStatus::NeedsAction,
                "tSELF_CANCEL",
            );
        } else {
            c.send(
                at,
                Command::TestPort {
                    event: update(false),
                },
            );
            c.wait(old + TEST + 1);
            assert_eq!(
                c.capture(2, Logic::Zero),
                vec![Logic::X; 2],
                "cancelled run's deadline must not complete the replacement"
            );
        }
    }
    base.wait(old + TEST + 1);
    assert_eq!(base.capture(2, Logic::One), vec![Logic::Zero; 2]);
}
#[test]
fn self_running_rejects_unload_ambiguous_cancel_and_reserved_rate() {
    // L7228 keep WIR; L7246/16066 cancel only self-test phase; rate L16045.
    for (kind, status) in [
        (3, DecisionStatus::Indeterminate),
        (2, DecisionStatus::Unsupported),
    ] {
        let mut base = Core::fresh();
        base.program(0x1c1a, self_word(kind, 0, 0, false), 9);
        let mut c = base.fork();
        c.shift(&bits(self_word(0, 0, 0, false), 9));
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(false),
            },
            status,
            "",
        );
        let mut c = base.fork();
        c.prepare_load(0);
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(true),
            },
            DecisionStatus::NeedsAction,
            "SELF_REP kept in WIR",
        );
        // WRST_n is asynchronous (Table 106 L12684): it executes, the run
        // is interrupted with unknown progress and result, and stops.
        let mut c = base.fork();
        c.s.enqueue_batch(batch(
            c.t + 1,
            Command::TestPort {
                event: PortEvent::Reset,
            },
        ))
        .unwrap();
        assert!(c.s.run_until(SimTime(c.t + 1)).is_err());
        let rows = c.s.row_repair();
        assert!(matches!(
            rows.self_repair.run,
            SelfRepairRun::Interrupted { .. }
        ));
        assert_eq!(rows.self_repair.results[0], None);
        assert_eq!(rows.progress_bits(), [Logic::X; 2]);
    }
    let mut c = Core::fresh();
    c.load(0x1c1a);
    c.shift(&bits(self_word(1, 0, 3, false), 9));
    c.reject(
        c.t + 1,
        Command::TestPort {
            event: update(false),
        },
        DecisionStatus::NeedsAction,
        "SELFR_REP_RATE",
    );
}
#[test]
fn self_rep_shared_capacity_changes_only_where_resources_can_be_consumed() {
    // L7292/L7298 + Table 68 L7318–7378: count/outcome is vendor-specific;
    // without a prior self-test, repair-only reports 00 (L7240).
    for shared in [Some(false), Some(true), None] {
        for kind in [1, 2, 3] {
            let mut config = cfg();
            config
                .device_identity
                .as_mut()
                .unwrap()
                .shared_repair_resources = shared;
            let mut c = Core::new(config);
            let u = c.program(0x1c1a, self_word(kind, 0, 0, true), 9);
            c.wait(u + HEAL + 1);
            c.load(0x19);
            let out = c.capture(64, Logic::One);
            let expected = if shared != Some(false) && kind == 3 {
                Logic::X
            } else {
                Logic::One
            };
            assert_eq!(out, vec![expected; 64]);
        }
    }
    // Repair-only AFTER a self-test does have latched vendor failures.
    let mut config = cfg();
    config
        .device_identity
        .as_mut()
        .unwrap()
        .shared_repair_resources = Some(true);
    let mut c = Core::new(config);
    let u = c.program(0x1c1a, self_word(1, 0, 0, false), 9);
    c.wait(u + TEST);
    c.shift(&bits(self_word(2, 0, 1, false), 9));
    c.port(update(false));
    let u = c.t;
    c.wait(u + REPAIR);
    c.load(0x1c1b);
    assert_eq!(&c.capture(8, Logic::Zero)[..2], &[Logic::X; 2]);
    c.load(0x19);
    assert_eq!(c.capture(64, Logic::Zero), vec![Logic::X; 64]);
}
#[test]
fn normalized_snapshot_preserves_partial_wdr_pending_fuses_and_self_run() {
    // L14175–14177 time-completion must survive snapshot; cancellation and
    // partial shift registers are also protocol state (SPEC §6/§13.1).
    let mut a = Core::fresh();
    a.query_capacity(0);
    a.load(8);
    let data = bits(row_word(bank(), 0x124, false, false), 26);
    a.shift(&data[..11]);
    let mut b = Core {
        s: Simulator::from_snapshot_bytes(&a.s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap(),
        t: a.t,
        inputs: vec![],
    };
    for c in [&mut a, &mut b] {
        c.shift(&data[11..]);
        c.port(update(false));
        c.wait(c.t + H);
    }
    assert_eq!(a.s.row_repair(), b.s.row_repair());
    assert_eq!(a.s.inspect(), b.s.inspect());
    let mut a = Core::fresh();
    let u = a.program(0x1c1a, self_word(1, 0, 0, false), 9);
    a.wait(u + TEST - 1);
    let mut b = Core {
        s: Simulator::from_snapshot_bytes(&a.s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap(),
        t: a.t,
        inputs: vec![],
    };
    for c in [&mut a, &mut b] {
        c.wait(u + TEST);
        assert_eq!(c.capture(2, Logic::X), vec![Logic::One; 2]);
    }
    assert_eq!(a.s.row_repair(), b.s.row_repair());
    assert_eq!(a.s.inspect(), b.s.inspect());
}

// Physical WSP: Figures 100/106; Table 134 L16483. Every 20 ns cycle has
// 1 ns required setup/0.5 ns hold in the synthetic profile (2 ns stimulus setup).
type Pins = BTreeMap<u64, Vec<PinDrive>>;
fn drive(e: &mut Pins, at: u64, pin: &str, value: Logic) {
    let ds = e.entry(at).or_default();
    if let Some(d) = ds.iter_mut().find(|d| d.pin == pin) {
        d.value = value;
    } else {
        ds.push(PinDrive {
            pin: pin.into(),
            driver: Driver::Controller,
            value,
        });
    }
}
struct Wire {
    e: Pins,
    rise: u64,
    normalized: Vec<(u64, PortEvent)>,
}
impl Wire {
    fn new() -> Self {
        let mut w = Self {
            e: Pins::new(),
            rise: 110 * NS,
            normalized: vec![],
        };
        for p in [
            "WRCK",
            "WRST_n",
            "SelectWIR",
            "CaptureWR",
            "ShiftWR",
            "UpdateWR",
            "WSI",
        ] {
            drive(&mut w.e, 0, p, Logic::Zero);
        }
        drive(&mut w.e, 100 * NS, "WRST_n", Logic::One);
        w.normalized
            .extend([(0, PortEvent::Reset), (100 * NS, PortEvent::ReleaseReset)]);
        for _ in 0..3 {
            w.cycle(false, None, false, false);
        }
        w
    }
    fn cycle(&mut self, wir: bool, input: Option<Logic>, capture: bool, upd: bool) -> u64 {
        let r = self.rise;
        for (p, v) in [
            ("SelectWIR", bit(wir)),
            ("ShiftWR", bit(input.is_some())),
            ("WSI", input.unwrap_or(Logic::Zero)),
            ("CaptureWR", bit(capture)),
        ] {
            drive(&mut self.e, r - 2 * NS, p, v);
        }
        drive(&mut self.e, r, "WRCK", Logic::One);
        drive(&mut self.e, r + 600_000, "ShiftWR", Logic::Zero);
        drive(&mut self.e, r + 600_000, "CaptureWR", Logic::Zero);
        if upd {
            drive(&mut self.e, r + 8 * NS, "UpdateWR", Logic::One);
            drive(&mut self.e, r + 10 * NS + 600_000, "UpdateWR", Logic::Zero);
        }
        drive(&mut self.e, r + 10 * NS, "WRCK", Logic::Zero);
        self.normalized.push((r, rising(wir, capture, input)));
        self.normalized.push((
            r + 10 * NS,
            PortEvent::Falling {
                select_wir: wir,
                update: upd,
            },
        ));
        self.rise += 20 * NS;
        r + 10 * NS
    }
    fn load(&mut self, code: u16) {
        self.cycle(true, None, false, false);
        for b in bits(u32::from(code), 13) {
            self.cycle(true, Some(b), false, false);
        }
        self.cycle(true, None, false, true);
        self.cycle(false, None, false, false);
    }
}
fn run_pins(s: &mut WspPinSession, e: &Pins, from: u64, until: u64) {
    for (&at, ds) in e.range(from..=until) {
        while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
            s.advance(t, &[]).unwrap();
        }
        s.advance(SimTime(at), ds).unwrap();
    }
    while let Some(t) = s.next_completion().filter(|t| t.0 <= until) {
        s.advance(t, &[]).unwrap();
    }
    if s.external_frontier().is_none_or(|t| t.0 < until) {
        s.advance(SimTime(until), &[]).unwrap();
    }
}
#[test]
fn physical_soft_repair_matches_normalized_and_restored_partial_shift() {
    // Actual rising ShiftWR and falling UpdateWR; Table 114 L14107–14146.
    let mut w = Wire::new();
    w.load(0x19);
    w.cycle(false, None, true, false);
    w.cycle(false, Some(Logic::Zero), false, false);
    w.cycle(false, Some(Logic::Zero), false, false);
    w.load(7);
    let data = bits(row_word(bank(), 0x125, false, false), 26);
    for &b in &data[..11] {
        w.cycle(false, Some(b), false, false);
    }
    let split = w.rise - NS;
    for &b in &data[11..] {
        w.cycle(false, Some(b), false, false);
    }
    let u = w.cycle(false, None, false, true);
    w.rise = u + S + 10 * NS;
    w.load(0x19);
    w.cycle(false, None, true, false);
    let mut output_times = vec![];
    for _ in 0..4 {
        output_times.push(w.rise - NS);
        w.cycle(false, Some(Logic::Zero), false, false);
    }
    let until = w.rise + NS;
    let mut a = WspPinSession::new(cfg().validate().unwrap()).unwrap();
    run_pins(&mut a, &w.e, 0, split);
    let mut b = WspPinSession::from_snapshot_bytes(&a.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
    a.drain_observations();
    a.drain_outputs();
    let mut normalized = Core::fresh();
    for (at, event) in w.normalized {
        normalized.send(at, Command::TestPort { event });
    }
    normalized.wait(until);
    for s in [&mut a, &mut b] {
        run_pins(s, &w.e, split + 1, until);
        let observations = s.drain_observations();
        let updates: Vec<_> = observations
            .iter()
            .filter(|o| o.kind == "RowRepairUpdated" && o.at == SimTime(u))
            .collect();
        assert_eq!(
            updates.len(),
            1,
            "soft must commit at the physical UpdateWR falling edge"
        );
        let state: RowRepairState = serde_json::from_str(&updates[0].detail).unwrap();
        assert_eq!(state.soft.len(), 1);
        assert_eq!(state.soft[0].group.row, 0x120);
        assert_eq!(state.soft[0].group.bank, bank());
        assert_eq!(state.capacity[&0], 2);
        assert_eq!(state.soft, normalized.s.row_repair().soft);
        assert_eq!(state.capacity, normalized.s.row_repair().capacity);
        assert_eq!(state.pending.as_ref().unwrap().until, SimTime(u + S));
        let outputs = s.drain_outputs();
        for at in &output_times {
            let v = outputs.iter().rev().find(|o| o.at.0 <= *at).unwrap().value;
            assert_eq!(v, Logic::One); // capacity remains 11, both banks.
        }
        assert_eq!(
            s.inspect_core().test_port.instruction,
            Instruction::HsRepCap { channel_select: 0 }
        );
    }
    assert_eq!(a.inspect_core(), b.inspect_core());
    assert_eq!(normalized.s.row_repair().soft.len(), 1);
    assert_eq!(normalized.s.row_repair().soft[0].group.row, 0x120);
    // IDs identify different input transports; compare protocol fields, not origins.
    assert_eq!(
        a.inspect_core().test_port.instruction,
        normalized.s.inspect().test_port.instruction
    );
    assert_eq!(
        a.inspect_core().test_port.serial_out,
        normalized.s.inspect().test_port.serial_out
    );
}

fn check_pin_stack_repair_mrs_timing(early_fs: u64, separate_confirmation: bool) {
    // Table 133 note 4 L16142 applies to the command's physical sample time,
    // not the later host time that confirms its hold window. Table 31
    // L2398–2423 MRS:
    // first C[7:0]=10000000, second=00101000 means MR1 <- 5 (LSB C0).
    // CA setup/hold = 10 ps; WSP hold = 0.5 ns, all synthetic. WIR UpdateWR
    // occurs at U, MRS's final CK falling edge at U-early_fs. BYPASS is a
    // control proving that the same MRS waveform is otherwise accepted.
    for code in [0, 8, 0x1c1a] {
        let mut w = Wire::new();
        // Keep mission CK on its declared phase; offset the independent WRCK.
        w.rise += NS / 2 + early_fs;
        let u = w.rise + 290 * NS;
        w.load(code);
        drive(&mut w.e, 0, "RESET_n", Logic::One);
        let mut ca = Pins::new();
        drive(&mut ca, 0, "CK_t", Logic::Zero);
        drive(&mut ca, 0, "CK_c", Logic::One);
        drive(&mut ca, 0, "APAR", Logic::Zero);
        drive(&mut ca, 0, "ARFU", Logic::Zero);
        for i in 0..10 {
            drive(&mut ca, 0, &format!("R{i}"), Logic::One);
        }
        for i in 0..8 {
            drive(&mut ca, 0, &format!("C{i}"), Logic::One);
        }
        // Continuous CK starts before MRS and continues through tMOD.
        for half in 0..=80 {
            let at = u - early_fs - 3 * NS / 2 + half * NS / 2;
            let col = match half {
                2 => 0x80, // MR address bit 0 on C7, MRS opcode C[2:0]=000.
                3 => 0x28, // value bits 0 and 2 on C3/C5.
                _ => 0xff, // CNOP.
            };
            for i in 0..8 {
                drive(
                    &mut ca,
                    at - 20_000,
                    &format!("C{i}"),
                    bit(col & (1 << i) != 0),
                );
            }
            drive(&mut ca, at, "CK_t", bit(half % 2 == 0));
            drive(&mut ca, at, "CK_c", bit(half % 2 != 0));
            ca.entry(at + 10_000).or_default();
        }
        let session = |hold| {
            let mut config = cfg();
            if separate_confirmation {
                let wsp = config.wsp.as_mut().unwrap();
                wsp.rising_hold.value = 0;
                wsp.falling_hold.value = 0;
            }
            ActPinSession::with_columns(
                {
                    let mut c = config;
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
                "synthetic row-repair simultaneous WSP/CA".into(),
            )
            .unwrap()
        };
        let mut stack = PinStack::new(BTreeMap::from([
            (
                0,
                session(if separate_confirmation {
                    20_000
                } else {
                    10_000
                }),
            ),
            (8, session(10_000)),
        ]))
        .unwrap();
        let mut times: Vec<_> = w.e.keys().chain(ca.keys()).copied().collect();
        times.sort_unstable();
        times.dedup();
        let mut conflict = None;
        let mut joint_commit = None;
        for at in times {
            // Process due work separately so the atomicity assertion refers
            // to exactly the failing physical step, not earlier valid work.
            while let Some(due) = stack.next_completion().filter(|t| t.0 < at) {
                let before = [
                    stack.channel(0).unwrap().inspect_core(),
                    stack.channel(8).unwrap().inspect_core(),
                ];
                match stack.advance(PinStackStep {
                    at: due,
                    ..Default::default()
                }) {
                    Ok(()) => {
                        if repair_and_mrs_changed_together(&stack, &before) {
                            joint_commit = Some(due.0);
                        }
                    }
                    Err(error) => {
                        conflict = Some((due.0, error, before));
                        break;
                    }
                }
            }
            if conflict.is_some() {
                break;
            }
            let step = PinStackStep {
                at: SimTime(at),
                shared: w.e.get(&at).cloned().unwrap_or_default(),
                channels: ca
                    .get(&at)
                    .map(|ds| {
                        if at == 0 {
                            BTreeMap::from([(0, ds.clone()), (8, ds.clone())])
                        } else {
                            BTreeMap::from([(8, ds.clone())])
                        }
                    })
                    .unwrap_or_default(),
                power_stable: false,
                ..Default::default()
            };
            {
                let before = [
                    stack.channel(0).unwrap().inspect_core(),
                    stack.channel(8).unwrap().inspect_core(),
                ];
                if let Err(error) = stack.advance(step) {
                    conflict = Some((at, error, before));
                    break;
                }
                if repair_and_mrs_changed_together(&stack, &before) {
                    joint_commit = Some(at);
                }
            }
            if conflict.is_some() {
                break;
            }
        }
        if code == 0 || early_fs == 1 {
            assert!(
                conflict.is_none(),
                "legal code={code:#x}, MRS precedes U by {early_fs} fs: {:?}",
                conflict.as_ref().map(|(at, e, _)| (at, e))
            );
            assert_eq!(
                stack.channel(8).unwrap().inspect_core().mode_registers[1],
                Some(5)
            );
            if code != 0 {
                assert_eq!(
                    joint_commit,
                    Some(u + NS / 2),
                    "both changes must be confirmed in the same outer step"
                );
                assert_eq!(
                    stack
                        .channel(0)
                        .unwrap()
                        .inspect_core()
                        .test_port
                        .reset_required
                        .as_ref()
                        .unwrap()
                        .at,
                    SimTime(u)
                );
                assert!(stack.diagnostics().is_empty());
            }
        } else {
            let (at, error, before) =
                conflict.expect("simultaneous MRS and repair load must conflict");
            assert_eq!(
                at,
                u + if separate_confirmation {
                    20_000
                } else {
                    NS / 2
                },
                "{error}"
            );
            if separate_confirmation {
                // B's MRS committed in an earlier physical confirmation
                // step, while A's WIR Update was still waiting on hold.
                assert_eq!(before[1].mode_registers[1], Some(5));
                assert!(before[1].closed_through.unwrap() >= SimTime(u));
                assert!(before[0].test_port.reset_required.is_none());
                assert!(before[0].closed_through.unwrap() < SimTime(u));
            }
            assert!(error.contains("operated normally at or after"), "{error}");
            assert!(!stack.diagnostics().is_empty());
            assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
            for (i, ch) in [0, 8].into_iter().enumerate() {
                assert_eq!(stack.channel(ch).unwrap().inspect_core(), before[i]);
            }
        }
    }
}

fn repair_and_mrs_changed_together(
    stack: &PinStack,
    before: &[hbm3_model::device::Inspection; 2],
) -> bool {
    before[0].test_port.reset_required.is_none()
        && before[1].mode_registers[1] == Some(4)
        && stack
            .channel(0)
            .unwrap()
            .inspect_core()
            .test_port
            .reset_required
            .is_some()
        && stack.channel(8).unwrap().inspect_core().mode_registers[1] == Some(5)
}
#[test]
fn pin_stack_positive_hold_detects_same_protocol_time_repair_mrs_conflict() {
    check_pin_stack_repair_mrs_timing(0, false);
}
#[test]
fn pin_stack_mrs_one_fs_before_repair_is_legal_when_confirmed_together() {
    // Table 133 note 4 L16142 applies from the repair's protocol time U.
    // A completed MRS at U-1 fs is not normal operation at/after U, even
    // when positive mission hold and pending WSP merge their confirmation.
    check_pin_stack_repair_mrs_timing(1, false);
}

#[test]
fn pin_stack_same_time_mrs_confirmed_before_hard_load_still_conflicts() {
    // Table 133 note 4 L16142 / SPEC §2: normal operation at L is forbidden
    // regardless of confirmation batching. A hold=20 ps, B hold=10 ps,
    // WSP hold=0. B commits MRS(U) first; A loading at U must still roll back.
    check_pin_stack_repair_mrs_timing(0, true);
}

#[test]
fn pin_stack_prior_mrs_confirmed_after_lock_is_not_retroactively_blocked() {
    // Table 133 note 4 L16142 / SPEC §2: the device restriction begins at
    // protocol time U. It cannot reject an earlier command just because its
    // evidence is confirmed later. Synthetic mission hold: A=10 ps, B=20 ps;
    // WSP hold=0. Table 31 L2398–2423, literal MR1 <- 5 below.
    let mrs_start = 480 * NS; // Leave WRCK restart margin for every U offset.
    let mrs_end = mrs_start + NS / 2;
    for u in [mrs_end + 5_000, mrs_start, mrs_start - 5_000] {
        for code in [0, 8] {
            let allowed = code == 0 || mrs_end < u;
            let mut w = Wire::new();
            w.rise = u - 290 * NS;
            w.load(code);
            drive(&mut w.e, 0, "RESET_n", Logic::One);
            let mut ca = Pins::new();
            for (p, v) in [
                ("CK_t", Logic::Zero),
                ("CK_c", Logic::One),
                ("APAR", Logic::Zero),
                ("ARFU", Logic::Zero),
            ] {
                drive(&mut ca, 0, p, v);
            }
            for i in 0..10 {
                drive(&mut ca, 0, &format!("R{i}"), Logic::One);
            }
            for i in 0..8 {
                drive(&mut ca, 0, &format!("C{i}"), Logic::One);
            }
            for half in 0..=84 {
                let at = mrs_start - NS + half * NS / 2;
                let col = match half {
                    2 => 0x80,
                    3 => 0x28,
                    _ => 0xff,
                };
                for i in 0..8 {
                    drive(
                        &mut ca,
                        at - 30_000,
                        &format!("C{i}"),
                        bit(col & (1 << i) != 0),
                    );
                }
                drive(&mut ca, at, "CK_t", bit(half % 2 == 0));
                drive(&mut ca, at, "CK_c", bit(half % 2 != 0));
            }
            let session = |hold| {
                let mut config = cfg();
                let wsp = config.wsp.as_mut().unwrap();
                wsp.rising_hold.value = 0;
                wsp.falling_hold.value = 0;
                ActPinSession::with_columns(
                    {
                        let mut c = config;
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
                    "synthetic delayed MRS after device lock propagation".into(),
                )
                .unwrap()
            };
            let mut stack =
                PinStack::new(BTreeMap::from([(0, session(10_000)), (8, session(20_000))]))
                    .unwrap();
            let mut times: Vec<_> =
                w.e.keys()
                    .chain(ca.keys())
                    .copied()
                    .chain([u + 10_000, mrs_end + 20_000])
                    .collect();
            times.sort_unstable();
            times.dedup();
            let mut frames: BTreeMap<_, _> = times
                .into_iter()
                .map(|at| {
                    let channels = ca
                        .get(&at)
                        .map(|ds| {
                            if at == 0 {
                                BTreeMap::from([(0, ds.clone()), (8, ds.clone())])
                            } else {
                                BTreeMap::from([(8, ds.clone())])
                            }
                        })
                        .unwrap_or_default();
                    (
                        at,
                        PinStackStep {
                            at: SimTime(at),
                            shared: w.e.get(&at).cloned().unwrap_or_default(),
                            channels,
                            power_stable: false,
                            ..Default::default()
                        },
                    )
                })
                .collect();
            let mut saw_lock_before_mrs_confirmation = false;
            let mut mrs_confirmed_at = None;
            let mut rejected = false;
            while let Some((&next, _)) = frames.first_key_value() {
                let step = if let Some(due) = stack.next_completion().filter(|t| t.0 < next) {
                    PinStackStep {
                        at: due,
                        ..Default::default()
                    }
                } else {
                    frames.pop_first().unwrap().1
                };
                let at = step.at.0;
                let before = stack.channel(8).unwrap().inspect_core();
                if let Err(error) = stack.advance(step) {
                    assert!(!allowed, "U={u}, code={code}, confirm={at}: {error}");
                    assert!(mrs_start >= u);
                    assert!(saw_lock_before_mrs_confirmation);
                    assert_eq!(at, mrs_end + 20_000, "{error}");
                    assert!(error.contains("RESET_n"), "{error}");
                    assert_eq!(
                        stack.channel(8).unwrap().inspect_core().mode_registers,
                        before.mode_registers
                    );
                    rejected = true;
                    break;
                }
                let b = stack.channel(8).unwrap().inspect_core();
                if before.mode_registers[1] == Some(4) && b.mode_registers[1] == Some(5) {
                    mrs_confirmed_at = Some(at);
                }
                if code == 8 && at == u + 10_000 {
                    let a = stack.channel(0).unwrap().inspect_core();
                    assert_eq!(
                        a.test_port.instruction,
                        Instruction::HardRepair { channel_select: 0 }
                    );
                    assert_eq!(a.test_port.reset_required.as_ref().unwrap().at, SimTime(u));
                    assert_eq!(b.mode_registers[1], Some(4));
                    assert!(b.closed_through.unwrap() < SimTime(mrs_end));
                    saw_lock_before_mrs_confirmation = true;
                }
            }
            if allowed {
                assert!(!rejected);
                assert_eq!(mrs_confirmed_at, Some(mrs_end + 20_000));
                assert_eq!(
                    stack.channel(8).unwrap().inspect_core().mode_registers[1],
                    Some(5)
                );
                assert!(stack.diagnostics().is_empty());
                if code == 8 {
                    assert!(saw_lock_before_mrs_confirmation);
                    assert_eq!(mrs_end, u - 5_000);
                    assert!(mrs_confirmed_at.unwrap() > u + 10_000);
                }
            } else {
                assert!(rejected);
                assert!(mrs_confirmed_at.is_none());
                assert_eq!(
                    stack.channel(8).unwrap().inspect_core().mode_registers[1],
                    Some(4)
                );
            }
        }
    }
}

#[test]
fn pin_stack_automatic_ready_uses_protocol_time_not_later_confirmation() {
    // Table 133 note 4 L16142: normal operation is barred starting at U.
    // §4.1 steps 6–7 L780–782 and §6.3.3.4 L4086: last MRS + tMOD.
    // This physical fixture's last MRS is EXIT+248 ns; synthetic tMOD=10 ns
    // gives Ready=EXIT+258 ns. Delay the post-reset mission waveform 1000 ns
    // to fit WIR shifting after tINIT3 (§4.4 L951). Only the final physical
    // UpdateWR differs between branches; no Complete or state editing.
    #[derive(serde::Deserialize)]
    struct InitPins {
        at: SimTime,
        drives: Vec<PinDrive>,
        #[serde(default)]
        power_stable: bool,
    }
    let release = 200_000 * NS;
    let shift = 1000 * NS;
    let exit = release + INIT3;
    let ready = exit + shift + 258 * NS;
    let split = ready - 3 * NS;
    let until = ready + 50_000;
    let mut frames = BTreeMap::<u64, PinStackStep>::new();
    for line in include_str!("../../../scenarios/pin-powerup-rw.jsonl")
        .lines()
        .skip(1)
    {
        let input: InitPins = serde_json::from_str(line).unwrap();
        let at = input.at.0 + if input.at.0 > release { shift } else { 0 };
        if at > until {
            continue;
        }
        let (shared, mission): (Vec<_>, Vec<_>) = input
            .drives
            .into_iter()
            .partition(|d| hbm3_model::pin_stack::SHARED_PINS.contains(&d.pin.as_str()));
        let mut channels = BTreeMap::from([(8, mission.clone())]);
        // A receives reset/clock-static evidence, then stays before Th.
        // B alone receives physical PDE/PDX and all MRS commands.
        if input.at.0 <= release {
            channels.insert(0, mission);
        }
        frames.insert(
            at,
            PinStackStep {
                at: SimTime(at),
                shared,
                channels,
                power_stable: input.power_stable,
                ..Default::default()
            },
        );
    }
    let mut w = Wire::new();
    w.rise = exit + 100 * NS;
    w.cycle(true, None, false, false);
    for b in bits(8, 13) {
        w.cycle(true, Some(b), false, false);
    }
    // Hold the final WRCK high across all candidate falling edges. IEEE1500
    // clock pulses exceed Table 134 minima; no maximum period is assumed.
    drive(&mut w.e, ready - 20 * NS, "WRCK", Logic::One);
    for (at, drives) in w.e {
        let frame = frames.entry(at).or_insert_with(|| PinStackStep {
            at: SimTime(at),
            ..Default::default()
        });
        for d in drives {
            frame.shared.retain(|old| old.pin != d.pin);
            frame.shared.push(d);
        }
    }
    let session = |hold| {
        let mut config = cfg();
        config.startup = Startup::Reset;
        let wsp = config.wsp.as_mut().unwrap();
        wsp.rising_hold.value = 0;
        wsp.falling_hold.value = 0;
        ActPinSession::with_data_strobes(
            {
                let mut c = config;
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
            "synthetic automatic Ready/repair, unequal hold".into(),
        )
        .unwrap()
    };
    let mut prefix =
        PinStack::new(BTreeMap::from([(0, session(10_000)), (8, session(20_000))])).unwrap();
    let tail = frames.split_off(&(split + 1));
    frames.entry(split).or_insert_with(|| PinStackStep {
        at: SimTime(split),
        ..Default::default()
    });
    for (_, step) in frames {
        prefix.advance(step).unwrap();
    }
    assert_eq!(
        prefix.channel(8).unwrap().inspect_core().initialization,
        InitState::AwaitMrs
    );
    assert_eq!(
        prefix
            .channel(0)
            .unwrap()
            .inspect_core()
            .test_port
            .instruction,
        Instruction::Bypass
    );
    prefix.drain_observations();
    for load_offset in [5_000i64, 0, -5_000] {
        let u = (ready as i64 + load_offset) as u64;
        for load in [false, true] {
            // An inactive UpdateWR is the control for every clock phase:
            // staged 08h has no effect until the real WIR update edge.
            let mut stack = prefix.clone();
            let mut frames = tail.clone();
            let mut port = Pins::new();
            drive(&mut port, ready - 2 * NS, "UpdateWR", bit(load));
            drive(&mut port, u, "WRCK", Logic::Zero);
            for (at, drives) in port {
                frames
                    .entry(at)
                    .or_insert_with(|| PinStackStep {
                        at: SimTime(at),
                        ..Default::default()
                    })
                    .shared
                    .extend(drives);
            }
            for at in [u + 10_000, ready + 20_000, until] {
                frames.entry(at).or_insert_with(|| PinStackStep {
                    at: SimTime(at),
                    ..Default::default()
                });
            }
            let mut ready_events = vec![];
            let mut saw_load_before_ready_confirmation = false;
            let mut rejected = false;
            let mut previous = split;
            while let Some((&next, _)) = frames.first_key_value() {
                let step = if let Some(due) = stack.next_completion().filter(|t| t.0 < next) {
                    PinStackStep {
                        at: due,
                        ..Default::default()
                    }
                } else {
                    frames.pop_first().unwrap().1
                };
                let at = step.at.0;
                assert!(at > previous, "repeated completion at {at}");
                previous = at;
                let before = [
                    stack.channel(0).unwrap().inspect_core(),
                    stack.channel(8).unwrap().inspect_core(),
                ];
                if let Err(error) = stack.advance(step) {
                    assert!(
                        load && load_offset <= 0,
                        "offset={load_offset}, load={load}, at={at}: {error}"
                    );
                    assert!(
                        error.contains("repair") || error.contains("RESET_n"),
                        "{error}"
                    );
                    assert!(at >= u + 10_000, "{error}");
                    if stack.diagnostics().iter().any(|d| d.withdrawn) {
                        for (i, ch) in [0, 8].into_iter().enumerate() {
                            assert_eq!(stack.channel(ch).unwrap().inspect_core(), before[i]);
                        }
                    }
                    rejected = true;
                    break;
                }
                for (channel, o) in stack.drain_observations() {
                    if channel == 8 && o.kind == "InitializationStateChanged" && o.detail == "Ready"
                    {
                        ready_events.push((o.at, SimTime(at)));
                    }
                }
                if load && at == u + 10_000 {
                    let a = stack.channel(0).unwrap().inspect_core();
                    assert_eq!(
                        a.test_port.instruction,
                        Instruction::HardRepair { channel_select: 0 }
                    );
                    assert_eq!(a.test_port.reset_required.as_ref().unwrap().at, SimTime(u));
                    assert_eq!(
                        stack.channel(8).unwrap().inspect_core().initialization,
                        InitState::AwaitMrs
                    );
                    saw_load_before_ready_confirmation = true;
                }
            }
            let b = stack.channel(8).unwrap().inspect_core();
            if !load || load_offset > 0 {
                assert!(!rejected);
                assert_eq!(b.initialization, InitState::Ready);
                assert_eq!(
                    ready_events,
                    vec![(SimTime(ready), SimTime(ready + 20_000))]
                );
                assert!(stack.diagnostics().is_empty());
                if load {
                    assert!(saw_load_before_ready_confirmation);
                    assert_eq!(ready, u - 5_000);
                    assert_eq!(
                        stack
                            .channel(0)
                            .unwrap()
                            .inspect_core()
                            .test_port
                            .instruction,
                        Instruction::HardRepair { channel_select: 0 }
                    );
                }
            } else {
                // Blocking automatic completion need not stop the stack,
                // but it must never publish Ready at or after lock U.
                assert!(saw_load_before_ready_confirmation || rejected);
                assert_ne!(b.initialization, InitState::Ready);
                assert!(ready_events.is_empty());
            }
        }
    }
}

#[test]
fn pin_stack_pre_completed_before_load_is_idle_despite_different_holds() {
    // §6.3.2.4 L2594–2596: idle at PRE edge + tRP. §13.5.6 L14161:
    // all channels must be idle while HARD_REPAIR is loaded. Evaluate this
    // at the loading channel's protocol time U, not B's older confirmation
    // frontier. Synthetic tRP=10 ns; B completes PRE at U-5 ps.
    let mut w = Wire::new();
    w.rise += 5_000; // Independent WRCK offset; PRE remains on a legal CK edge.
    let u = w.rise + 290 * NS;
    w.load(8);
    drive(&mut w.e, 0, "RESET_n", Logic::One);
    let pre = u - 10 * NS - 5_000;
    let first_ck = pre - 30 * NS;
    let mut ca = Pins::new();
    for (pin, value) in [
        ("CK_t", Logic::Zero),
        ("CK_c", Logic::One),
        ("APAR", Logic::Zero),
        ("ARFU", Logic::Zero),
    ] {
        drive(&mut ca, 0, pin, value);
    }
    for i in 0..10 {
        drive(&mut ca, 0, &format!("R{i}"), Logic::One);
    }
    for i in 0..8 {
        drive(&mut ca, 0, &format!("C{i}"), Logic::One);
    }
    for half in 0..=160 {
        let at = first_ck + half * NS / 2;
        // Table 30 L2038–2090 hand transcription, bank=PC=SID=0:
        // ACT row 0x120: R[9:0] = 006, 007, 083; PREpb = 001.
        let row = match half {
            0 => 0x006,
            1 => 0x007,
            2 => 0x083,
            60 => 0x001,
            _ => 0x3ff,
        };
        for i in 0..10 {
            drive(
                &mut ca,
                at - 30_000,
                &format!("R{i}"),
                bit(row & (1 << i) != 0),
            );
        }
        drive(&mut ca, at, "CK_t", bit(half % 2 == 0));
        drive(&mut ca, at, "CK_c", bit(half % 2 != 0));
    }
    let session = |hold| {
        let mut config = cfg();
        // Synthetic WSP hold=0 isolates unequal mission holds; the WIR
        // Update still takes effect at its physical falling edge U.
        let wsp = config.wsp.as_mut().unwrap();
        wsp.rising_hold.value = 0;
        wsp.falling_hold.value = 0;
        ActPinSession::with_columns(
            {
                let mut c = config;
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
            "synthetic unequal-hold PRE/repair fixture".into(),
        )
        .unwrap()
    };
    let mut stack =
        PinStack::new(BTreeMap::from([(0, session(10_000)), (8, session(20_000))])).unwrap();
    let mut times: Vec<_> =
        w.e.keys()
            .chain(ca.keys())
            .copied()
            .chain([pre - NS, pre + 20_000, u + 10_000, u + 20_000])
            .collect();
    times.sort_unstable();
    times.dedup();
    for at in times {
        let channels = ca
            .get(&at)
            .map(|ds| {
                if at == 0 {
                    BTreeMap::from([(0, ds.clone()), (8, ds.clone())])
                } else {
                    BTreeMap::from([(8, ds.clone())])
                }
            })
            .unwrap_or_default();
        stack
            .advance(PinStackStep {
                at: SimTime(at),
                shared: w.e.get(&at).cloned().unwrap_or_default(),
                channels,
                power_stable: false,
                ..Default::default()
            })
            .unwrap_or_else(|error| panic!("at={at}, U={u}: {error}"));
        let b = stack.channel(8).unwrap();
        if at == pre - NS {
            assert_eq!(
                b.bank(bank()),
                hbm3_model::device::BankState::Active { row: 0x120 }
            );
        }
        if at == pre + 20_000 || at == u + 10_000 {
            assert_eq!(
                b.bank(bank()),
                hbm3_model::device::BankState::Precharging { until: u - 5_000 }
            );
        }
        if at == u + 10_000 {
            let a = stack.channel(0).unwrap().inspect_core();
            assert_eq!(
                a.test_port.instruction,
                Instruction::HardRepair { channel_select: 0 }
            );
            assert_eq!(a.test_port.reset_required.as_ref().unwrap().at, SimTime(u));
            assert_eq!(a.closed_through, Some(SimTime(u)));
            assert_eq!(b.inspect_core().closed_through, Some(SimTime(u - 10_000)));
        }
        if at == u + 20_000 {
            assert_eq!(b.bank(bank()), hbm3_model::device::BankState::Idle);
        }
    }
    assert!(stack.diagnostics().is_empty());
}

#[test]
fn pin_stack_refresh_idle_after_load_cannot_retroactively_satisfy_bank_idle() {
    // §6.3.2.5 L2869: idle only after REF completes; §13.5.6 L14161:
    // all channels idle while 08h is loaded, including B without row_repair.
    // REF at 421 ns + synthetic tRFCab=40 ns finishes at U+5 ps.
    // B confirms that completion at U+15 ps; A confirms loading at U+20 ps.
    // B is already Idle in that outer step, but was still Refreshing at U.
    let mut w = Wire::new();
    w.rise += NS - 5_000;
    let u = w.rise + 290 * NS;
    w.load(8);
    drive(&mut w.e, 0, "RESET_n", Logic::One);
    let refresh = u + 5_000 - 40 * NS;
    let mut ca = Pins::new();
    for (pin, value) in [
        ("CK_t", Logic::Zero),
        ("CK_c", Logic::One),
        ("APAR", Logic::Zero),
        ("ARFU", Logic::Zero),
    ] {
        drive(&mut ca, 0, pin, value);
    }
    for i in 0..10 {
        drive(&mut ca, 0, &format!("R{i}"), Logic::One);
    }
    for i in 0..8 {
        drive(&mut ca, 0, &format!("C{i}"), Logic::One);
    }
    for half in 0..=164 {
        let at = refresh - NS + half * NS / 2;
        // Table 30 L2132–2148 REFab: R0/R1 high, R2/PC/R8 low;
        // other inputs valid. No ACT or other normal command near U.
        let row = if half == 2 { 0x003 } else { 0x3ff };
        for i in 0..10 {
            drive(
                &mut ca,
                at - 30_000,
                &format!("R{i}"),
                bit(row & (1 << i) != 0),
            );
        }
        drive(&mut ca, at, "CK_t", bit(half % 2 == 0));
        drive(&mut ca, at, "CK_c", bit(half % 2 != 0));
    }
    let session = |selected: bool| {
        let mut config = cfg();
        if !selected {
            let r: Config =
                serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json"))
                    .unwrap();
            config.features.push("refresh".into());
            config.refresh = r.refresh;
            config.row_repair = None;
        }
        let wsp = config.wsp.as_mut().unwrap();
        wsp.rising_hold.value = 0;
        wsp.falling_hold.value = 0;
        ActPinSession::with_columns(
            {
                let mut c = config;
                let ca = c.ca_input.as_mut().unwrap();
                ca.setup.value = 10_000;
                ca.hold.value = if selected { 20_000 } else { 10_000 };
                ca.pulse_width.value = ca.setup.value + ca.hold.value;
                c
            }
            .validate()
            .unwrap(),
            SimDuration(10_000),
            SimDuration(if selected { 20_000 } else { 10_000 }),
            "synthetic REF/repair different confirmation steps".into(),
        )
        .unwrap()
    };
    let mut stack =
        PinStack::new(BTreeMap::from([(0, session(true)), (8, session(false))])).unwrap();
    let mut times: Vec<_> =
        w.e.keys()
            .chain(ca.keys())
            .copied()
            .chain([refresh + 10_000, u + 10_000, u + 15_000, u + 20_000])
            .collect();
    times.sort_unstable();
    times.dedup();
    let mut frames: BTreeMap<_, _> = times
        .into_iter()
        .map(|at| {
            let channels = ca
                .get(&at)
                .map(|ds| {
                    if at == 0 {
                        BTreeMap::from([(0, ds.clone()), (8, ds.clone())])
                    } else {
                        BTreeMap::from([(8, ds.clone())])
                    }
                })
                .unwrap_or_default();
            (
                at,
                PinStackStep {
                    at: SimTime(at),
                    shared: w.e.get(&at).cloned().unwrap_or_default(),
                    channels,
                    power_stable: false,
                    ..Default::default()
                },
            )
        })
        .collect();
    let mut saw_refreshing = false;
    let mut saw_idle_before_load_confirmation = false;
    let mut rejected = false;
    while let Some((&next, _)) = frames.first_key_value() {
        let step = if let Some(due) = stack.next_completion().filter(|t| t.0 < next) {
            PinStackStep {
                at: due,
                ..Default::default()
            }
        } else {
            frames.pop_first().unwrap().1
        };
        let at = step.at.0;
        let before = [
            stack.channel(0).unwrap().inspect_core(),
            stack.channel(8).unwrap().inspect_core(),
        ];
        if let Err(error) = stack.advance(step) {
            assert_eq!(at, u + 20_000, "{error}");
            assert!(error.contains("idle"), "{error}");
            assert!(saw_refreshing && saw_idle_before_load_confirmation);
            assert_eq!(
                stack.channel(8).unwrap().bank(bank()),
                hbm3_model::device::BankState::Idle
            );
            assert!(!stack.diagnostics().is_empty());
            assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
            for (i, ch) in [0, 8].into_iter().enumerate() {
                assert_eq!(stack.channel(ch).unwrap().inspect_core(), before[i]);
            }
            rejected = true;
            break;
        }
        if at == refresh + 10_000 {
            assert_eq!(
                stack.channel(8).unwrap().bank(bank()),
                hbm3_model::device::BankState::Refreshing { until: u + 5_000 }
            );
            saw_refreshing = true;
        }
        if at == u + 15_000 {
            assert_eq!(
                stack.channel(8).unwrap().bank(bank()),
                hbm3_model::device::BankState::Idle
            );
            assert!(
                stack
                    .channel(0)
                    .unwrap()
                    .inspect_core()
                    .test_port
                    .reset_required
                    .is_none()
            );
            saw_idle_before_load_confirmation = true;
        }
    }
    assert!(
        rejected,
        "REF completed after U must not permit HARD_REPAIR loading at U"
    );
}

#[test]
fn failed_auto_precharge_does_not_make_bank_idle_for_soft_repair_loading() {
    // Table 133 note 5 L16142 requires actual bank idle. §6.3.2.4
    // L2634: AP must complete its recovery and tRP. SPEC §10: failed
    // write evidence cannot discharge a dependent close. No plan is queried.
    // Hand timeline: WRITE=100 ns, WRA=104 ns, WL=4 CK; their E values
    // are 106/110 ns. WR=20 CK -> WRA AP=130 ns, tRP=10 ns -> idle=140 ns,
    // provided both bursts succeed. Omit the prior WRITE's last beat to
    // fail that dependency while supplying all eight WRA beats unchanged.
    for missing in [false, true] {
        let mut config = cfg();
        let ap: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
        config.features.push("auto_precharge".into());
        config.auto_precharge = ap.auto_precharge;
        config.auto_precharge.as_mut().unwrap().wr_cycles = 20;
        config.timings.get_mut(&Timing::Wr).unwrap().value = 20 * NS;
        config.transfer_failure_policy = TransferFailurePolicy::InvalidateBeatAndContinue;
        let mut c = Core::new(config);
        c.send(
            70 * NS,
            Command::Activate {
                bank: bank(),
                row: 7,
            },
        );
        c.send(
            100 * NS,
            Command::Write {
                bank: bank(),
                column: 0,
            },
        );
        for (start, transfer) in [(104 * NS, 100 * NS), (108 * NS, 104 * NS)] {
            for index in 0..8u8 {
                if missing && start == 104 * NS && index == 7 {
                    continue;
                }
                let at = start + u64::from(index) * NS / 4;
                let mut b = batch(
                    at,
                    Command::WriteAuto {
                        bank: bank(),
                        column: 1,
                    },
                );
                if at != 104 * NS {
                    b.commands.clear();
                }
                b.writes.push(WriteInput {
                    transfer: format!("l3-{transfer}"),
                    index,
                    beat: Beat {
                        value: 100 + u32::from(index),
                        known_mask: u32::MAX,
                        ..Default::default()
                    },
                    raw: None,
                });
                c.s.enqueue_batch(b).unwrap();
            }
        }
        c.wait(150 * NS);
        let trace = c.s.drain_observations();
        assert_eq!(
            c.s.bank(bank()),
            if missing {
                hbm3_model::device::BankState::Active { row: 7 }
            } else {
                hbm3_model::device::BankState::Idle
            }
        );
        assert_eq!(
            trace
                .iter()
                .any(|o| o.id == format!("l3-{}", 104 * NS) && o.kind == "AutoPrechargeStarted"),
            !missing
        );
        if missing {
            assert!(trace.iter().any(|o| o.kind == "FactEffectSuppressed"
                && o.id == format!("l3-{}", 104 * NS)
                && o.detail.contains(&format!("l3-{}", 100 * NS))));
        }
        let target = BurstAddress {
            column: 1,
            ..address(7)
        };
        assert!(
            c.s.read_memory(target)
                .iter()
                .all(|b| b.known_mask == u32::MAX)
        );
        c.prepare_load(7);
        if missing {
            c.reject(
                c.t + 1,
                Command::TestPort {
                    event: update(true),
                },
                DecisionStatus::NeedsAction,
                "bank idle",
            );
        } else {
            c.port(update(true));
            assert_eq!(
                c.s.inspect().test_port.instruction,
                Instruction::SoftRepair { channel_select: 0 }
            );
        }
    }
}

#[test]
fn row_sid_pc_bank_bit_positions_and_capacity_order_are_independent() {
    // Tables 114/115 row/SID/PC L14119–14140/L14193–14214 and Table 130
    // L15963–15992. Table 4 density 0011 = 16H: SID[1:0] both supported.
    let mut config = cfg();
    config.density_code = "0011".into();
    config.timings.insert(Timing::CcdReadSid, {
        // Table 93 note 17: tCCDS + 1 nCK.
        let mut p = config.timings[&Timing::CcdShort].clone();
        p.value += 1;
        p
    });
    for op in [7, 8] {
        let mut c = Core::new(config.clone());
        let target = BankKey {
            pc: 1,
            sid: 3,
            bank: 13,
        };
        let u = c.program(op, row_word(target, 0x1234, false, false), 26);
        c.wait(u + H);
        let group = if op == 7 {
            &c.s.row_repair().soft[0].group
        } else {
            &c.s.row_repair().hard[0]
        };
        assert_eq!(group.bank, target);
        assert_eq!(group.row, 0x1230);
        c.load(0x19);
        let out = c.capture(256, Logic::One);
        // 32*3 + 16*1 + 13 = 125 -> bits [251:250]; no bank-index helper.
        for i in 0..128 {
            assert_eq!(
                &out[2 * i..2 * i + 2],
                &if op == 8 && i == 125 {
                    [Logic::One, Logic::Zero]
                } else {
                    [Logic::One; 2]
                }
            );
        }
    }
}
#[test]
fn hard_reserved_controls_missing_granularity_and_resource_evidence_reject() {
    // Table 115 [25:24] reserved L14189; vendor granularity L14069 and
    // resource counts L14067/L15937; no invented replacement row/count.
    for control in [1 << 24, 1 << 25] {
        let mut c = Core::fresh();
        c.query_capacity(0);
        c.load(8);
        c.shift(&bits(row_word(bank(), 0x120, false, false) | control, 26));
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(false),
            },
            DecisionStatus::NeedsAction,
            "reserved bits",
        );
    }
    for mode in 0..3 {
        let mut config = cfg();
        match mode {
            0 => {
                config
                    .device_identity
                    .as_mut()
                    .unwrap()
                    .ppr_ignored_row_bits = None;
            }
            1 => config.row_repair.as_mut().unwrap().resources_per_bank = None,
            _ => {
                config
                    .row_repair
                    .as_mut()
                    .unwrap()
                    .resources_per_bank
                    .as_mut()
                    .unwrap()
                    .count = 0;
            }
        }
        let mut c = Core::new(config);
        c.query_capacity(0);
        c.load(8);
        c.shift(&bits(row_word(bank(), 0x120, false, false), 26));
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(false),
            },
            DecisionStatus::Unsupported,
            "",
        );
    }
}
#[test]
fn hard_external_reset_at_completion_preserves_fuses_and_clears_obligation() {
    // L14159 reset required after completion, L14177 tHREP completion.
    for delta in [0, 1] {
        let mut c = Core::fresh();
        let u = c.program(8, row_word(bank(), 0x120, false, false), 26);
        c.send(
            u + H + delta,
            Command::Initialize {
                action: InitAction::FunctionalReset { wrst_low: true },
            },
        );
        assert_eq!(c.s.row_repair().hard.len(), 1);
        assert_eq!(c.s.row_repair().capacity[&0], 1);
        assert!(c.s.row_repair().pending.is_none());
        assert!(c.s.row_repair().reset_required.is_none());
    }
}
fn awaiting_ready() -> (Core, u64) {
    let mut c = Core::fresh();
    for (at, action) in [
        (1, InitAction::FunctionalReset { wrst_low: true }),
        (10 * NS, InitAction::ClockStatic),
        (200_000 * NS, InitAction::ReleaseReset),
    ] {
        c.send(at, Command::Initialize { action });
    }
    let t = 200_000 * NS + INIT3;
    c.send(
        t + 1,
        Command::TestPort {
            event: PortEvent::ReleaseReset,
        },
    );
    for (at, action) in [
        (t + 10 * NS, InitAction::DrivePdeCnop),
        (t + 12 * NS, InitAction::StartClock),
        (t + 30 * NS, InitAction::ExitPowerDown { wdqs_static: true }),
    ] {
        c.send(at, Command::Initialize { action });
    }
    let mrs = t + 230 * NS;
    for (a, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
        c.send(
            mrs + a as u64 * 4 * NS,
            Command::ModeRegisterSet {
                address: a as u8,
                value,
            },
        );
    }
    c.wait(mrs + 25 * NS);
    assert_eq!(c.s.initialization_state(), InitState::AwaitMrs);
    (c, mrs + 34 * NS)
}
fn check_other_channel_complete() {
    // Table 133 note 4 L16142: no channel may return to normal operation
    // until RESET_n. Explicit Complete must honor the same device
    // restriction as mission commands. The control branch proves all other
    // initialization requirements are satisfied at the requested time.
    for code in [8, 0x1c1a] {
        let (c, ready) = awaiting_ready();
        let mut control = c.fork();
        control.send(
            ready,
            Command::Initialize {
                action: InitAction::Complete,
            },
        );
        assert_eq!(control.s.initialization_state(), InitState::Ready);
        let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
        for b in c.inputs {
            stack
                .enqueue(StackBatch {
                    at: b.at,
                    stack: vec![],
                    channels: BTreeMap::from([(8, b)]),
                })
                .unwrap();
        }
        stack.run_until(SimTime(c.t)).unwrap();
        let mut t = c.t;
        // Local port instruction on channel 0 leaves channel 8's MRS path
        // untouched; the device-wide post-repair restriction still applies.
        for event in wir(code) {
            t += 1;
            stack_step(
                &mut stack,
                t,
                None,
                BTreeMap::from([(0, batch(t, Command::TestPort { event }))]),
            )
            .unwrap();
        }
        let err = stack_step(
            &mut stack,
            ready,
            None,
            BTreeMap::from([(
                8,
                batch(
                    ready,
                    Command::Initialize {
                        action: InitAction::Complete,
                    },
                ),
            )]),
        )
        .unwrap_err();
        assert!(err.contains("repair") || err.contains("RESET_n"), "{err}");
    }
}
#[test]
fn note4_blocks_other_channel_explicit_complete() {
    check_other_channel_complete();
}

#[test]
fn note4_local_wir_update_and_other_channel_complete_withdraw_whole_batch() {
    // Table 133 note 4 L16142: entering normal operation is forbidden too.
    // Channel 8 has satisfied every initialization timing requirement;
    // only channel 0 receives the WIR Update in this nonbroadcast batch.
    for code in [8, 0x1c1a] {
        let (c, ready) = awaiting_ready();
        let mut control = c.fork();
        control.send(
            ready,
            Command::Initialize {
                action: InitAction::Complete,
            },
        );
        assert_eq!(control.s.initialization_state(), InitState::Ready);
        let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
        for b in c.inputs {
            stack
                .enqueue(StackBatch {
                    at: b.at,
                    stack: vec![],
                    channels: BTreeMap::from([(8, b)]),
                })
                .unwrap();
        }
        stack.run_until(SimTime(c.t)).unwrap();
        let mut t = c.t;
        for event in wir(code).into_iter().take(14) {
            local_port(&mut stack, &mut t, 0, event);
        }
        let before = [
            stack.channel(0).unwrap().inspect(),
            stack.channel(8).unwrap().inspect(),
        ];
        let rows = [
            stack.channel(0).unwrap().row_repair().clone(),
            stack.channel(8).unwrap().row_repair().clone(),
        ];
        stack.drain_observations();
        let error = stack_step(
            &mut stack,
            ready,
            None,
            BTreeMap::from([
                (
                    0,
                    batch(
                        ready,
                        Command::TestPort {
                            event: update(true),
                        },
                    ),
                ),
                (
                    8,
                    batch(
                        ready,
                        Command::Initialize {
                            action: InitAction::Complete,
                        },
                    ),
                ),
            ]),
        )
        .unwrap_err();
        assert!(error.contains("operated normally at or after"), "{error}");
        assert!(!stack.diagnostics().is_empty());
        assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
        assert!(stack.drain_observations().is_empty());
        for (i, ch) in [0, 8].into_iter().enumerate() {
            assert_eq!(stack.channel(ch).unwrap().inspect(), before[i]);
            assert_eq!(stack.channel(ch).unwrap().row_repair(), &rows[i]);
        }
        assert_eq!(
            stack.channel(8).unwrap().initialization_state(),
            InitState::AwaitMrs
        );
    }
}

#[test]
fn shared_capacity_remains_reported_until_self_repair_completion() {
    // HS_REP_CAP updates on COMPLETION, L15939/L7292, not START. Inspect
    // the resource state while SELF_REP must remain loaded (L7228), then
    // read the actual WDR after its Table 67 maximum has elapsed.
    let mut config = cfg();
    config
        .device_identity
        .as_mut()
        .unwrap()
        .shared_repair_resources = Some(true);
    let mut c = Core::new(config);
    let u = c.program(0x1c1a, self_word(3, 0, 0, true), 9);
    c.wait(u + HEAL - 1);
    assert!(
        c.s.row_repair().capacity_unknown.is_empty(),
        "HS_REP_CAP changes at completion, not at start"
    );
    c.wait(u + HEAL);
    c.load(0x19);
    assert_eq!(c.capture(64, Logic::Zero), vec![Logic::X; 64]);
}

#[test]
fn external_reset_and_reinitialization_restore_stack_mission_after_hard_or_self() {
    // L14159 / L7244 / Table 133 note 4 L16142: RESET_n followed by
    // initialization restores operation. Merely unloading cannot do so.
    for code in [8, 0x1c1a] {
        let (mut stack, mut t) = populated_stack();
        stack_load(&mut stack, &mut t, code);
        stack_step(
            &mut stack,
            t + 1,
            Some(StackEvent::ResetN { low: true }),
            BTreeMap::new(),
        )
        .unwrap();
        let offset = (t + 100 * NS).div_ceil(NS) * NS;
        let (template, ready) = awaiting_ready();
        for b in template.inputs {
            // FunctionalReset/ReleaseReset are the normalized external
            // RESET_n source. All subsequent steps are actual initialization
            // commands, not a replacement preinitialized Simulator.
            let at = b.at.0 + offset;
            if matches!(
                b.commands[0].command,
                Command::Initialize {
                    action: InitAction::ReleaseReset
                }
            ) {
                stack_step(
                    &mut stack,
                    at,
                    Some(StackEvent::ResetN { low: false }),
                    BTreeMap::new(),
                )
                .unwrap();
                continue;
            }
            let input = batch(at, b.commands[0].command.clone());
            stack_step(
                &mut stack,
                at,
                None,
                BTreeMap::from([(0, input.clone()), (8, input)]),
            )
            .unwrap();
        }
        let ready = ready + offset;
        let complete = batch(
            ready,
            Command::Initialize {
                action: InitAction::Complete,
            },
        );
        stack_step(
            &mut stack,
            ready,
            None,
            BTreeMap::from([(0, complete.clone()), (8, complete)]),
        )
        .unwrap();
        let at = ready + 10 * NS;
        let act = batch(
            at,
            Command::Activate {
                bank: bank(),
                row: 0x120,
            },
        );
        stack_step(
            &mut stack,
            at,
            None,
            BTreeMap::from([(0, act.clone()), (8, act)]),
        )
        .unwrap();
        stack.run_until(SimTime(at + NS)).unwrap();
        for ch in [0, 8] {
            assert_eq!(
                stack.channel(ch).unwrap().initialization_state(),
                InitState::Ready
            );
            assert!(matches!(
                stack.channel(ch).unwrap().bank(bank()),
                hbm3_model::device::BankState::Active { row: 0x120 }
            ));
        }
    }
}

// §4.3 / §4.4: external RESET_n, WRST_n held HIGH preserves the WIR;
// no control-state editing, and non-BYPASS port work waits full tINIT3.
fn reset_preserving_wir(c: &mut Core) {
    let instruction = c.s.inspect().test_port.instruction;
    let at = c.t + 1;
    c.send(
        at,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: false },
        },
    );
    c.send(
        at + 10 * NS,
        Command::Initialize {
            action: InitAction::ClockStatic,
        },
    );
    let release = at + 200_000 * NS;
    c.send(
        release,
        Command::Initialize {
            action: InitAction::ReleaseReset,
        },
    );
    c.wait(release + INIT3);
    assert_eq!(c.s.inspect().test_port.instruction, instruction);
}
#[test]
fn hs_rep_cap_capture_is_required_per_channel_not_just_instruction_loading() {
    // §13.5.20 L15939/L15947 requires a prior read. SPEC §2 project
    // evidence policy chooses one Capture on this channel since chip reset;
    // that evidence lifetime is not uniquely specified by JEDEC.
    for code in [7, 8] {
        for prior in [0, 1, 2] {
            let mut c = Core::fresh();
            if prior == 1 {
                c.load(0x19);
                c.shift(&[Logic::Zero; 2]);
            }
            if prior == 2 {
                c.query_capacity(1);
            } // another channel's Capture
            c.load(code);
            c.shift(&bits(row_word(bank(), 0x120, false, false) & !1, 26));
            c.port(update(false)); // START=0 does not perform a repair.
            assert!(c.s.row_repair().pending.is_none());
            c.shift(&bits(row_word(bank(), 0x120, false, false), 26));
            c.reject(
                c.t + 1,
                Command::TestPort {
                    event: update(false),
                },
                DecisionStatus::NeedsAction,
                "HS_REP_CAP before repair",
            );
        }
        let mut c = Core::fresh();
        c.query_capacity(0);
        c.port(PortEvent::Reset);
        c.port(PortEvent::ReleaseReset);
        // WRST_n resets wrapper selection, not the chip's query epoch.
        c.load(code);
        c.shift(&bits(row_word(bank(), 0x120, false, false), 26));
        c.port(update(false));
        assert!(c.s.row_repair().pending.is_some());
    }
}
#[test]
fn chip_reset_and_poweroff_invalidate_the_capacity_query() {
    // L15939 + SPEC §2 query epoch: external chip reset / power-up.
    let mut c = Core::fresh();
    c.query_capacity(0);
    c.load(8);
    reset_preserving_wir(&mut c);
    assert!(!c.s.row_repair().capacity_queried);
    c.shift(&bits(row_word(bank(), 0x120, false, false), 26));
    c.reject(
        c.t + 1,
        Command::TestPort {
            event: update(false),
        },
        DecisionStatus::NeedsAction,
        "HS_REP_CAP before repair",
    );
    let mut c = Core::fresh();
    c.query_capacity(0);
    let mut stack = replay(&c);
    stack_step(
        &mut stack,
        c.t + 1,
        Some(StackEvent::PowerOff),
        BTreeMap::new(),
    )
    .unwrap();
    assert!(!stack.channel(0).unwrap().row_repair().capacity_queried);
}
#[test]
fn undo_and_lock_do_not_require_a_new_resource_query() {
    // L14071/L14073 modify an existing resource. SPEC excludes these
    // controls from L15939's allocation prerequisite. Do not query here;
    // absent-resource ambiguity must reach Unsupported, not HS_REP_CAP.
    for (undo, lock) in [(true, false), (false, true)] {
        let mut c = Core::fresh();
        c.load(7);
        c.shift(&bits(row_word(bank(), 0x120, undo, lock), 26));
        c.reject(
            c.t + 1,
            Command::TestPort {
                event: update(false),
            },
            DecisionStatus::Unsupported,
            "resource identity",
        );
        assert!(
            !c.s.diagnostics()
                .iter()
                .any(|d| d.decision.as_ref().is_some_and(|v| v
                    .blockers
                    .iter()
                    .any(|b| b.rule.rule.contains("HS_REP_CAP"))))
        );
    }
}
#[test]
fn repair_load_waits_for_refresh_completion_at_minus_one_exact_plus_one() {
    // L2869/L2915: banks return to idle only when REF/REFpb finishes.
    for (command, duration) in [
        (Command::RefreshAll { pc: 0 }, 40 * NS),
        (Command::RefreshBank { bank: bank() }, 10 * NS),
    ] {
        for code in [7, 8, 0x1c1a] {
            for delta in [-1i64, 0, 1] {
                let mut c = Core::new(refresh_cfg());
                c.send(10 * NS, command.clone());
                c.wait(11 * NS);
                c.prepare_load(code);
                let at = (10 * NS + duration).checked_add_signed(delta).unwrap();
                if delta < 0 {
                    c.reject(
                        at,
                        Command::TestPort {
                            event: update(true),
                        },
                        DecisionStatus::NeedsAction,
                        "bank idle",
                    );
                } else {
                    c.send(
                        at,
                        Command::TestPort {
                            event: update(true),
                        },
                    );
                }
            }
        }
    }
}
#[test]
fn write_only_repair_shift_returns_old_bits_and_wrstr_preserves_them() {
    // §13.3.2 L12796 explicitly says shift out the old content; §13.3.4
    // L12810 exempts repair registers from WRST_n clearing. No START update
    // is needed to test shift storage, and Capture is inert L14091/L14171.
    for code in [7, 8] {
        let mut c = Core::fresh();
        c.load(code);
        let a = bits(0x02a5_936c, 26);
        let b = bits(0x015a_6c92, 26);
        c.shift(&a);
        c.port(rising(false, true, None));
        assert_eq!(c.shift(&b), a);
        c.port(PortEvent::Reset);
        c.port(PortEvent::ReleaseReset);
        c.load(code);
        assert_eq!(c.shift(&[Logic::Zero; 26]), b);
        assert_eq!(c.shift(&[Logic::One; 26]), vec![Logic::Zero; 26]);
        assert!(c.s.row_repair().pending.is_none());
    }
}
#[test]
fn hard_update_cannot_use_a_preprogram_reset_or_skip_the_new_capacity_query() {
    // §13.5.6 L14159 "subsequent chip reset". Under SPEC's L15939
    // query-epoch rule a RESET_n -> unchanged 08h -> START Update cannot
    // yet program: RESET_n invalidated the required 19h Capture. Preserve
    // that missing prerequisite instead of bypassing it in the fixture.
    let mut c = Core::fresh();
    c.query_capacity(0);
    c.load(8);
    let reset_at = c.t + 1;
    reset_preserving_wir(&mut c);
    finish_reset_initialization(&mut c);
    assert!(c.s.row_repair().reset_required.is_none());
    c.shift(&bits(row_word(bank(), 0x120, false, false), 26));
    let mut missing = c.fork();
    missing.reject(
        missing.t + 1,
        Command::TestPort {
            event: update(false),
        },
        DecisionStatus::NeedsAction,
        "HS_REP_CAP before repair",
    );
    // Table 133 note 4 L16142: reselecting 08h establishes the restriction
    // before START Update. §13.5.6 L14159 requires a subsequent reset;
    // a later Update must not move an already established lock forward.
    let u = c.program(8, row_word(bank(), 0x120, false, false), 26);
    c.wait(u + H);
    let lock_at = c.s.row_repair().reset_required.as_ref().unwrap().at;
    assert!(lock_at > SimTime(reset_at) && lock_at <= SimTime(u));
    assert_eq!(c.s.row_repair().hard.len(), 1);
    let at = (c.t + 10 * NS).div_ceil(NS) * NS;
    c.reject(
        at,
        Command::Activate {
            bank: bank(),
            row: 0x120,
        },
        DecisionStatus::NeedsAction,
        "reset",
    );
}
#[test]
fn self_start_without_reloading_wir_reestablishes_postprogram_reset_requirement() {
    // L7244 + Table 133 note 4 L16142. SELF_REP does not have the 19h
    // prerequisite, so RESET_n -> unchanged WIR -> Update is a legal path.
    let mut c = Core::fresh();
    c.load(0x1c1a);
    reset_preserving_wir(&mut c);
    finish_reset_initialization(&mut c);
    assert!(c.s.row_repair().reset_required.is_none());
    assert!(c.s.inspect().test_port.reset_required.is_none());
    c.shift(&bits(self_word(3, 0, 0, false), 9));
    c.port(update(false));
    let u = c.t;
    assert_eq!(
        c.s.row_repair().reset_required.as_ref().unwrap().at,
        SimTime(u)
    );
    // Isolate row reset_required from the older undefined-interface duty:
    // RESET_n cleared the latter, while this Update reestablished the former.
    // RNOP/CNOP still only preserve idle (§6.3.2.1/§6.3.3.1).
    assert!(c.s.inspect().test_port.reset_required.is_none());
    for command in [Command::RowNop, Command::ColumnNop] {
        let at = (c.t + 2 * NS).div_ceil(NS) * NS;
        c.send(at, command);
        c.wait(at + NS);
        assert!(c.s.row_repair().reset_required.is_some());
        assert!(matches!(
            c.s.row_repair().self_repair.run,
            SelfRepairRun::Running { .. }
        ));
    }
    c.wait(u + HEAL);
    let at = (c.t + 10 * NS).div_ceil(NS) * NS;
    c.reject(
        at,
        Command::Activate {
            bank: bank(),
            row: 0x120,
        },
        DecisionStatus::NeedsAction,
        "external RESET_n",
    );
}
#[test]
fn hard_rejects_soft_resource_in_same_bank_including_locked_resources() {
    // L14067/L14073 shared bank resources with vendor-specific ownership;
    // SPEC does not invent which occupied spare can be permanently fused.
    for lock in [false, true] {
        let mut base = Core::fresh();
        let u = base.program(7, row_word(bank(), 0x120, false, false), 26);
        base.wait(u + S);
        if lock {
            let u = base.program(7, row_word(bank(), 0x120, false, true), 26);
            base.wait(u + S);
        }
        base.query_capacity(0);
        base.load(8);
        for target in [
            bank(),
            BankKey {
                pc: 0,
                sid: 0,
                bank: 1,
            },
        ] {
            let mut c = base.fork();
            c.shift(&bits(row_word(target, 0x140, false, false), 26));
            if target == bank() {
                c.reject(
                    c.t + 1,
                    Command::TestPort {
                        event: update(false),
                    },
                    DecisionStatus::Unsupported,
                    "soft repair",
                );
            } else {
                c.port(update(false));
                c.wait(c.t + H);
                assert_eq!(c.s.row_repair().hard[0].bank, target);
            }
        }
    }
}
#[test]
fn shared_override_preserves_zero_and_the_last_reserved_resource() {
    // §6.12 L7298 + Table 68 L7318–7378: absent resources stay absent;
    // override=0 leaves the last resource to host. Other outcomes lack a
    // vendor failure count and remain X. Changes happen at completion.
    for count in [0, 1, 2] {
        for over in [false, true] {
            let mut config = cfg();
            config
                .device_identity
                .as_mut()
                .unwrap()
                .shared_repair_resources = Some(true);
            config
                .row_repair
                .as_mut()
                .unwrap()
                .resources_per_bank
                .as_mut()
                .unwrap()
                .count = count;
            let mut c = Core::new(config);
            let u = c.program(0x1c1a, self_word(3, 0, 0, over), 9);
            c.wait(u + HEAL - 1);
            assert!(c.s.row_repair().capacity_unknown.is_empty());
            c.wait(u + HEAL);
            c.load(0x19);
            let out = c.capture(64, Logic::One);
            let expected = if count == 0 {
                [Logic::Zero; 2]
            } else if count == 1 && !over {
                [Logic::One, Logic::Zero]
            } else {
                [Logic::X; 2]
            };
            for pair in out.as_chunks::<2>().0 {
                assert_eq!(pair, &expected);
            }
        }
    }
}
#[test]
fn unshared_override_is_dont_care_and_shared_soft_conflict_is_sid_scoped() {
    // Table 131 note 2 L16066: SHARED_OVERRIDE is don't-care when not
    // shared. L7298: soft repairs left in the shared SID are not guaranteed.
    let mut c = Core::fresh();
    c.load(0x1c1a);
    let mut data = bits(self_word(3, 0, 0, false), 9);
    data[8] = Logic::X;
    c.shift(&data);
    c.port(update(false));
    let u = c.t;
    c.wait(u + HEAL);
    c.load(0x19);
    assert_eq!(c.capture(64, Logic::Zero), vec![Logic::One; 64]);
    for shared in [false, true] {
        let mut config = cfg();
        config.density_code = "0011".into();
        config.timings.insert(Timing::CcdReadSid, {
            // Table 93 note 17: tCCDS + 1 nCK.
            let mut p = config.timings[&Timing::CcdShort].clone();
            p.value += 1;
            p
        });
        config
            .device_identity
            .as_mut()
            .unwrap()
            .shared_repair_resources = Some(shared);
        let mut base = Core::new(config);
        let u = base.program(7, row_word(bank(), 0x120, false, false), 26);
        base.wait(u + S);
        for sid in [0, 1] {
            let mut c = base.fork();
            c.load(0x1c1a);
            c.shift(&bits(self_word(3, sid, 0, false), 9));
            if shared && sid == 0 {
                c.reject(
                    c.t + 1,
                    Command::TestPort {
                        event: update(false),
                    },
                    DecisionStatus::Unsupported,
                    "soft repairs",
                );
            } else {
                c.port(update(false));
                assert!(matches!(
                    c.s.row_repair().self_repair.run,
                    SelfRepairRun::Running { .. }
                ));
            }
        }
    }
}
fn local_port(stack: &mut Stack, t: &mut u64, ch: u8, event: PortEvent) {
    *t += 1;
    stack_step(
        stack,
        *t,
        None,
        BTreeMap::from([(ch, batch(*t, Command::TestPort { event }))]),
    )
    .unwrap();
}
fn local_load(stack: &mut Stack, t: &mut u64, ch: u8, code: u16) {
    for event in wir(code).into_iter().chain([rising(false, false, None)]) {
        local_port(stack, t, ch, event);
    }
}
#[test]
fn self_group_idle_check_reaches_channels_with_different_local_wirs_and_configs() {
    // L7226 + Table 108 note 4 L13180: the group named by the selected
    // channel's declaration must be idle even if another channel received
    // no WIR or has a different declaration. Post-check is device-wide.
    for other in [1u8, 8] {
        let mut config = cfg();
        if other == 8 {
            let groups = config
                .row_repair
                .as_mut()
                .unwrap()
                .self_repair
                .as_mut()
                .unwrap();
            groups.group_1c = vec![0, 2, 3, 4, 5, 6, 7, 8];
            groups.group_1d = vec![1, 9, 10, 11, 12, 13, 14, 15];
        }
        let mut stack = Stack::new(BTreeMap::from([(0, config), (other, cfg())])).unwrap();
        stack_step(
            &mut stack,
            10 * NS,
            None,
            BTreeMap::from([(
                other,
                batch(
                    10 * NS,
                    Command::Activate {
                        bank: bank(),
                        row: 0x120,
                    },
                ),
            )]),
        )
        .unwrap();
        stack.run_until(SimTime(11 * NS)).unwrap();
        let mut t = 20 * NS;
        for event in wir(0x1c1a).into_iter().take(14) {
            local_port(&mut stack, &mut t, 0, event);
        }
        let before = [
            stack.channel(0).unwrap().inspect(),
            stack.channel(other).unwrap().inspect(),
        ];
        let err = stack_step(
            &mut stack,
            t + 1,
            None,
            BTreeMap::from([(
                0,
                batch(
                    t + 1,
                    Command::TestPort {
                        event: update(true),
                    },
                ),
            )]),
        )
        .unwrap_err();
        assert!(err.contains("idle"), "{err}");
        assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
        assert_eq!(stack.channel(0).unwrap().inspect(), before[0]);
        assert_eq!(stack.channel(other).unwrap().inspect(), before[1]);
    }
    // Positive scope check: busy channel 8 is outside default group 1Ch.
    let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (8, cfg())])).unwrap();
    stack_step(
        &mut stack,
        10 * NS,
        None,
        BTreeMap::from([(
            8,
            batch(
                10 * NS,
                Command::Activate {
                    bank: bank(),
                    row: 0x120,
                },
            ),
        )]),
    )
    .unwrap();
    stack.run_until(SimTime(11 * NS)).unwrap();
    let mut t = 20 * NS;
    local_load(&mut stack, &mut t, 0, 0x1c1a);
}
#[test]
fn nonbroadcast_self_starts_cannot_run_both_groups_in_parallel() {
    // §6.12 L7188 forbids parallel 1Ch and 1Dh; same-group channels may
    // operate together. Use local inputs so shared WIR cannot mask this.
    for (other, code, allowed) in [(1, 0x1c1a, true), (8, 0x1d1a, false)] {
        let mut stack = Stack::new(BTreeMap::from([(0, cfg()), (other, cfg())])).unwrap();
        let mut t = 0;
        local_load(&mut stack, &mut t, 0, 0x1c1a);
        local_load(&mut stack, &mut t, other, code);
        for ch in [0, other] {
            for bit in bits(self_word(1, 0, 0, false), 9) {
                local_port(&mut stack, &mut t, ch, rising(false, false, Some(bit)));
            }
        }
        local_port(&mut stack, &mut t, 0, update(false));
        let before = [
            stack.channel(0).unwrap().row_repair().clone(),
            stack.channel(other).unwrap().row_repair().clone(),
        ];
        let inspect = [
            stack.channel(0).unwrap().inspect(),
            stack.channel(other).unwrap().inspect(),
        ];
        let result = stack_step(
            &mut stack,
            t + 1,
            None,
            BTreeMap::from([(
                other,
                batch(
                    t + 1,
                    Command::TestPort {
                        event: update(false),
                    },
                ),
            )]),
        );
        if allowed {
            result.unwrap();
            assert!(matches!(
                stack.channel(other).unwrap().row_repair().self_repair.run,
                SelfRepairRun::Running { .. }
            ));
        } else {
            let error = result.unwrap_err();
            assert!(error.contains("both channel groups"), "{error}");
            assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
            for (i, ch) in [0, other].into_iter().enumerate() {
                assert_eq!(stack.channel(ch).unwrap().row_repair(), &before[i]);
                assert_eq!(stack.channel(ch).unwrap().inspect(), inspect[i]);
            }
        }
    }
}
#[test]
fn row_repair_and_self_timing_hold_th_until_completion() {
    // §4.4 L963: ALL applicable IEEE1500 timing requirements before Th;
    // Table 134 notes 9/10 L16483 and Table 67 maxima L7250–7286.
    for (code, word, width, delay) in [
        (7, row_word(bank(), 0x120, false, false), 26, S),
        (8, row_word(bank(), 0x120, false, false), 26, H),
        (0x1c1a, self_word(1, 0, 0, false), 9, TEST),
    ] {
        let mut base = Core::fresh();
        reset_preserving_wir(&mut base);
        let u = base.program(code, word, width);
        for action in [
            InitAction::DrivePdeCnop,
            InitAction::StartClock,
            InitAction::ExitPowerDown { wdqs_static: true },
            InitAction::Complete,
        ] {
            let mut c = base.fork();
            c.reject(
                u + delay - 1,
                Command::Initialize { action },
                DecisionStatus::NeedsAction,
                "minimum time before Th",
            );
        }
        if code == 7 {
            for delta in [0, 1] {
                let mut c = base.fork();
                c.send(
                    u + S + delta,
                    Command::Initialize {
                        action: InitAction::DrivePdeCnop,
                    },
                );
            }
        }
    }
}

fn finish_reset_initialization(c: &mut Core) {
    let t = (c.t + 10 * NS).div_ceil(NS) * NS;
    c.send(
        t,
        Command::Initialize {
            action: InitAction::DrivePdeCnop,
        },
    );
    c.send(
        t + 2 * NS,
        Command::Initialize {
            action: InitAction::StartClock,
        },
    );
    c.send(
        t + 20 * NS,
        Command::Initialize {
            action: InitAction::ExitPowerDown { wdqs_static: true },
        },
    );
    let mrs = t + 220 * NS;
    for (address, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
        c.send(
            mrs + address as u64 * 4 * NS,
            Command::ModeRegisterSet {
                address: address as u8,
                value,
            },
        );
    }
    c.send(
        mrs + 34 * NS,
        Command::Initialize {
            action: InitAction::Complete,
        },
    );
    assert_eq!(c.s.initialization_state(), InitState::Ready);
}
fn continuing(mut config: Config) -> Config {
    config.violation_policy = hbm3_model::config::ViolationPolicy::RejectAndContinue;
    config
}
fn probe(s: &Simulator, at: u64, command: Command) -> hbm3_model::decision::CommandDecision {
    s.evaluate(
        SimTime(at),
        &CommandInput {
            id: "probe".into(),
            command,
        },
    )
    .unwrap()
    .decision
}
fn has_blocker(
    d: &hbm3_model::decision::CommandDecision,
    status: DecisionStatus,
    rule: &str,
) -> bool {
    d.blockers
        .iter()
        .any(|b| b.status == status && b.rule.rule.contains(rule))
}
fn interruption(
    s: &Simulator,
) -> (
    hbm3_model::response::RepairInterruption,
    hbm3_model::response::HostAction,
) {
    let d = s.diagnostics().last().unwrap();
    let hbm3_model::response::DeviceConsequence::RepairInterrupted(i) = &d.consequence else {
        panic!("{d:?}")
    };
    (i.clone(), d.host_action)
}
#[test]
fn wrst_cuts_hard_repair_executes_and_leaves_fuses_unknown_for_good() {
    // Table 106 L12684: WRST_n is asynchronous. Table 134 note 10 L16483:
    // tHREP runs from UpdateWR until the instruction is invalidated. The
    // fuse outcome of an early WRST_n is the model's unknown: neither stored
    // nor declared absent, and never completed later.
    use hbm3_model::response::{HostAction, InterruptedRepair};
    let mut finals = vec![];
    for strict in [true, false] {
        let mut c = Core::new(if strict { cfg() } else { continuing(cfg()) });
        let u = c.program(8, row_word(bank(), 0x120, false, false), 26);
        let at = u + H - 1;
        let before = c.s.snapshot_bytes(SNAP).unwrap();
        let inputs = c.inputs.clone();
        let reset = batch(
            at,
            Command::TestPort {
                event: PortEvent::Reset,
            },
        );
        c.s.enqueue_batch(reset.clone()).unwrap();
        assert_eq!(c.s.run_until(SimTime(at)).is_err(), strict);
        c.t = at;
        let (i, action) = interruption(&c.s);
        assert_eq!(
            (i.repair, i.persistent, i.cancelled_until),
            (InterruptedRepair::HardRow, true, SimTime(u + H))
        );
        assert_eq!(
            action,
            if strict {
                HostAction::Stop
            } else {
                HostAction::Continue
            }
        );
        // The reset executed under either policy.
        assert!(c.s.inspect().test_port.reset_asserted);
        assert_eq!(c.s.inspect().test_port.instruction, Instruction::Bypass);
        finals.push(c.s.row_repair().clone());
        if strict {
            continue;
        }
        // Restoring before the reset and replaying it equals continuous
        // execution; so does restoring after it.
        let mut r = Simulator::from_snapshot_bytes(&before, SNAP).unwrap();
        r.enqueue_batch(reset.clone()).unwrap();
        r.run_until(SimTime(at)).unwrap();
        assert_eq!(r.row_repair(), c.s.row_repair());
        assert_eq!(r.diagnostics(), c.s.diagnostics());
        let mut r =
            Simulator::from_snapshot_bytes(&c.s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap();
        // No revival past the old deadline.
        for s in [&mut c.s, &mut r] {
            s.run_until(SimTime(u + H + NS)).unwrap();
        }
        c.t = u + H + NS;
        assert_eq!(r.row_repair(), c.s.row_repair());
        let rows = c.s.row_repair();
        assert!(rows.hard.is_empty() && rows.pending.is_none());
        assert_eq!(rows.hard_unknown.len(), 1);
        assert!(rows.capacity_unknown.contains(&bank()));
        assert_eq!(rows.hs_rep_cap_bits(1)[0..2], [Logic::X; 2]);
        // A further repair in the bank is not certified.
        c.port(PortEvent::ReleaseReset);
        c.query_capacity(0);
        c.load(8);
        c.shift(&bits(row_word(bank(), 0x140, false, false), 26));
        assert!(has_blocker(
            &probe(
                &c.s,
                c.t + 1,
                Command::TestPort {
                    event: update(false)
                }
            ),
            DecisionStatus::Indeterminate,
            "repair state after WRST_n interruption"
        ));
        // RESET_n ends the reset requirement, not the fuse uncertainty.
        c.send(
            c.t + 1,
            Command::Initialize {
                action: InitAction::FunctionalReset { wrst_low: false },
            },
        );
        let rows = c.s.row_repair();
        assert!(rows.reset_required.is_none());
        assert_eq!(rows.hard_unknown.len(), 1);
        assert!(rows.capacity_unknown.contains(&bank()));
        // A power cycle keeps it too (section 13.5.6 L14159).
        let mut stack = Stack::new(BTreeMap::from([(0, continuing(cfg()))])).unwrap();
        for b in &inputs {
            stack
                .enqueue(StackBatch {
                    at: b.at,
                    stack: vec![],
                    channels: BTreeMap::from([(0, b.clone())]),
                })
                .unwrap();
        }
        stack_step(&mut stack, at, None, BTreeMap::from([(0, reset)])).unwrap();
        stack_step(
            &mut stack,
            u + H + NS,
            Some(StackEvent::PowerOff),
            BTreeMap::new(),
        )
        .unwrap();
        let rows = stack.channel(0).unwrap().row_repair();
        assert!(rows.hard.is_empty());
        assert_eq!(rows.hard_unknown.len(), 1);
        assert!(rows.capacity_unknown.contains(&bank()));
    }
    assert_eq!(finals[0], finals[1]);
}
#[test]
fn wrst_cuts_soft_repair_mapping_and_data_unknown_until_reset_n() {
    // Table 134 note 9 L16483 (tSREP); section 13.5.5: RESET_n reverts soft
    // repairs. The interrupted mapping is unknown, so is the group's data.
    use hbm3_model::response::{HostAction, InterruptedRepair};
    let mut c = Core::new(continuing(cfg()));
    c.store(0x121);
    let u = c.program(7, row_word(bank(), 0x120, false, false), 26);
    c.send(
        u + S - 1,
        Command::TestPort {
            event: PortEvent::Reset,
        },
    );
    let (i, action) = interruption(&c.s);
    assert_eq!(
        (i.repair, i.persistent, action),
        (InterruptedRepair::SoftRow, false, HostAction::Continue)
    );
    c.port(PortEvent::ReleaseReset);
    c.wait(u + S + NS);
    let rows = c.s.row_repair().clone();
    assert!(rows.soft.is_empty() && rows.pending.is_none());
    assert_eq!(rows.soft_unknown.len(), 1);
    assert!(rows.soft_unknown[0].contains(bank(), 0x121));
    c.read(0x121, false);
    // Unknown mapping cannot be locked, undone or extended.
    c.load(7);
    c.shift(&bits(row_word(bank(), 0x120, false, true), 26));
    assert!(has_blocker(
        &probe(
            &c.s,
            c.t + 1,
            Command::TestPort {
                event: update(false)
            }
        ),
        DecisionStatus::Indeterminate,
        "repair state after WRST_n interruption"
    ));
    // RESET_n reverts whatever was mapped and clears the unknown.
    c.port(rising(false, false, None));
    c.send(
        c.t + 1,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: false },
        },
    );
    assert!(c.s.row_repair().soft_unknown.is_empty());
    let u = c.program(7, row_word(bank(), 0x120, false, false), 26);
    c.wait(u + S);
    assert_eq!(c.s.row_repair().soft.len(), 1);
}
#[test]
fn wrst_cuts_self_repair_progress_and_result_unknown_never_complete() {
    // Section 6.12 L7228: SELF_REP stays in the WIR while it runs; Table 67
    // maximum time. Interrupted: SR_PROGRESS and the SID's result unknown,
    // shared resources unknown at once, and no later completion.
    use hbm3_model::response::InterruptedRepair;
    let mut config = continuing(cfg());
    config
        .device_identity
        .as_mut()
        .unwrap()
        .shared_repair_resources = Some(true);
    let mut c = Core::new(config);
    let u = c.program(0x1c1a, self_word(3, 0, 0, false), 9);
    assert!(c.s.row_repair().capacity_unknown.is_empty());
    c.send(
        u + HEAL / 2,
        Command::TestPort {
            event: PortEvent::Reset,
        },
    );
    let (i, _) = interruption(&c.s);
    assert_eq!(
        (i.repair, i.cancelled_until),
        (InterruptedRepair::SelfRepair, SimTime(u + HEAL))
    );
    c.wait(u + HEAL + NS);
    let rows = c.s.row_repair();
    assert!(matches!(
        rows.self_repair.run,
        SelfRepairRun::Interrupted { .. }
    ));
    assert_eq!(rows.progress_bits(), [Logic::X; 2]);
    assert_eq!(rows.self_repair.results[0], None);
    assert!(rows.self_repair.capacity_unknown_on_completion.is_empty());
    assert!(rows.capacity_unknown.contains(&bank()));
    assert!(rows.reset_required.is_some());
    // RESET_n restarts the progress fields; resource uncertainty stays.
    c.send(
        c.t + 1,
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: true },
        },
    );
    let rows = c.s.row_repair();
    assert_eq!(rows.self_repair.run, SelfRepairRun::NotRunning);
    assert!(rows.capacity_unknown.contains(&bank()));
    // Repair-only without a prior self-test starts with a known 00b result
    // (section 6.12 L7240); interrupting it leaves the result unknown too.
    let mut c = Core::new(continuing(cfg()));
    let u = c.program(0x1c1a, self_word(2, 0, 0, false), 9);
    assert_eq!(c.s.row_repair().self_repair.results[0], Some(0));
    c.send(
        u + REPAIR / 2,
        Command::TestPort {
            event: PortEvent::Reset,
        },
    );
    assert_eq!(c.s.row_repair().self_repair.results[0], None);
}
#[test]
fn physical_wrst_low_during_tsrep_resets_without_wrck_and_is_not_rolled_back() {
    // Table 106 L12684: WRST_n LOW resets the wrapper asynchronously, with
    // no WRCK edge. StrictStop stops after the reset, which stays committed.
    let mut w = Wire::new();
    w.load(0x19);
    w.cycle(false, None, true, false);
    w.cycle(false, Some(Logic::Zero), false, false);
    w.cycle(false, Some(Logic::Zero), false, false);
    w.load(7);
    for b in bits(row_word(bank(), 0x125, false, false), 26) {
        w.cycle(false, Some(b), false, false);
    }
    let u = w.cycle(false, None, false, true);
    let cut = u + S / 2;
    let mut s = WspPinSession::new(cfg().validate().unwrap()).unwrap();
    run_pins(&mut s, &w.e, 0, u);
    s.advance(
        SimTime(cut),
        &[PinDrive {
            pin: "WRST_n".into(),
            driver: Driver::Controller,
            value: Logic::Zero,
        }],
    )
    .unwrap();
    // The sampled reset reaches the core at its pin time; the stop surfaces
    // on the session's next step.
    let t = s.next_completion().unwrap();
    assert!(s.advance(t, &[]).is_err());
    assert!(s.stopped());
    let core = s.inspect_core();
    assert!(core.test_port.reset_asserted);
    assert_eq!(core.test_port.instruction, Instruction::Bypass);
    let d = core.diagnostics.last().unwrap();
    assert!(
        matches!(&d.consequence, hbm3_model::response::DeviceConsequence::RepairInterrupted(i)
            if i.repair == hbm3_model::response::InterruptedRepair::SoftRow && d.at == SimTime(cut)),
        "{d:?}"
    );
}
#[test]
fn shared_wrst_cutting_hard_repair_is_not_withdrawn_by_the_stack() {
    // Table 106 L12684: the shared WRST_n resets every wrapper; a stop
    // under StrictStop cannot withdraw the step and restore the old WIR.
    let mut c = Core::fresh();
    let u = c.program(8, row_word(bank(), 0x120, false, false), 26);
    let mut stack = replay(&c);
    let at = u + H - 1;
    assert!(
        stack_step(
            &mut stack,
            at,
            Some(StackEvent::Port(PortEvent::Reset)),
            BTreeMap::new()
        )
        .is_err()
    );
    let channel = stack.channel(0).unwrap();
    assert!(channel.inspect().test_port.reset_asserted);
    assert!(channel.row_repair().pending.is_none());
    assert_eq!(channel.row_repair().hard_unknown.len(), 1);
}
#[test]
fn table66_self_rep_covers_each_stack_height_with_two_instructions_per_sid() {
    // Table 66 (REF:7192–7219), by hand: 4H SID {0} in 2 instructions, 8H
    // {0,1} in 4, 12H {0,1,2} in 6, 16H {0,1,2,3} in 8 — one SELF_REP per
    // SID and channel group (1Ch, 1Dh). Heights by Table 4 density code.
    // The fixture's vendor groups are 1Ch = channels 0–7, 1Dh = 8–15.
    let groups = cfg().row_repair.unwrap().self_repair.unwrap();
    let mut all: Vec<u8> = groups
        .group_1c
        .iter()
        .chain(&groups.group_1d)
        .copied()
        .collect();
    all.sort();
    assert_eq!(all, (0..16).collect::<Vec<u8>>());
    for (code, sids, instructions) in [
        ("0000", vec![0u8], 2),
        ("0001", vec![0, 1], 4),
        ("0010", vec![0, 1, 2], 6),
        ("0011", vec![0, 1, 2, 3], 8),
    ] {
        assert_eq!(sids.len() * 2, instructions);
        for sid in 0..4u8 {
            let mut config = cfg();
            config.density_code = code.into();
            if code != "0000" {
                config.timings.insert(Timing::CcdReadSid, {
                    // Table 93 note 17: tCCDS + 1 nCK.
                    let mut p = config.timings[&Timing::CcdShort].clone();
                    p.value += 1;
                    p
                });
            }
            let present = sids.contains(&sid);
            // Channel 0 is in 1Ch: 1Dh does not select it.
            let mut other = Core::new(config.clone());
            other.program(0x1d1a, self_word(1, u32::from(sid), 0, false), 9);
            assert_eq!(
                other.s.row_repair().self_repair.run,
                SelfRepairRun::NotRunning
            );
            let mut c = Core::new(config);
            c.load(0x1c1a);
            c.shift(&bits(self_word(1, u32::from(sid), 0, false), 9));
            if present {
                c.port(update(false));
                assert!(
                    matches!(c.s.row_repair().self_repair.run, SelfRepairRun::Running { sid: s, .. } if s == sid),
                    "{code} SID{sid}"
                );
            } else {
                c.reject(
                    c.t + 1,
                    Command::TestPort {
                        event: update(false),
                    },
                    DecisionStatus::NeedsAction,
                    "self repair SID",
                );
            }
        }
    }
}

fn shared_core(count: u8) -> Core {
    let mut config = cfg();
    config
        .device_identity
        .as_mut()
        .unwrap()
        .shared_repair_resources = Some(true);
    config
        .row_repair
        .as_mut()
        .unwrap()
        .resources_per_bank
        .as_mut()
        .unwrap()
        .count = count;
    Core::new(config)
}
/// Every bank of SID0: bank 0 of PC0 has `fails`/`repaired`, the rest none.
fn sid0_outcome(run_at: u64, fails: u8, repaired: u8) -> hbm3_model::row_repair::SelfRepairOutcome {
    use hbm3_model::row_repair::{BankRepairOutcome, SelfRepairOutcome};
    SelfRepairOutcome {
        run_at: SimTime(run_at),
        banks: (0..2)
            .flat_map(|pc| (0..16).map(move |bank| (pc, bank)))
            .map(|(pc, bank)| {
                let first = pc == 0 && bank == 0;
                BankRepairOutcome {
                    pc,
                    bank,
                    fails: if first { fails } else { 0 },
                    repaired: if first { repaired } else { 0 },
                }
            })
            .collect(),
        rescan_required: false,
        source: "synthetic vendor self-repair result; Table 68 example".into(),
    }
}
fn sid0_result(c: &mut Core) -> [Logic; 2] {
    c.load(0x1c1b);
    let out = c.capture(8, Logic::Zero);
    [out[0], out[1]]
}
fn code(v: u8) -> [Logic; 2] {
    [bit(v & 1 != 0), bit(v & 2 != 0)]
}
#[test]
fn table68_six_rows_from_declared_vendor_outcomes() {
    // Table 68 (REF:7300-7378): resources before, fails, SHARED_OVERRIDE,
    // repairs this run (vendor count, note 1), resources after, Table 132
    // result (REF:16103: 00 none, 01 fails remain, 10 unrepairable).
    let bank0 = hbm3_model::row_repair::bank_index(bank());
    for (r, f, over, k, after, result) in [
        (1, 2, false, 0, 1, 0b10),
        (1, 2, true, 1, 0, 0b10),
        (2, 2, false, 0, 2, 0b10),
        (2, 2, true, 1, 1, 0b01),
        (2, 2, true, 2, 0, 0b00),
        (3, 2, false, 1, 2, 0b01),
        (3, 2, false, 2, 1, 0b00),
        (3, 2, true, 1, 2, 0b01),
        (3, 2, true, 2, 1, 0b00),
        // Beyond the table: one repair of three fails leaves two for one
        // resource, which REF:7242 calls unrepairable.
        (2, 3, true, 1, 1, 0b10),
    ] {
        let mut c = shared_core(r);
        let u = c.program(0x1c1a, self_word(3, 0, 0, over), 9);
        c.s.declare_self_repair_outcome(sid0_outcome(u, f, k))
            .unwrap();
        c.wait(u + HEAL - 1);
        assert_eq!(
            c.s.row_repair().capacity[&bank0],
            r,
            "updated only at completion"
        );
        c.wait(u + HEAL);
        let rows = c.s.row_repair();
        assert_eq!(rows.capacity[&bank0], after, "{r}/{f}/{over}/{k}");
        assert!(rows.capacity_unknown.is_empty(), "{r}/{f}/{over}/{k}");
        assert_eq!(sid0_result(&mut c), code(result), "{r}/{f}/{over}/{k}");
    }
}
#[test]
fn self_repair_outcomes_outside_table68_or_unbound_are_refused() {
    for (r, f, over, k) in [
        (2, 2, false, 1), // override 0 with resources = fails: no repair
        (1, 2, true, 2),  // more repairs than resources
        (3, 2, false, 0), // the DRAM does repair here
        (3, 2, true, 3),  // more repairs than fails
    ] {
        let mut c = shared_core(r);
        let u = c.program(0x1c1a, self_word(3, 0, 0, over), 9);
        let before = c.s.row_repair().clone();
        assert!(
            c.s.declare_self_repair_outcome(sid0_outcome(u, f, k))
                .is_err()
        );
        assert_eq!(c.s.row_repair(), &before);
    }
    let mut c = shared_core(2);
    let u = c.program(0x1c1a, self_word(3, 0, 0, true), 9);
    // Wrong run, then a correct one only once, and never after completion.
    assert!(
        c.s.declare_self_repair_outcome(sid0_outcome(u + 1, 2, 1))
            .is_err()
    );
    c.s.declare_self_repair_outcome(sid0_outcome(u, 2, 1))
        .unwrap();
    assert!(
        c.s.declare_self_repair_outcome(sid0_outcome(u, 2, 1))
            .is_err()
    );
    let mut late = shared_core(2);
    let u = late.program(0x1c1a, self_word(3, 0, 0, true), 9);
    late.wait(u + HEAL);
    assert!(
        late.s
            .declare_self_repair_outcome(sid0_outcome(u, 2, 1))
            .is_err()
    );
    // Unshared resources: Table 68 does not apply; not modeled.
    let mut unshared = Core::fresh();
    let u = unshared.program(0x1c1a, self_word(3, 0, 0, false), 9);
    assert!(
        unshared
            .s
            .declare_self_repair_outcome(sid0_outcome(u, 1, 1))
            .is_err()
    );
}
#[test]
fn auto_repair_consumes_the_latched_fails_and_partial_evidence_stays_unknown() {
    // REF:7236: after fails remain, auto-repair only (10b) repairs further
    // fails of the previous self-test until 00b.
    let bank0 = hbm3_model::row_repair::bank_index(bank());
    let mut c = shared_core(3);
    let u = c.program(0x1c1a, self_word(3, 0, 0, true), 9);
    c.s.declare_self_repair_outcome(sid0_outcome(u, 2, 1))
        .unwrap();
    c.wait(u + HEAL);
    assert_eq!(sid0_result(&mut c), code(0b01));
    c.load(0x1c1a);
    c.shift(&bits(self_word(2, 0, 0, true), 9));
    c.port(update(false));
    let u = c.t;
    // The latched count is binding: one fail left, not two.
    assert!(
        c.s.declare_self_repair_outcome(sid0_outcome(u, 2, 1))
            .is_err()
    );
    c.s.declare_self_repair_outcome(sid0_outcome(u, 1, 1))
        .unwrap();
    // The pending evidence is part of the state: a restored snapshot
    // completes the run the same way.
    let mut restored = Core {
        s: Simulator::from_snapshot_bytes(&c.s.snapshot_bytes(SNAP).unwrap(), SNAP).unwrap(),
        t: c.t,
        inputs: vec![],
    };
    for c in [&mut c, &mut restored] {
        c.wait(u + REPAIR);
        assert_eq!(c.s.row_repair().capacity[&bank0], 1);
        assert_eq!(sid0_result(c), code(0b00));
    }
    // Evidence for only one bank: resources known there, result unknown.
    let mut c = shared_core(3);
    let u = c.program(0x1c1a, self_word(3, 0, 0, true), 9);
    let mut partial = sid0_outcome(u, 2, 2);
    partial.banks.truncate(1);
    c.s.declare_self_repair_outcome(partial).unwrap();
    c.wait(u + HEAL);
    assert_eq!(c.s.row_repair().capacity[&bank0], 1);
    assert_eq!(sid0_result(&mut c), [Logic::X; 2]);
    // No evidence at all: as before, the result and resources are unknown.
    let mut c = shared_core(3);
    let u = c.program(0x1c1a, self_word(3, 0, 0, true), 9);
    c.wait(u + HEAL);
    assert_eq!(sid0_result(&mut c), [Logic::X; 2]);
    assert!(c.s.row_repair().capacity_unknown.contains(&bank()));
}
#[test]
fn declared_row_fuse_outcome_resolves_only_that_cut_store() {
    // Table 134 note 10 leaves a cut tHREP undefined. Vendor evidence
    // bound to the group and the cutting reset's time says whether the
    // fuse was blown; the bank's reported resources stay unknown.
    use hbm3_model::device::{FuseOutcome, FuseTarget};
    for blown in [false, true] {
        let mut c = Core::new(continuing(cfg()));
        let u = c.program(8, row_word(bank(), 0x120, false, false), 26);
        let at = u + H - 1;
        c.send(
            at,
            Command::TestPort {
                event: PortEvent::Reset,
            },
        );
        let group = c.s.row_repair().hard_unknown[0];
        let evidence = |interrupted_at: u64| FuseOutcome {
            fuse: FuseTarget::Row {
                group,
                interrupted_at: SimTime(interrupted_at),
                blown,
            },
            source: "synthetic vendor fuse readout".into(),
        };
        assert!(c.s.declare_fuse_outcome(evidence(at + 1)).is_err());
        c.s.declare_fuse_outcome(evidence(at)).unwrap();
        let rows = c.s.row_repair();
        assert!(rows.hard_unknown.is_empty());
        assert_eq!(rows.hard.contains(&group), blown);
        assert!(rows.capacity_unknown.contains(&bank()));
        assert!(
            c.s.declare_fuse_outcome(evidence(at)).is_err(),
            "consumed once"
        );
    }
}
fn shared_count_cfg(count: u8) -> Config {
    let mut config = cfg();
    config
        .device_identity
        .as_mut()
        .unwrap()
        .shared_repair_resources = Some(true);
    config
        .row_repair
        .as_mut()
        .unwrap()
        .resources_per_bank
        .as_mut()
        .unwrap()
        .count = count;
    config
}
#[test]
fn stack_and_pin_stack_forward_self_repair_and_fuse_evidence_per_channel() {
    // SELF_REP runs on a group of channels (section 6.12, REF:7188): each
    // channel's vendor outcome reaches its own core through the stack.
    let mut stack = Stack::new(BTreeMap::from([
        (0, shared_count_cfg(2)),
        (1, shared_count_cfg(2)),
    ]))
    .unwrap();
    let mut t = 10 * NS;
    let broadcast = |stack: &mut Stack, t: &mut u64, e: PortEvent| {
        *t += 1;
        stack_step(stack, *t, Some(StackEvent::Port(e)), BTreeMap::new()).unwrap();
    };
    for e in wir(0x1c1a).into_iter().chain([rising(false, false, None)]) {
        broadcast(&mut stack, &mut t, e);
    }
    for b in bits(self_word(3, 0, 0, true), 9) {
        broadcast(&mut stack, &mut t, rising(false, false, Some(b)));
    }
    broadcast(&mut stack, &mut t, update(false));
    let u = t;
    assert!(
        stack
            .declare_self_repair_outcome(2, sid0_outcome(u, 2, 1))
            .is_err()
    );
    stack
        .declare_self_repair_outcome(0, sid0_outcome(u, 2, 1))
        .unwrap();
    stack
        .declare_self_repair_outcome(1, sid0_outcome(u, 2, 2))
        .unwrap();
    stack.run_until(SimTime(u + HEAL)).unwrap();
    let bank0 = hbm3_model::row_repair::bank_index(bank());
    for (channel, after, result) in [(0, 1, 1), (1, 0, 0)] {
        let rows = stack.channel(channel).unwrap().row_repair();
        assert_eq!(rows.capacity[&bank0], after, "channel {channel}");
        assert_eq!(
            rows.self_repair.results[0],
            Some(result),
            "channel {channel}"
        );
    }
    let fuse = hbm3_model::device::FuseOutcome {
        fuse: hbm3_model::device::FuseTarget::Row {
            group: hbm3_model::row_repair::RowGroup {
                bank: bank(),
                row: 0x120,
                ignored: 5,
            },
            interrupted_at: SimTime(u),
            blown: true,
        },
        source: "synthetic vendor fuse readout".into(),
    };
    assert!(
        stack
            .declare_fuse_outcome(0, fuse.clone())
            .unwrap_err()
            .contains("no hard repair")
    );
    // PinStack: evidence rides a step for its channel; for a channel with
    // no running SELF_REP it is that channel's input error.
    let mut pins = PinStack::new(BTreeMap::from([(
        0,
        ActPinSession::with_data_strobes(
            cfg().validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic repair evidence routing".into(),
        )
        .unwrap(),
    )]))
    .unwrap();
    let step = |evidence| PinStackStep {
        at: SimTime(NS),
        repair_evidence: BTreeMap::from([(0, vec![evidence])]),
        ..Default::default()
    };
    let error = pins
        .clone()
        .advance(step(hbm3_model::pin_stack::RepairEvidence::SelfRepair(
            sid0_outcome(0, 1, 1),
        )))
        .unwrap_err();
    assert!(
        error.contains("channel 0") && error.contains("no SELF_REP"),
        "{error}"
    );
    let error = pins
        .advance(step(hbm3_model::pin_stack::RepairEvidence::Fuse(fuse)))
        .unwrap_err();
    assert!(error.contains("no hard repair"), "{error}");
}
