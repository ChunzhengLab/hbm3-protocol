//! JESD238B.01 sections 13.5.5/13.5.6/13.5.20/13.5.21 and 6.12: memory
//! array (row) repair. Repair resources (redundant rows) are per PC and bank
//! and vendor specific; their count is only known from a declared profile.
//! A soft repair maps a row group (PPR_RA ignored bits, Table 120) onto a
//! spare row without copying data; a hard repair is permanent once tHREP has
//! elapsed; self repair runs vendor patterns whose outcome is never invented.
use crate::{Result, contracts::FactRef, device::BankKey, pins::Logic, types::SimTime};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Tables 114/115: the 26-bit SOFT_REPAIR/HARD_REPAIR WDR, LSB first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct RepairVector {
    pub lock: bool,
    pub undo: bool,
    pub target: BankKey,
    /// SOFT_ROW/HARD_ROW [16:1]: RFU (RA15) and RA[14:0].
    pub row: u32,
    pub start: bool,
}
impl RepairVector {
    /// None if a field that decides the operation is unknown. With START=0
    /// nothing is initiated, so the address fields may stay unknown.
    pub fn from_bits(bits: &[Logic]) -> Result<Option<Self>> {
        if bits.len() != 26 {
            return Err("SOFT_REPAIR/HARD_REPAIR WDR is 26 bits; Tables 114/115".into());
        }
        let field = |lo: usize, width: usize| -> Option<u32> {
            (0..width).try_fold(0u32, |acc, i| {
                bits[lo + i].known().map(|b| acc | (u32::from(b) << i))
            })
        };
        let Some(start) = field(0, 1) else {
            return Ok(None);
        };
        if start == 0 {
            return Ok(Some(Self {
                lock: false,
                undo: false,
                target: BankKey {
                    pc: 0,
                    sid: 0,
                    bank: 0,
                },
                row: 0,
                start: false,
            }));
        }
        let (Some(row), Some(bank), Some(sid), Some(pc), Some(undo), Some(lock)) = (
            field(1, 16),
            field(17, 4),
            field(21, 2),
            field(23, 1),
            field(24, 1),
            field(25, 1),
        ) else {
            return Ok(None);
        };
        Ok(Some(Self {
            lock: lock == 1,
            undo: undo == 1,
            target: BankKey {
                pc: pc as u8,
                sid: sid as u8,
                bank: bank as u8,
            },
            row,
            start: true,
        }))
    }
}
/// A repaired row group: rows whose non-ignored bits equal `row`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct RowGroup {
    pub bank: BankKey,
    pub row: u32,
    /// DEVICE_ID PPR_RA (Table 120): 1 = row bit ignored for matching.
    pub ignored: u16,
}
impl RowGroup {
    pub fn contains(&self, bank: BankKey, row: u32) -> bool {
        self.bank == bank && (self.row ^ row) & !u32::from(self.ignored) == 0
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SoftRepair {
    pub group: RowGroup,
    /// Section 13.5.5: only a chip reset or power cycle unlocks.
    pub locked: bool,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RowRepairKind {
    Soft,
    Hard,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PendingRowRepair {
    pub kind: RowRepairKind,
    /// The hard group to store once `until` has elapsed; None for soft.
    pub hard: Option<RowGroup>,
    /// The soft group this UpdateWR allocated, undid or locked; its
    /// mapping is unknown if WRST_n interrupts tSREP.
    pub soft: Option<RowGroup>,
    pub at: SimTime,
    /// Table 134 notes 9/10: the instruction may not be invalidated before.
    pub until: SimTime,
    pub origin: FactRef,
}
/// SR_PROGRESS (Table 131) as far as the device's evidence goes.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum SelfRepairRun {
    NotRunning,
    /// The vendor decides when each phase ends; only the maximum time
    /// (Table 67) is known, after which the run is complete.
    Running {
        rep_type: u8,
        sid: u8,
        at: SimTime,
        until: SimTime,
        origin: FactRef,
    },
    Complete,
    /// Cancelled during self-test (Table 131 note 1); another self repair
    /// must wait tSELF_CANCEL.
    Cancelled {
        until: SimTime,
    },
    /// WRST_n went LOW while it ran (section 6.12 keeps SELF_REP in the
    /// WIR); how far the vendor's phases got is unknown, so SR_PROGRESS is
    /// XX and the run never completes.
    Interrupted {
        at: SimTime,
        origin: FactRef,
    },
}
/// Vendor evidence for one SELF_REP run (section 6.12, Table 68), bound to
/// the run by its start: per bank of the run's SID, the failing rows the
/// self-test holds before this run's repairs and the repairs this run made.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SelfRepairOutcome {
    /// Protocol time of the SELF_REP UpdateWR that started the run.
    pub run_at: SimTime,
    pub banks: Vec<BankRepairOutcome>,
    /// The vendor reports that the self-test must run again (Table 132 11b).
    #[serde(default)]
    pub rescan_required: bool,
    pub source: String,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BankRepairOutcome {
    pub pc: u8,
    pub bank: u8,
    pub fails: u8,
    pub repaired: u8,
}
/// Table 132 per SID: Some(0) = not run since INIT or no fails; None = only
/// the vendor's self-test knows.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SelfRepairState {
    pub run: SelfRepairRun,
    pub results: [Option<u8>; 4],
    /// SIDs whose self-test has latched fail addresses since INIT.
    pub tested: [bool; 4],
    /// Banks whose reported resources become unknown when the running
    /// shared self repair completes (section 13.5.20: updated on completion).
    #[serde(default)]
    pub capacity_unknown_on_completion: Vec<BankKey>,
    /// The running run's SHARED_OVERRIDE and the DEVICE_ID resource sharing.
    #[serde(default)]
    pub run_override: bool,
    #[serde(default)]
    pub run_shared: Option<bool>,
    /// Vendor evidence for the running run, applied at its completion.
    #[serde(default)]
    pub declared: Option<SelfRepairOutcome>,
    /// Fails a self-test latched that later runs have not repaired, keyed by
    /// `bank_index`, where vendor evidence gave them.
    #[serde(default)]
    pub remaining: BTreeMap<u16, u8>,
}
impl Default for SelfRepairState {
    fn default() -> Self {
        Self {
            run: SelfRepairRun::NotRunning,
            results: [Some(0); 4],
            tested: [false; 4],
            capacity_unknown_on_completion: vec![],
            run_override: false,
            run_shared: None,
            declared: None,
            remaining: BTreeMap::new(),
        }
    }
}
/// Table 130's bank order: 32*SID + 16*PC + bank.
pub fn bank_index(bank: BankKey) -> u16 {
    32 * u16::from(bank.sid) + 16 * u16::from(bank.pc) + u16::from(bank.bank)
}
/// Per-channel row repair state.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RowRepairState {
    /// Resources a bank reports in HS_REP_CAP, keyed by `bank_index`;
    /// absent = unknown (vendor). Hard (and shared self) repairs decrement
    /// it; soft use does not.
    pub capacity: BTreeMap<u16, u8>,
    pub soft: Vec<SoftRepair>,
    /// Stored hard repairs; they survive power-off (section 13.5.6).
    pub hard: Vec<RowGroup>,
    pub pending: Option<PendingRowRepair>,
    /// Table 133 note 4: a hard or self repair was used on this channel;
    /// no channel may operate normally before an external RESET_n.
    pub reset_required: Option<crate::ieee1500::DestructiveAccess>,
    pub self_repair: SelfRepairState,
    /// Banks whose capacity a shared self repair changed by an unknown amount.
    pub capacity_unknown: BTreeSet<BankKey>,
    /// Section 13.5.20: the host shall use HS_REP_CAP before any hard or
    /// soft repair; set by a CaptureWR on this channel since the last chip
    /// reset or power-up.
    #[serde(default)]
    pub capacity_queried: bool,
    /// When SOFT_REPAIR (selected), HARD_REPAIR or SELF_REP (selected) was
    /// loaded; banks must stay idle from then on while it stays loaded.
    #[serde(default)]
    pub loaded_at: Option<SimTime>,
    /// Soft groups whose mapping is unknown after WRST_n interrupted tSREP;
    /// reverted (and cleared) by RESET_n or a power cycle.
    pub soft_unknown: Vec<RowGroup>,
    /// Groups whose fuses are unknown after WRST_n interrupted tHREP; they
    /// persist like `hard` (section 13.5.6).
    pub hard_unknown: Vec<RowGroup>,
    /// Each cut hard store with the time of the reset that cut it, until
    /// vendor evidence names whether its fuse was blown.
    #[serde(default)]
    pub hard_interrupted: Vec<(RowGroup, SimTime)>,
}
impl RowRepairState {
    /// Whether an interrupted repair left `bank`'s repair state unknown.
    pub fn repair_unknown(&self, bank: BankKey) -> bool {
        self.soft_unknown
            .iter()
            .chain(&self.hard_unknown)
            .any(|g| g.bank == bank)
    }
    /// WRST_n LOW at `at` invalidates the instruction (Table 134 notes 9/10,
    /// section 6.12) before the repair or self repair it started finished.
    /// The port reset happens; the repair's outcome is unknown and is never
    /// completed later. Returns the interrupted repairs and the groups whose
    /// data becomes unknown. Model policy: the standard does not define the
    /// device after such a violation, so nothing is guessed either way.
    pub(crate) fn interrupt(&mut self, at: SimTime) -> Interrupted {
        let mut out = Interrupted::default();
        if let Some(pending) = self.pending.take_if(|p| at < p.until) {
            match (pending.hard, pending.soft) {
                (Some(group), _) => {
                    // Neither stored nor known to be absent: the bank's
                    // reported resources are unknown too.
                    self.capacity_unknown.insert(group.bank);
                    self.hard_unknown.push(group);
                    self.hard_interrupted.push((group, at));
                    out.groups.push(group);
                }
                (None, Some(group)) => {
                    self.soft.retain(|s| s.group != group);
                    self.soft_unknown.push(group);
                    out.groups.push(group);
                }
                (None, None) => {}
            }
            out.repairs.push(pending);
        }
        if let SelfRepairRun::Running {
            sid,
            until,
            ref origin,
            ..
        } = self.self_repair.run
            && at < until
        {
            out.self_repair = Some((origin.clone(), until));
            self.self_repair.results[usize::from(sid)] = None;
            self.self_repair.declared = None;
            self.self_repair
                .remaining
                .retain(|&i, _| i / 32 != u16::from(sid));
            self.capacity_unknown.extend(std::mem::take(
                &mut self.self_repair.capacity_unknown_on_completion,
            ));
            self.self_repair.run = SelfRepairRun::Interrupted {
                at,
                origin: origin.clone(),
            };
        }
        out
    }
    /// Resources a soft repair may still allocate in `bank` (the report
    /// minus soft use, which the report does not track; section 13.5.5).
    pub fn soft_available(&self, bank: BankKey) -> Option<u8> {
        if self.capacity_unknown.contains(&bank) {
            return None;
        }
        let used = self.soft.iter().filter(|s| s.group.bank == bank).count();
        self.capacity
            .get(&bank_index(bank))
            .map(|c| c.saturating_sub(u8::try_from(used).unwrap_or(u8::MAX)))
    }
    /// Store a hard repair whose tHREP has elapsed by `at`.
    pub(crate) fn settle(&mut self, at: SimTime) {
        if let Some(pending) = self.pending.take_if(|p| p.until <= at)
            && let Some(group) = pending.hard
        {
            if let Some(c) = self.capacity.get_mut(&bank_index(group.bank)) {
                *c = c.saturating_sub(1);
            }
            self.hard.push(group);
        }
        if let SelfRepairRun::Running {
            until,
            sid,
            rep_type,
            ..
        } = self.self_repair.run
            && until <= at
        {
            if let Some(outcome) = self.self_repair.declared.take() {
                self.apply_self_repair(sid, rep_type, &outcome);
            }
            self.self_repair.run = SelfRepairRun::Complete;
            self.capacity_unknown.extend(std::mem::take(
                &mut self.self_repair.capacity_unknown_on_completion,
            ));
        }
    }
    /// Vendor evidence for a cut hard repair (outside the standard): whether
    /// its fuse was blown. The bank's reported resources stay unknown (other
    /// uncertain consumption cannot be excluded), and the group's data too.
    pub(crate) fn declare_fuse(
        &mut self,
        group: RowGroup,
        interrupted_at: SimTime,
        blown: bool,
    ) -> crate::Result<()> {
        let Some(i) = self
            .hard_interrupted
            .iter()
            .position(|(g, at)| *g == group && *at == interrupted_at)
        else {
            return Err("no hard repair of that group was cut at that time".into());
        };
        self.hard_interrupted.remove(i);
        if let Some(j) = self.hard_unknown.iter().position(|g| *g == group) {
            self.hard_unknown.remove(j);
        }
        if blown {
            if let Some(c) = self.capacity.get_mut(&bank_index(group.bank)) {
                *c = c.saturating_sub(1);
            }
            self.hard.push(group);
        }
        Ok(())
    }
    /// A bank's resources as reported, when known.
    fn known_capacity(&self, key: BankKey) -> Option<u8> {
        (!self.capacity_unknown.contains(&key))
            .then(|| self.capacity.get(&bank_index(key)).copied())
            .flatten()
    }
    /// Section 6.12 / Table 68: accept vendor evidence for the running
    /// SELF_REP before it completes. Only the shared-resource case is
    /// modeled; each bank's repairs must be what Table 68 allows: without
    /// SHARED_OVERRIDE the DRAM repairs only while it can keep one resource
    /// for the host (resources > fails), with it up to the resources; when
    /// it may repair, it repairs at least one (the count per run is the
    /// vendor's, Table 68 note 1).
    pub(crate) fn declare_self_repair(
        &mut self,
        outcome: SelfRepairOutcome,
        now: SimTime,
    ) -> crate::Result<()> {
        let SelfRepairRun::Running {
            rep_type,
            sid,
            at,
            until,
            ..
        } = self.self_repair.run
        else {
            return Err("no SELF_REP is running for this outcome".into());
        };
        if outcome.run_at != at {
            return Err(format!(
                "the outcome names the run started at {} fs, the running SELF_REP started at {} fs",
                outcome.run_at.0, at.0
            ));
        }
        if now >= until {
            return Err(
                "the SELF_REP already completed; its outcome comes before completion".into(),
            );
        }
        if self.self_repair.declared.is_some() {
            return Err("this SELF_REP's outcome was already declared".into());
        }
        if outcome.source.trim().is_empty() {
            return Err("a self-repair outcome needs its vendor source".into());
        }
        if self.self_repair.run_shared != Some(true) {
            return Err(
                "self-repair outcomes are modeled only with shared resources (Table 68)".into(),
            );
        }
        let mut seen = BTreeSet::new();
        let tested_before = rep_type & 1 != 0 || self.self_repair.tested[usize::from(sid)];
        for b in &outcome.banks {
            if b.pc > 1 || b.bank > 15 || !seen.insert((b.pc, b.bank)) {
                return Err(format!(
                    "bank PC{} {} is out of range or repeated",
                    b.pc, b.bank
                ));
            }
            let key = BankKey {
                pc: b.pc,
                sid,
                bank: b.bank,
            };
            if b.repaired > b.fails {
                return Err(format!("{key:?}: more repairs than fails"));
            }
            if rep_type == 0b01 && b.repaired != 0 {
                return Err("a self-test-only run repairs nothing".into());
            }
            if rep_type == 0b10 {
                // Auto-repair consumes the previous self-test's fails; with
                // none latched there is nothing to repair (00b).
                if !tested_before && b.fails != 0 {
                    return Err("auto-repair without a previous self-test has no fails".into());
                }
                if let Some(&left) = self.self_repair.remaining.get(&bank_index(key))
                    && left != b.fails
                {
                    return Err(format!(
                        "{key:?}: auto-repair works on the {left} fails the self-test left"
                    ));
                }
            }
            if rep_type & 0b10 != 0
                && let Some(r) = self.known_capacity(key)
            {
                let allowed = if self.self_repair.run_override {
                    b.fails.min(r)
                } else if r > b.fails {
                    b.fails
                } else {
                    0
                };
                if b.repaired > allowed {
                    return Err(format!(
                        "{key:?}: {} repairs exceed what Table 68 allows ({allowed}) with {r} resources and {} fails",
                        b.repaired, b.fails
                    ));
                }
                if allowed > 0 && b.repaired == 0 {
                    return Err(format!("{key:?}: Table 68 has the DRAM auto-repair here"));
                }
            }
        }
        self.self_repair.declared = Some(outcome);
        Ok(())
    }
    /// Table 68 at completion: resources after the declared repairs, the
    /// fails still latched, and Table 132's result for the SID once every
    /// bank of it is declared (00 none left, 01 fails remain and resources
    /// can still take them, 10 unrepairable, 11 rerun as the vendor says).
    fn apply_self_repair(&mut self, sid: u8, rep_type: u8, outcome: &SelfRepairOutcome) {
        let override_bit = self.self_repair.run_override;
        let mut verdict = Some(0u8);
        // This run's evidence replaces what earlier runs left for the SID.
        self.self_repair
            .remaining
            .retain(|&i, _| i / 32 != u16::from(sid));
        for b in &outcome.banks {
            let key = BankKey {
                pc: b.pc,
                sid,
                bank: b.bank,
            };
            let index = bank_index(key);
            let left = b.fails - b.repaired;
            let after = self.known_capacity(key).map(|r| {
                if rep_type & 0b10 != 0 {
                    r - b.repaired
                } else {
                    r
                }
            });
            if let Some(after) = after {
                self.capacity.insert(index, after);
                self.self_repair
                    .capacity_unknown_on_completion
                    .retain(|k| *k != key);
            }
            self.self_repair.remaining.insert(index, left);
            let usable = after.map(|a| if override_bit { a } else { a.saturating_sub(1) });
            verdict = match (verdict, left, usable) {
                (v, 0, _) => v,
                (_, _, None) => None,
                (Some(v), l, Some(u)) => Some(if l > u { 2 } else { v.max(1) }),
                (None, _, _) => None,
            };
        }
        let complete = outcome.banks.len() == 32;
        self.self_repair.results[usize::from(sid)] = if !complete {
            None
        } else if outcome.rescan_required {
            Some(3)
        } else {
            verdict
        };
    }
    pub fn hard_in_progress(&self, at: SimTime) -> Option<&PendingRowRepair> {
        self.pending
            .as_ref()
            .filter(|p| p.kind == RowRepairKind::Hard && at < p.until)
    }
    pub fn self_repair_running(&self, at: SimTime) -> Option<SimTime> {
        match self.self_repair.run {
            SelfRepairRun::Running { until, .. } if at < until => Some(until),
            _ => None,
        }
    }
    /// The next time a repair completes by time alone.
    pub fn next_completion(&self, now: u64) -> Option<SimTime> {
        let pending = self.pending.as_ref().map(|p| p.until);
        let running = match self.self_repair.run {
            SelfRepairRun::Running { until, .. } => Some(until),
            _ => None,
        };
        pending
            .into_iter()
            .chain(running)
            .filter(|t| t.0 > now)
            .min()
    }
    /// Table 130: two bits per bank at 2*(32*SID + 16*PC + bank), Gray coded
    /// (00 none, 01 one, 11 two or more); X where the count is unknown.
    pub fn hs_rep_cap_bits(&self, supported_sids: u8) -> Vec<Logic> {
        let mut bits = vec![Logic::X; 256];
        for sid in 0..4u8 {
            if supported_sids & (1 << sid) == 0 {
                continue;
            }
            for pc in 0..2u8 {
                for bank in 0..16u8 {
                    let key = BankKey { pc, sid, bank };
                    if self.capacity_unknown.contains(&key) {
                        continue;
                    }
                    let Some(count) = self.capacity.get(&bank_index(key)) else {
                        continue;
                    };
                    let code = match count {
                        0 => 0b00,
                        1 => 0b01,
                        _ => 0b11,
                    };
                    let at = 2 * (32 * usize::from(sid) + 16 * usize::from(pc) + usize::from(bank));
                    for i in 0..2 {
                        bits[at + i] = if code & (1 << i) != 0 {
                            Logic::One
                        } else {
                            Logic::Zero
                        };
                    }
                }
            }
        }
        bits
    }
    /// Table 131 SR_PROGRESS of a settled state: 00 not running, 11
    /// complete; within its maximum time the phase is the vendor's (X).
    pub fn progress_bits(&self) -> [Logic; 2] {
        match self.self_repair.run {
            SelfRepairRun::NotRunning | SelfRepairRun::Cancelled { .. } => [Logic::Zero; 2],
            SelfRepairRun::Complete => [Logic::One; 2],
            SelfRepairRun::Running { .. } | SelfRepairRun::Interrupted { .. } => [Logic::X; 2],
        }
    }
    /// Table 132; unsupported SIDs report 00 (note 1).
    pub fn results_bits(&self, supported_sids: u8) -> Vec<Logic> {
        let mut bits = vec![Logic::Zero; 8];
        for sid in 0..4 {
            if supported_sids & (1 << sid) == 0 {
                continue;
            }
            for i in 0..2 {
                bits[2 * sid + i] = match self.self_repair.results[sid] {
                    Some(v) if v & (1 << i) != 0 => Logic::One,
                    Some(_) => Logic::Zero,
                    None => Logic::X,
                };
            }
        }
        bits
    }
    /// A chip reset or power cycle reverts soft repairs (and unlocks them)
    /// and ends the post-repair reset requirement (section 13.5.5, Table 133
    /// note 4). Self repair results restart from "not run since INIT".
    /// Soft groups of unknown mapping revert as well; hard fuse uncertainty
    /// stays.
    pub(crate) fn chip_reset(&mut self) -> Vec<RowGroup> {
        self.reset_required = None;
        self.pending = None;
        self.capacity_queried = false;
        self.self_repair = SelfRepairState::default();
        std::mem::take(&mut self.soft)
            .into_iter()
            .map(|s| s.group)
            .chain(std::mem::take(&mut self.soft_unknown))
            .collect()
    }
}
/// What one WRST_n LOW interrupted.
#[derive(Debug, Default)]
pub(crate) struct Interrupted {
    pub repairs: Vec<PendingRowRepair>,
    /// The running self repair's start and its maximum completion time.
    pub self_repair: Option<(FactRef, SimTime)>,
    pub groups: Vec<RowGroup>,
}
