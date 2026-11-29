//! Per-SID refresh rounds (JESD238B.01 §6.3.2.6, Figure 27).
//! Long-term refresh debt is tracked separately; these are not retention guarantees.
use crate::{Result, device::BankKey};
use std::collections::BTreeMap;
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
struct Round {
    mask: u16,
    barrier: u64,
    /// The internal refresh counter relative to the last reset (Table 34:
    /// the rows the next refresh of this SID targets). Its absolute value
    /// is the vendor's; `unknown` after self refresh, which advances it by
    /// an amount the device alone knows.
    generation: u64,
    unknown: bool,
}
/// One (PC, SID) round as observed: the REFpb bank count (mask) and the
/// relative refresh counter (None when unknown).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RoundView {
    pub pc: u8,
    pub sid: u8,
    pub mask: u16,
    pub generation: Option<u64>,
}
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct RefreshRounds {
    rounds: BTreeMap<(u8, u8), Round>,
}
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RoundViolation {
    pub bank: BankKey,
    pub at: u64,
    pub mask: u16,
    pub barrier: u64,
    pub waiting_for_completion: bool,
}
impl RoundViolation {
    pub fn message(&self) -> String {
        if self.waiting_for_completion {
            format!("REFpb round barrier until {}", self.barrier)
        } else {
            "REFpb repeats bank before all 16 banks in SID refreshed".into()
        }
    }
}
impl RefreshRounds {
    pub fn assess_barrier(&self, bank: BankKey, at: u64) -> Option<RoundViolation> {
        // R.1-12: select Table 35 notes 3/4's per-SID round scope.
        // Sections 6.3.2.6/7 leave the following SID unqualified; the
        // choice and its cross-SID permission are recorded in docs/standards-and-limits.md.
        let round = self.rounds.get(&(bank.pc, bank.sid))?;
        (at < round.barrier).then_some(RoundViolation {
            bank,
            at,
            mask: round.mask,
            barrier: round.barrier,
            waiting_for_completion: true,
        })
    }
    /// A proposal changes no live round. The same assessment backs accept and
    /// simulator preparation, so a query never increments the real mask.
    pub fn prepare_accept(
        &self,
        bank: BankKey,
        at: u64,
        recovery: u64,
    ) -> Result<(Self, Option<RoundViolation>)> {
        if bank.pc > 1 || bank.bank >= 16 || bank.sid > 3 {
            return Err("invalid refresh address".into());
        }
        let r = self
            .rounds
            .get(&(bank.pc, bank.sid))
            .cloned()
            .unwrap_or_default();
        let mask = if r.mask == u16::MAX { 0 } else { r.mask };
        let bit = 1u16 << bank.bank;
        if at < r.barrier || mask & bit != 0 {
            return Ok((
                self.clone(),
                Some(RoundViolation {
                    bank,
                    at,
                    mask: r.mask,
                    barrier: r.barrier,
                    waiting_for_completion: at < r.barrier,
                }),
            ));
        }
        let mut next = self.clone();
        let mask = mask | bit;
        // Table 34: the 16th REFpb of a set completes the round; the bank
        // count returns to 0 and the refresh counter advances.
        let (barrier, generation) = if mask == u16::MAX {
            (
                at.checked_add(recovery).ok_or("refresh barrier overflow")?,
                r.generation + 1,
            )
        } else {
            (r.barrier, r.generation)
        };
        next.rounds.insert(
            (bank.pc, bank.sid),
            Round {
                mask,
                barrier,
                generation,
                unknown: r.unknown,
            },
        );
        Ok((next, None))
    }
    pub fn accept(&mut self, bank: BankKey, at: u64, recovery: u64) -> Result<()> {
        let (next, violation) = self.prepare_accept(bank, at, recovery)?;
        if let Some(v) = violation {
            return Err(v.message());
        }
        *self = next;
        Ok(())
    }
    /// REFab to `pc` (section 6.3.2.6, Table 34): every SID's bank count
    /// returns to 0 and the banks are refreshed at the current counter,
    /// which then advances. A pending round barrier no longer applies.
    pub fn refresh_all(&mut self, pc: u8, sids: &[u8]) {
        for &sid in sids {
            let round = self.rounds.entry((pc, sid)).or_default();
            round.mask = 0;
            round.barrier = 0;
            round.generation += 1;
        }
    }
    /// SRE: bank counts return to 0 (section 6.3.2.6); the device refreshes
    /// internally, so the counter becomes unknown.
    pub fn self_refresh_entry(&mut self, pcs_sids: &[(u8, u8)]) {
        for &key in pcs_sids {
            let round = self.rounds.entry(key).or_default();
            round.mask = 0;
            round.barrier = 0;
            round.unknown = true;
        }
    }
    pub fn views(&self) -> Vec<RoundView> {
        self.rounds
            .iter()
            .map(|(&(pc, sid), r)| RoundView {
                pc,
                sid,
                mask: if r.mask == u16::MAX { 0 } else { r.mask },
                generation: (!r.unknown).then_some(r.generation),
            })
            .collect()
    }
    pub fn mask(&self, pc: u8, sid: u8) -> u16 {
        self.rounds.get(&(pc, sid)).map_or(0, |r| r.mask)
    }
}

/// Refresh accounting from an explicitly declared initialization epoch.
/// Each bank owes one refresh per effective tREFI. REFab services every bank in
/// its PC; REFpb services only its target, so partial rounds cannot erase
/// another bank's debt.
///
/// Debt is a phase: refreshes owed accumulate at `rate / interval` per fs
/// (`interval` is the base 1x tREFI; `rate` the Table 44 multiplier) and stop
/// in self refresh. Postponement (at most 8 owed beyond the serviced count)
/// and the 9 x tREFI gap are measured in this phase; the dense limit uses
/// the current effective tREFI in physical time. With a constant rate this is
/// exactly the fixed-interval rule of section 6.3.2.5; across a band change
/// it is a model policy (the standard gives no conversion), see docs/standards-and-limits.md.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Ledger {
    serviced: u64,
    last: u64,
    last_phase: u128,
    recent: std::collections::VecDeque<u64>,
    service_dependency: Option<String>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct RefreshAccounting {
    paused: Option<u64>,
    pause_dependency: Option<String>,
    base_epoch: u64,
    interval: u64,
    initial_rate: u64,
    rate: u64,
    /// Phase settled at `anchor`, in fs x multiplier (one refresh = interval).
    anchor: u64,
    phase: u128,
    banks: BTreeMap<BankKey, Ledger>,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AccountingFailure {
    Paused,
    GapOverdue,
    EarlierDebt,
    DenseRate,
}
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct AccountingViolation {
    pub kind: AccountingFailure,
    pub bank: Option<BankKey>,
    pub at: u64,
    pub earliest: Option<u64>,
    pub epoch: u64,
    pub interval: u64,
    pub serviced: u64,
    pub last: Option<u64>,
    pub recent: Vec<u64>,
}
/// A recurring controller obligation, viewed from the accounting ledger.
/// Suspension preserves its count and shifts its deadline on resume; elapsed
/// time alone never supplies a refresh command.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RefreshObligation {
    pub bank: BankKey,
    pub epoch: u64,
    pub serviced: u64,
    pub deadline: Option<crate::types::SimTime>,
    pub paused_at: Option<crate::types::SimTime>,
    pub pause_dependency: Option<String>,
    pub service_dependency: Option<String>,
    pub owner: crate::contracts::Responsibility,
    pub status: crate::contracts::Status,
    pub evidence: crate::contracts::RuleRef,
}
impl AccountingViolation {
    pub fn message(&self) -> &'static str {
        match self.kind {
            AccountingFailure::Paused => "external refresh during self refresh",
            AccountingFailure::GapOverdue => "refresh gap exceeds 9*tREFI",
            AccountingFailure::EarlierDebt => {
                "refresh service cannot erase an earlier overdue obligation"
            }
            AccountingFailure::DenseRate => "more than 9 refreshes to bank in tREFI window",
        }
    }
}
/// A phase (time x rate) as a signed value for differences; phases stay far
/// below i128::MAX for any representable time.
fn signed(phase: u128) -> i128 {
    i128::try_from(phase).unwrap_or(i128::MAX)
}
fn div_ceil_signed(n: i128, d: i128) -> i128 {
    let q = n.div_euclid(d);
    if n.rem_euclid(d) == 0 { q } else { q + 1 }
}
impl RefreshAccounting {
    pub fn new(epoch: u64, interval: u64, keys: Vec<BankKey>) -> Result<Self> {
        Self::new_with_rate(epoch, interval, 1, keys)
    }
    pub fn new_with_rate(epoch: u64, interval: u64, rate: u64, keys: Vec<BankKey>) -> Result<Self> {
        if interval == 0 || keys.is_empty() || !matches!(rate, 1 | 2 | 4) {
            return Err("refresh accounting requires interval, banks and a Table 44 rate".into());
        }
        let span = interval.checked_mul(9).ok_or("refresh interval overflow")?;
        epoch.checked_add(span).ok_or("refresh epoch overflow")?;
        let mut banks = BTreeMap::new();
        for key in keys {
            if banks
                .insert(
                    key,
                    Ledger {
                        serviced: 0,
                        last: epoch,
                        last_phase: 0,
                        recent: Default::default(),
                        service_dependency: None,
                    },
                )
                .is_some()
            {
                return Err("duplicate refresh bank".into());
            }
        }
        Ok(Self {
            paused: None,
            pause_dependency: None,
            base_epoch: epoch,
            interval,
            initial_rate: rate,
            rate,
            anchor: epoch,
            phase: 0,
            banks,
        })
    }
    /// Phase at `at` (not before the last settlement).
    fn phase_at(&self, at: u64) -> u128 {
        if self.paused.is_some() || at <= self.anchor {
            return self.phase;
        }
        self.phase + u128::from(at - self.anchor) * u128::from(self.rate)
    }
    /// The physical time at which the phase reaches `target` at the current
    /// rate (may precede the anchor for a target already passed).
    fn time_of_phase(&self, target: u128, round_up: bool) -> i128 {
        let delta = signed(target) - signed(self.phase);
        let rate = i128::from(self.rate);
        let steps = if round_up {
            div_ceil_signed(delta, rate)
        } else {
            delta.div_euclid(rate)
        };
        i128::from(self.anchor) + steps
    }
    /// The epoch that gives the phase at `at` at the current rate (reports).
    fn equivalent_epoch(&self, at: u64) -> u64 {
        let reference = self.paused.unwrap_or(at.max(self.anchor));
        let epoch =
            i128::from(reference) - signed(self.phase_at(reference) / u128::from(self.rate));
        u64::try_from(epoch.max(0)).unwrap_or(0)
    }
    /// The last service time on the same scale (shifted by self refresh).
    fn equivalent_last(&self, ledger: &Ledger, at: u64) -> u64 {
        let reference = self.paused.unwrap_or(at.max(self.anchor));
        let phase = self.phase_at(reference);
        let back = (phase - ledger.last_phase.min(phase)) / u128::from(self.rate);
        u64::try_from((i128::from(reference) - signed(back)).max(0)).unwrap_or(0)
    }
    /// Effective tREFI (Table 44) for reports and the dense limit.
    fn effective_interval(&self) -> u64 {
        self.interval / self.rate
    }
    fn deadlines(&self, ledger: &Ledger) -> (i128, i128) {
        let interval = u128::from(self.interval);
        let debt = self.time_of_phase((u128::from(ledger.serviced) + 9) * interval, true);
        // Gap may equal 9*tREFI. The first failing integer-fs instant is one fs later.
        let gap = self.time_of_phase(ledger.last_phase + 9 * interval, false) + 1;
        (debt, gap)
    }
    fn bank_deadline(&self, ledger: &Ledger) -> i128 {
        let (debt, gap) = self.deadlines(ledger);
        debt.min(gap)
    }
    fn violation(
        &self,
        kind: AccountingFailure,
        bank: BankKey,
        ledger: &Ledger,
        at: u64,
        earliest: Option<u64>,
    ) -> AccountingViolation {
        AccountingViolation {
            kind,
            bank: Some(bank),
            at,
            earliest,
            epoch: self.equivalent_epoch(at),
            interval: self.effective_interval(),
            serviced: ledger.serviced,
            last: Some(self.equivalent_last(ledger, at)),
            recent: ledger.recent.iter().copied().collect(),
        }
    }
    fn overdue(
        &self,
        bank: BankKey,
        ledger: &Ledger,
        at: u64,
        service_at_boundary: bool,
    ) -> Vec<AccountingViolation> {
        let (debt, gap) = self.deadlines(ledger);
        let at_i = i128::from(at);
        [
            (
                AccountingFailure::EarlierDebt,
                at_i > debt || (!service_at_boundary && at_i == debt),
            ),
            (AccountingFailure::GapOverdue, at_i >= gap),
        ]
        .into_iter()
        .filter(|(_, expired)| *expired)
        .map(|(kind, _)| self.violation(kind, bank, ledger, at, None))
        .collect()
    }
    pub fn assess_deadlines(&self, at: u64) -> Result<Vec<AccountingViolation>> {
        let at = self.paused.unwrap_or(at);
        if at < self.base_epoch {
            return Err("refresh time before initialization epoch".into());
        }
        Ok(self
            .banks
            .iter()
            .flat_map(|(bank, ledger)| self.overdue(*bank, ledger, at, false))
            .collect())
    }
    pub fn obligations(
        &self,
        at: u64,
        evidence: &crate::contracts::RuleRef,
    ) -> Vec<RefreshObligation> {
        self.banks
            .iter()
            .map(|(bank, ledger)| {
                let failures = self.overdue(*bank, ledger, self.paused.unwrap_or(at), false);
                RefreshObligation {
                    bank: *bank,
                    epoch: self.equivalent_epoch(at),
                    serviced: ledger.serviced,
                    deadline: u64::try_from(self.bank_deadline(ledger))
                        .ok()
                        .map(crate::types::SimTime),
                    paused_at: self.paused.map(crate::types::SimTime),
                    pause_dependency: self.pause_dependency.clone(),
                    service_dependency: ledger.service_dependency.clone(),
                    owner: crate::contracts::Responsibility::Controller,
                    status: failures
                        .first()
                        .map_or(crate::contracts::Status::Planned, |v| {
                            crate::contracts::Status::Failed {
                                reason: v.message().into(),
                            }
                        }),
                    evidence: evidence.clone(),
                }
            })
            .collect()
    }
    pub fn next_deadline(&self) -> Option<u64> {
        if self.paused.is_some() {
            return None;
        }
        self.banks
            .values()
            .map(|l| self.bank_deadline(l))
            .min()
            .and_then(|t| u64::try_from(t).ok())
    }
    pub fn check(&self, at: u64) -> Result<()> {
        let violations = self.assess_deadlines(at)?;
        if let Some(v) = violations.first() {
            return Err(format!(
                "refresh obligation overdue for {}; serviced={} elapsed_fs={}; JESD238B.01 6.3.2.5",
                v.bank
                    .map_or_else(|| "the channel".into(), |b| format!("{b:?}")),
                v.serviced,
                v.at - v.epoch.min(v.at)
            ));
        }
        Ok(())
    }
    /// Service at a deadline precedes the deadline audit at the same timestamp.
    /// Transactional: any invalid bank or excessive rate rejects all service targets.
    pub fn service(&mut self, at: u64, targets: &[BankKey]) -> Result<()> {
        let (next, violations) = self.prepare_service(at, targets)?;
        if !violations.is_empty() {
            return Err(violations
                .iter()
                .map(AccountingViolation::message)
                .collect::<Vec<_>>()
                .join("; "));
        }
        *self = next;
        Ok(())
    }
    /// Preserve all applicable per-bank debt/rate blockers and prepare one
    /// transactional successor. Invalid proposals cannot partially service debt.
    pub fn prepare_service(
        &self,
        at: u64,
        targets: &[BankKey],
    ) -> Result<(Self, Vec<AccountingViolation>)> {
        if at < self.base_epoch || targets.is_empty() {
            return Err("invalid refresh service epoch/targets".into());
        }
        if self.paused.is_some() {
            return Ok((
                self.clone(),
                vec![AccountingViolation {
                    kind: AccountingFailure::Paused,
                    bank: None,
                    at,
                    earliest: None,
                    epoch: self.equivalent_epoch(at),
                    interval: self.effective_interval(),
                    serviced: 0,
                    last: None,
                    recent: vec![],
                }],
            ));
        }
        if at < self.anchor {
            return Err("refresh service precedes the last rate settlement".into());
        }
        let mut unique = std::collections::BTreeSet::new();
        let mut staged = self.clone();
        let mut violations = vec![];
        let phase = self.phase_at(at);
        let rate = u128::from(self.rate);
        for key in targets {
            if !unique.insert(*key) {
                return Err("duplicate refresh service target".into());
            }
            let ledger = staged.banks.get_mut(key).ok_or("unknown refresh bank")?;
            if at < ledger.last {
                return Err("nonmonotonic refresh service".into());
            }
            violations.extend(self.overdue(*key, ledger, at, true));
            // "Within tREFI" uses the current effective tREFI (Table 44).
            // History is kept for the base window, the widest any band can
            // reopen, so a later downgrade still sees earlier services.
            let within = |t: u64| u128::from(at - t) * rate < u128::from(self.interval);
            let kept: std::collections::VecDeque<_> = ledger
                .recent
                .iter()
                .copied()
                .filter(|t| at - *t < self.interval)
                .collect();
            let recent: Vec<_> = kept.iter().copied().filter(|t| within(*t)).collect();
            if recent.len() >= 9 {
                let earliest = recent[0]
                    .checked_add(self.interval.div_ceil(self.rate))
                    .ok_or("refresh rate time overflow")?;
                violations.push(self.violation(
                    AccountingFailure::DenseRate,
                    *key,
                    ledger,
                    at,
                    Some(earliest),
                ));
            }
            ledger.recent = kept;
            ledger.serviced = ledger
                .serviced
                .checked_add(1)
                .ok_or("refresh count overflow")?;
            ledger.last = at;
            ledger.last_phase = phase;
            ledger.recent.push_back(at);
        }
        if violations.is_empty() {
            Ok((staged, violations))
        } else {
            Ok((self.clone(), violations))
        }
    }
    /// Model bookkeeping while test mode gives no array-retention guarantee.
    /// Freeze existing obligations without granting refresh service or clearing failures.
    pub(crate) fn freeze_for_ecc_test(&mut self, at: u64) -> Result<()> {
        if self.paused.is_some() || at < self.base_epoch {
            return Err("invalid ECC test retention frontier".into());
        }
        self.settle(at)?;
        self.paused = Some(at);
        Ok(())
    }
    pub(crate) fn prepare_service_fact(
        &self,
        fact: &crate::contracts::BackgroundFact,
    ) -> Result<(Self, Vec<AccountingViolation>)> {
        if fact.status != crate::contracts::Status::Planned || fact.refresh_targets.is_empty() {
            return Err("refresh service requires an accepted scoped supply fact".into());
        }
        let (mut next, violations) = self.prepare_service(fact.started.0, &fact.refresh_targets)?;
        if violations.is_empty() {
            for target in &fact.refresh_targets {
                next.banks
                    .get_mut(target)
                    .ok_or("unknown refresh target")?
                    .service_dependency = Some(fact.operation.clone());
            }
        }
        Ok((next, violations))
    }
    pub(crate) fn pause_for(&mut self, fact: &crate::contracts::BackgroundFact) -> Result<()> {
        if !fact.suspends_external_refresh
            || fact.scope != crate::contracts::Scope::Channel
            || fact.status != crate::contracts::Status::Planned
        {
            return Err("refresh suspension requires active channel execution fact".into());
        }
        self.pause(fact.started.0)?;
        self.pause_dependency = Some(fact.operation.clone());
        Ok(())
    }
    pub(crate) fn resume_from(
        &mut self,
        fact: &crate::contracts::BackgroundFact,
        at: crate::types::SimTime,
    ) -> Result<()> {
        if self.pause_dependency.as_ref().is_none_or(|dependency| {
            dependency != &fact.operation || self.paused != Some(fact.started.0)
        }) || fact.status != crate::contracts::Status::Planned
        {
            return Err("refresh resume requires matching active suspension fact".into());
        }
        self.resume(at.0)
    }
    /// Advance the settled phase to `at` at the current rate.
    fn settle(&mut self, at: u64) -> Result<()> {
        if self.paused.is_none() {
            if at < self.anchor {
                return Err("refresh phase settlement backwards".into());
            }
            self.phase = self.phase_at(at);
            self.anchor = at;
        }
        Ok(())
    }
    pub fn pause(&mut self, at: u64) -> Result<()> {
        if self.paused.is_some() {
            return Err("already in self refresh".into());
        }
        self.check(at)?;
        self.settle(at)?;
        self.paused = Some(at);
        Ok(())
    }
    pub fn resume(&mut self, at: u64) -> Result<()> {
        let start = self.paused.ok_or("not in self refresh")?;
        if at < start {
            return Err("self refresh time backwards".into());
        }
        let mut next = self.clone();
        next.paused = None;
        next.pause_dependency = None;
        // The phase stayed frozen; owed refreshes resume from the exit.
        next.anchor = at;
        for ledger in next.banks.values_mut() {
            // Rate limits use physical service timestamps, not paused debt
            // time; keep the base window (see prepare_service).
            while ledger
                .recent
                .front()
                .is_some_and(|t| at - *t >= next.interval)
            {
                ledger.recent.pop_front();
            }
        }
        *self = next;
        Ok(())
    }
    /// A Table 44 band change at `at`: the phase owed so far is kept (integer
    /// debt and fraction); only its future growth changes. Self refresh keeps
    /// the phase frozen and the new rate applies from the exit.
    pub fn set_rate(&mut self, at: u64, rate: u64) -> Result<()> {
        if !matches!(rate, 1 | 2 | 4) {
            return Err("refresh rate must be a Table 44 multiplier".into());
        }
        if at < self.base_epoch {
            return Err("refresh rate change before initialization epoch".into());
        }
        self.settle(at)?;
        self.rate = rate;
        Ok(())
    }
    pub fn rate(&self) -> u64 {
        self.rate
    }
    pub fn postponed(&self, key: BankKey, at: u64) -> Result<u64> {
        let at = self.paused.unwrap_or(at);
        let l = self.banks.get(&key).ok_or("unknown refresh bank")?;
        if at < self.base_epoch {
            return Err("time before refresh epoch".into());
        }
        let owed = self.phase_at(at) / u128::from(self.interval);
        Ok(u64::try_from(owed)
            .unwrap_or(u64::MAX)
            .saturating_sub(l.serviced))
    }
}

impl RefreshAccounting {
    #[cfg(test)]
    pub(crate) fn interval_value(&self) -> u64 {
        self.interval
    }
    /// The native arithmetic is a projection of committed facts, never an
    /// independent supply/notification ledger. Rebuild also repairs any lost
    /// consumer cache update and keeps referenced facts authoritative.
    /// `rates` are the committed band changes (time, multiplier).
    pub(crate) fn rebuilt(
        &self,
        facts: &crate::contracts::Ledger,
        at: u64,
        rates: &[(u64, u64)],
    ) -> Result<Self> {
        use crate::contracts::{BackgroundKind, Status};
        let mut next = Self::new_with_rate(
            self.base_epoch,
            self.interval,
            self.initial_rate,
            self.banks.keys().copied().collect(),
        )?;
        // Same-time order: settle the old rate segment and apply the new
        // band, then resume, service and pause (docs/architecture.md).
        enum Action<'a> {
            Rate(u64),
            Resume,
            Service(&'a crate::contracts::BackgroundFact),
            Pause(&'a crate::contracts::BackgroundFact),
        }
        let mut events: Vec<(u64, u8, String, Action<'_>)> = vec![];
        for &(time, rate) in rates
            .iter()
            .filter(|(t, _)| *t >= self.base_epoch && *t <= at)
        {
            events.push((time, 0, String::new(), Action::Rate(rate)));
        }
        for fact in facts
            .background_facts()
            .filter(|f| f.started.0 >= self.base_epoch && f.started.0 <= at)
        {
            if !fact.refresh_targets.is_empty() {
                events.push((
                    fact.started.0,
                    2,
                    fact.operation.clone(),
                    Action::Service(fact),
                ));
            }
            if fact.suspends_external_refresh {
                events.push((
                    fact.started.0,
                    3,
                    fact.operation.clone(),
                    Action::Pause(fact),
                ));
                let end = match fact.status {
                    Status::Cancelled { at, .. } => Some(at),
                    _ => fact.until,
                };
                if let Some(end) = end.filter(|end| end.0 <= at) {
                    events.push((end.0, 1, fact.operation.clone(), Action::Resume));
                }
            }
        }
        events.sort_by(|a, b| (a.0, a.1, &a.2).cmp(&(b.0, b.1, &b.2)));
        for (time, _, _, action) in events {
            match action {
                Action::Rate(rate) => next.set_rate(time, rate)?,
                Action::Resume => next.resume(time)?,
                Action::Service(fact) => {
                    next.service(time, &fact.refresh_targets)?;
                    for bank in &fact.refresh_targets {
                        next.banks
                            .get_mut(bank)
                            .ok_or("unknown committed refresh target")?
                            .service_dependency = Some(fact.operation.clone());
                    }
                }
                Action::Pause(fact) => {
                    if fact.kind == BackgroundKind::EccEngineTest {
                        next.freeze_for_ecc_test(time)?;
                    } else {
                        next.pause(time)?;
                    }
                    next.pause_dependency = Some(fact.operation.clone());
                }
            }
        }
        Ok(next)
    }
}
