//! Per-SID refresh rounds (JESD238B.01 §6.3.2.6, Figure 27).
//! Long-term refresh debt is tracked separately; these are not retention guarantees.
use crate::{Result, device::BankKey};
use std::collections::BTreeMap;
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
struct Round {
    mask: u16,
    barrier: u64,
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
        // choice and its cross-SID permission are recorded in JEDEC-REVIEW.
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
        let barrier = if mask == u16::MAX {
            at.checked_add(recovery).ok_or("refresh barrier overflow")?
        } else {
            r.barrier
        };
        next.rounds
            .insert((bank.pc, bank.sid), Round { mask, barrier });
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
    pub fn synchronize_pc(&mut self, pc: u8) {
        self.rounds.retain(|(p, _), _| *p != pc);
    }
    pub fn mask(&self, pc: u8, sid: u8) -> u16 {
        self.rounds.get(&(pc, sid)).map_or(0, |r| r.mask)
    }
}

/// Fixed-temperature refresh accounting from an explicitly declared initialization epoch.
/// Each bank receives one obligation per tREFI. REFab services every bank in its PC;
/// REFpb services only its target, so partial rounds cannot erase another bank's debt.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Ledger {
    serviced: u64,
    last: u64,
    recent: std::collections::VecDeque<u64>,
    service_dependency: Option<String>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct RefreshAccounting {
    paused: Option<u64>,
    pause_dependency: Option<String>,
    epoch: u64,
    base_epoch: u64,
    interval: u64,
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
impl RefreshAccounting {
    pub fn new(epoch: u64, interval: u64, keys: Vec<BankKey>) -> Result<Self> {
        if interval == 0 || keys.is_empty() {
            return Err("refresh accounting requires interval and banks".into());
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
            epoch,
            base_epoch: epoch,
            interval,
            banks,
        })
    }
    fn deadlines(&self, ledger: &Ledger) -> (u128, u128) {
        let debt =
            u128::from(self.epoch) + (u128::from(ledger.serviced) + 9) * u128::from(self.interval);
        // Gap may equal 9*tREFI. The first failing integer-fs instant is one fs later.
        let gap = u128::from(ledger.last) + 9 * u128::from(self.interval) + 1;
        (debt, gap)
    }
    fn bank_deadline(&self, ledger: &Ledger) -> u128 {
        let (debt, gap) = self.deadlines(ledger);
        debt.min(gap)
    }
    fn overdue(
        &self,
        bank: BankKey,
        ledger: &Ledger,
        at: u64,
        service_at_boundary: bool,
    ) -> Vec<AccountingViolation> {
        let (debt, gap) = self.deadlines(ledger);
        [
            (
                AccountingFailure::EarlierDebt,
                u128::from(at) > debt || (!service_at_boundary && u128::from(at) == debt),
            ),
            (AccountingFailure::GapOverdue, u128::from(at) >= gap),
        ]
        .into_iter()
        .filter(|(_, expired)| *expired)
        .map(|(kind, _)| AccountingViolation {
            kind,
            bank: Some(bank),
            at,
            earliest: None,
            epoch: self.epoch,
            interval: self.interval,
            serviced: ledger.serviced,
            last: Some(ledger.last),
            recent: ledger.recent.iter().copied().collect(),
        })
        .collect()
    }
    pub fn assess_deadlines(&self, at: u64) -> Result<Vec<AccountingViolation>> {
        let at = self.paused.unwrap_or(at);
        if at < self.epoch {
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
                    epoch: self.epoch,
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
                "refresh obligation overdue for {:?}; serviced={} elapsed_fs={}; JESD238B.01 6.3.2.5",
                v.bank.unwrap(),
                v.serviced,
                v.at - v.epoch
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
                .map(|v| v.message())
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
        if at < self.epoch || targets.is_empty() {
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
                    epoch: self.epoch,
                    interval: self.interval,
                    serviced: 0,
                    last: None,
                    recent: vec![],
                }],
            ));
        }
        let mut unique = std::collections::BTreeSet::new();
        let mut staged = self.clone();
        let mut violations = vec![];
        for key in targets {
            if !unique.insert(*key) {
                return Err("duplicate refresh service target".into());
            }
            let ledger = staged.banks.get_mut(key).ok_or("unknown refresh bank")?;
            if at < ledger.last {
                return Err("nonmonotonic refresh service".into());
            }
            violations.extend(self.overdue(*key, ledger, at, true));
            let recent: std::collections::VecDeque<_> = ledger
                .recent
                .iter()
                .copied()
                .filter(|t| at - *t < self.interval)
                .collect();
            if recent.len() >= 9 {
                violations.push(AccountingViolation {
                    kind: AccountingFailure::DenseRate,
                    bank: Some(*key),
                    at,
                    earliest: Some(
                        recent[0]
                            .checked_add(self.interval)
                            .ok_or("refresh rate time overflow")?,
                    ),
                    epoch: self.epoch,
                    interval: self.interval,
                    serviced: ledger.serviced,
                    last: Some(ledger.last),
                    recent: ledger.recent.iter().copied().collect(),
                });
            }
            ledger.recent = recent;
            ledger.serviced = ledger
                .serviced
                .checked_add(1)
                .ok_or("refresh count overflow")?;
            ledger.last = at;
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
        if self.paused.is_some() || at < self.epoch {
            return Err("invalid ECC test retention frontier".into());
        }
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
    pub fn pause(&mut self, at: u64) -> Result<()> {
        if self.paused.is_some() {
            return Err("already in self refresh".into());
        }
        self.check(at)?;
        self.paused = Some(at);
        Ok(())
    }
    pub fn resume(&mut self, at: u64) -> Result<()> {
        let start = self.paused.ok_or("not in self refresh")?;
        let elapsed = at.checked_sub(start).ok_or("self refresh time backwards")?;
        let mut next = self.clone();
        next.epoch = next.epoch.checked_add(elapsed).ok_or("epoch overflow")?;
        for ledger in next.banks.values_mut() {
            ledger.last = ledger
                .last
                .checked_add(elapsed)
                .ok_or("refresh last time overflow")?;
            // Rate limits use physical service timestamps, not paused debt time.
            while ledger
                .recent
                .front()
                .is_some_and(|t| at - *t >= next.interval)
            {
                ledger.recent.pop_front();
            }
        }
        next.paused = None;
        next.pause_dependency = None;
        *self = next;
        Ok(())
    }
    pub fn postponed(&self, key: BankKey, at: u64) -> Result<u64> {
        let at = self.paused.unwrap_or(at);
        let l = self.banks.get(&key).ok_or("unknown refresh bank")?;
        let elapsed = at
            .checked_sub(self.epoch)
            .ok_or("time before refresh epoch")?;
        Ok((elapsed / self.interval).saturating_sub(l.serviced))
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
    pub(crate) fn rebuilt(&self, facts: &crate::contracts::Ledger, at: u64) -> Result<Self> {
        use crate::contracts::{BackgroundKind, Status};
        let mut next = Self::new(
            self.base_epoch,
            self.interval,
            self.banks.keys().copied().collect(),
        )?;
        let mut events = vec![];
        for fact in facts
            .background_facts()
            .filter(|f| f.started.0 >= self.base_epoch && f.started.0 <= at)
        {
            if !fact.refresh_targets.is_empty() {
                events.push((fact.started.0, 1u8, fact));
            }
            if fact.suspends_external_refresh {
                events.push((fact.started.0, 2u8, fact));
                let end = match fact.status {
                    Status::Cancelled { at, .. } => Some(at),
                    _ => fact.until,
                };
                if let Some(end) = end.filter(|end| end.0 <= at) {
                    events.push((end.0, 0u8, fact));
                }
            }
        }
        events.sort_by(|a, b| (a.0, a.1, &a.2.operation).cmp(&(b.0, b.1, &b.2.operation)));
        for (time, action, fact) in events {
            match action {
                0 => next.resume(time)?,
                1 => {
                    next.service(time, &fact.refresh_targets)?;
                    for bank in &fact.refresh_targets {
                        next.banks
                            .get_mut(bank)
                            .ok_or("unknown committed refresh target")?
                            .service_dependency = Some(fact.operation.clone());
                    }
                }
                _ => {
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
