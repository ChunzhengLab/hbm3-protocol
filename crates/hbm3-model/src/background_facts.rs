//! Scoped execution facts shared by refresh, ECS and self refresh. Producers
//! bind protocol semantics; this ledger only checks lifetime, scope and evidence.
use super::*;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BackgroundKind {
    RefreshAll,
    RefreshBank,
    SelfRefresh,
    EccEngineTest,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct EcsBinding {
    pub mr9: u8,
    pub config: crate::ecs::EcsConfig,
    pub evidence: RuleRef,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BackgroundFact {
    pub operation: String,
    pub kind: BackgroundKind,
    pub scope: Scope,
    pub started: SimTime,
    pub until: Option<SimTime>,
    pub minimum_until: Option<SimTime>,
    /// Planned denotes an accepted, active execution window; its completion
    /// is confirmed by the scheduled end or a real exit, never ECS evidence.
    pub status: Status,
    pub evidence: RuleRef,
    pub refresh_targets: Vec<BankKey>,
    pub suspends_external_refresh: bool,
    pub ecs: Option<EcsBinding>,
    pub ecs_scan: Option<String>,
    pub ended_by: Option<String>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct EcsEffectFact {
    pub operation: String,
    pub trigger: String,
    pub at: SimTime,
    pub address: BurstAddress,
    pub status: Status,
    pub scan: Option<String>,
    pub vendor_source: String,
}
impl BackgroundFact {
    pub(crate) fn ecs_binding(
        &self,
        address: BurstAddress,
        started: SimTime,
        completed: SimTime,
    ) -> Result<&EcsBinding> {
        let binding = self.ecs.as_ref().ok_or(
            "ECS trigger must be an accepted REFab or SRE with ECSREF/ECSSRF enabled; REFpb/RFM do not trigger Auto ECS",
        )?;
        if !matches!(self.status, Status::Planned | Status::Confirmed) {
            return Err("ECS trigger execution was failed or cancelled".into());
        }
        let target = BankKey {
            pc: address.pc,
            sid: address.sid,
            bank: address.bank,
        };
        if !self.scope.matches(Some(target)) {
            return Err("ECS REFab requires same PC / matching execution scope".into());
        }
        if started < self.started
            || completed < started
            || completed.0.saturating_sub(started.0) > binding.config.completion_max.value
        {
            return Err("ECS completion outside observed start/tECSC maximum".into());
        }
        if self.until.is_some_and(|end| completed > end) {
            return Err("ECS completion must occur during REFab or active matching SRE".into());
        }
        Ok(binding)
    }
}
impl Ledger {
    pub(crate) fn background_facts(&self) -> impl Iterator<Item = &BackgroundFact> {
        self.background.values()
    }
    pub(crate) fn ecs_effect(&self, id: &str) -> Option<&EcsEffectFact> {
        self.ecs_effects.get(id)
    }
    pub(crate) fn reset_ecs_assessment(&mut self) {
        self.last_ecs_scan = None;
    }
    pub(crate) fn ecs_effects(&self) -> impl Iterator<Item = &EcsEffectFact> {
        self.ecs_effects.values()
    }
    pub(crate) fn background(&self, id: &str) -> Result<&BackgroundFact> {
        self.background
            .get(id)
            .ok_or_else(|| "ECS trigger must be an accepted REFab or SRE execution fact".into())
    }
    pub(crate) fn active_ecc_test(&self) -> Option<&BackgroundFact> {
        self.ecc_test_fact
            .as_ref()
            .and_then(|id| self.background.get(id))
    }
    pub(crate) fn active_self_refresh(&self) -> Option<&BackgroundFact> {
        self.self_refresh_fact
            .as_ref()
            .and_then(|id| self.background.get(id))
    }
    pub(crate) fn commit_background(&mut self, mut fact: BackgroundFact) -> Result<()> {
        if self.background.contains_key(&fact.operation) || fact.status != Status::Planned {
            return Err("duplicate or invalid background execution fact".into());
        }
        if fact.kind == BackgroundKind::SelfRefresh {
            if self.self_refresh_fact.is_some() {
                return Err("overlapping channel self-refresh fact".into());
            }
            self.self_refresh_fact = Some(fact.operation.clone());
        }
        if fact.kind == BackgroundKind::EccEngineTest {
            if self.ecc_test_fact.is_some() {
                return Err("overlapping ECC test fact".into());
            }
            self.ecc_test_fact = Some(fact.operation.clone());
        }
        if !fact.suspends_external_refresh && fact.ecs.is_some() && !fact.refresh_targets.is_empty()
        {
            fact.ecs_scan.clone_from(&self.active_ecs_scan);
        }
        self.background.insert(fact.operation.clone(), fact);
        Ok(())
    }
    pub(crate) fn finish_background(
        &mut self,
        id: &str,
        at: SimTime,
        ended_by: Option<String>,
    ) -> Result<bool> {
        let fact = self
            .background
            .get_mut(id)
            .ok_or("missing background execution fact")?;
        // A stale event is inert after cancellation, never a resurrection.
        if fact.status != Status::Planned {
            return Ok(false);
        }
        if fact.until.is_some_and(|end| end != at)
            || fact.minimum_until.is_some_and(|minimum| at < minimum)
            || at < fact.started
        {
            return Err("background completion does not satisfy its bound facts".into());
        }
        fact.until = Some(at);
        fact.ended_by = ended_by;
        fact.status = Status::Confirmed;
        if self.self_refresh_fact.as_deref() == Some(id) {
            self.self_refresh_fact = None;
        }
        if self.ecc_test_fact.as_deref() == Some(id) {
            self.ecc_test_fact = None;
        }
        Ok(true)
    }
    pub(crate) fn confirm_ecs_effect(&mut self, effect: EcsEffectFact) -> Result<()> {
        if self.ecs_effects.contains_key(&effect.operation) {
            return Err("duplicate confirmed ECS effect".into());
        }
        if let Some(scan) = &effect.scan
            && !self.ecs_scans.contains_key(scan)
        {
            return Err("missing ECS scan fact".into());
        }
        self.ecs_effects.insert(effect.operation.clone(), effect);
        Ok(())
    }
}

impl Ledger {
    pub(crate) fn ecs_scan(&self, id: &str) -> Option<&crate::ecs::Scan> {
        self.ecs_scans.get(id)
    }
    pub(crate) fn active_ecs_scan(&self) -> Option<&crate::ecs::Scan> {
        self.active_ecs_scan
            .as_ref()
            .and_then(|id| self.ecs_scan(id))
    }
    pub(crate) fn start_ecs_scan(&mut self, mut scan: crate::ecs::Scan) -> Result<String> {
        if self.active_ecs_scan.is_some() {
            return Err("overlapping ECS scan fact".into());
        }
        scan.id = format!("ecs-scan:{}", self.next_ecs_scan);
        self.next_ecs_scan = self
            .next_ecs_scan
            .checked_add(1)
            .ok_or("ECS scan identity overflow")?;
        let id = scan.id.clone();
        self.ecs_scans.insert(id.clone(), scan);
        self.active_ecs_scan = Some(id.clone());
        Ok(id)
    }
    pub(crate) fn cancel_ecs_scan(
        &mut self,
        at: SimTime,
        reason: &str,
    ) -> Option<crate::ecs::ScanView> {
        let id = self.active_ecs_scan.take()?;
        // `start_ecs_scan` records every scan it makes active.
        let scan = self
            .ecs_scans
            .get_mut(&id)
            .expect("the active ECS scan is recorded");
        scan.status = Status::Cancelled {
            at,
            reason: reason.into(),
        };
        let view = self.ecs_scan_view(&self.ecs_scans[&id], at).0;
        self.last_cancelled_ecs_scan = Some(id);
        Some(view)
    }
    pub(crate) fn finish_ecs_scan(
        &mut self,
        id: &str,
        at: SimTime,
    ) -> Result<Vec<crate::ecs::ScanAssessment>> {
        if self.active_ecs_scan.as_deref() != Some(id) {
            return Ok(vec![]);
        }
        let scan = self
            .ecs_scans
            .get(id)
            .ok_or("internal: the active ECS scan is not recorded")?;
        if scan.deadline != at {
            return Err("internal ECS scan deadline mismatch".into());
        }
        let assessments = scan.assessments(self, at);
        if let Some(scan) = self.ecs_scans.get_mut(id) {
            scan.status = Status::Confirmed;
        }
        self.active_ecs_scan = None;
        self.last_ecs_scan = Some(id.into());
        Ok(assessments)
    }
    pub(crate) fn last_ecs_assessment(&self) -> Vec<crate::ecs::ScanAssessment> {
        self.last_ecs_scan.as_ref().map_or_else(Vec::new, |id| {
            let scan = &self.ecs_scans[id];
            scan.assessments(self, scan.deadline)
        })
    }
    pub(crate) fn last_cancelled_ecs_scan(&self) -> Option<crate::ecs::ScanView> {
        self.last_cancelled_ecs_scan.as_ref().map(|id| {
            let scan = &self.ecs_scans[id];
            let Status::Cancelled { at, .. } = scan.status else {
                unreachable!()
            };
            self.ecs_scan_view(scan, at).0
        })
    }
    pub(crate) fn ecs_scan_view(
        &self,
        scan: &crate::ecs::Scan,
        at: SimTime,
    ) -> (crate::ecs::ScanView, u64) {
        let mut dependencies: [Vec<String>; 2] = Default::default();
        if scan.modes & 0x10 != 0 {
            for fact in self.background.values().filter(|fact| {
                fact.ecs_scan.as_deref() == Some(scan.id.as_str()) && fact.started <= at
            }) {
                if let Scope::Dword(pc) = fact.scope {
                    dependencies[usize::from(pc)].push(fact.operation.clone());
                }
            }
        }
        let mut suspended: u64 = 0;
        let mut suspended_since = None;
        let mut suspension_dependency = None;
        for fact in self
            .background
            .values()
            .filter(|fact| fact.suspends_external_refresh && fact.started <= at)
        {
            let until = match fact.status {
                Status::Cancelled { at, .. } => Some(at),
                _ => fact.until,
            };
            let start = fact.started.0.max(scan.start.0);
            let end = until.map_or(at.0, |t| t.0.min(at.0));
            suspended = suspended.saturating_add(end.saturating_sub(start));
            if until.is_none() && fact.status == Status::Planned {
                suspended_since = Some(SimTime(start));
                suspension_dependency = Some(fact.operation.clone());
            }
        }
        let mut accesses: [BTreeSet<(u8, u32, u8)>; 8] = Default::default();
        for effect in self
            .ecs_effects
            .values()
            .filter(|effect| effect.scan.as_deref() == Some(scan.id.as_str()))
        {
            if effect.at > at {
                continue;
            }
            let a = effect.address;
            accesses[crate::ecs::EcsState::index(a)].insert((a.bank, a.row, a.column));
        }
        (
            crate::ecs::ScanView {
                id: scan.id.clone(),
                start: scan.start,
                deadline: scan.deadline,
                accesses_required: scan.accesses_required,
                accesses_seen: std::array::from_fn(|i| accesses[i].len() as u64),
                refab_count: std::array::from_fn(|pc| dependencies[pc].len() as u64),
                refab_dependencies: dependencies,
                modes: scan.modes,
                suspended_since,
                suspension_dependency,
                status: scan.status.clone(),
                owner: Responsibility::Controller,
                evidence: scan.evidence.clone(),
            },
            suspended,
        )
    }
}
