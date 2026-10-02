//! Scoped execution facts shared by refresh, ECS and self refresh. Producers
//! bind protocol semantics; this ledger only checks lifetime, scope and evidence.
use super::*;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BackgroundKind {
    RefreshAll,
    RefreshBank,
    SelfRefresh,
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
    pub ended_by: Option<String>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct EcsEffectFact {
    pub operation: String,
    pub trigger: String,
    pub at: SimTime,
    pub address: BurstAddress,
    pub status: Status,
    pub binding: EcsBinding,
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
            || completed.0 - started.0 > binding.config.completion_max.value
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
    pub(crate) fn ecs_effects(&self) -> impl Iterator<Item = &EcsEffectFact> {
        self.ecs_effects.values()
    }
    pub(crate) fn background(&self, id: &str) -> Result<&BackgroundFact> {
        self.background
            .get(id)
            .ok_or_else(|| "ECS trigger must be an accepted REFab or SRE execution fact".into())
    }
    pub(crate) fn active_self_refresh(&self) -> Option<&BackgroundFact> {
        self.self_refresh_fact
            .as_ref()
            .and_then(|id| self.background.get(id))
    }
    pub(crate) fn commit_background(&mut self, fact: BackgroundFact) -> Result<()> {
        if self.background.contains_key(&fact.operation) || fact.status != Status::Planned {
            return Err("duplicate or invalid background execution fact".into());
        }
        if fact.suspends_external_refresh {
            if self.self_refresh_fact.is_some() {
                return Err("overlapping channel self-refresh fact".into());
            }
            self.self_refresh_fact = Some(fact.operation.clone());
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
        Ok(true)
    }
    pub(crate) fn confirm_ecs_effect(&mut self, effect: EcsEffectFact) -> Result<()> {
        if self.ecs_effects.contains_key(&effect.operation) {
            return Err("duplicate confirmed ECS effect".into());
        }
        self.ecs_effects.insert(effect.operation.clone(), effect);
        Ok(())
    }
}
