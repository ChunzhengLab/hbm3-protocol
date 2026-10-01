//! Shared logical facts for the fixed-clock data path. No command decoding or
//! JEDEC timing formulas live here; producers declare bounds and consumers ask
//! for capabilities. Pin producers declare shared physical edge obligations here.
use crate::{
    Result,
    config::TransferFailurePolicy,
    data_trust::{WriteFault, WriteFaultKind},
    device::BankKey,
    memory::{Beat, BurstAddress},
    response::ObligationRef,
    response::{ExecutionResult, Failure},
    types::SimTime,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum FactKey {
    DataStart,
    DataEnd,
    RowCloseReady,
    RowCloseFallingReady,
    ReadSameGroupReady,
    ReadOtherGroupReady,
    PowerDownReady,
    SelfRefreshReady,
    AutoPrechargeStart,
    AutoPrechargeDone,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FactRef {
    pub operation: String,
    pub fact: FactKey,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RuleRef {
    pub rule: String,
    pub source: String,
}
impl RuleRef {
    pub(crate) fn new(rule: &str, source: &str) -> Self {
        Self {
            rule: rule.into(),
            source: source.into(),
        }
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Status {
    Planned,
    Confirmed,
    Failed { reason: String },
    Cancelled { at: SimTime, reason: String },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Dependency {
    Fact(FactKey),
    Obligation(u8),
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Fact {
    pub at: SimTime,
    pub status: Status,
    pub dependencies: Vec<Dependency>,
    pub evidence: RuleRef,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Responsibility {
    Controller,
    Device,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Obligation {
    pub index: u8,
    /// Inclusive, exact logical beat slot. The deadline audit runs after input.
    pub at: SimTime,
    pub owner: Responsibility,
    pub status: Status,
    pub supplied: Option<Beat>,
    pub failure: Option<WriteFault>,
    pub input_evidence: Option<crate::data_trust::DataEvidence>,
    pub evidence: RuleRef,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Capability {
    CloseRow,
    ReadColumn,
    PowerDown,
    SelfRefresh,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Scope {
    Channel,
    Dword(u8),
    Bank(BankKey),
    SameGroup(BankKey),
    OtherGroupInPc(BankKey),
}
impl Scope {
    fn matches(self, target: Option<BankKey>) -> bool {
        match (self, target) {
            (Self::Channel, _) => true,
            (Self::Dword(pc), Some(b)) => pc == b.pc,
            (Self::Bank(a), Some(b)) => a == b,
            (Self::SameGroup(a), Some(b)) => {
                a.pc == b.pc && a.sid == b.sid && a.bank / 4 == b.bank / 4
            }
            (Self::OtherGroupInPc(a), Some(b)) => {
                a.pc == b.pc && (a.sid != b.sid || a.bank / 4 != b.bank / 4)
            }
            _ => false,
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Edge {
    Rising,
    Falling,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Restriction {
    pub capability: Capability,
    pub scope: Scope,
    pub bound: FactKey,
    pub falling_bound: Option<FactKey>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Requirement {
    pub capability: Capability,
    pub target: Option<BankKey>,
    pub at: SimTime,
    pub edge: Edge,
    /// A scheduled effect may depend on outstanding input obligations. The
    /// dependency must be confirmed when the effect actually executes.
    pub forecast: bool,
    pub evidence: RuleRef,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ResourceClaim {
    pub pc: u8,
    /// Half-open logical DQ interval; adjacent bursts are compatible.
    pub start: FactKey,
    pub end: FactKey,
    pub evidence: RuleRef,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModeSnapshot {
    pub ck_fs: u64,
    pub clock_epoch: u64,
    pub pl_cycles: u64,
    pub wl_cycles: u64,
    pub rl_cycles: u64,
    pub wr_cycles: u64,
    pub ras_cycles: u64,
    pub rtp_cycles: u64,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ScheduledClose {
    pub bank: BankKey,
    pub start: FactKey,
    pub completion: FactKey,
    pub dependencies: Vec<FactRef>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct OperationPlan {
    pub id: String,
    pub start: SimTime,
    pub decode_complete: SimTime,
    pub address: BurstAddress,
    pub mode: ModeSnapshot,
    pub facts: BTreeMap<FactKey, Fact>,
    pub resources: Vec<ResourceClaim>,
    pub obligations: Vec<Obligation>,
    pub restrictions: Vec<Restriction>,
    pub requirements: Vec<Requirement>,
    pub scheduled_close: Option<ScheduledClose>,
    /// Reset cancels this operation's remaining work, preserving past evidence.
    pub cancellation: Option<(SimTime, String)>,
    pub physical_failures: Vec<crate::write_strobe::PhysicalWriteFault>,
}
impl OperationPlan {
    pub fn fact(&self, key: FactKey) -> &Fact {
        &self.facts[&key]
    }
    pub fn is_write(&self) -> bool {
        self.obligations[0].owner == Responsibility::Controller
    }
    pub fn data_pending(&self) -> bool {
        self.cancellation.is_none() && self.obligations.iter().any(|o| o.status == Status::Planned)
    }
    pub(crate) fn add_fact(
        &mut self,
        key: FactKey,
        at: u64,
        dependencies: Vec<Dependency>,
        evidence: RuleRef,
    ) {
        self.facts.insert(
            key,
            Fact {
                at: SimTime(at),
                status: Status::Planned,
                dependencies,
                evidence,
            },
        );
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EvaluationStatus {
    Allowed,
    BlockedUntil,
    NeedsAction,
    Indeterminate,
}
/// Outstanding controller evidence, resolved from the same obligations used by
/// execution. A physical sample replaces its logical beat in this explanation;
/// it is not a second independently fulfillable obligation.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PendingInput {
    Beat {
        obligation: ObligationRef,
        at: SimTime,
        evidence: RuleRef,
    },
    PhysicalEdge(PhysicalEdgeObligation),
    PhysicalSample(PhysicalWriteSampleView),
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Blocker {
    pub status: EvaluationStatus,
    pub candidate: String,
    pub producer: FactRef,
    pub scope: Scope,
    pub rule: RuleRef,
    pub producer_rule: RuleRef,
    pub actual: SimTime,
    pub required: SimTime,
    pub earliest_start: Option<SimTime>,
    pub detail: String,
    pub failures: Vec<WriteFault>,
    pub physical_failures: Vec<crate::write_strobe::PhysicalWriteFault>,
    pub pending_inputs: Vec<PendingInput>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Evaluation {
    pub status: EvaluationStatus,
    pub blockers: Vec<Blocker>,
    pub checked_facts: Vec<FactRef>,
    /// Conditional lower bound for this subset of constraints, never a promise
    /// that the complete command (state, slots, other timings) can execute.
    pub conditional_earliest: Option<SimTime>,
}
impl Evaluation {
    pub(crate) fn allowed() -> Self {
        Self {
            status: EvaluationStatus::Allowed,
            blockers: vec![],
            checked_facts: vec![],
            conditional_earliest: None,
        }
    }
    fn push(&mut self, blocker: Blocker) {
        if let Some(at) = blocker.earliest_start {
            self.conditional_earliest =
                Some(self.conditional_earliest.map_or(at, |old| old.max(at)));
        }
        self.blockers.push(blocker);
        self.status = if self
            .blockers
            .iter()
            .any(|b| b.status == EvaluationStatus::NeedsAction)
        {
            EvaluationStatus::NeedsAction
        } else if self
            .blockers
            .iter()
            .any(|b| b.status == EvaluationStatus::Indeterminate)
        {
            EvaluationStatus::Indeterminate
        } else {
            EvaluationStatus::BlockedUntil
        };
    }
    pub(crate) fn require_allowed(&self) -> Result<()> {
        if self.blockers.is_empty() {
            return Ok(());
        }
        Err(self
            .blockers
            .iter()
            .map(|b| {
                format!(
                    "{}: {} reference={}:{:?} actual_fs={} earliest_fs={}; {}; {} / {}",
                    b.rule.rule,
                    b.candidate,
                    b.producer.operation,
                    b.producer.fact,
                    b.actual.0,
                    b.required.0,
                    b.detail,
                    b.rule.source,
                    b.producer_rule.source
                )
            })
            .collect::<Vec<_>>()
            .join("; "))
    }
}

/// One physical edge can satisfy several compatible train members. Its status
/// is stored once, independently of the logical beat confirmation frontier.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PhysicalEdgeObligation {
    pub pc: u8,
    pub at: SimTime,
    pub edge: crate::pins::Edge,
    pub operations: Vec<String>,
    pub owner: Responsibility,
    pub status: Status,
    pub confirmed_at: Option<SimTime>,
    pub evidence: RuleRef,
}

/// A physical window binds the existing logical beat obligation. There is no
/// second mutable beat status: confirmation/failure comes from that obligation.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PhysicalWriteSample {
    pub pc: u8,
    pub operation: String,
    pub index: u8,
    pub at: SimTime,
    pub setup_fs: u64,
    pub hold_until: SimTime,
    pub evidence: RuleRef,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PhysicalSampleState {
    WaitingForEdge,
    Holding,
    Complete(Status),
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PhysicalWriteSampleView {
    pub window: PhysicalWriteSample,
    pub state: PhysicalSampleState,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub(crate) struct Ledger {
    operations: BTreeMap<String, OperationPlan>,
    physical_edges: BTreeMap<(u8, SimTime), PhysicalEdgeObligation>,
    physical_samples: BTreeMap<(String, u8), PhysicalWriteSample>,
}
impl Ledger {
    fn sample_view(&self, window: &PhysicalWriteSample) -> PhysicalWriteSampleView {
        let obligation = &self.operations[&window.operation].obligations[window.index as usize];
        let state = if obligation.status != Status::Planned {
            PhysicalSampleState::Complete(obligation.status.clone())
        } else if self.physical_edges[&(window.pc, window.at)].status == Status::Confirmed {
            PhysicalSampleState::Holding
        } else {
            PhysicalSampleState::WaitingForEdge
        };
        PhysicalWriteSampleView {
            window: window.clone(),
            state,
        }
    }
    pub fn next_physical_edge(&self, pc: u8) -> Option<(SimTime, crate::pins::Edge)> {
        self.physical_edges
            .values()
            .find(|o| o.pc == pc && o.status == Status::Planned)
            .map(|o| (o.at, o.edge))
    }
    pub fn physical_sample_views(&self) -> Vec<PhysicalWriteSampleView> {
        self.physical_samples
            .values()
            .map(|window| self.sample_view(window))
            .collect()
    }
    pub fn next_physical_deadline(&self) -> Option<SimTime> {
        self.physical_edges
            .values()
            .filter(|o| o.status == Status::Planned)
            .map(|o| o.at)
            .chain(self.physical_samples.values().filter_map(|window| {
                let obligation =
                    &self.operations[&window.operation].obligations[window.index as usize];
                (obligation.status == Status::Planned
                    && self.physical_edges[&(window.pc, window.at)].status == Status::Confirmed)
                    .then_some(window.hold_until)
            }))
            .min()
    }
    pub fn physical_edges(&self) -> impl Iterator<Item = &PhysicalEdgeObligation> {
        self.physical_edges.values()
    }
    pub fn declare_physical_edges(
        &mut self,
        pc: u8,
        declaration: crate::write_strobe::WriteEdgeDeclaration,
    ) -> Result<()> {
        let plan = self.get(&declaration.operation)?;
        if !plan.is_write() || plan.address.pc != pc || plan.cancellation.is_some() {
            return Err("internal: physical declaration has no active WRITE target".into());
        }
        if declaration.edges.len() != 16 || declaration.edges.windows(2).any(|w| w[0].0 >= w[1].0) {
            return Err("internal: malformed physical WRITE declaration".into());
        }
        if declaration.samples.len() != 8 {
            return Err("internal: incomplete physical WRITE sample declaration".into());
        }
        for (index, sample) in declaration.samples.iter().enumerate() {
            if sample.index as usize != index
                || sample.at != plan.obligations[index].at
                || sample.setup_fs == 0
                || sample.hold_until <= sample.at
                || !declaration.edges.iter().any(|(at, _)| *at == sample.at)
                || self
                    .physical_samples
                    .contains_key(&(declaration.operation.clone(), sample.index))
            {
                return Err(
                    "internal: physical sample is not bound to its logical WRITE slot".into(),
                );
            }
        }
        for (at, edge) in &declaration.edges {
            if let Some(old) = self.physical_edges.get(&(pc, *at))
                && (old.edge != *edge
                    || old.status != Status::Planned
                    || old.operations.contains(&declaration.operation))
            {
                return Err("internal: incompatible or closed physical edge declaration".into());
            }
        }
        for sample in declaration.samples {
            self.physical_samples.insert(
                (declaration.operation.clone(), sample.index),
                PhysicalWriteSample {
                    pc,
                    operation: declaration.operation.clone(),
                    index: sample.index,
                    at: sample.at,
                    setup_fs: sample.setup_fs,
                    hold_until: sample.hold_until,
                    evidence: RuleRef::new("WRITE-tDIVW", &declaration.source),
                },
            );
        }
        for (at, edge) in declaration.edges {
            let entry =
                self.physical_edges
                    .entry((pc, at))
                    .or_insert_with(|| PhysicalEdgeObligation {
                        pc,
                        at,
                        edge,
                        operations: vec![],
                        owner: Responsibility::Controller,
                        status: Status::Planned,
                        confirmed_at: None,
                        evidence: RuleRef::new("WRITE-WDQS-train", &declaration.source),
                    });
            entry.operations.push(declaration.operation.clone());
            entry.operations.sort();
        }
        Ok(())
    }
    pub fn confirm_physical_edge(
        &mut self,
        pc: u8,
        at: SimTime,
        edge: crate::pins::Edge,
    ) -> Result<()> {
        let obligation = self
            .physical_edges
            .get_mut(&(pc, at))
            .ok_or("internal: undeclared physical WRITE edge")?;
        if obligation.status != Status::Planned || obligation.edge != edge {
            return Err("internal: invalid physical WRITE confirmation".into());
        }
        obligation.status = Status::Confirmed;
        obligation.confirmed_at = Some(at);
        Ok(())
    }
    fn physical_pending(&self, id: &str) -> bool {
        self.physical_edges
            .values()
            .any(|o| o.status == Status::Planned && o.operations.iter().any(|member| member == id))
    }
    pub fn plans(&self) -> impl Iterator<Item = &OperationPlan> {
        self.operations.values()
    }
    pub fn get(&self, id: &str) -> Result<&OperationPlan> {
        self.operations
            .get(id)
            .ok_or_else(|| format!("missing operation plan {id}"))
    }
    pub fn active_data(&self) -> Vec<String> {
        self.plans()
            .filter(|p| p.data_pending())
            .map(|p| p.id.clone())
            .collect()
    }
    pub fn pending_close_until(&self, bank: BankKey) -> Option<u64> {
        self.plans()
            .filter(|p| p.cancellation.is_none())
            .filter_map(|p| {
                let close = p.scheduled_close.as_ref()?;
                let done = p.fact(close.completion);
                (close.bank == bank && done.status != Status::Confirmed).then_some(done.at.0)
            })
            .max()
    }
    /// Can a committed internal effect be projected without inventing future
    /// controller evidence? Follow both local and cross-operation AP inputs.
    pub fn projection_status(&self, reference: &FactRef, now: SimTime) -> Result<EvaluationStatus> {
        let plan = self.get(&reference.operation)?;
        let fact = plan.fact(reference.fact);
        if plan.cancellation.is_some() || Self::failed_dependency(plan, reference.fact).is_some() {
            return Ok(EvaluationStatus::NeedsAction);
        }
        if fact.status == Status::Confirmed {
            return Ok(EvaluationStatus::Allowed);
        }
        if self.pending_input(plan, reference.fact) || fact.at <= now {
            return Ok(EvaluationStatus::Indeterminate);
        }
        if matches!(
            reference.fact,
            FactKey::AutoPrechargeStart | FactKey::AutoPrechargeDone
        ) && let Some(close) = &plan.scheduled_close
        {
            let mut result = EvaluationStatus::Allowed;
            for dependency in &close.dependencies {
                let status = self.projection_status(dependency, now)?;
                if status == EvaluationStatus::NeedsAction {
                    return Ok(status);
                }
                if status != EvaluationStatus::Allowed {
                    result = status;
                }
            }
            return Ok(result);
        }
        Ok(EvaluationStatus::Allowed)
    }
    pub fn evaluate(
        &self,
        id: &str,
        start: SimTime,
        now: SimTime,
        requirements: &[Requirement],
        resources: &[ResourceClaim],
        candidate: Option<&OperationPlan>,
    ) -> Result<Evaluation> {
        let mut result = Evaluation::allowed();
        for old in self.plans().filter(|p| p.cancellation.is_none()) {
            for request in requirements {
                for restriction in &old.restrictions {
                    if restriction.capability != request.capability
                        || !restriction.scope.matches(request.target)
                    {
                        continue;
                    }
                    let key = if request.edge == Edge::Falling {
                        restriction.falling_bound.unwrap_or(restriction.bound)
                    } else {
                        restriction.bound
                    };
                    let bound = old.fact(key);
                    let reference = FactRef {
                        operation: old.id.clone(),
                        fact: key,
                    };
                    if !result.checked_facts.contains(&reference) {
                        result.checked_facts.push(reference.clone());
                    }
                    let (status, detail) = if let Some(reason) = Self::failed_dependency(old, key) {
                        (EvaluationStatus::NeedsAction, reason)
                    } else if !request.forecast && self.pending_input(old, key) {
                        (
                            EvaluationStatus::Indeterminate,
                            "controller evidence is still pending".to_string(),
                        )
                    } else if request.at < bound.at {
                        (
                            EvaluationStatus::BlockedUntil,
                            "minimum capability bound".to_string(),
                        )
                    } else if request.at <= now && bound.status != Status::Confirmed {
                        (
                            EvaluationStatus::Indeterminate,
                            "required fact has not been confirmed".into(),
                        )
                    } else {
                        continue;
                    };
                    result.push(Blocker {
                        status,
                        candidate: id.into(),
                        producer: FactRef {
                            operation: old.id.clone(),
                            fact: key,
                        },
                        scope: restriction.scope,
                        rule: request.evidence.clone(),
                        producer_rule: bound.evidence.clone(),
                        actual: request.at,
                        required: bound.at,
                        earliest_start: if request.at < bound.at {
                            Some(SimTime(
                                start
                                    .0
                                    .checked_add(bound.at.0 - request.at.0)
                                    .ok_or("time overflow")?,
                            ))
                        } else {
                            None
                        },
                        detail,
                        failures: self.fact_failures(&reference)?,
                        physical_failures: self.fact_physical_failures(&reference)?,
                        pending_inputs: self.pending_inputs(&reference)?,
                    });
                }
            }
            if let Some(candidate) = candidate {
                for new in resources {
                    for claim in &old.resources {
                        let (a, b) = (candidate.fact(new.start).at, candidate.fact(new.end).at);
                        let (c, d) = (old.fact(claim.start).at, old.fact(claim.end).at);
                        if new.pc == claim.pc && a < d && c < b {
                            result.push(Blocker {
                                status: EvaluationStatus::BlockedUntil,
                                candidate: id.into(),
                                producer: FactRef {
                                    operation: old.id.clone(),
                                    fact: claim.end,
                                },
                                scope: Scope::Dword(new.pc),
                                rule: new.evidence.clone(),
                                producer_rule: claim.evidence.clone(),
                                actual: a,
                                required: d,
                                earliest_start: Some(SimTime(
                                    start.0.checked_add(d.0 - a.0).ok_or("time overflow")?,
                                )),
                                detail: format!(
                                    "DWORD data window conflict on PC{}; half-open intervals",
                                    new.pc
                                ),
                                failures: self.fact_failures(&FactRef {
                                    operation: old.id.clone(),
                                    fact: claim.end,
                                })?,
                                physical_failures: self.fact_physical_failures(&FactRef {
                                    operation: old.id.clone(),
                                    fact: claim.end,
                                })?,
                                pending_inputs: self.pending_inputs(&FactRef {
                                    operation: old.id.clone(),
                                    fact: claim.end,
                                })?,
                            });
                        }
                    }
                }
            }
        }
        Ok(result)
    }
    fn failed_dependency(plan: &OperationPlan, key: FactKey) -> Option<String> {
        let fact = plan.fact(key);
        if !plan.physical_failures.is_empty() {
            return Some("physical WRITE contract failed".into());
        }
        if let Status::Failed { reason } = &fact.status {
            return Some(reason.clone());
        }
        for dep in &fact.dependencies {
            match dep {
                Dependency::Fact(k) => {
                    if let Some(reason) = Self::failed_dependency(plan, *k) {
                        return Some(reason);
                    }
                }
                Dependency::Obligation(i) => {
                    if let Status::Failed { reason } = &plan.obligations[*i as usize].status {
                        return Some(reason.clone());
                    }
                }
            }
        }
        None
    }
    fn pending_input(&self, plan: &OperationPlan, key: FactKey) -> bool {
        if !matches!(key, FactKey::DataStart | FactKey::DataEnd) && self.physical_pending(&plan.id)
        {
            return true;
        }
        plan.fact(key)
            .dependencies
            .iter()
            .any(|dependency| match dependency {
                Dependency::Fact(key) => self.pending_input(plan, *key),
                Dependency::Obligation(index) => {
                    let obligation = &plan.obligations[*index as usize];
                    obligation.owner == Responsibility::Controller
                        && obligation.status == Status::Planned
                }
            })
    }
    fn pending_inputs(&self, reference: &FactRef) -> Result<Vec<PendingInput>> {
        let mut inputs = vec![];
        self.collect_pending_inputs(reference, &mut vec![], &mut inputs)?;
        Ok(inputs)
    }
    fn collect_pending_inputs(
        &self,
        reference: &FactRef,
        visited: &mut Vec<FactRef>,
        inputs: &mut Vec<PendingInput>,
    ) -> Result<()> {
        if visited.contains(reference) {
            return Ok(());
        }
        visited.push(reference.clone());
        let plan = self.get(&reference.operation)?;
        if plan.cancellation.is_some() || plan.fact(reference.fact).status == Status::Confirmed {
            return Ok(());
        }
        let mut push = |input| {
            if !inputs.contains(&input) {
                inputs.push(input);
            }
        };
        if !matches!(reference.fact, FactKey::DataStart | FactKey::DataEnd) {
            for edge in self
                .physical_edges
                .values()
                .filter(|edge| edge.status == Status::Planned && edge.operations.contains(&plan.id))
            {
                push(PendingInput::PhysicalEdge(edge.clone()));
            }
        }
        for dependency in &plan.fact(reference.fact).dependencies {
            if let Dependency::Obligation(index) = dependency {
                let obligation = &plan.obligations[*index as usize];
                if obligation.owner == Responsibility::Controller
                    && obligation.status == Status::Planned
                {
                    push(
                        if let Some(window) = self.physical_samples.get(&(plan.id.clone(), *index))
                        {
                            PendingInput::PhysicalSample(self.sample_view(window))
                        } else {
                            PendingInput::Beat {
                                obligation: ObligationRef {
                                    operation: plan.id.clone(),
                                    index: *index,
                                },
                                at: obligation.at,
                                evidence: obligation.evidence.clone(),
                            }
                        },
                    );
                }
            }
        }
        for dependency in &plan.fact(reference.fact).dependencies {
            if let Dependency::Fact(fact) = dependency {
                self.collect_pending_inputs(
                    &FactRef {
                        operation: plan.id.clone(),
                        fact: *fact,
                    },
                    visited,
                    inputs,
                )?;
            }
        }
        if let Some(close) = &plan.scheduled_close
            && close.start == reference.fact
        {
            for dependency in &close.dependencies {
                self.collect_pending_inputs(dependency, visited, inputs)?;
            }
        }
        Ok(())
    }
    pub fn commit(&mut self, plan: OperationPlan) -> Result<()> {
        if self.operations.contains_key(&plan.id) {
            return Err("duplicate operation plan".into());
        }
        self.operations.insert(plan.id.clone(), plan);
        Ok(())
    }
    /// Digital continuation receives distinct slots independently. Unknown
    /// identity/address has no scoped recovery contract and aborts preparation.
    /// A duplicate of an already confirmed slot never rewrites past evidence.
    pub fn receive_batch<'a>(
        &mut self,
        at: SimTime,
        inputs: impl IntoIterator<Item = (&'a str, u8, Beat)>,
        policy: TransferFailurePolicy,
    ) -> ExecutionResult<Vec<Failure>> {
        let inputs: Vec<_> = inputs.into_iter().collect();
        let mut groups: BTreeMap<(&str, u8), Vec<Beat>> = BTreeMap::new();
        for (id, index, beat) in inputs {
            groups.entry((id, index)).or_default().push(beat);
        }
        let mut valid = vec![];
        let mut failures = vec![];
        for ((id, index), beats) in groups {
            let plan = self.operations.get(id).ok_or_else(|| {
                Failure::unbound_input(
                    "write beat has no accepted WRITE; no target recovery contract",
                )
            })?;
            let obligation = plan.obligations.get(index as usize).ok_or_else(|| {
                Failure::unbound_input("unexpected write beat index; no target recovery contract")
            })?;
            if !plan.is_write() || plan.cancellation.is_some() {
                return Err(Failure::unbound_input(
                    "write evidence has no active WRITE target",
                ));
            }
            if obligation.status != Status::Planned {
                failures.push(Failure::terminal_write(format!("unexpected write evidence for terminal obligation {id}:beat{index}; prior result retained"), obligation.failure.clone()));
                continue;
            }
            let kind = if obligation.at != at {
                Some(WriteFaultKind::Mistimed)
            } else if beats.len() != 1 || obligation.supplied.is_some() {
                Some(WriteFaultKind::Duplicate)
            } else {
                None
            };
            if let Some(kind) = kind {
                failures.push(Failure::invalid_write(
                    format!(
                        "{}; obligation={id}:beat{index}",
                        match kind {
                            WriteFaultKind::Duplicate => "duplicate write beat within input batch",
                            WriteFaultKind::Mistimed => "mistimed write beat",
                            WriteFaultKind::Missing => "missing write beat",
                            WriteFaultKind::Strobe => "failed WRITE strobe",
                            WriteFaultKind::Sampling => "failed WRITE sampling window",
                        }
                    ),
                    WriteFault {
                        obligation: ObligationRef {
                            operation: id.into(),
                            index,
                        },
                        kind,
                        expected_at: obligation.at,
                        detected_at: at,
                        physical: None,
                        sampling: vec![],
                    },
                ));
            } else {
                valid.push((id, index, beats[0]));
            }
        }
        if failures.is_empty() || policy == TransferFailurePolicy::InvalidateBeatAndContinue {
            for (id, index, beat) in valid {
                self.operations.get_mut(id).unwrap().obligations[index as usize].supplied =
                    Some(beat);
            }
        }
        Ok(failures)
    }
    pub fn receive_sampled_batch(
        &mut self,
        at: SimTime,
        beats: &[crate::write_strobe::ReceivedWriteBeat],
        policy: TransferFailurePolicy,
    ) -> ExecutionResult<Vec<Failure>> {
        // Preserve physical sampling causes before projection into logical data.
        // Validate all metadata before the logical receipt transaction commits.
        let mut evidence = vec![];
        for beat in beats {
            if let Some(window) = self
                .physical_samples
                .get(&(beat.input.transfer.clone(), beat.input.index))
                && (beat.at != window.at
                    || beat.confirmed_at != window.hold_until
                    || self.physical_edges[&(window.pc, window.at)].status != Status::Confirmed)
            {
                return Err(Failure::internal(
                    "internal: sampled WRITE does not fulfill its declared physical window",
                ));
            }
            if beat.at != at
                || beat
                    .lane_reports
                    .iter()
                    .any(|r| r.sampled_at != at || r.finalized_at != beat.confirmed_at)
            {
                return Err(Failure::internal(
                    "internal: sampled WRITE evidence has inconsistent frontiers",
                ));
            }
            evidence.push(
                crate::data_trust::DataEvidence::sampled(
                    !beat.input.beat.known_mask,
                    &beat.lane_reports,
                )
                .map_err(Failure::internal)?,
            );
        }
        let mut failures = self.receive_batch(
            at,
            beats
                .iter()
                .map(|b| (b.input.transfer.as_str(), b.input.index, b.input.beat)),
            policy,
        )?;
        for (beat, evidence) in beats.iter().zip(evidence) {
            let obligation = &mut self
                .operations
                .get_mut(&beat.input.transfer)
                .unwrap()
                .obligations[beat.input.index as usize];
            if obligation.status == Status::Planned
                && obligation.supplied.is_some()
                && !evidence.unknown.is_empty()
            {
                obligation.input_evidence = Some(evidence.clone());
            }
            let timing_faults: Vec<_> = beat
                .lane_reports
                .iter()
                .filter(|r| {
                    r.faults.iter().any(|f| {
                        matches!(
                            f,
                            crate::sampling::SampleFault::Setup { .. }
                                | crate::sampling::SampleFault::Hold { .. }
                        )
                    })
                })
                .cloned()
                .collect();
            if obligation.status == Status::Planned
                && obligation.supplied.is_some()
                && !timing_faults.is_empty()
            {
                let fault = WriteFault {
                    obligation: ObligationRef {
                        operation: beat.input.transfer.clone(),
                        index: beat.input.index,
                    },
                    kind: WriteFaultKind::Sampling,
                    expected_at: beat.at,
                    detected_at: beat.confirmed_at,
                    physical: None,
                    sampling: timing_faults,
                };
                let mut metadata = evidence;
                metadata.protocol_failures.push(fault.clone());
                let mut failure = Failure::invalid_write(
                    "invalid WRITE DQ setup/hold evidence; confirmed unaffected lanes retained",
                    fault,
                );
                failure.confirmed_data = Some(Box::new((beat.input.beat, metadata)));
                failures.push(failure);
            }
        }
        Ok(failures)
    }
    pub fn operation_failures(&self, id: &str) -> Result<Vec<WriteFault>> {
        Ok(self
            .get(id)?
            .obligations
            .iter()
            .filter_map(|o| o.failure.clone())
            .collect())
    }
    /// Reconstruct the exact causal roots through the same dependency graph
    /// used by projection and confirmation, including cross-operation AP.
    pub fn fact_failures(&self, reference: &FactRef) -> Result<Vec<WriteFault>> {
        let plan = self.get(&reference.operation)?;
        let mut failures = vec![];
        for dependency in &plan.fact(reference.fact).dependencies {
            let roots = match dependency {
                Dependency::Obligation(index) => plan.obligations[*index as usize]
                    .failure
                    .clone()
                    .into_iter()
                    .collect(),
                Dependency::Fact(fact) => self.fact_failures(&FactRef {
                    operation: reference.operation.clone(),
                    fact: *fact,
                })?,
            };
            for fault in roots {
                if !failures.contains(&fault) {
                    failures.push(fault);
                }
            }
        }
        if let Some(close) = &plan.scheduled_close
            && close.start == reference.fact
        {
            for dependency in &close.dependencies {
                for fault in self.fact_failures(dependency)? {
                    if !failures.contains(&fault) {
                        failures.push(fault);
                    }
                }
            }
        }
        Ok(failures)
    }
    pub fn fulfill(&mut self, id: &str, index: u8, at: SimTime) -> ExecutionResult<Option<Beat>> {
        let plan = self
            .operations
            .get_mut(id)
            .ok_or_else(|| Failure::internal("internal: missing obligation operation"))?;
        let obligation = plan
            .obligations
            .get_mut(index as usize)
            .ok_or_else(|| Failure::internal("internal: invalid obligation index"))?;
        if obligation.at != at
            || obligation.status != Status::Planned
            || plan.cancellation.is_some()
        {
            return Err(Failure::internal("internal: invalid obligation audit"));
        }
        if obligation.owner == Responsibility::Controller && obligation.supplied.is_none() {
            let mut failure = Failure::missing_input(format!(
                "missing BL8 beat {index} for {id}; obligation={id}:beat{index}; {}",
                obligation.evidence.source
            ));
            failure.write_fault = Some(Box::new(WriteFault {
                obligation: ObligationRef {
                    operation: id.into(),
                    index,
                },
                kind: WriteFaultKind::Missing,
                expected_at: obligation.at,
                detected_at: at,
                physical: None,
                sampling: vec![],
            }));
            return Err(failure);
        }
        obligation.status = Status::Confirmed;
        Ok(obligation.supplied.take())
    }
    pub fn confirm(&mut self, id: &str, key: FactKey, at: SimTime) -> Result<()> {
        if !matches!(key, FactKey::DataStart | FactKey::DataEnd) && self.physical_pending(id) {
            return Err("internal: milestone has unconfirmed physical WRITE obligation".into());
        }
        if let Some(close) = self.get(id)?.scheduled_close.as_ref()
            && close.start == key
        {
            for dependency in &close.dependencies {
                if self
                    .get(&dependency.operation)?
                    .fact(dependency.fact)
                    .status
                    != Status::Confirmed
                {
                    return Err(format!(
                        "internal: {id}:{key:?} has unconfirmed prior fact {dependency:?}"
                    ));
                }
            }
        }
        let plan = self
            .operations
            .get_mut(id)
            .ok_or("internal: missing milestone operation")?;
        let fact = plan.fact(key);
        if fact.at != at || fact.status != Status::Planned || plan.cancellation.is_some() {
            return Err("internal: invalid milestone completion".into());
        }
        for dependency in &fact.dependencies {
            let status = match dependency {
                Dependency::Fact(key) => &plan.fact(*key).status,
                Dependency::Obligation(index) => &plan.obligations[*index as usize].status,
            };
            if *status != Status::Confirmed {
                return Err(format!(
                    "internal: {id}:{key:?} has unconfirmed dependency {dependency:?}"
                ));
            }
        }
        plan.facts.get_mut(&key).unwrap().status = Status::Confirmed;
        Ok(())
    }
    /// Accepted obligations fail outside candidate rollback. Their dependent
    /// milestones cannot become confirmed merely because time passes.
    pub fn fail_obligation(&mut self, fault: WriteFault, reason: &str) -> Result<Vec<FactRef>> {
        let plan = self
            .operations
            .get_mut(&fault.obligation.operation)
            .ok_or("internal: failure without an operation")?;
        let index = fault.obligation.index;
        let obligation = plan
            .obligations
            .get_mut(index as usize)
            .ok_or("internal: failure without an obligation")?;
        if obligation.status != Status::Planned || obligation.owner != Responsibility::Controller {
            return Err("internal: attempt to fail terminal or device-owned obligation".into());
        }
        obligation.failure = Some(fault);
        obligation.supplied = None;
        plan.obligations[index as usize].status = Status::Failed {
            reason: reason.into(),
        };
        Ok(self.propagate_failures(reason))
    }
    fn propagate_failures(&mut self, reason: &str) -> Vec<FactRef> {
        let mut affected = vec![];
        loop {
            let mut failed = vec![];
            for plan in self.plans().filter(|p| p.cancellation.is_none()) {
                for (&key, fact) in &plan.facts {
                    if fact.status != Status::Planned {
                        continue;
                    }
                    let prior_failed = plan.scheduled_close.as_ref().is_some_and(|close| {
                        close.start == key
                            && close.dependencies.iter().any(|dependency| {
                                Self::failed_dependency(
                                    &self.operations[&dependency.operation],
                                    dependency.fact,
                                )
                                .is_some()
                            })
                    });
                    if prior_failed || Self::failed_dependency(plan, key).is_some() {
                        failed.push(FactRef {
                            operation: plan.id.clone(),
                            fact: key,
                        });
                    }
                }
            }
            if failed.is_empty() {
                break;
            }
            for reference in &failed {
                self.operations
                    .get_mut(&reference.operation)
                    .unwrap()
                    .facts
                    .get_mut(&reference.fact)
                    .unwrap()
                    .status = Status::Failed {
                    reason: reason.into(),
                };
            }
            affected.extend(failed);
        }
        affected
    }
    /// Abort unfinished work in the explicitly bounded physical train. Confirmed
    /// facts and beats remain historical facts; confidence is recorded separately.
    pub fn fail_physical(
        &mut self,
        fault: &crate::write_strobe::PhysicalWriteFault,
    ) -> Result<(Vec<WriteFault>, Vec<FactRef>)> {
        if fault.operations.is_empty() {
            return Err("internal: physical fault has no operation scope".into());
        }
        for id in &fault.operations {
            let plan = self.get(id)?;
            if !plan.is_write() || plan.cancellation.is_some() {
                return Err("internal: physical fault refers to an inactive WRITE".into());
            }
        }
        let reason = format!(
            "physical WRITE {:?} detected at {} fs",
            fault.kind, fault.detected_at.0
        );
        let mut obligations = vec![];
        let mut facts = vec![];
        for edge in self.physical_edges.values_mut() {
            if edge.status == Status::Planned
                && edge
                    .operations
                    .iter()
                    .any(|id| fault.operations.contains(id))
            {
                edge.status = Status::Failed {
                    reason: reason.clone(),
                };
            }
        }
        for id in &fault.operations {
            let plan = self.operations.get_mut(id).unwrap();
            plan.physical_failures.push(fault.clone());
            for o in &mut plan.obligations {
                if o.status == Status::Planned {
                    let failure = WriteFault {
                        obligation: ObligationRef {
                            operation: id.clone(),
                            index: o.index,
                        },
                        kind: WriteFaultKind::Strobe,
                        expected_at: o.at,
                        detected_at: fault.detected_at,
                        physical: Some(fault.clone()),
                        sampling: vec![],
                    };
                    o.status = Status::Failed {
                        reason: reason.clone(),
                    };
                    o.supplied = None;
                    o.failure = Some(failure.clone());
                    obligations.push(failure);
                }
            }
        }
        facts.extend(self.propagate_failures(&reason));
        Ok((obligations, facts))
    }
    pub fn fact_physical_failures(
        &self,
        reference: &FactRef,
    ) -> Result<Vec<crate::write_strobe::PhysicalWriteFault>> {
        let plan = self.get(&reference.operation)?;
        let mut roots = plan.physical_failures.clone();
        let mut prior: Vec<_> = plan
            .fact(reference.fact)
            .dependencies
            .iter()
            .filter_map(|d| {
                if let Dependency::Fact(fact) = d {
                    Some(FactRef {
                        operation: plan.id.clone(),
                        fact: *fact,
                    })
                } else {
                    None
                }
            })
            .collect();
        if let Some(close) = &plan.scheduled_close
            && close.start == reference.fact
        {
            prior.extend(close.dependencies.clone());
        }
        for dependency in prior {
            for root in self.fact_physical_failures(&dependency)? {
                if !roots.contains(&root) {
                    roots.push(root);
                }
            }
        }
        Ok(roots)
    }
    pub fn cancel_pending(&mut self, at: SimTime, reason: &str) -> Vec<String> {
        let mut cancelled = vec![];
        for edge in self.physical_edges.values_mut() {
            if edge.status == Status::Planned {
                edge.status = Status::Cancelled {
                    at,
                    reason: reason.into(),
                };
            }
        }
        for plan in self
            .operations
            .values_mut()
            .filter(|p| p.cancellation.is_none())
        {
            plan.cancellation = Some((at, reason.into()));
            for status in plan
                .facts
                .values_mut()
                .map(|f| &mut f.status)
                .chain(plan.obligations.iter_mut().map(|o| &mut o.status))
            {
                if *status == Status::Planned {
                    *status = Status::Cancelled {
                        at,
                        reason: reason.into(),
                    };
                }
            }
            cancelled.push(plan.id.clone());
        }
        cancelled
    }
}

#[cfg(test)]
mod physical_tests {
    use super::*;
    use crate::device::{Command, CommandInput, InputBatch, Simulator};

    fn accepted_write() -> (Ledger, crate::write_strobe::WriteEdgeDeclaration) {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        let mut core = Simulator::new(config.validate().unwrap());
        let bank = BankKey {
            pc: 0,
            sid: 0,
            bank: 0,
        };
        for (at, id, command) in [
            (1_000_000, "act", Command::Activate { bank, row: 7 }),
            (13_000_000, "write", Command::Write { bank, column: 3 }),
        ] {
            core.enqueue_batch(InputBatch {
                at: SimTime(at),
                commands: vec![CommandInput {
                    id: id.into(),
                    command,
                }],
                writes: vec![],
            })
            .unwrap();
        }
        core.run_until(SimTime(16_000_000)).unwrap();
        let mut ledger = Ledger::default();
        ledger.commit(core.inspect().operations.remove(0)).unwrap();
        let mut receiver = crate::write_strobe::WriteStrobeReceiver::new(
            "write".into(),
            SimTime(13_000_000),
            crate::write_strobe::WriteStrobeConfig {
                ck: crate::types::SimDuration(1_000_000),
                wl: 4,
                dqss_fs: 0,
                setup: crate::types::SimDuration(10_000),
                hold: crate::types::SimDuration(10_000),
                source: "synthetic train contract".into(),
            },
        )
        .unwrap();
        (ledger, receiver.take_declarations().remove(0))
    }

    #[test]
    fn elapsed_time_and_complete_data_cannot_discharge_missing_postamble() {
        let (mut ledger, declaration) = accepted_write();
        ledger
            .declare_physical_edges(0, declaration.clone())
            .unwrap();
        // Isolate the independent physical obligation from already fulfilled
        // logical data dependencies; neither elapsed time nor logical data
        // provides the final physical edge evidence.
        let plan = ledger.operations.get_mut("write").unwrap();
        for o in &mut plan.obligations {
            o.status = Status::Confirmed;
        }
        for f in plan.facts.values_mut() {
            f.status = Status::Confirmed;
        }
        let bound = plan.fact(FactKey::RowCloseReady).at;
        plan.facts.get_mut(&FactKey::RowCloseReady).unwrap().status = Status::Planned;
        for (at, edge) in declaration.edges.iter().take(15) {
            ledger.confirm_physical_edge(0, *at, *edge).unwrap();
        }
        assert_eq!(
            ledger
                .projection_status(
                    &FactRef {
                        operation: "write".into(),
                        fact: FactKey::RowCloseReady
                    },
                    SimTime(0)
                )
                .unwrap(),
            EvaluationStatus::Indeterminate
        );
        assert_eq!(
            ledger
                .projection_status(
                    &FactRef {
                        operation: "write".into(),
                        fact: FactKey::RowCloseReady
                    },
                    SimTime(bound.0 + 1_000_000)
                )
                .unwrap(),
            EvaluationStatus::Indeterminate
        );
        assert!(
            ledger
                .confirm("write", FactKey::RowCloseReady, bound)
                .is_err()
        );
        let (at, edge) = declaration.edges[15];
        let pending = ledger
            .pending_inputs(&FactRef {
                operation: "write".into(),
                fact: FactKey::RowCloseReady,
            })
            .unwrap();
        assert_eq!(pending.len(), 1);
        assert!(matches!(&pending[0], PendingInput::PhysicalEdge(o)
            if o.at == at && o.edge == edge && o.operations == ["write"]
            && o.status == Status::Planned));
        ledger.confirm_physical_edge(0, at, edge).unwrap();
        ledger
            .confirm("write", FactKey::RowCloseReady, bound)
            .unwrap();
        assert!(ledger.confirm_physical_edge(0, at, edge).is_err());
        assert!(
            ledger
                .pending_inputs(&FactRef {
                    operation: "write".into(),
                    fact: FactKey::RowCloseReady,
                })
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn pending_sample_explains_edge_wait_and_hold_without_duplicate_beat() {
        let (mut ledger, declaration) = accepted_write();
        let window = declaration.samples[0].clone();
        ledger.declare_physical_edges(0, declaration).unwrap();
        let reference = FactRef {
            operation: "write".into(),
            fact: FactKey::RowCloseReady,
        };
        let pending = ledger.pending_inputs(&reference).unwrap();
        assert_eq!(
            pending
                .iter()
                .filter(|p| matches!(p, PendingInput::PhysicalEdge(_)))
                .count(),
            16
        );
        assert_eq!(
            pending
                .iter()
                .filter(|p| matches!(p, PendingInput::PhysicalSample(_)))
                .count(),
            8
        );
        assert!(
            !pending
                .iter()
                .any(|p| matches!(p, PendingInput::Beat { .. }))
        );
        assert!(
            pending
                .iter()
                .any(|p| matches!(p, PendingInput::PhysicalSample(s)
            if s.window.index == 0 && s.state == PhysicalSampleState::WaitingForEdge))
        );
        ledger
            .confirm_physical_edge(0, window.at, crate::pins::Edge::Rising)
            .unwrap();
        let holding = ledger.pending_inputs(&reference).unwrap();
        assert!(
            holding
                .iter()
                .any(|p| matches!(p, PendingInput::PhysicalSample(s)
            if s.window.index == 0 && s.state == PhysicalSampleState::Holding
            && s.window.hold_until == window.hold_until))
        );
        assert!(
            !holding
                .iter()
                .any(|p| matches!(p, PendingInput::PhysicalEdge(e) if e.at == window.at))
        );
        let bytes = crate::snapshot::encode(b"pending", &ledger, "test").unwrap();
        let restored: Ledger = crate::snapshot::decode(b"pending", &bytes, "test").unwrap();
        assert_eq!(restored.pending_inputs(&reference).unwrap(), holding);
        ledger.cancel_pending(window.at, "reset");
        assert!(ledger.pending_inputs(&reference).unwrap().is_empty());
    }

    #[test]
    fn physical_receipt_requires_the_declared_hold_endpoint() {
        let (mut ledger, declaration) = accepted_write();
        let window = declaration.samples[0].clone();
        ledger.declare_physical_edges(0, declaration).unwrap();
        ledger
            .confirm_physical_edge(0, window.at, crate::pins::Edge::Rising)
            .unwrap();
        let mut receipt = crate::write_strobe::ReceivedWriteBeat {
            at: window.at,
            confirmed_at: SimTime(window.hold_until.0 - 1),
            input: crate::device::WriteInput {
                transfer: "write".into(),
                index: 0,
                beat: Beat {
                    value: 0,
                    known_mask: u32::MAX,
                },
            },
            lane_reports: (0..32)
                .map(|lane| crate::sampling::SampleReport {
                    id: format!("0/{lane}"),
                    pin: format!("DQ{lane}"),
                    sampled_at: window.at,
                    finalized_at: SimTime(window.hold_until.0 - 1),
                    value: Some(false),
                    rule: "WRITE-tDIVW".into(),
                    source: "synthetic hold contract".into(),
                    faults: vec![],
                })
                .collect(),
        };
        assert!(
            ledger
                .receive_sampled_batch(window.at, &[receipt.clone()], TransferFailurePolicy::Stop)
                .is_err()
        );
        assert!(
            ledger.get("write").unwrap().obligations[0]
                .supplied
                .is_none()
        );
        receipt.confirmed_at = window.hold_until;
        for report in &mut receipt.lane_reports {
            report.finalized_at = window.hold_until;
        }
        assert!(
            ledger
                .receive_sampled_batch(window.at, &[receipt], TransferFailurePolicy::Stop)
                .unwrap()
                .is_empty()
        );
        ledger.fulfill("write", 0, window.at).unwrap();
        assert_eq!(
            ledger.physical_sample_views()[0].state,
            PhysicalSampleState::Complete(Status::Confirmed)
        );
    }

    #[test]
    fn reset_cancels_physical_tail_without_rewriting_confirmed_prefix() {
        let (mut ledger, declaration) = accepted_write();
        ledger
            .declare_physical_edges(0, declaration.clone())
            .unwrap();
        let (at, edge) = declaration.edges[0];
        ledger.confirm_physical_edge(0, at, edge).unwrap();
        let reset = SimTime(at.0 + 1);
        ledger.cancel_pending(reset, "reset");
        assert_eq!(
            ledger
                .physical_edges()
                .filter(|o| o.status == Status::Confirmed)
                .count(),
            1
        );
        assert_eq!(
            ledger
                .physical_edges()
                .filter(|o| matches!(o.status, Status::Cancelled { at, .. } if at == reset))
                .count(),
            15
        );
        let (at, edge) = declaration.edges[1];
        assert!(ledger.confirm_physical_edge(0, at, edge).is_err());
    }
}
