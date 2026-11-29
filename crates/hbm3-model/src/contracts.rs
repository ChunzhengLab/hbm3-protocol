//! Shared logical facts for the fixed-clock data path. No command decoding or
//! JEDEC timing formulas live here; producers declare bounds and consumers ask
//! for capabilities. Pin producers declare shared physical edge obligations here.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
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
use std::collections::{BTreeMap, BTreeSet};

#[path = "background_facts.rs"]
mod background;
pub use background::{BackgroundFact, BackgroundKind, EcsBinding, EcsEffectFact};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum FactKey {
    CandidateRequest,
    InputObserved,
    CommandExecution,
    Configuration,
    InitializationAction,
    TestPortAction,
    ModeProgramming,
    DataStart,
    DataEnd,
    ParityStart,
    ParityEnd,
    WriteParityDisableReady,
    ModeRegisterReady,
    RowCloseReady,
    RowCloseFallingReady,
    ReadSameGroupReady,
    ReadOtherGroupReady,
    PowerDownReady,
    SelfRefreshReady,
    AutoPrechargeStart,
    AutoPrechargeDone,
    /// A fact recorded by the stack container (docs/architecture.md), not by a channel.
    StackFact,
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
    #[serde(default)]
    pub parameters: Vec<ParameterBinding>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ParameterBinding {
    pub name: String,
    /// Native units, before the rule's CK conversion/rounding.
    pub value: u64,
    pub unit: crate::config::Unit,
    pub origin: ParameterOrigin,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ParameterOrigin {
    Standard {
        source: String,
    },
    Profile {
        field: String,
        evidence: Option<crate::config::Evidence>,
    },
    ModeRegister {
        address: u8,
        encoded: u8,
        programming: Option<crate::registers::ProgrammingEvent>,
        initial_profile_field: Option<String>,
        initial_evidence: Option<crate::config::Evidence>,
    },
    Command {
        operation: String,
        start: SimTime,
    },
}
impl RuleRef {
    pub(crate) fn new(rule: &str, source: &str) -> Self {
        Self {
            rule: rule.into(),
            source: source.into(),
            parameters: vec![],
        }
    }
    pub(crate) fn with_parameters(mut self, parameters: Vec<ParameterBinding>) -> Self {
        self.parameters = parameters;
        self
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
    PhysicalEdges { through: SimTime },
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
pub struct ParityUi {
    /// Associated logical DQ, captured at the data obligation, never reread from memory.
    pub data: Option<Beat>,
    pub received: Option<crate::pins::Logic>,
    pub dbi: Option<[crate::pins::Logic; 4]>,
    pub expected: Option<crate::pins::Logic>,
    pub sampling: Option<crate::sampling::SampleReport>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Obligation {
    pub index: u8,
    /// Data occupies indices 0..7; delayed DPAR occupies 8..15.
    pub parity: Option<ParityUi>,
    /// Inclusive, exact logical beat slot. The deadline audit runs after input.
    pub at: SimTime,
    pub owner: Responsibility,
    pub status: Status,
    pub supplied: Option<Beat>,
    pub failure: Option<WriteFault>,
    pub input_evidence: Option<crate::data_trust::DataEvidence>,
    pub evidence: RuleRef,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Capability {
    CloseRow,
    ReadColumn,
    PowerDown,
    SelfRefresh,
    DisableWriteParity,
    ProgramModeRegister,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Scope {
    Channel,
    Dword(u8),
    Bank(BankKey),
    SameGroup(BankKey),
    OtherGroupInPc(BankKey),
    /// Shared by every channel of the stack (docs/architecture.md): reset, power, the
    /// IEEE1500 port, CATTRIP and the ARFM level agreement.
    Device,
}
impl Scope {
    fn matches(self, target: Option<BankKey>) -> bool {
        match (self, target) {
            (Self::Channel | Self::Device, _) => true,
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
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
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
pub enum ResourceKind {
    Dq,
    Dpar,
    /// Drive occupancy by the device (READ) or the controller (WRITE): only
    /// different drivers on the same pins contend (Table 93 note 18).
    DqDevice,
    DqHost,
    DparDevice,
    DparHost,
}
impl ResourceKind {
    fn conflicts(&self, other: &Self) -> bool {
        use ResourceKind::*;
        matches!(
            (self, other),
            (Dq, Dq)
                | (Dpar, Dpar)
                | (DqDevice, DqHost)
                | (DqHost, DqDevice)
                | (DparDevice, DparHost)
                | (DparHost, DparDevice)
        )
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ResourceClaim {
    pub pc: u8,
    pub kind: ResourceKind,
    /// Half-open signal interval; adjacent bursts are compatible.
    pub start: FactKey,
    pub end: FactKey,
    pub evidence: RuleRef,
    /// A fixed interval computed at acceptance (drive occupancy), used in
    /// place of the facts; `end` then names the fact it ends with.
    #[serde(default)]
    pub span: Option<(SimTime, SimTime)>,
}
impl ResourceClaim {
    fn interval(&self, plan: &OperationPlan) -> (SimTime, SimTime) {
        self.span
            .unwrap_or_else(|| (plan.fact(self.start).at, plan.fact(self.end).at))
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModeSnapshot {
    pub ck_fs: u64,
    /// Index of the clock epoch the operation was accepted in.
    pub clock_epoch: u64,
    /// That epoch's CK rising-edge reference.
    #[serde(default)]
    pub ck_origin_fs: u64,
    pub pl_cycles: u64,
    pub mr0: u8,
    /// MR7 at issue (DWORD loopback, Table 18).
    #[serde(default)]
    pub mr7: u8,
    pub mr9: Option<u8>,
    pub wl_cycles: u64,
    pub rl_cycles: u64,
    pub wr_cycles: u64,
    pub ras_cycles: u64,
    pub rtp_cycles: u64,
    pub parameters: Vec<ParameterBinding>,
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
    /// Completed plans superseded by stronger confirmed bounds, or cancelled.
    /// Their full causal records remain available through inspection/history.
    pub archived_plan_count: usize,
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
            archived_plan_count: 0,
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
                // `bound_fs` is the producer's bound for this requirement;
                // the earliest start of the whole candidate, when waiting can
                // meet it, is separate.
                let earliest = b
                    .earliest_start
                    .map(|t| format!(" earliest_start_fs={}", t.0))
                    .unwrap_or_default();
                format!(
                    "{}: {} reference={}:{:?} actual_fs={} bound_fs={}{earliest}; {}; {} / {}",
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

/// Accepted control evidence. Consumers retain references rather than copies of
/// this event or an independently reconstructed control history.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ControlFact {
    pub reference: FactRef,
    pub at: SimTime,
    pub scope: Scope,
    pub event: ControlEvent,
    pub input: ControlInputSource,
    pub constraints: Vec<RuleRef>,
    pub evidence: RuleRef,
    pub dependencies: Vec<FactRef>,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ControlInputSource {
    QueryRequest,
    SampledMission,
    MissionCommand,
    Configuration,
    Normalized,
    SampledInitialization,
    SampledWrapper,
    ModeRegisterCommand,
    ModeRegisterWrapper { sampled: bool },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ControlEvent {
    Input {
        requested_at: SimTime,
        command: crate::device::Command,
    },
    CommandExecution {
        start: SimTime,
        command: crate::device::Command,
    },
    Configuration {
        startup: crate::config::Startup,
    },
    Initialization(crate::lifecycle::InitAction),
    TestPort(crate::ieee1500::PortEvent),
    ModeProgramming {
        command_start: SimTime,
        values: Vec<(u8, u8)>,
    },
}
/// Identity of the producer which last changed a specialized state. This is
/// an index of shared facts, not another copy of those facts or their values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub(crate) enum StateSubject {
    Lifecycle,
    Bank(BankKey),
    PowerDown,
    SelfRefresh,
    Mode(u8),
    RefreshRound { pc: u8, sid: u8 },
    RefreshAccounting,
    Raa(BankKey),
    EccPair(u8),
}
/// Compact causal summary of a retired operation (stage-5 retention).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RetiredOperation {
    pub id: String,
    pub start: SimTime,
    pub outcome: String,
    pub physical_failures: usize,
}
/// Measurable retained state: live collection sizes plus bounded summaries of
/// what has been retired. Live sizes must not grow with scenario length for a
/// steady workload; the retired counters do.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RetentionView {
    pub history: usize,
    pub operations: usize,
    pub active: usize,
    pub control_facts: usize,
    pub physical_edges: usize,
    pub physical_samples: usize,
    pub physical_reads: usize,
    /// Background (refresh, RFM, self refresh, ECC test) facts and ECS scans
    /// and effects. Not yet compacted: they grow with a steady REF/ECS
    /// workload (a known limit in docs/standards-and-limits.md).
    pub background_facts: usize,
    pub ecs_scans: usize,
    pub ecs_effects: usize,
    pub retired_operations: u64,
    pub retired_control_facts: u64,
    pub retired_physical_edges: u64,
    pub recent_retired: Vec<RetiredOperation>,
    pub input_ids: usize,
    pub batches: usize,
    pub slots: usize,
}
const RECENT_RETIRED: usize = 32;
/// How many entries a `retain` removed, for the retired counters.
fn retired_count(before: usize, after: usize) -> u64 {
    u64::try_from(before.saturating_sub(after)).unwrap_or(u64::MAX)
}
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub(crate) struct Ledger {
    control: BTreeMap<(String, FactKey), ControlFact>,
    state_sources: BTreeMap<StateSubject, FactRef>,
    operations: BTreeMap<String, OperationPlan>,
    active: BTreeSet<String>,
    dominant: BTreeMap<(Capability, Scope, Edge), (SimTime, String)>,
    retirement_frontier_fs: u64,
    physical_edges: BTreeMap<(u8, SimTime), PhysicalEdgeObligation>,
    physical_samples: BTreeMap<(String, u8), PhysicalWriteSample>,
    physical_timing: BTreeMap<String, crate::write_strobe::WriteStrobeConfig>,
    /// READ trains: controller WDQS input obligations plus the device output
    /// window that depends on them (§6.3.3.2, Figures 31/33).
    physical_read: BTreeMap<String, crate::read_strobe::ReadEdgeDeclaration>,
    background: BTreeMap<String, BackgroundFact>,
    self_refresh_fact: Option<String>,
    ecc_test_fact: Option<String>,
    ecs_effects: BTreeMap<String, EcsEffectFact>,
    ecs_scans: BTreeMap<String, crate::ecs::Scan>,
    active_ecs_scan: Option<String>,
    last_ecs_scan: Option<String>,
    last_cancelled_ecs_scan: Option<String>,
    next_ecs_scan: u64,
    retired_operations: u64,
    retired_control_facts: u64,
    retired_physical_edges: u64,
    recent_retired: std::collections::VecDeque<RetiredOperation>,
}
impl Ledger {
    pub(crate) fn state_source(&self, subject: StateSubject) -> FactRef {
        self.state_sources
            .get(&subject)
            .or_else(|| self.state_sources.get(&StateSubject::Lifecycle))
            .cloned()
            .unwrap_or_else(|| FactRef {
                operation: "$configuration".into(),
                fact: FactKey::Configuration,
            })
    }
    pub(crate) fn bind_state_source(&mut self, subject: StateSubject, reference: FactRef) {
        self.state_sources.insert(subject, reference);
    }
    pub(crate) fn reset_state_sources(&mut self, reference: FactRef) {
        self.state_sources.clear();
        self.state_sources
            .insert(StateSubject::Lifecycle, reference);
    }
    pub(crate) fn contains_fact(&self, reference: &FactRef) -> bool {
        self.control_fact(reference).is_some()
            || self
                .operations
                .get(&reference.operation)
                .is_some_and(|p| p.facts.contains_key(&reference.fact))
    }

    pub(crate) fn commit_control(&mut self, fact: ControlFact) -> Result<()> {
        let key = (fact.reference.operation.clone(), fact.reference.fact);
        if self.control.contains_key(&key) {
            return Err("duplicate accepted control fact".into());
        }
        self.control.insert(key, fact);
        Ok(())
    }
    pub(crate) fn control_facts(&self) -> impl Iterator<Item = &ControlFact> {
        self.control.values()
    }
    pub(crate) fn control_fact(&self, reference: &FactRef) -> Option<&ControlFact> {
        self.control
            .get(&(reference.operation.clone(), reference.fact))
    }

    pub fn retention_view(&self, history: usize) -> RetentionView {
        RetentionView {
            history,
            operations: self.operations.len(),
            active: self.active.len(),
            control_facts: self.control.len(),
            physical_edges: self.physical_edges.len(),
            physical_samples: self.physical_samples.len(),
            physical_reads: self.physical_read.len(),
            background_facts: self.background.len(),
            ecs_scans: self.ecs_scans.len(),
            ecs_effects: self.ecs_effects.len(),
            retired_operations: self.retired_operations,
            retired_control_facts: self.retired_control_facts,
            retired_physical_edges: self.retired_physical_edges,
            recent_retired: self.recent_retired.iter().cloned().collect(),
            input_ids: 0,
            batches: 0,
            slots: 0,
        }
    }
    /// Remove terminal history that no decision can consult any more: a plan
    /// that is not active (pending, failed-in-progress or a dominant root),
    /// whose facts and obligations all precede `cut`, together with its
    /// physical declarations; and control facts that are neither recent,
    /// future requests, current state sources, owned by a live plan or
    /// background fact, nor a transitive dependency of a kept fact.
    pub fn compact(&mut self, cut: SimTime) {
        let roots: BTreeSet<&String> = self.dominant.values().map(|(_, id)| id).collect();
        let retirable = |p: &OperationPlan| {
            !self.active.contains(&p.id)
                && !roots.contains(&p.id)
                && p.start < cut
                && p.facts.values().all(|f| f.at < cut)
                && p.obligations.iter().all(|o| o.at < cut)
                && !self.background.contains_key(&p.id)
        };
        // An auto-precharge that has not completed yet still confirms and
        // projects through the plans it cites (its causal dependencies), so
        // those stay, however old. A completed AP needs them no more, which
        // keeps the kept set bounded in a long RDA/WRA stream.
        let mut kept: BTreeSet<&String> = self
            .operations
            .values()
            .filter(|p| !retirable(p))
            .map(|p| &p.id)
            .collect();
        let mut frontier: Vec<&String> = kept.iter().copied().collect();
        while let Some(id) = frontier.pop() {
            let Some(plan) = self.operations.get(id) else {
                continue;
            };
            let Some(close) = plan.scheduled_close.as_ref() else {
                continue;
            };
            let done = plan
                .facts
                .get(&close.completion)
                .is_some_and(|f| f.status == Status::Confirmed);
            if done || plan.cancellation.is_some() {
                continue;
            }
            for dependency in &close.dependencies {
                if let Some((cited, _)) = self.operations.get_key_value(&dependency.operation)
                    && kept.insert(cited)
                {
                    frontier.push(cited);
                }
            }
        }
        let retired: Vec<String> = self
            .operations
            .keys()
            .filter(|id| !kept.contains(id))
            .cloned()
            .collect();
        for id in &retired {
            let plan = self.operations.remove(id).expect("listed plan");
            let outcome = if plan.cancellation.is_some() {
                "cancelled"
            } else if !plan.physical_failures.is_empty()
                || plan
                    .obligations
                    .iter()
                    .any(|o| matches!(o.status, Status::Failed { .. }))
                || plan
                    .facts
                    .values()
                    .any(|f| matches!(f.status, Status::Failed { .. }))
            {
                "failed"
            } else {
                "confirmed"
            };
            self.retired_operations = self.retired_operations.saturating_add(1);
            // Ordered by (start, id) and truncated to the most recent ones, so
            // the summary is independent of when compaction happened to run.
            let summary = RetiredOperation {
                id: id.clone(),
                start: plan.start,
                outcome: outcome.into(),
                physical_failures: plan.physical_failures.len(),
            };
            let position = self
                .recent_retired
                .iter()
                .position(|r| (r.start, &r.id) > (summary.start, &summary.id))
                .unwrap_or(self.recent_retired.len());
            self.recent_retired.insert(position, summary);
            while self.recent_retired.len() > RECENT_RETIRED {
                self.recent_retired.pop_front();
            }
            self.physical_timing.remove(id);
            self.physical_read.remove(id);
            self.physical_samples.retain(|(op, _), _| op != id);
        }
        let before = self.physical_edges.len();
        let operations = &self.operations;
        self.physical_edges.retain(|_, edge| {
            edge.status == Status::Planned
                || edge.operations.iter().any(|id| operations.contains_key(id))
        });
        self.retired_physical_edges = self
            .retired_physical_edges
            .saturating_add(retired_count(before, self.physical_edges.len()));
        // Control facts: keep a dependency-closed set rooted at what can still
        // be consulted; everything else becomes part of the retired counters.
        let mut keep: BTreeSet<(String, FactKey)> = BTreeSet::new();
        for reference in self.state_sources.values() {
            keep.insert((reference.operation.clone(), reference.fact));
        }
        for (key, fact) in &self.control {
            let future_request = matches!(
                fact.event,
                ControlEvent::Input { requested_at, .. } if requested_at >= cut
            );
            if fact.at >= cut
                || future_request
                || self.operations.contains_key(&key.0)
                || self.background.contains_key(&key.0)
                || self.ecs_effects.contains_key(&key.0)
            {
                keep.insert(key.clone());
            }
        }
        let mut frontier: Vec<(String, FactKey)> = keep.iter().cloned().collect();
        while let Some(key) = frontier.pop() {
            if let Some(fact) = self.control.get(&key) {
                for dependency in &fact.dependencies {
                    let next = (dependency.operation.clone(), dependency.fact);
                    if keep.insert(next.clone()) {
                        frontier.push(next);
                    }
                }
            }
        }
        let before = self.control.len();
        self.control.retain(|key, _| keep.contains(key));
        self.retired_control_facts = self
            .retired_control_facts
            .saturating_add(retired_count(before, self.control.len()));
    }
    /// Retire only proven completion, not elapsed deadlines. One completed
    /// producer remains for every capability/scope/edge bound so future AP
    /// still records its causal references. Pending and failed work stays live.
    pub fn retire_completed(&mut self, frontier: SimTime) {
        if frontier.0 < self.retirement_frontier_fs {
            return;
        }
        self.retirement_frontier_fs = frontier.0;
        self.dominant
            .retain(|_, (_, id)| self.operations[id].cancellation.is_none());
        let mut terminal = BTreeSet::new();
        for id in &self.active {
            let plan = &self.operations[id];
            if plan.cancellation.is_some() {
                terminal.insert(id.clone());
                continue;
            }
            if !plan.physical_failures.is_empty()
                || plan
                    .obligations
                    .iter()
                    .any(|o| o.status != Status::Confirmed)
                || plan
                    .facts
                    .values()
                    .any(|f| f.status != Status::Confirmed || f.at > frontier)
                // A READ's device drive may outlast its facts (tHZ). Not
                // reachable while the profile's System tRTW covers note 18
                // at its own RL/WL, kept for profiles that do not.
                || plan.resources.iter().any(|r| r.interval(plan).1 > frontier)
            {
                continue;
            }
            terminal.insert(id.clone());
            for restriction in &plan.restrictions {
                for (edge, key) in [
                    (Edge::Rising, restriction.bound),
                    (
                        Edge::Falling,
                        restriction.falling_bound.unwrap_or(restriction.bound),
                    ),
                ] {
                    let at = plan.fact(key).at;
                    let root = self
                        .dominant
                        .entry((restriction.capability, restriction.scope, edge))
                        .or_insert((at, id.clone()));
                    if (at, plan.start, id) > (root.0, self.operations[&root.1].start, &root.1) {
                        *root = (at, id.clone());
                    }
                }
            }
        }
        let roots: BTreeSet<_> = self.dominant.values().map(|(_, id)| id.clone()).collect();
        self.active
            .retain(|id| !terminal.contains(id) || roots.contains(id));
    }
    fn active_plans(&self) -> impl Iterator<Item = &OperationPlan> {
        self.active.iter().map(|id| &self.operations[id])
    }
    /// Resolve observed edges and autonomous deadlines against accepted common
    /// obligations. Timing formulas remain owned by the declaration producer.
    pub fn assess_physical_edge(
        &self,
        pc: u8,
        at: SimTime,
        actual: Option<crate::pins::Edge>,
        invalid: bool,
    ) -> Result<Option<crate::write_strobe::PhysicalWriteFault>> {
        use crate::write_strobe::{PhysicalWriteFault, StrobeFaultKind};
        let expected = self.next_physical_edge(pc);
        let kind = if invalid {
            Some(StrobeFaultKind::InvalidDifferential)
        } else if let Some((time, edge)) = expected {
            if at > time || (at == time && actual.is_none()) {
                Some(StrobeFaultKind::MissingEdge)
            } else if actual.is_some_and(|e| at != time || e != edge) {
                Some(StrobeFaultKind::UnexpectedPhase)
            } else {
                None
            }
        } else {
            actual.map(|_| StrobeFaultKind::ExtraEdge)
        };
        let Some(kind) = kind else { return Ok(None) };
        let reference = expected.map_or(at, |(time, _)| time);
        let mut ends = BTreeMap::<String, SimTime>::new();
        for edge in self.physical_edges.values().filter(|e| e.pc == pc) {
            for id in &edge.operations {
                if self.get(id)?.cancellation.is_none() {
                    ends.entry(id.clone())
                        .and_modify(|end| *end = (*end).max(edge.at))
                        .or_insert(edge.at);
                }
            }
        }
        let mut operations: Vec<_> = ends
            .iter()
            .filter(|(_, end)| **end >= reference)
            .map(|(id, _)| id.clone())
            .collect();
        if operations.is_empty()
            && let Some(last) = ends.values().max()
        {
            operations = ends
                .iter()
                .filter(|(_, end)| *end == last)
                .map(|(id, _)| id.clone())
                .collect();
        }
        let first = operations
            .first()
            .ok_or("internal: physical edge fault has no declared operation")?;
        let (direction, ck_fs, wl_cycles, dqss_fs, source) =
            if let Some(timing) = self.physical_timing.get(first) {
                (
                    crate::write_strobe::StrobeDirection::Write,
                    timing.ck.0,
                    timing.wl,
                    timing.dqss_fs,
                    format!(
                        "JESD238B.01 section 6.3.3.3; Figures 40-42; {}",
                        timing.source
                    ),
                )
            } else {
                let read = self
                    .physical_read
                    .get(first)
                    .ok_or("internal: physical strobe timing declaration missing")?;
                (
                    crate::write_strobe::StrobeDirection::Read,
                    read.ck.0,
                    read.rl,
                    read.dqss_fs,
                    format!(
                        "JESD238B.01 section 6.3.3.2; Figures 31/33; {}",
                        read.source
                    ),
                )
            };
        Ok(Some(PhysicalWriteFault {
            direction,
            kind,
            operations,
            expected_at: expected.map(|e| e.0),
            expected_edge: expected.map(|e| e.1),
            actual_edge: actual,
            detected_at: at,
            ck_fs,
            wl_cycles,
            dqss_fs,
            source,
        }))
    }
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
    /// Authoritative physical WRITE activity for one PC: an edge still owed
    /// by the controller, or a declared sample window whose beat obligation is
    /// unresolved. Pin receivers buffer evidence; they do not decide this.
    pub fn physical_write_pending(&self, pc: u8) -> bool {
        self.physical_edges.values().any(|e| {
            e.pc == pc
                && e.status == Status::Planned
                && e.operations
                    .iter()
                    .any(|id| self.physical_timing.contains_key(id))
        }) || self.physical_samples.values().any(|w| {
            w.pc == pc
                && self.operations[&w.operation].obligations[w.index as usize].status
                    == Status::Planned
        })
    }
    /// Authoritative READ activity for one PC at `at`: a WDQS edge the
    /// controller still owes, or a declared device output window (RDQS, data,
    /// parity and their release) that has not ended for a live READ.
    pub fn physical_read_pending(&self, pc: u8, at: SimTime) -> bool {
        self.physical_edges.values().any(|e| {
            e.pc == pc
                && e.status == Status::Planned
                && e.operations
                    .iter()
                    .any(|id| self.physical_read.contains_key(id))
        }) || self.physical_read.values().any(|d| {
            d.pc == pc
                && at < d.outputs_until
                && self
                    .operations
                    .get(&d.operation)
                    .is_some_and(|p| p.cancellation.is_none() && p.physical_failures.is_empty())
        })
    }
    /// Whether a READ on `pc` still owes WDQS edges at or after `at`: a WRITE
    /// train starting at `at` would share them. Device outputs after the last
    /// owed edge do not count; the bus itself judges their contention.
    pub fn read_wdqs_owed_from(&self, pc: u8, at: SimTime) -> bool {
        self.physical_edges.values().any(|e| {
            e.pc == pc
                && e.status == Status::Planned
                && e.at >= at
                && e.operations
                    .iter()
                    .any(|id| self.physical_read.contains_key(id))
        })
    }
    pub fn declare_physical_read_edges(
        &mut self,
        declaration: crate::read_strobe::ReadEdgeDeclaration,
    ) -> Result<()> {
        let plan = self.get(&declaration.operation)?;
        let pc = declaration.pc;
        if plan.is_write() || plan.address.pc != pc || plan.cancellation.is_some() {
            return Err("internal: physical READ declaration has no active READ target".into());
        }
        if self.physical_read.contains_key(&declaration.operation)
            || declaration.edges.is_empty()
            || declaration.edges.windows(2).any(|w| w[0].0 >= w[1].0)
            || declaration
                .edges
                .last()
                .is_some_and(|(at, _)| *at > declaration.outputs_until)
        {
            return Err("internal: malformed physical READ declaration".into());
        }
        for (at, edge) in &declaration.edges {
            if let Some(existing) = self.physical_edges.get(&(pc, *at))
                && (existing.edge != *edge
                    || existing.status != Status::Planned
                    || existing
                        .operations
                        .iter()
                        .any(|id| !self.physical_read.contains_key(id)))
            {
                return Err("internal: READ WDQS edge conflicts with an owed train".into());
            }
        }
        for (at, edge) in &declaration.edges {
            let entry =
                self.physical_edges
                    .entry((pc, *at))
                    .or_insert_with(|| PhysicalEdgeObligation {
                        pc,
                        at: *at,
                        edge: *edge,
                        operations: vec![],
                        owner: Responsibility::Controller,
                        status: Status::Planned,
                        confirmed_at: None,
                        evidence: RuleRef::new("READ-WDQS-train", &declaration.source),
                    });
            entry.operations.push(declaration.operation.clone());
            entry.operations.sort();
        }
        self.physical_read
            .insert(declaration.operation.clone(), declaration);
        Ok(())
    }
    /// The boundary at which a physical WRITE fault took effect: the owed
    /// edge for a missing edge, otherwise the observed discovery time.
    pub fn physical_fault_boundary(fault: &crate::write_strobe::PhysicalWriteFault) -> SimTime {
        if fault.kind == crate::write_strobe::StrobeFaultKind::MissingEdge {
            fault.expected_at.unwrap_or(fault.detected_at)
        } else {
            fault.detected_at
        }
    }
    /// A deferred fault is inert when every operation it scopes was already
    /// cancelled strictly before the fault boundary (a stale event never
    /// resurrects cancelled work). Cancellation at or after the boundary
    /// keeps the fault: the earlier physical failure stands.
    pub fn physical_fault_superseded(
        &self,
        fault: &crate::write_strobe::PhysicalWriteFault,
    ) -> Result<bool> {
        let boundary = Self::physical_fault_boundary(fault);
        if fault.operations.is_empty() {
            return Err("internal: physical fault has no operation scope".into());
        }
        let mut superseded = true;
        for id in &fault.operations {
            match &self.get(id)?.cancellation {
                Some((at, _)) if *at < boundary => {}
                _ => superseded = false,
            }
        }
        Ok(superseded)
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
        if plan.fact(FactKey::DataStart).status != Status::Planned {
            return Err("internal: physical WRITE declaration after data execution began".into());
        }
        // 16 data edges, then PL x 4 parity edges when the plan has parity.
        let expected_edges = if plan.obligations.len() == 16 {
            usize::try_from(plan.mode.pl_cycles)
                .ok()
                .and_then(|pl| pl.checked_mul(4))
        } else {
            Some(0)
        }
        .and_then(|parity| parity.checked_add(16));
        if declaration
            .edges
            .get(15)
            .is_none_or(|(at, _)| *at != declaration.data_last_edge)
            || Some(declaration.edges.len()) != expected_edges
            || declaration.edges.windows(2).any(|w| w[0].0 >= w[1].0)
        {
            return Err("internal: malformed physical WRITE declaration".into());
        }
        if declaration.samples.len() != plan.obligations.len() {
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
        let last_edge = declaration.edges.last().ok_or("empty physical train")?.0;
        fn uses_parity(plan: &OperationPlan, key: FactKey) -> bool {
            key == FactKey::ParityEnd
                || plan
                    .fact(key)
                    .dependencies
                    .iter()
                    .any(|d| matches!(d, Dependency::Fact(k) if uses_parity(plan, *k)))
        }
        let supports: Vec<_> = plan
            .facts
            .keys()
            .filter(|key| {
                !matches!(
                    key,
                    FactKey::DataStart
                        | FactKey::DataEnd
                        | FactKey::ParityStart
                        | FactKey::ParityEnd
                        | FactKey::WriteParityDisableReady
                )
            })
            .map(|key| {
                (
                    *key,
                    if uses_parity(plan, *key) {
                        last_edge
                    } else {
                        declaration.data_last_edge
                    },
                )
            })
            .collect();
        for (key, through) in supports {
            self.fact_mut(&declaration.operation, key)?
                .dependencies
                .push(Dependency::PhysicalEdges { through });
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
        self.physical_timing
            .insert(declaration.operation.clone(), declaration.timing);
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
    pub fn plans(&self) -> impl Iterator<Item = &OperationPlan> {
        self.operations.values()
    }
    pub fn get(&self, id: &str) -> Result<&OperationPlan> {
        self.operations
            .get(id)
            .ok_or_else(|| format!("missing operation plan {id}"))
    }
    // Mutable access after the caller has resolved the ID; a miss is an
    // internal error, never a panic.
    fn plan_mut(&mut self, id: &str) -> Result<&mut OperationPlan> {
        self.operations
            .get_mut(id)
            .ok_or_else(|| format!("internal: missing operation plan {id}"))
    }
    fn fact_mut(&mut self, id: &str, key: FactKey) -> Result<&mut Fact> {
        self.plan_mut(id)?
            .facts
            .get_mut(&key)
            .ok_or_else(|| format!("internal: {id} has no fact {key:?}"))
    }
    fn obligation_mut(&mut self, id: &str, index: usize) -> Result<&mut Obligation> {
        self.plan_mut(id)?
            .obligations
            .get_mut(index)
            .ok_or_else(|| format!("internal: {id} has no obligation {index}"))
    }
    fn parity_mut(&mut self, id: &str, index: usize) -> Result<&mut ParityUi> {
        self.obligation_mut(id, index)?
            .parity
            .as_mut()
            .ok_or_else(|| format!("internal: {id} obligation {index} carries no parity"))
    }
    pub fn active_data(&self) -> Vec<String> {
        self.active_plans()
            .filter(|p| p.data_pending())
            .map(|p| p.id.clone())
            .collect()
    }
    pub fn pending_close_until(&self, bank: BankKey) -> Option<u64> {
        self.active_plans()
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
        let forward = start.0 >= self.retirement_frontier_fs
            && requirements
                .iter()
                .all(|r| r.at.0 >= self.retirement_frontier_fs)
            && candidate.is_none_or(|p| {
                resources
                    .iter()
                    .all(|r| r.interval(p).0.0 >= self.retirement_frontier_fs)
            });
        let plans: Box<dyn Iterator<Item = &OperationPlan> + '_> = if forward {
            result.archived_plan_count = self.operations.len().saturating_sub(self.active.len());
            Box::new(self.active_plans())
        } else {
            Box::new(self.plans())
        };
        for old in plans.filter(|p| p.cancellation.is_none()) {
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
                        // A failed bound gives no time: waiting cannot meet
                        // it. A bound waiting on controller input is still a
                        // conditional lower bound (docs/architecture.md, conditional earliest start).
                        earliest_start: if status != EvaluationStatus::NeedsAction
                            && request.at < bound.at
                        {
                            Some(SimTime(
                                bound
                                    .at
                                    .0
                                    .checked_sub(request.at.0)
                                    .and_then(|wait| start.0.checked_add(wait))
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
                        let (a, b) = new.interval(candidate);
                        let (c, d) = claim.interval(old);
                        if new.pc == claim.pc && new.kind.conflicts(&claim.kind) && a < d && c < b {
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
                                    d.0.checked_sub(a.0)
                                        .and_then(|wait| start.0.checked_add(wait))
                                        .ok_or("time overflow")?,
                                )),
                                detail: format!(
                                    "DWORD {} on PC{}; half-open intervals",
                                    match new.kind {
                                        ResourceKind::Dq => "data window conflict",
                                        ResourceKind::Dpar => "parity window conflict",
                                        ResourceKind::DqDevice | ResourceKind::DqHost =>
                                            "data bus drive contention",
                                        ResourceKind::DparDevice | ResourceKind::DparHost =>
                                            "parity bus drive contention",
                                    },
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
                Dependency::PhysicalEdges { .. } => {}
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
        plan.fact(key)
            .dependencies
            .iter()
            .any(|dependency| match dependency {
                Dependency::PhysicalEdges { through } => self.physical_edges.values().any(|e| {
                    e.at <= *through
                        && e.operations.contains(&plan.id)
                        && e.status == Status::Planned
                }),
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
        for dependency in &plan.fact(reference.fact).dependencies {
            if let Dependency::PhysicalEdges { through } = dependency {
                for edge in self.physical_edges.values().filter(|e| {
                    e.at <= *through
                        && e.operations.contains(&plan.id)
                        && e.status == Status::Planned
                }) {
                    push(PendingInput::PhysicalEdge(edge.clone()));
                }
            }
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
        self.active.insert(plan.id.clone());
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
            for beat in &beats {
                if let Some(md) = beat.metadata {
                    md.validate().map_err(Failure::input)?;
                }
            }
            let obligation = plan.obligations.get(index as usize).ok_or_else(|| {
                Failure::unbound_input("unexpected write beat index; no target recovery contract")
            })?;
            if obligation.parity.is_some() || !plan.is_write() || plan.cancellation.is_some() {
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
                self.obligation_mut(id, usize::from(index))
                    .map_err(Failure::internal)?
                    .supplied = Some(beat);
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
                    || (beat.confirmed_at != window.hold_until
                        && !(beat.reset_at == Some(beat.confirmed_at)
                            && beat.confirmed_at < window.hold_until))
                    || self.physical_edges[&(window.pc, window.at)].status != Status::Confirmed)
            {
                return Err(Failure::internal(
                    "internal: sampled WRITE does not fulfill its declared physical window",
                ));
            }
            // Lanes latch at or after the WDQS edge (unmatched path, Table 92
            // tWDQS2DQ_I) and confirm by the beat's declared confirmation.
            if beat.at != at
                || beat
                    .lane_reports
                    .iter()
                    .any(|r| r.sampled_at < at || r.finalized_at > beat.confirmed_at)
            {
                return Err(Failure::internal(
                    "internal: sampled WRITE evidence has inconsistent frontiers",
                ));
            }
            let mut data_evidence = crate::data_trust::DataEvidence::sampled(
                !beat.input.beat.known_mask,
                &beat.lane_reports,
            )
            .map_err(Failure::internal)?;
            let mode = &self
                .get(&beat.input.transfer)
                .map_err(Failure::internal)?
                .mode;
            // DWORD loopback keeps the ECC buffers on and samples them as
            // raw data (section 6.8.2 f).
            let md_enabled =
                mode.mr9.is_some_and(|m| m & 1 != 0) || crate::loopback::enabled(mode.mr7);
            if md_enabled {
                let md = beat
                    .input
                    .beat
                    .metadata
                    .ok_or_else(|| Failure::internal("physical metadata sample missing"))?;
                if beat.metadata_reports.len() != 2
                    || beat.metadata_reports.iter().enumerate().any(|(i, r)| {
                        r.pin != format!("ECC{i}")
                            || r.sampled_at < beat.at
                            || r.finalized_at > beat.confirmed_at
                            || r.value.filter(|_| r.faults.is_empty())
                                != if md.known_mask & (1 << i) != 0 {
                                    Some(md.value & (1 << i) != 0)
                                } else {
                                    None
                                }
                    })
                {
                    return Err(Failure::internal("invalid ECC metadata sampling evidence"));
                }
                for (i, r) in beat.metadata_reports.iter().enumerate() {
                    if md.known_mask & (1 << i) == 0 {
                        data_evidence
                            .metadata_unknown
                            .push(crate::data_trust::UnknownBits {
                                mask: 1 << i,
                                cause: crate::data_trust::UnknownCause::Sampling(r.clone()),
                            });
                    }
                }
                data_evidence
                    .metadata_samples
                    .clone_from(&beat.metadata_reports);
            } else if !beat.metadata_reports.is_empty() {
                return Err(Failure::internal(
                    "physical metadata sampled while MD disabled",
                ));
            }
            evidence.push(data_evidence);
        }
        let mut failures = self.receive_batch(
            at,
            beats
                .iter()
                .map(|b| (b.input.transfer.as_str(), b.input.index, b.input.beat)),
            policy,
        )?;
        for (beat, evidence) in beats.iter().zip(evidence) {
            let obligation = self
                .obligation_mut(&beat.input.transfer, usize::from(beat.input.index))
                .map_err(Failure::internal)?;
            if obligation.status == Status::Planned
                && obligation.supplied.is_some()
                && (!evidence.unknown.is_empty() || !evidence.metadata_samples.is_empty())
            {
                obligation.input_evidence = Some(evidence.clone());
            }
            let timing_faults: Vec<_> = beat
                .lane_reports
                .iter()
                .chain(beat.metadata_reports.iter())
                .chain(beat.raw_reports.iter())
                .filter(|r| {
                    r.faults.iter().any(|f| {
                        matches!(
                            f,
                            crate::sampling::SampleFault::Setup { .. }
                                | crate::sampling::SampleFault::Hold { .. }
                                | crate::sampling::SampleFault::PulseWidth { .. }
                                | crate::sampling::SampleFault::UndeclaredTiming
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
    pub(crate) fn receive_parities(
        &mut self,
        at: SimTime,
        inputs: &[crate::data_parity::WriteParityInput],
    ) -> ExecutionResult<()> {
        let mut seen = BTreeSet::new();
        for input in inputs {
            let plan = self.get(&input.transfer).map_err(Failure::input)?;
            let o = plan
                .obligations
                .get(usize::from(input.index) + 8)
                .filter(|_| input.index < 8)
                .ok_or_else(|| Failure::input("no corresponding WRITE parity obligation"))?;
            if !plan.is_write()
                || plan.cancellation.is_some()
                || o.at != at
                || o.status != Status::Planned
                || o.parity.as_ref().is_none_or(|p| p.received.is_some())
                || !seen.insert((&input.transfer, input.index))
            {
                return Err(Failure::input(
                    "invalid, mistimed or duplicate WRITE parity input",
                ));
            }
            if plan.mode.mr0 & 2 == 0 && input.dbi.is_some() {
                return Err(Failure::input("DBI sideband supplied with WDBI disabled"));
            }
        }
        for input in inputs {
            let parity = self
                .parity_mut(&input.transfer, usize::from(input.index) + 8)
                .map_err(Failure::internal)?;
            parity.received = Some(input.value);
            parity.dbi = input.dbi;
        }
        Ok(())
    }
    pub(crate) fn receive_sampled_parities(
        &mut self,
        at: SimTime,
        inputs: &[crate::write_strobe::ReceivedWriteParity],
    ) -> ExecutionResult<()> {
        for p in inputs {
            let window = self
                .physical_samples
                .get(&(
                    p.input.transfer.clone(),
                    p.input
                        .index
                        .checked_add(8)
                        .ok_or_else(|| Failure::internal("parity UI index overflow"))?,
                ))
                .ok_or_else(|| Failure::internal("undeclared physical parity receipt"))?;
            if p.at != at
                || (p.confirmed_at != window.hold_until
                    && !(p.reset_at == Some(p.confirmed_at) && p.confirmed_at < window.hold_until))
                || p.report.sampled_at < p.at
                || p.report.finalized_at > p.confirmed_at
                || p.report.pin != "DPAR"
                || window.at != p.at
                || self.physical_edges[&(window.pc, window.at)].status != Status::Confirmed
            {
                return Err(Failure::internal(
                    "invalid physical parity sampling frontier",
                ));
            }
        }
        self.receive_parities(
            at,
            &inputs.iter().map(|p| p.input.clone()).collect::<Vec<_>>(),
        )?;
        for p in inputs {
            self.parity_mut(&p.input.transfer, usize::from(p.input.index) + 8)
                .map_err(Failure::internal)?
                .sampling = Some(p.report.clone());
        }
        Ok(())
    }
    pub(crate) fn capture_parity_data(
        &mut self,
        id: &str,
        index: u8,
        data: Beat,
        expected: Option<crate::pins::Logic>,
    ) {
        if let Some(o) = self
            .operations
            .get_mut(id)
            .and_then(|p| p.obligations.get_mut(usize::from(index) + 8))
            && let Some(parity) = o.parity.as_mut()
        {
            parity.data = Some(data);
            parity.expected = expected;
        }
    }
    pub(crate) fn set_parity_expected(
        &mut self,
        id: &str,
        index: u8,
        expected: crate::pins::Logic,
    ) -> Result<()> {
        self.parity_mut(id, usize::from(index))?.expected = Some(expected);
        Ok(())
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
        if self.control_fact(reference).is_some() {
            return Ok(vec![]);
        }
        let plan = self.get(&reference.operation)?;
        let mut failures = vec![];
        for dependency in &plan.fact(reference.fact).dependencies {
            let roots = match dependency {
                Dependency::PhysicalEdges { .. } => vec![],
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
        if obligation.owner == Responsibility::Controller
            && if let Some(parity) = &obligation.parity {
                parity.received.is_none()
            } else {
                obligation.supplied.is_none()
            }
        {
            if let Some(window) = self.physical_samples.get(&(id.to_owned(), index)) {
                return Err(Failure::internal(format!(
                    "internal: physical WRITE sample receipt missing for {id}:beat{index}; edge={} fs, hold_until={} fs; {}; physical deadlines and sampling must be resolved before logical audit",
                    window.at.0, window.hold_until.0, window.evidence.source
                )));
            }
            let mut failure = Failure::missing_input(format!(
                "missing {} {index} for {id}; obligation={id}:beat{index}; {}",
                if obligation.parity.is_some() {
                    "DPAR UI"
                } else {
                    "BL8 beat"
                },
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
        for dependency in &self.get(id)?.fact(key).dependencies {
            if let Dependency::PhysicalEdges { through } = dependency
                && self.physical_edges.values().any(|e| {
                    e.at <= *through
                        && e.operations.iter().any(|op| op == id)
                        && e.status != Status::Confirmed
                })
            {
                return Err("internal: milestone has unconfirmed physical WRITE obligation".into());
            }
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
                Dependency::PhysicalEdges { .. } => &Status::Confirmed,
                Dependency::Fact(key) => &plan.fact(*key).status,
                Dependency::Obligation(index) => &plan.obligations[*index as usize].status,
            };
            if *status != Status::Confirmed {
                return Err(format!(
                    "internal: {id}:{key:?} has unconfirmed dependency {dependency:?}"
                ));
            }
        }
        self.fact_mut(id, key)?.status = Status::Confirmed;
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
        self.propagate_failures(reason)
    }
    fn propagate_failures(&mut self, reason: &str) -> Result<Vec<FactRef>> {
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
                self.fact_mut(&reference.operation, reference.fact)?.status = Status::Failed {
                    reason: reason.into(),
                };
            }
            affected.extend(failed);
        }
        Ok(affected)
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
            let declared = if plan.is_write() {
                self.physical_timing.contains_key(id)
            } else {
                self.physical_read.contains_key(id)
            };
            if !declared || plan.cancellation.is_some() {
                return Err("internal: physical fault refers to an inactive strobe train".into());
            }
        }
        self.active.extend(fault.operations.iter().cloned());
        let reason = format!(
            "physical {} {:?} detected at {} fs",
            match fault.direction {
                crate::write_strobe::StrobeDirection::Write => "WRITE",
                crate::write_strobe::StrobeDirection::Read => "READ",
            },
            fault.kind,
            fault.detected_at.0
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
            let plan = self.plan_mut(id)?;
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
        facts.extend(self.propagate_failures(&reason)?);
        Ok((obligations, facts))
    }
    pub fn fact_physical_failures(
        &self,
        reference: &FactRef,
    ) -> Result<Vec<crate::write_strobe::PhysicalWriteFault>> {
        if self.control_fact(reference).is_some() {
            return Ok(vec![]);
        }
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
        self.cancel_ecs_scan(at, reason);
        let mut cancelled = vec![];
        self.self_refresh_fact = None;
        self.ecc_test_fact = None;
        for fact in self.background.values_mut() {
            if fact.status == Status::Planned {
                fact.status = Status::Cancelled {
                    at,
                    reason: reason.into(),
                };
                cancelled.push(fact.operation.clone());
            }
        }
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

    fn accepted_core() -> Simulator {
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
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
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
        core
    }
    fn accepted_write() -> (Ledger, crate::write_strobe::WriteEdgeDeclaration) {
        let core = accepted_core();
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
                pulse_width: Default::default(),
                latch: Default::default(),
                lane_offsets: Default::default(),
            },
        )
        .unwrap();
        (ledger, receiver.take_declarations().remove(0))
    }
    #[test]
    fn retirement_retains_pending_and_failed_facts_beyond_their_nominal_times() {
        let (mut ledger, _) = accepted_write();
        let template = ledger.get("write").unwrap().clone();
        let mut completed = template.clone();
        completed.id = "completed".into();
        for f in completed.facts.values_mut() {
            f.status = Status::Confirmed;
        }
        for o in &mut completed.obligations {
            o.status = Status::Confirmed;
        }
        let mut newer = completed.clone();
        newer.id = "newer".into();
        newer.start = SimTime(100_000_000);
        for f in newer.facts.values_mut() {
            f.at.0 += 100_000_000;
        }
        let mut failed = completed.clone();
        failed.id = "failed".into();
        failed.obligations[0].status = Status::Failed {
            reason: "missing beat".into(),
        };
        for p in [completed, newer, failed] {
            ledger.commit(p).unwrap();
        }
        ledger.retire_completed(SimTime(1_000_000_000));
        assert_eq!(
            ledger.active,
            BTreeSet::from(["write".into(), "newer".into(), "failed".into()])
        );
        assert!(ledger.get("completed").is_ok());
        // Internal historical assessments must still consult archived bounds.
        let bound = template.fact(FactKey::RowCloseReady);
        let historical = ledger
            .evaluate(
                "pre",
                SimTime(0),
                SimTime(0),
                &[Requirement {
                    capability: Capability::CloseRow,
                    target: Some(BankKey {
                        pc: template.address.pc,
                        sid: template.address.sid,
                        bank: template.address.bank,
                    }),
                    at: SimTime(0),
                    edge: Edge::Rising,
                    forecast: false,
                    evidence: bound.evidence.clone(),
                }],
                &[],
                None,
            )
            .unwrap();
        assert_eq!(historical.archived_plan_count, 0);
        assert!(
            historical
                .blockers
                .iter()
                .any(|b| b.producer.operation == "completed")
        );
        assert_eq!(
            ledger.get("write").unwrap().obligations[0].status,
            Status::Planned
        );
        ledger.cancel_pending(SimTime(1_000_000_001), "reset");
        ledger.retire_completed(SimTime(1_000_000_002));
        assert!(ledger.active.is_empty());
        assert!(ledger.dominant.is_empty());
        assert_eq!(
            ledger.get("failed").unwrap().obligations[0].status,
            Status::Failed {
                reason: "missing beat".into()
            }
        );
    }
    #[test]
    fn physical_declarations_must_precede_data_execution() {
        let (mut ledger, declaration) = accepted_write();
        ledger
            .operations
            .get_mut("write")
            .unwrap()
            .facts
            .get_mut(&FactKey::DataStart)
            .unwrap()
            .status = Status::Confirmed;
        let before = crate::snapshot::encode(b"retirement", &ledger, "test").unwrap();
        assert!(
            ledger
                .declare_physical_edges(0, declaration)
                .unwrap_err()
                .contains("after data execution")
        );
        assert_eq!(
            crate::snapshot::encode(b"retirement", &ledger, "test").unwrap(),
            before
        );
    }
    #[test]
    fn missing_adapter_receipt_is_internal_without_reclassifying_controller_input() {
        use crate::response::FailureKind;
        let (mut ledger, declaration) = accepted_write();
        let window = declaration.samples[0].clone();
        let missing = ledger.fulfill("write", 0, window.at).unwrap_err();
        assert!(missing.write_fault.is_some());
        ledger.declare_physical_edges(0, declaration).unwrap();
        for confirmed in [false, true] {
            if confirmed {
                ledger
                    .confirm_physical_edge(0, window.at, crate::pins::Edge::Rising)
                    .unwrap();
            }
            let failure = ledger.fulfill("write", 0, window.at).unwrap_err();
            assert_eq!(failure.kind, FailureKind::Internal);
            assert!(failure.write_fault.is_none());
            assert!(failure.message.contains("hold_until=17010000"));
            assert_eq!(
                ledger.get("write").unwrap().obligations[0].status,
                Status::Planned
            );
        }
    }
    #[test]
    fn simulator_does_not_blame_controller_when_physical_adapter_omits_receipt() {
        use crate::response::{Cause, DeviceConsequence, DiagnosticKind};
        let (_, declaration) = accepted_write();
        let at = declaration.samples[0].at;
        let edges = declaration.edges.clone();
        let mut core = accepted_core();
        core.declare_physical_write(0, declaration).unwrap();
        for (time, edge) in edges.into_iter().filter(|(time, _)| *time <= at) {
            core.confirm_physical_write_edge(0, time, edge).unwrap();
        }
        assert!(
            core.run_until(at)
                .unwrap_err()
                .contains("sample receipt missing")
        );
        let diagnostic = core.diagnostics().last().unwrap();
        assert_eq!(diagnostic.kind, DiagnosticKind::InternalError);
        assert_eq!(diagnostic.consequence, DeviceConsequence::InternalFailure);
        assert!(
            diagnostic.causes.iter().any(
                |cause| matches!(cause,Cause::Obligation(r) if r.operation=="write"&&r.index==0)
            )
        );
        assert_eq!(
            core.inspect().operations[0].obligations[0].status,
            Status::Planned
        );
        assert!(
            core.inspect().operations[0].obligations[0]
                .failure
                .is_none()
        );
        assert!(core.inspect().stopped);
    }
    #[test]
    fn common_obligations_detect_silent_deadlines_and_observed_phase_errors() {
        use crate::write_strobe::StrobeFaultKind;
        let (mut ledger, declaration) = accepted_write();
        let (at, edge) = declaration.edges[0];
        ledger.declare_physical_edges(0, declaration).unwrap();
        assert!(
            ledger
                .assess_physical_edge(0, SimTime(at.0 - 1), None, false)
                .unwrap()
                .is_none()
        );
        let missing = ledger
            .assess_physical_edge(0, at, None, false)
            .unwrap()
            .unwrap();
        assert_eq!(missing.kind, StrobeFaultKind::MissingEdge);
        assert_eq!(missing.operations, vec!["write"]);
        assert_eq!(missing.expected_at, Some(at));
        assert_eq!(missing.expected_edge, Some(edge));
        assert_eq!(missing.ck_fs, 1_000_000);
        assert_eq!(missing.wl_cycles, 4);
        assert_eq!(missing.dqss_fs, 0);
        assert!(
            ledger
                .assess_physical_edge(0, at, Some(edge), false)
                .unwrap()
                .is_none()
        );
        assert_eq!(ledger.next_physical_edge(0), Some((at, edge))); // Assessment does not fabricate receipt.
        let late = ledger
            .assess_physical_edge(0, SimTime(at.0 + 1), Some(edge), false)
            .unwrap()
            .unwrap();
        assert_eq!(late.kind, StrobeFaultKind::MissingEdge);
        let early = ledger
            .assess_physical_edge(0, SimTime(at.0 - 1), Some(edge), false)
            .unwrap()
            .unwrap();
        assert_eq!(early.kind, StrobeFaultKind::UnexpectedPhase);
        let opposite = if edge == crate::pins::Edge::Rising {
            crate::pins::Edge::Falling
        } else {
            crate::pins::Edge::Rising
        };
        assert_eq!(
            ledger
                .assess_physical_edge(0, at, Some(opposite), false)
                .unwrap()
                .unwrap()
                .kind,
            StrobeFaultKind::UnexpectedPhase
        );
        assert_eq!(
            ledger
                .assess_physical_edge(0, at, None, true)
                .unwrap()
                .unwrap()
                .kind,
            StrobeFaultKind::InvalidDifferential
        );
        assert!(
            ledger
                .assess_physical_edge(1, at, None, false)
                .unwrap()
                .is_none()
        );
        ledger.fail_physical(&missing).unwrap();
        assert!(
            ledger
                .physical_edges()
                .all(|e| matches!(e.status, Status::Failed { .. }))
        );
        assert!(
            ledger
                .get("write")
                .unwrap()
                .obligations
                .iter()
                .all(|o| matches!(o.status, Status::Failed { .. }))
        );
    }
    #[test]
    fn common_edge_receipts_and_extra_edge_keep_confirmed_history() {
        use crate::write_strobe::StrobeFaultKind;
        let (mut ledger, declaration) = accepted_write();
        let edges = declaration.edges.clone();
        ledger.declare_physical_edges(0, declaration).unwrap();
        for (at, edge) in &edges {
            assert!(
                ledger
                    .assess_physical_edge(0, *at, Some(*edge), false)
                    .unwrap()
                    .is_none()
            );
            ledger.confirm_physical_edge(0, *at, *edge).unwrap();
        }
        let at = SimTime(edges.last().unwrap().0.0 + 1);
        assert!(
            ledger
                .assess_physical_edge(0, at, None, false)
                .unwrap()
                .is_none()
        );
        let extra = ledger
            .assess_physical_edge(0, at, Some(crate::pins::Edge::Rising), false)
            .unwrap()
            .unwrap();
        assert_eq!(extra.kind, StrobeFaultKind::ExtraEdge);
        assert_eq!(extra.operations, vec!["write"]);
        assert_eq!(extra.expected_at, None);
        ledger.fail_physical(&extra).unwrap();
        assert!(
            ledger
                .physical_edges()
                .all(|e| e.status == Status::Confirmed)
        );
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
            metadata_reports: vec![],
            raw_reports: vec![],
            at: window.at,
            confirmed_at: SimTime(window.hold_until.0 - 1),
            input: crate::device::WriteInput {
                transfer: "write".into(),
                index: 0,
                beat: Beat {
                    value: 0,
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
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
            reset_at: None,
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
    #[test]
    fn compaction_keeps_dependency_closure_future_requests_and_live_plans() {
        let (mut ledger, _) = accepted_write();
        let fact = |op: &str, key, at: u64, event, dependencies| ControlFact {
            reference: FactRef {
                operation: op.into(),
                fact: key,
            },
            at: SimTime(at),
            scope: Scope::Channel,
            event,
            input: ControlInputSource::Normalized,
            constraints: vec![],
            evidence: RuleRef::new("unit", "unit"),
            dependencies,
        };
        let input = |requested: u64| ControlEvent::Input {
            requested_at: SimTime(requested),
            command: crate::device::Command::RowNop,
        };
        let executed = ControlEvent::CommandExecution {
            start: SimTime(1),
            command: crate::device::Command::RowNop,
        };
        let anchor = FactRef {
            operation: "anchor".into(),
            fact: FactKey::CommandExecution,
        };
        for f in [
            // Old and unreferenced: retired.
            fact("stale", FactKey::InputObserved, 1, input(1), vec![]),
            // Old but a dependency of a recent fact: kept.
            fact(
                "anchor",
                FactKey::CommandExecution,
                1,
                executed.clone(),
                vec![],
            ),
            fact(
                "recent",
                FactKey::CommandExecution,
                900,
                executed,
                vec![anchor],
            ),
            // Received long ago for a request still in the future: kept.
            fact("future", FactKey::InputObserved, 1, input(5_000), vec![]),
            // The receipt of a live (still active) plan: kept.
            fact("write", FactKey::InputObserved, 1, input(1), vec![]),
        ] {
            ledger.commit_control(f).unwrap();
        }
        ledger.compact(SimTime(500));
        let kept: BTreeSet<String> = ledger
            .control_facts()
            .map(|f| f.reference.operation.clone())
            .collect();
        assert_eq!(
            kept,
            BTreeSet::from([
                "anchor".into(),
                "recent".into(),
                "future".into(),
                "write".into()
            ])
        );
        let view = ledger.retention_view(0);
        assert_eq!(view.retired_control_facts, 1);
        // The pending WRITE plan itself is never retired.
        assert!(ledger.get("write").is_ok());
        assert_eq!(view.retired_operations, 0);
        // Not even when it lies far behind the cut: pending (and failed) work
        // stays live however old it is; only terminal history is retired.
        ledger.compact(SimTime(u64::MAX / 4));
        assert!(ledger.get("write").is_ok());
        assert!(
            ledger.physical_samples.is_empty()
                || ledger
                    .physical_samples
                    .values()
                    .all(|w| w.operation == "write")
        );
        assert_eq!(ledger.retention_view(0).retired_operations, 0);
    }
    #[test]
    fn read_trains_own_controller_edges_and_device_output_window() {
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
            (13_000_000, "read", Command::Read { bank, column: 3 }),
        ] {
            core.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(at),
                commands: vec![CommandInput {
                    id: id.into(),
                    command,
                }],
                writes: vec![],
            })
            .unwrap();
        }
        core.run_until(SimTime(14_000_000)).unwrap();
        let mut ledger = Ledger::default();
        let read = core
            .inspect()
            .operations
            .into_iter()
            .find(|p| p.id == "read")
            .unwrap();
        ledger.commit(read).unwrap();
        let declaration = crate::read_strobe::ReadEdgeDeclaration {
            pc: 0,
            operation: "read".into(),
            edges: vec![
                (SimTime(20_000_000), crate::pins::Edge::Rising),
                (SimTime(20_250_000), crate::pins::Edge::Falling),
            ],
            outputs_until: SimTime(25_000_000),
            ck: crate::types::SimDuration(1_000_000),
            rl: 6,
            dqss_fs: 0,
            source: "unit".into(),
        };
        ledger
            .declare_physical_read_edges(declaration.clone())
            .unwrap();
        assert!(ledger.declare_physical_read_edges(declaration).is_err());
        // READ activity is scoped per PC and is not WRITE activity.
        assert!(ledger.physical_read_pending(0, SimTime(14_000_000)));
        assert!(!ledger.physical_read_pending(1, SimTime(14_000_000)));
        assert!(!ledger.physical_write_pending(0));
        // Once the owed edges are observed, the device output window still
        // holds the PC until its declared end.
        for (at, edge) in [
            (SimTime(20_000_000), crate::pins::Edge::Rising),
            (SimTime(20_250_000), crate::pins::Edge::Falling),
        ] {
            ledger.confirm_physical_edge(0, at, edge).unwrap();
        }
        assert!(ledger.physical_read_pending(0, SimTime(24_999_999)));
        assert!(!ledger.physical_read_pending(0, SimTime(25_000_000)));
    }
    #[test]
    fn common_facts_own_write_activity_and_deferred_fault_adjudication() {
        let (mut ledger, declaration) = accepted_write();
        assert!(!ledger.physical_write_pending(0));
        ledger
            .declare_physical_edges(0, declaration.clone())
            .unwrap();
        // Activity is scoped: PC1 is independent of PC0's WRITE train.
        assert!(ledger.physical_write_pending(0));
        assert!(!ledger.physical_write_pending(1));
        let (owed, edge) = declaration.edges[1];
        let fault = |kind, detected: SimTime| crate::write_strobe::PhysicalWriteFault {
            direction: crate::write_strobe::StrobeDirection::Write,
            kind,
            operations: vec!["write".into()],
            expected_at: Some(owed),
            expected_edge: Some(edge),
            actual_edge: None,
            detected_at: detected,
            ck_fs: 1_000_000,
            wl_cycles: 4,
            dqss_fs: 0,
            source: "unit".into(),
        };
        use crate::write_strobe::StrobeFaultKind as K;
        let missing = fault(K::MissingEdge, SimTime(owed.0 + 5_000));
        // A missing edge takes effect at the owed edge, not at discovery.
        assert_eq!(Ledger::physical_fault_boundary(&missing), owed);
        assert!(!ledger.physical_fault_superseded(&missing).unwrap());
        // Cancellation at the boundary keeps the earlier physical failure.
        let mut same_time = ledger.clone();
        same_time.cancel_pending(owed, "reset");
        assert!(!same_time.physical_fault_superseded(&missing).unwrap());
        // Cancellation strictly before the boundary makes the stale fault inert,
        // and cancelled obligations no longer count as WRITE activity.
        ledger.cancel_pending(SimTime(owed.0 - 1), "reset");
        assert!(ledger.physical_fault_superseded(&missing).unwrap());
        assert!(!ledger.physical_write_pending(0));
        // Non-missing faults are bounded by their observed discovery time.
        let late = fault(K::UnexpectedPhase, SimTime(owed.0 - 2));
        assert_eq!(Ledger::physical_fault_boundary(&late), SimTime(owed.0 - 2));
        assert!(!ledger.physical_fault_superseded(&late).unwrap());
    }
}
