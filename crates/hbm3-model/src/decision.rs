//! Composite decisions for the migrated fixed-clock logical command path.
//! Allowed is conditional on the recorded view and absence of new input. It
//! does not certify physical pin sampling or a vendor timing profile.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::{
    contracts::{Evaluation, RuleRef, Scope},
    device::{BankKey, BankState, CommandInput},
    response::Cause,
    timing::Assessment,
    types::SimTime,
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DecisionStatus {
    Allowed,
    BlockedUntil,
    Indeterminate,
    NeedsAction,
    Unsupported,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BankPredicate {
    Idle,
    Active,
    NotRefreshing,
}
impl BankPredicate {
    pub(crate) fn accepts(self, state: &BankState) -> bool {
        match self {
            Self::Idle => *state == BankState::Idle,
            Self::Active => matches!(state, BankState::Active { .. }),
            Self::NotRefreshing => !matches!(state, BankState::Refreshing { .. }),
        }
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StateCheck {
    pub bank: BankKey,
    pub at: SimTime,
    pub predicate: BankPredicate,
    pub observed: BankState,
    pub projected: bool,
    pub certain: bool,
    /// When the currently idle bank became idle, if it happened after the
    /// command reference. A later decode cannot retroactively satisfy it.
    pub idle_after_reference: Option<SimTime>,
    pub satisfied: bool,
    pub rule: RuleRef,
    pub facts: Vec<crate::contracts::FactRef>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Evidence {
    State(StateCheck),
    CommandSlot {
        column: bool,
        at: SimTime,
        owner: String,
    },
    References(Vec<Cause>),
    ModeRegister(crate::registers::RegisterViolation),
    RefreshRound(crate::refresh::RoundViolation),
    RefreshAccounting(crate::refresh::AccountingViolation),
    RefreshManagement(crate::rfm::RaaViolation),
    RefreshManagementLevelChange(crate::rfm::RaaLevelChangeViolation),
    Initialization(crate::lifecycle::CommandReadiness),
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Blocker {
    pub facts: Vec<crate::contracts::FactRef>,
    pub status: DecisionStatus,
    pub scope: Scope,
    pub rule: RuleRef,
    pub at: SimTime,
    pub conditional_earliest_start: Option<SimTime>,
    pub evidence: Evidence,
    pub detail: String,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Coverage {
    pub logical_fixed_clock: bool,
    pub physical_sampling: bool,
    pub simultaneous_peers: bool,
    pub unsupported_command: bool,
    pub evaluated_domains: Vec<Domain>,
    #[serde(default)]
    pub control_input: Option<crate::contracts::ControlInputSource>,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Domain {
    InputAdmission,
    CommandBus,
    Initialization,
    WrapperPort,
    Power,
    BankState,
    CommandIntervals,
    DataFactsAndResources,
    PendingCommands,
    ModeRegisters,
    RefreshRounds,
    RefreshAccounting,
    RefreshManagement,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandDecision {
    pub request: Option<crate::contracts::ControlFact>,
    pub status: DecisionStatus,
    pub candidate_start: SimTime,
    pub states: Vec<StateCheck>,
    pub timing: Assessment,
    pub data: Evaluation,
    /// Non-interval constraints (state, slots, power, lifecycle, evidence).
    pub blockers: Vec<Blocker>,
    /// A conditional lower bound, never a promised next executable command.
    pub conditional_earliest_start: Option<SimTime>,
    pub coverage: Coverage,
}
impl CommandDecision {
    pub(crate) fn new(start: u64) -> Self {
        Self {
            request: None,
            status: DecisionStatus::Allowed,
            candidate_start: SimTime(start),
            states: vec![],
            timing: Assessment::default(),
            data: Evaluation::allowed(),
            blockers: vec![],
            conditional_earliest_start: None,
            coverage: Coverage {
                logical_fixed_clock: true,
                physical_sampling: false,
                simultaneous_peers: false,
                unsupported_command: false,
                evaluated_domains: vec![],
                control_input: None,
            },
        }
    }
    pub(crate) fn finish(&mut self) {
        use crate::contracts::EvaluationStatus as D;
        use DecisionStatus as S;
        for blocker in &mut self.blockers {
            if let Evidence::References(causes) = &blocker.evidence {
                for cause in causes {
                    if let Cause::Fact(reference) = cause
                        && !blocker.facts.contains(reference)
                    {
                        blocker.facts.push(reference.clone());
                    }
                }
            }
            if let Some(request) = &self.request
                && !blocker.facts.contains(&request.reference)
            {
                blocker.facts.push(request.reference.clone());
            }
        }
        let mut statuses: Vec<_> = self.blockers.iter().map(|b| b.status).collect();
        statuses.push(match self.data.status {
            D::Allowed => S::Allowed,
            D::BlockedUntil => S::BlockedUntil,
            D::Indeterminate => S::Indeterminate,
            D::NeedsAction => S::NeedsAction,
        });
        if !self.timing.violations.is_empty() {
            statuses.push(S::BlockedUntil);
        }
        self.status = [
            S::Unsupported,
            S::NeedsAction,
            S::Indeterminate,
            S::BlockedUntil,
        ]
        .into_iter()
        .find(|s| statuses.contains(s))
        .unwrap_or(S::Allowed);
        self.coverage.unsupported_command |=
            self.blockers.iter().any(|b| b.status == S::Unsupported);
        self.conditional_earliest_start = self
            .blockers
            .iter()
            .filter_map(|b| b.conditional_earliest_start)
            .chain(self.data.conditional_earliest)
            .chain(self.timing.violations.iter().map(|v| {
                SimTime(
                    v.earliest
                        .0
                        .saturating_sub(v.candidate_at.0.saturating_sub(self.candidate_start.0)),
                )
            }))
            .max();
    }
    pub(crate) fn message(&self) -> String {
        let mut messages: Vec<_> = self
            .blockers
            .iter()
            .map(|b| format!("{}: {}; {}", b.rule.rule, b.detail, b.rule.source))
            .collect();
        if let Err(message) = self.data.require_allowed() {
            messages.push(message);
        }
        if !self.timing.violations.is_empty() {
            messages.push(crate::response::Failure::timing(self.timing.violations.clone()).message);
        }
        messages.join("; ")
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandEvaluation {
    pub state_version: String,
    pub observed_at: SimTime,
    pub candidate: CommandInput,
    pub decision: CommandDecision,
}
