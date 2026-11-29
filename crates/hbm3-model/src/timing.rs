//! Typed timing operators. Callers commit history only after a whole command batch is accepted.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::{
    Result,
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EventKind {
    ActStart,
    Activate,
    ReadStart,
    WriteStart,
    WriteRecoveryStart,
    Precharge,
    RefreshBank,
    RefreshAll,
    ModeRegisterSet,
    PowerDownEnter,
    PowerDownExit,
    SelfRefreshEnter,
    SelfRefreshExit,
    SelfRefreshHold,
    CaAccess,
    CaParityDisable,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Scope {
    pub channel: u16,
    pub pc: u8,
    pub sid: u8,
    pub bank: u8,
    /// A READ/WRITE issued with DWORD loopback enabled (MR7 OP0): it is a
    /// DWORD MISR operation, not an array access (section 6.8.2).
    #[serde(default)]
    pub dword_loopback: bool,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Relation {
    SameChannel,
    SamePc,
    SameBank,
    SameGroup,
    SameGroupDifferentBank,
    DifferentBank,
    DifferentGroup,
    DifferentGroupSameSid,
    DifferentSid,
    /// Different SID, where neither command is a DWORD MISR operation:
    /// tCCDR does not apply with DWORD loopback enabled (Table 93 note 17).
    DifferentSidOutsideDwordLoopback,
}
impl Scope {
    fn matches(self, other: Self, relation: Relation) -> bool {
        if self.channel != other.channel {
            return false;
        }
        if relation == Relation::SameChannel {
            return true;
        }
        if self.pc != other.pc {
            return false;
        }
        match relation {
            Relation::SameChannel => true,
            Relation::SamePc => true,
            Relation::SameBank => self.sid == other.sid && self.bank == other.bank,
            Relation::SameGroup => self.sid == other.sid && self.bank / 4 == other.bank / 4,
            Relation::SameGroupDifferentBank => {
                self.sid == other.sid && self.bank / 4 == other.bank / 4 && self.bank != other.bank
            }
            Relation::DifferentBank => self.sid != other.sid || self.bank != other.bank,
            Relation::DifferentGroup => self.sid != other.sid || self.bank / 4 != other.bank / 4,
            Relation::DifferentGroupSameSid => {
                self.sid == other.sid && self.bank / 4 != other.bank / 4
            }
            Relation::DifferentSid => self.sid != other.sid,
            Relation::DifferentSidOutsideDwordLoopback => {
                self.sid != other.sid && !self.dword_loopback && !other.dword_loopback
            }
        }
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TimingEvent {
    pub id: String,
    pub at: SimTime,
    pub kind: EventKind,
    pub scope: Scope,
}
#[derive(Debug, Clone)]
pub enum Operator {
    MinimumInterval {
        from: EventKind,
        to: EventKind,
        relation: Relation,
        minimum: SimDuration,
    },
    /// At most `limit` counted events in (candidate.at-window, candidate.at].
    RollingCount {
        counted: Vec<EventKind>,
        relation: Relation,
        window: SimDuration,
        limit: usize,
    },
}
#[derive(Debug, Clone)]
pub struct Rule {
    pub parameters: Vec<crate::contracts::ParameterBinding>,
    pub id: String,
    pub source: String,
    pub operator: Operator,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Violation {
    pub parameters: Vec<crate::contracts::ParameterBinding>,
    pub facts: Vec<crate::contracts::FactRef>,
    pub rule: String,
    pub source: String,
    pub event_id: String,
    pub reference_ids: Vec<String>,
    /// Nonnegative elapsed time. For a future peer reference this is zero;
    /// `candidate_at` and `references[].at` retain the signed ordering evidence.
    pub actual_fs: u64,
    pub required_fs: u64,
    pub earliest: SimTime,
    pub scope: Scope,
    pub candidate_at: SimTime,
    pub references: Vec<TimingEvent>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RuleCheck {
    pub parameters: Vec<crate::contracts::ParameterBinding>,
    pub facts: Vec<crate::contracts::FactRef>,
    pub rule: String,
    pub source: String,
    pub event: TimingEvent,
    pub references: Vec<TimingEvent>,
    pub required_fs: u64,
    pub violated: bool,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Assessment {
    pub checks: Vec<RuleCheck>,
    pub violations: Vec<Violation>,
}
/// Only the declared interval/count families, not complete command legality.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IntervalQuery {
    pub candidate_start: SimTime,
    pub observed_at: SimTime,
    pub assessment: Assessment,
    /// In command-start coordinates (ACT's actual-activation offset removed).
    /// State, slots, future inputs and other constraint families still apply.
    pub conditional_earliest_start: Option<SimTime>,
}

/// Evaluate declarations against immutable references. This is also used by
/// TimingHistory and the real device; it does not commit, sort in-place, or
/// infer protocol rules. A future peer reference is a conflict, not u64 wrap.
pub fn evaluate(
    rules: &[Rule],
    history: &[TimingEvent],
    event: &TimingEvent,
) -> Result<Assessment> {
    evaluate_with_clock(rules, history, event, None)
}
impl Rule {
    /// A minimum interval whose profile parameter is given in CK cycles
    /// requires that many valid CK cycles (Table 93 nCK), not elapsed time.
    pub fn cycle_count(&self) -> Option<u64> {
        let Operator::MinimumInterval { .. } = self.operator else {
            return None;
        };
        self.parameters
            .first()
            .filter(|p| p.unit == crate::config::Unit::CkCycles)
            .map(|p| p.value)
    }
}
/// As `evaluate`, with the device's valid CK runs: a cycle-counted interval
/// ends at its reference's `n`-th same-phase tick that CK actually carries
/// (SPEC section 6; design decision #3); a time interval keeps physical
/// elapsed time. Without `clock`, CK is taken as one continuous epoch.
pub fn evaluate_with_clock(
    rules: &[Rule],
    history: &[TimingEvent],
    event: &TimingEvent,
    clock: Option<&crate::clock_edges::ClockEdges>,
) -> Result<Assessment> {
    let mut out = Assessment::default();
    for rule in rules {
        let (references, required, violation) = match &rule.operator {
            Operator::MinimumInterval {
                from,
                to,
                relation,
                minimum,
            } if *to == event.kind => {
                let previous = history
                    .iter()
                    .filter(|p| p.kind == *from && event.scope.matches(p.scope, *relation))
                    .max_by(|a, b| (a.at, &a.id).cmp(&(b.at, &b.id)));
                let references: Vec<_> = previous.into_iter().cloned().collect();
                let violation = if let Some(previous) = previous {
                    let earliest = match (rule.cycle_count(), clock) {
                        // A stopped CK supplies no more ticks: the stop
                        // itself is the only known lower bound.
                        (Some(n), Some(clock)) => {
                            SimTime(match clock.after_ticks(previous.at.0, n)? {
                                Some(t) => t,
                                None => clock
                                    .stopped()
                                    .unwrap_or(previous.at.0)
                                    .max(event.at.0.saturating_add(1)),
                            })
                        }
                        _ => previous.at.checked_add(*minimum)?,
                    };
                    (event.at < earliest).then(|| Violation {
                        parameters: rule.parameters.clone(),
                        facts: vec![],
                        rule: rule.id.clone(),
                        source: rule.source.clone(),
                        event_id: event.id.clone(),
                        reference_ids: vec![previous.id.clone()],
                        // Nonnegative, as `actual_fs`: a future peer reference
                        // or a stopped CK can put `earliest` before it.
                        actual_fs: event.at.0.saturating_sub(previous.at.0),
                        required_fs: earliest.0.saturating_sub(previous.at.0),
                        earliest,
                        scope: event.scope,
                        candidate_at: event.at,
                        references: references.clone(),
                    })
                } else {
                    None
                };
                (references, minimum.0, violation)
            }
            Operator::RollingCount {
                counted,
                relation,
                window,
                limit,
            } if counted.contains(&event.kind) => {
                if *limit == 0 {
                    return Err("rolling count requires positive limit".into());
                }
                let mut recent: Vec<_> = history
                    .iter()
                    .filter(|p| {
                        counted.contains(&p.kind)
                            && event.scope.matches(p.scope, *relation)
                            && p.at <= event.at
                            && event.at.0.saturating_sub(p.at.0) < window.0
                    })
                    .cloned()
                    .collect();
                recent.sort_by(|a, b| (a.at, &a.id).cmp(&(b.at, &b.id)));
                let violation = if recent.len() >= *limit {
                    let boundary = &recent[recent.len().saturating_sub(*limit)];
                    Some(Violation {
                        parameters: rule.parameters.clone(),
                        facts: vec![],
                        rule: rule.id.clone(),
                        source: rule.source.clone(),
                        event_id: event.id.clone(),
                        reference_ids: recent.iter().map(|p| p.id.clone()).collect(),
                        actual_fs: event.at.0.saturating_sub(boundary.at.0),
                        required_fs: window.0,
                        earliest: boundary.at.checked_add(*window)?,
                        scope: event.scope,
                        candidate_at: event.at,
                        references: recent.clone(),
                    })
                } else {
                    None
                };
                (recent, window.0, violation)
            }
            _ => continue,
        };
        out.checks.push(RuleCheck {
            parameters: rule.parameters.clone(),
            facts: vec![],
            rule: rule.id.clone(),
            source: rule.source.clone(),
            event: event.clone(),
            references,
            required_fs: required,
            violated: violation.is_some(),
        });
        if let Some(violation) = violation {
            out.violations.push(violation);
        }
    }
    Ok(out)
}
#[derive(Debug, Clone)]
pub struct TimingHistory {
    rules: Vec<Rule>,
    events: VecDeque<TimingEvent>,
    retention: u64,
    frontier: Option<SimTime>,
}
impl TimingHistory {
    pub fn new(rules: Vec<Rule>) -> Result<Self> {
        let mut retention = 0;
        let mut ids = std::collections::BTreeSet::new();
        for rule in &rules {
            if rule.id.is_empty() || rule.source.is_empty() || !ids.insert(&rule.id) {
                return Err("timing rule needs unique ID and source".into());
            }
            let span = match &rule.operator {
                Operator::MinimumInterval { minimum, .. } => minimum.0,
                Operator::RollingCount {
                    window,
                    limit,
                    counted,
                    ..
                } => {
                    if *limit == 0 || counted.is_empty() {
                        return Err("invalid rolling window".into());
                    }
                    window.0
                }
            };
            if span == 0 {
                return Err("timing bound must be positive".into());
            }
            retention = retention.max(span);
        }
        Ok(Self {
            rules,
            events: VecDeque::new(),
            retention,
            frontier: None,
        })
    }
    pub fn check(&self, event: &TimingEvent) -> Result<Vec<Violation>> {
        if self.frontier.is_some_and(|t| event.at < t) {
            return Err("timing event predates committed history".into());
        }
        Ok(evaluate(
            &self.rules,
            &self.events.iter().cloned().collect::<Vec<_>>(),
            event,
        )?
        .violations)
    }

    /// Batch checking uses a cloned history and includes simultaneous candidate interactions.
    /// Acceptance is atomic. Rejecting a batch leaves history and its frontier untouched.
    pub fn accept_batch(&mut self, events: &[TimingEvent]) -> Result<Vec<Violation>> {
        if events.windows(2).any(|w| w[0].at != w[1].at) {
            return Err("timing batch must have one timestamp".into());
        }
        let mut staged = self.clone();
        let mut violations = Vec::new();
        // Evaluate in both directions at equal time: scope relation is symmetric, but from/to is not.
        for (i, event) in events.iter().enumerate() {
            let mut view = self.clone();
            for (j, peer) in events.iter().enumerate() {
                if i != j {
                    view.commit(peer.clone())?;
                }
            }
            violations.extend(view.check(event)?);
            staged.commit(event.clone())?;
        }
        if violations.is_empty() {
            *self = staged;
        }
        Ok(violations)
    }
    fn commit(&mut self, event: TimingEvent) -> Result<()> {
        if self.frontier.is_some_and(|t| event.at < t) {
            return Err("nonmonotonic timing history".into());
        }
        self.frontier = Some(event.at);
        while self
            .events
            .front()
            .is_some_and(|p| event.at.0.saturating_sub(p.at.0) >= self.retention)
        {
            self.events.pop_front();
        }
        self.events.push_back(event);
        Ok(())
    }
    pub fn retained_events(&self) -> usize {
        self.events.len()
    }
}
