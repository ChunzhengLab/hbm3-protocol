//! State predicates and simultaneous-effect compatibility. Command semantics
//! supply these declarations; the mechanism does not match command names.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::{
    Result,
    contracts::RuleRef,
    device::{BankKey, BankState},
    types::SimTime,
};

pub(crate) use crate::decision::BankPredicate;
#[derive(Debug, Clone)]
pub(crate) struct StateRequirement {
    pub bank: BankKey,
    pub at: SimTime,
    pub predicate: BankPredicate,
    pub source: RuleRef,
}
#[derive(Debug, Clone)]
pub(crate) struct StateEffect {
    pub bank: BankKey,
    pub at: SimTime,
    pub state: BankState,
    pub source: RuleRef,
}
#[derive(Debug, Default)]
pub(crate) struct StateContract {
    pub id: String,
    pub requirements: Vec<StateRequirement>,
    pub effects: Vec<StateEffect>,
}
impl StateContract {
    /// Future ACT state predicates are checked at activation, not its first
    /// encoding edge. An already-running precharge may finish between them.
    pub fn check_snapshot(&self, at: SimTime, bank: impl Fn(BankKey) -> BankState) -> Result<()> {
        for requirement in &self.requirements {
            if requirement.at <= at && !requirement.predicate.accepts(&bank(requirement.bank)) {
                return Err(format!(
                    "{}: {} requires {:?} bank {:?} at_fs={}; {}",
                    requirement.source.rule,
                    self.id,
                    requirement.predicate,
                    requirement.bank,
                    requirement.at.0,
                    requirement.source.source
                ));
            }
        }
        Ok(())
    }
}
/// The receipt of a same-time candidate: the resolvable fact behind it.
pub(crate) fn receipt(id: &str) -> crate::contracts::FactRef {
    crate::contracts::FactRef {
        operation: id.into(),
        fact: crate::contracts::FactKey::InputObserved,
    }
}
/// Conflicts carry both declarations' rules and both candidates' receipts.
pub(crate) fn check_peers(
    contracts: &[StateContract],
) -> std::result::Result<(), crate::response::Failure> {
    use crate::response::Failure;
    for (i, candidate) in contracts.iter().enumerate() {
        for (j, peer) in contracts.iter().enumerate() {
            if i == j {
                continue;
            }
            for requirement in &candidate.requirements {
                for effect in &peer.effects {
                    if requirement.bank == effect.bank
                        && effect.at <= requirement.at
                        && !requirement.predicate.accepts(&effect.state)
                    {
                        return Err(Failure::conflict(
                            format!(
                                "state prerequisite conflict: {} requires {:?} bank {:?} at_fs={}, producer={} changes it to {:?} at_fs={}; {} / {}",
                                candidate.id,
                                requirement.predicate,
                                requirement.bank,
                                requirement.at.0,
                                peer.id,
                                effect.state,
                                effect.at.0,
                                requirement.source.source,
                                effect.source.source
                            ),
                            vec![requirement.source.clone(), effect.source.clone()],
                            vec![receipt(&candidate.id), receipt(&peer.id)],
                            vec![],
                        ));
                    }
                }
            }
            for a in &candidate.effects {
                for b in &peer.effects {
                    if a.bank == b.bank && a.at == b.at && a.state != b.state {
                        return Err(Failure::conflict(
                            format!(
                                "incompatible state effects: {} / {} on {:?}; {} / {}",
                                candidate.id, peer.id, a.bank, a.source.source, b.source.source
                            ),
                            vec![a.source.clone(), b.source.clone()],
                            vec![receipt(&candidate.id), receipt(&peer.id)],
                            vec![],
                        ));
                    }
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn bank() -> BankKey {
        BankKey {
            pc: 0,
            sid: 0,
            bank: 0,
        }
    }
    fn reader(id: &str, predicate: BankPredicate) -> StateContract {
        StateContract {
            id: id.into(),
            requirements: vec![StateRequirement {
                bank: bank(),
                at: SimTime(10),
                predicate,
                source: RuleRef::new("state", "state operator test"),
            }],
            effects: vec![],
        }
    }
    #[test]
    fn common_bank_is_not_an_exclusive_lock() {
        let a = reader("a", BankPredicate::Active);
        let b = reader("b", BankPredicate::Active);
        check_peers(&[a, b]).unwrap();
        let a = reader("a", BankPredicate::NotRefreshing);
        let mut b = reader("b", BankPredicate::NotRefreshing);
        b.effects.push(StateEffect {
            bank: bank(),
            at: SimTime(10),
            state: BankState::Precharging { until: 20 },
            source: RuleRef::new("close", "state operator test"),
        });
        check_peers(&[a, b]).unwrap();
        let a = reader("a", BankPredicate::Active);
        let mut b = reader("b", BankPredicate::NotRefreshing);
        b.effects.push(StateEffect {
            bank: bank(),
            at: SimTime(10),
            state: BankState::Precharging { until: 20 },
            source: RuleRef::new("close", "state operator test"),
        });
        let conflict = check_peers(&[a, b]).unwrap_err();
        assert!(conflict.message.contains("state prerequisite conflict"));
        let evidence = conflict.conflict.unwrap();
        assert_eq!(evidence.facts, vec![receipt("a"), receipt("b")]);
        assert_eq!(evidence.rules.len(), 2);
    }
}
