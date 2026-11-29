//! Causal identities for decisions and committed state. Input receipt is
//! evidence of a request, never evidence that its command executed.
use super::*;
use crate::{
    contracts::{
        ControlEvent, ControlFact, ControlInputSource, FactRef, ParameterBinding, ParameterOrigin,
        RuleRef, Scope, StateSubject,
    },
    decision::CommandDecision,
};
impl Simulator {
    pub(super) fn request_fact(&self, at: u64, input: &CommandInput) -> ControlFact {
        ControlFact {
            reference: FactRef {
                operation: input.id.clone(),
                fact: FactKey::CandidateRequest,
            },
            at: self
                .contracts
                .control_fact(&FactRef {
                    operation: input.id.clone(),
                    fact: FactKey::InputObserved,
                })
                .map_or(SimTime(self.now), |f| f.at),
            scope: Scope::Channel,
            event: ControlEvent::Input {
                requested_at: SimTime(at),
                command: input.command.clone(),
            },
            input: ControlInputSource::QueryRequest,
            evidence: RuleRef::new(
                "candidate request",
                "docs/architecture.md and docs/profiles-and-adaptation.md; request does not certify execution",
            ),
            constraints: vec![],
            dependencies: vec![],
        }
    }
    pub(super) fn bind_request(&self, issued: &Issued, out: &mut CommandDecision) {
        if out.request.is_none() {
            let submitted = self.contracts.control_fact(&FactRef {
                operation: issued.id.clone(),
                fact: FactKey::InputObserved,
            });
            let command = if let Some(ControlFact {
                event: ControlEvent::Input { command, .. },
                ..
            }) = submitted
            {
                command
            } else {
                issued.received_command.as_ref().unwrap_or(&issued.command)
            };
            out.request = Some(self.request_fact(
                issued.start,
                &CommandInput {
                    id: issued.id.clone(),
                    command: command.clone(),
                },
            ));
        }
    }
    pub(super) fn source(&self, subject: StateSubject) -> FactRef {
        self.contracts.state_source(subject)
    }
    pub(super) fn source_cause(&self, subject: StateSubject) -> Cause {
        Cause::Fact(self.source(subject))
    }
    pub(super) fn input_cause(&self, operation: &str) -> Cause {
        Cause::Fact(FactRef {
            operation: operation.into(),
            fact: FactKey::InputObserved,
        })
    }
    pub(super) fn command_cause(&self, operation: &str) -> Cause {
        Cause::Fact(FactRef {
            operation: operation.into(),
            fact: FactKey::CommandExecution,
        })
    }
    pub(super) fn timing_source(&self, operation: &str) -> FactRef {
        let accepted = FactRef {
            operation: operation.into(),
            fact: FactKey::CommandExecution,
        };
        if self.contracts.contains_fact(&accepted) {
            accepted
        } else {
            let received = FactRef {
                operation: operation.into(),
                fact: FactKey::InputObserved,
            };
            if self.contracts.contains_fact(&received) {
                received
            } else {
                FactRef {
                    operation: operation.into(),
                    fact: FactKey::CandidateRequest,
                }
            }
        }
    }
    /// The evaluated candidate is identified by its request fact in both a
    /// read-only query and the real commit, so the two decisions stay equal;
    /// the request fact itself records when (and whether) input was observed.
    fn candidate_source(&self, operation: &str) -> FactRef {
        let accepted = FactRef {
            operation: operation.into(),
            fact: FactKey::CommandExecution,
        };
        if self.contracts.contains_fact(&accepted) {
            accepted
        } else {
            FactRef {
                operation: operation.into(),
                fact: FactKey::CandidateRequest,
            }
        }
    }
    pub(super) fn bind_interval_sources(&self, assessment: &mut crate::timing::Assessment) {
        for check in &mut assessment.checks {
            check.facts = check
                .references
                .iter()
                .map(|e| self.timing_source(&e.id))
                .collect();
            check.facts.push(self.candidate_source(&check.event.id));
        }
        for violation in &mut assessment.violations {
            violation.facts = violation
                .references
                .iter()
                .map(|e| self.timing_source(&e.id))
                .collect();
            violation
                .facts
                .push(self.candidate_source(&violation.event_id));
        }
    }
    pub(super) fn ck_binding(&self) -> ParameterBinding {
        ParameterBinding {
            name: "CK".into(),
            value: self.ck(),
            unit: crate::config::Unit::Fs,
            origin: ParameterOrigin::Profile {
                field: "ck_period_fs".into(),
                evidence: None,
            },
        }
    }
    pub(super) fn observe_input(
        &mut self,
        at: SimTime,
        input: &CommandInput,
        source: ControlInputSource,
    ) -> Result<()> {
        let reference = FactRef {
            operation: input.id.clone(),
            fact: FactKey::InputObserved,
        };
        if self.contracts.control_fact(&reference).is_some() {
            return Ok(());
        }
        self.contracts.commit_control(ControlFact {
            reference,
            at: SimTime(self.now),
            scope: Scope::Channel,
            event: ControlEvent::Input {
                requested_at: at,
                command: input.command.clone(),
            },
            input: source,
            evidence: RuleRef::new(
                "input receipt",
                "docs/architecture.md and docs/profiles-and-adaptation.md; observed request, not an accepted command",
            ),
            constraints: vec![],
            dependencies: vec![self.lifecycle.configuration_origin()],
        })
    }
    pub(super) fn prepare_command_source(
        &self,
        issued: &Issued,
        decision: &CommandDecision,
        prepared: &mut PreparedCommand,
    ) -> Result<()> {
        let targets = self.affected_banks(&issued.command)?;
        let mut dependencies = vec![
            FactRef {
                operation: issued.id.clone(),
                fact: FactKey::InputObserved,
            },
            self.source(StateSubject::Lifecycle),
            self.source(StateSubject::PowerDown),
            self.source(StateSubject::SelfRefresh),
        ];
        for bank in &targets {
            dependencies.push(self.source(StateSubject::Bank(*bank)));
        }
        for address in [0, 1, 2, 3, 4, 5, 8, 9] {
            dependencies.push(self.source(StateSubject::Mode(address)));
        }
        if prepared.raa.is_some() {
            for bank in &targets {
                dependencies.push(self.source(StateSubject::Raa(*bank)));
            }
        }
        if prepared.refresh_rounds.is_some() {
            for bank in &targets {
                dependencies.push(self.source(StateSubject::RefreshRound {
                    pc: bank.pc,
                    sid: bank.sid,
                }));
            }
        }
        if prepared.refresh_accounting.is_some() {
            dependencies.push(self.source(StateSubject::RefreshAccounting));
        }
        if prepared.ecc_test.is_some() {
            for bank in &targets {
                dependencies.push(self.source(StateSubject::EccPair(bank.pc)));
            }
        }
        let mut unique = vec![];
        for reference in dependencies {
            if !unique.contains(&reference) {
                unique.push(reference);
            }
        }
        let mut parameters = issued.mode_parameters.clone();
        parameters.push(self.ck_binding());
        let reference = FactRef {
            operation: issued.id.clone(),
            fact: FactKey::CommandExecution,
        };
        prepared.source = Some(reference.clone());
        prepared.control_facts.push(ControlFact {
            reference,
            at: SimTime(self.now),
            scope: targets
                .first()
                .filter(|_| targets.len() == 1)
                .map_or(Scope::Channel, |b| Scope::Bank(*b)),
            event: ControlEvent::CommandExecution {
                start: SimTime(issued.start),
                command: issued.command.clone(),
            },
            input: ControlInputSource::MissionCommand,
            evidence: RuleRef::new(
                "committed command",
                "project command transaction; JESD238B.01 sections 6.3/6.9",
            )
            .with_parameters(parameters),
            constraints: decision
                .states
                .iter()
                .map(|s| s.rule.clone())
                .chain(decision.timing.checks.iter().map(|c| {
                    RuleRef::new(&c.rule, &c.source).with_parameters(c.parameters.clone())
                }))
                .collect(),
            dependencies: unique,
        });
        if prepared.refresh_rounds.is_some() {
            for bank in &targets {
                let subject = StateSubject::RefreshRound {
                    pc: bank.pc,
                    sid: bank.sid,
                };
                if !prepared.source_subjects.contains(&subject) {
                    prepared.source_subjects.push(subject);
                }
            }
        }
        if prepared.refresh_accounting.is_some() {
            prepared
                .source_subjects
                .push(StateSubject::RefreshAccounting);
        }
        if prepared.ecc_test.is_some() {
            for bank in &targets {
                let subject = StateSubject::EccPair(bank.pc);
                if !prepared.source_subjects.contains(&subject) {
                    prepared.source_subjects.push(subject);
                }
            }
        }
        Ok(())
    }
}
