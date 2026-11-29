//! One transactional preparation for normalized and sampled initialization.
use super::*;
use crate::{
    contracts::{
        ControlEvent, ControlFact, FactRef, ParameterBinding, ParameterOrigin, RuleRef, Scope,
    },
    decision::{Blocker, CommandDecision, DecisionStatus as S, Domain, Evidence},
    lifecycle::{InitAction, InitState},
};

pub(super) struct PreparedInitialization {
    pub lifecycle: crate::lifecycle::Lifecycle,
    pub port: crate::ieee1500::PortState,
    pub fact: ControlFact,
    pub reset_source: Option<crate::lifecycle::ResetSource>,
    /// RESET_n or power-up asserted, even under an HBM_RESET hold: a chip
    /// reset reloads the lane shadow and satisfies a hard repair's reset.
    pub external_reset: bool,
}
fn missing(
    out: &mut CommandDecision,
    status: S,
    rule: &str,
    source: &str,
    detail: &str,
    reference: FactRef,
) {
    out.blockers.push(Blocker {
        facts: vec![],
        status,
        scope: Scope::Channel,
        rule: RuleRef::new(rule, source),
        at: out.candidate_start,
        conditional_earliest_start: None,
        evidence: Evidence::References(vec![Cause::Fact(reference)]),
        detail: detail.into(),
    });
}
impl Simulator {
    pub(super) fn prepare_initialization(
        &self,
        at: u64,
        input: &CommandInput,
        action: &InitAction,
        physical: bool,
    ) -> Result<(CommandDecision, Option<PreparedInitialization>)> {
        let input_source = if physical {
            crate::contracts::ControlInputSource::SampledInitialization
        } else {
            crate::contracts::ControlInputSource::Normalized
        };
        let mut missing_parameters = CommandDecision::new(at);
        missing_parameters.request = Some(self.request_fact(at, input));
        missing_parameters.coverage.control_input = Some(input_source);
        missing_parameters
            .coverage
            .evaluated_domains
            .push(Domain::Initialization);
        let Some(mrs) = self.config.raw().mrs.as_ref() else {
            missing(
                &mut missing_parameters,
                S::Unsupported,
                "initialization MRS parameters",
                "JESD238B.01 section 4; Table 7; project parameter contract",
                "initialization requires MRS timings",
                self.lifecycle.configuration_origin(),
            );
            missing_parameters.coverage.unsupported_command = true;
            missing_parameters.finish();
            return Ok((missing_parameters, None));
        };
        let wrapper = self.lifecycle.mode_delay_is_wrapper();
        let delay = if wrapper {
            self.config
                .raw()
                .mode_register_port
                .as_ref()
                .map(|p| &p.update_delay)
        } else {
            Some(&mrs.mode_delay)
        };
        let Some(delay) = delay else {
            missing(
                &mut missing_parameters,
                S::Unsupported,
                "initialization wrapper parameters",
                "JESD238B.01 section 13.5.13; Table 134 tUPDMRS",
                "initialization requires wrapper mode update timing",
                self.lifecycle.configuration_origin(),
            );
            missing_parameters.coverage.unsupported_command = true;
            missing_parameters.finish();
            return Ok((missing_parameters, None));
        };
        let parameter = ParameterBinding {
            name: if wrapper { "tUPDMRS" } else { "tMOD" }.into(),
            value: delay.value,
            unit: delay.unit,
            origin: ParameterOrigin::Profile {
                field: if wrapper {
                    "mode_register_port.update_delay"
                } else {
                    "mrs.mode_delay"
                }
                .into(),
                evidence: Some(delay.evidence.clone()),
            },
        };
        let reference = FactRef {
            operation: input.id.clone(),
            fact: FactKey::InitializationAction,
        };
        let preparation = self.lifecycle.prepare_action(
            at,
            action,
            self.grid(),
            parameter.clone(),
            self.test_port.hbm_reset,
            reference.clone(),
        );
        let mut decision = preparation.decision;
        decision.request = Some(self.request_fact(at, input));
        decision.coverage.control_input = Some(input_source);
        let mut dependencies = preparation.dependencies;
        let mut constraints = preparation.rules;
        if matches!(action, InitAction::FunctionalReset { .. })
            && self.lane_repair.pending.as_ref().is_some_and(|p| {
                p.kind == crate::lane_repair::RepairKind::Hard && SimTime(at) < p.until
            })
        {
            missing(
                &mut decision,
                S::Unsupported,
                "chip reset during hard lane repair",
                "JESD238B.01 section 13.5.15; Table 134 note 18",
                "a chip reset before tHLREP completes leaves the fuse outcome unknown; not modeled",
                self.lifecycle.configuration_origin(),
            );
        }
        // Section 4.4: tSLREP/tHLREP must be met before continuing to Th
        // (Figure 6: PDE/CNOP driven, then CK, PDX and normal operation).
        if matches!(
            action,
            InitAction::DrivePdeCnop
                | InitAction::StartClock
                | InitAction::ExitPowerDown { .. }
                | InitAction::Complete
        ) && let Some((until, origin, what)) = self
            .lane_repair
            .pending
            .as_ref()
            .map(|p| {
                (
                    p.until,
                    p.origin.clone(),
                    format!("{:?} lane repair", p.kind),
                )
            })
            .into_iter()
            .chain(self.row_repair.pending.as_ref().map(|p| {
                (
                    p.until,
                    p.origin.clone(),
                    format!("{:?} row repair", p.kind),
                )
            }))
            .chain(match &self.row_repair.self_repair.run {
                crate::row_repair::SelfRepairRun::Running { until, origin, .. } => {
                    Some((*until, origin.clone(), "self repair".to_string()))
                }
                _ => None,
            })
            .filter(|(until, ..)| SimTime(at) < *until)
            .max_by_key(|(until, ..)| *until)
        {
            decision.blockers.push(Blocker {
                facts: vec![],
                status: S::NeedsAction,
                scope: Scope::Channel,
                rule: RuleRef::new(
                    "lane repair minimum time before Th",
                    "JESD238B.01 section 4.4; Figure 6; Table 134 notes 17/18",
                ),
                at: SimTime(at),
                conditional_earliest_start: Some(until),
                evidence: Evidence::References(vec![Cause::Fact(origin)]),
                detail: format!(
                    "{what} completes at {} fs; initialization may not continue before it",
                    until.0
                ),
            });
        }
        // A chip reset while fuses are blown (tHREP, self repair) leaves the
        // outcome unknown (Table 134 note 10, section 6.12).
        // Section 13.5.16: a disabled channel only responds to the resets
        // that can re-enable it.
        if self.test_port.disabled
            && !matches!(
                action,
                InitAction::PowerStable { .. }
                    | InitAction::FunctionalReset { .. }
                    | InitAction::ReleaseReset
                    | InitAction::ClockStatic
                    | InitAction::ClockUnstable
                    | InitAction::ClockFloating
            )
        {
            missing(
                &mut decision,
                S::NeedsAction,
                "channel disabled",
                "JESD238B.01 section 13.5.16",
                "the channel was disabled by CHANNEL_DISABLE",
                self.lifecycle.configuration_origin(),
            );
        }
        if matches!(action, InitAction::FunctionalReset { .. })
            && (self.row_repair.hard_in_progress(SimTime(at)).is_some()
                || self.row_repair.self_repair_running(SimTime(at)).is_some())
        {
            missing(
                &mut decision,
                S::Unsupported,
                "chip reset during hard or self repair",
                "JESD238B.01 sections 6.12/13.5.6; Table 134 note 10",
                "a chip reset before the repair completes leaves the fuse outcome unknown; not modeled",
                self.lifecycle.configuration_origin(),
            );
        }
        // From the repair's protocol time on; an earlier completion that is
        // only confirmed later is not barred.
        if matches!(action, InitAction::Complete)
            && let Some(lock) = self
                .row_repair
                .reset_required
                .iter()
                .chain(self.device_repair_lock.iter())
                .find(|lock| at >= lock.at.0)
        {
            missing(
                &mut decision,
                S::NeedsAction,
                "chip reset after hard or self repair",
                lock.lock_rule().0,
                &format!(
                    "{} requires RESET_n LOW before normal operation",
                    lock.instruction
                ),
                self.lifecycle.configuration_origin(),
            );
        }
        if matches!(action, InitAction::Complete) && self.lane_repair.reset_required {
            missing(
                &mut decision,
                S::NeedsAction,
                "chip reset after hard lane repair",
                "JESD238B.01 section 13.5.15; Table 133 note 4",
                "a hard lane repair requires RESET_n LOW for tPW_RESET before normal operation",
                self.lifecycle.configuration_origin(),
            );
        }
        if matches!(action, InitAction::Complete)
            && self.config.raw().ecs.is_some()
            && self.registers.read(9)?.is_none()
        {
            missing(
                &mut decision,
                S::NeedsAction,
                "ECS initial mode programming",
                "JESD238B.01 section 6.9.4; Table 55",
                "ECS requires explicit MR9 programming during initialization; section 6.9.4",
                self.lifecycle.mode_programming_origin(),
            );
        }
        let mut successor = preparation.successor;
        let mut port = self.test_port.clone();
        let is_reset = matches!(
            action,
            InitAction::PowerStable { .. } | InitAction::FunctionalReset { .. }
        );
        if is_reset {
            port.reset_required = None;
            let wrapper_reset = matches!(
                action,
                InitAction::PowerStable { .. } | InitAction::FunctionalReset { wrst_low: true }
            );
            if !physical && wrapper_reset {
                // Preflight BOTH reset sources before changing any live state.
                if port.hbm_reset
                    && let Some(lifecycle) = &successor
                {
                    let clear = lifecycle.prepare_test_reset(at, false, reference.clone());
                    decision.blockers.extend(clear.decision.blockers);
                    constraints.extend(clear.rules);
                    for dependency in clear.dependencies {
                        if dependency != reference && !dependencies.contains(&dependency) {
                            dependencies.push(dependency);
                        }
                    }
                    successor = clear.successor;
                }
                port.functional_reset(SimTime(at));
                port.bind_evidence(reference.clone());
            }
        }
        decision.finish();
        if decision.status != S::Allowed {
            return Ok((decision, None));
        }
        let lifecycle = successor.ok_or("allowed initialization has no prepared successor")?;
        let reset_source = (is_reset && self.lifecycle.state() != InitState::ResetHeld).then_some(
            if matches!(action, InitAction::PowerStable { .. }) {
                crate::lifecycle::ResetSource::PowerUp
            } else {
                crate::lifecycle::ResetSource::ResetN
            },
        );
        let fact = ControlFact {
            reference,
            at: SimTime(at),
            scope: Scope::Channel,
            event: ControlEvent::Initialization(action.clone()),
            input: input_source,
            dependencies,
            constraints,
            evidence: RuleRef::new(
                "accepted initialization action",
                "JESD238B.01 sections 4.1/4.3; Table 7; section 13.5.3",
            )
            .with_parameters(vec![parameter]),
        };
        Ok((
            decision,
            Some(PreparedInitialization {
                lifecycle,
                port,
                fact,
                reset_source,
                external_reset: is_reset,
            }),
        ))
    }
}
