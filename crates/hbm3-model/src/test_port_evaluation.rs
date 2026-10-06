//! Wrapper state-machine preparation participates in the composite decision.
//! The port supplies a proposed successor, never mutates the Simulator itself.
use super::*;
use crate::{
    contracts::{ControlEvent, ControlFact, FactRef, RuleRef, Scope},
    decision::{Blocker, CommandDecision, DecisionStatus as S, Domain, Evidence},
    ieee1500::{Instruction, PortEvent, PortReport, PortState},
};
pub(super) struct PreparedPort {
    pub port: PortState,
    pub lifecycle: crate::lifecycle::Lifecycle,
    pub modes: Option<PreparedCommand>,
    pub lanes: Option<crate::lane_repair::LaneRepairState>,
    pub rows: Option<super::row_repair_port::PreparedRows>,
    /// Repairs an asynchronous WRST_n LOW interrupted (lanes, rows, self).
    pub interrupted: Vec<crate::response::RepairInterruption>,
    pub loopback: Option<super::loopback_port::PreparedLoopback>,
    pub misc: super::misc_port::PreparedMisc,
    pub report: PortReport,
    pub reset_started: bool,
    pub fact: ControlFact,
}
impl Simulator {
    pub(super) fn prepare_test_port(
        &self,
        at: u64,
        input: &CommandInput,
        event: &PortEvent,
        physical: bool,
    ) -> Result<(CommandDecision, Option<PreparedPort>)> {
        let input_source = if physical {
            crate::contracts::ControlInputSource::SampledWrapper
        } else {
            crate::contracts::ControlInputSource::Normalized
        };
        let mut decision = CommandDecision::new(at);
        decision.request = Some(self.request_fact(at, input));
        decision.coverage.control_input = Some(input_source);
        decision
            .coverage
            .evaluated_domains
            .push(Domain::WrapperPort);
        let mut port = self.test_port.clone();
        if self.config.raw().lane_repair.is_some() {
            port.set_lane_shadow(self.lane_repair.shadow.bits());
        }
        if let Some(config) = &self.config.raw().row_repair {
            // The wrapper reads the repair state as of this event.
            let mut rows = self.row_repair.clone();
            rows.settle(SimTime(at));
            let mask = |channels: &[u8]| channels.iter().fold(0u16, |m, c| m | (1 << c));
            port.set_row_views(crate::ieee1500::RowRepairViews {
                hs_cap: rows.hs_rep_cap_bits(port.supported_sids),
                progress: rows.progress_bits(),
                results: rows.results_bits(port.supported_sids),
                groups: config
                    .self_repair
                    .as_ref()
                    .map(|s| (mask(&s.group_1c), mask(&s.group_1d))),
            });
        }
        port.set_channel_disable_support(
            self.config
                .raw()
                .channel_disable
                .as_ref()
                .map(|c| c.all_channels.is_some()),
        );
        if self.config.raw().wosc.is_some() {
            port.set_wosc_view(self.wosc.bits());
        }
        if self.config.raw().extest.is_some() {
            port.set_boundary_view(
                self.boundary_views
                    .range(..=SimTime(at))
                    .next_back()
                    .map(|(_, v)| v.clone())
                    .unwrap_or_else(|| vec![crate::pins::Logic::X; crate::boundary::WBR_BITS]),
            );
        }
        if self.config.raw().loopback.is_some() {
            port.set_loopback_views(crate::ieee1500::LoopbackViews {
                dword: self.loopback.dword_bits(),
                aword: self.loopback.aword_bits(),
                sticky: self.loopback.sticky_bits(),
            });
        }
        let before_port = port.clone();
        let mut modes = match self.prepare_wrapper_modes(at, &mut port, input, event) {
            Ok(modes) => modes,
            Err(failure) => {
                if let Some(failed) = failure.decision {
                    decision.blockers.extend(failed.blockers);
                    // Interval violations (the CAPAR tPARAC hold) reject too.
                    decision.timing.checks.extend(failed.timing.checks);
                    decision.timing.violations.extend(failed.timing.violations);
                    decision
                        .coverage
                        .evaluated_domains
                        .extend(failed.coverage.evaluated_domains);
                } else {
                    return Err(failure.message);
                }
                None
            }
        };
        // Section 6.8.2 a: the AWORD and DWORD MISR modes are exclusive on
        // either MR programming path.
        if self.loopback.aword_config.enabled
            && modes
                .as_ref()
                .and_then(|p| p.registers.as_ref())
                .is_some_and(|r| r.read(7).ok().flatten().is_some_and(crate::loopback::enabled))
        {
            decision.blockers.push(Blocker {
                facts: vec![],
                status: S::NeedsAction,
                scope: Scope::Channel,
                rule: RuleRef::new("AWORD and DWORD MISR modes exclusive", "JESD238B.01 section 6.8.2 a"),
                at: SimTime(at),
                conditional_earliest_start: None,
                evidence: Evidence::References(vec![Cause::Fact(self.test_port.evidence_ref())]),
                detail: "the AWORD MISR modes are enabled".into(),
            });
        }
        if self.loopback.aword_config.enabled
            && modes
                .as_ref()
                .and_then(|p| p.registers.as_ref())
                .is_some_and(|r| r.read(0).ok().flatten().is_some_and(|mr0| mr0 & 0x40 != 0))
        {
            decision.coverage.unsupported_command = true;
            decision.blockers.push(Blocker {
                facts: vec![],
                status: S::Unsupported,
                scope: Scope::Channel,
                rule: RuleRef::new("AWORD MISR with CA parity", "JESD238B.01 section 6.8.2 h"),
                at: SimTime(at),
                conditional_earliest_start: None,
                evidence: Evidence::References(vec![Cause::Fact(self.test_port.evidence_ref())]),
                detail: "CA parity checking during the AWORD MISR modes is not modeled".into(),
            });
        }
        if let Some(prepared) = &mut modes {
            for fact in &mut prepared.control_facts {
                fact.input =
                    crate::contracts::ControlInputSource::ModeRegisterWrapper { sampled: physical };
            }
        }
        if physical {
            port.confirm_sampled_select(event);
        }
        let mut report = match port.prepare(SimTime(at), &input.id, event) {
            Ok(report) => report,
            Err(violation) => {
                decision.coverage.unsupported_command |= violation.status == S::Unsupported;
                decision.blockers.push(Blocker {
                    facts: vec![],
                    status: violation.status,
                    scope: Scope::Channel,
                    rule: violation.rule,
                    at: SimTime(at),
                    conditional_earliest_start: None,
                    evidence: Evidence::References(vec![
                        Cause::Fact(self.test_port.evidence_ref()),
                        Cause::Fact(self.lifecycle.configuration_origin()),
                        Cause::Command {
                            operation: input.id.clone(),
                            start: SimTime(at),
                        },
                    ]),
                    detail: violation.detail,
                });
                decision.finish();
                return Ok((decision, None));
            }
        };
        port = report.state.clone();
        report.ac_timing_checked = physical;
        report.initialization_timing_checked = physical;
        if physical
            && !port.reset_asserted
            && !matches!(port.instruction, Instruction::Bypass)
            && matches!(
                event,
                PortEvent::Rising {
                    select_wir: false,
                    capture: true,
                    ..
                } | PortEvent::Rising {
                    select_wir: false,
                    shift: true,
                    ..
                } | PortEvent::Falling { update: true, .. }
            )
        {
            let window = self
                .lifecycle
                .assess_wrapper_instruction(at, matches!(port.instruction, Instruction::HbmReset));
            decision.blockers.extend(window.blockers);
            decision
                .coverage
                .evaluated_domains
                .push(Domain::Initialization);
        }
        let reference = FactRef {
            operation: input.id.clone(),
            fact: FactKey::TestPortAction,
        };
        // Section 13.8 (REF:16567): boundary scan is entered before normal
        // memory operation, "e.g. before CK starts toggling"; section 4.4
        // (REF:949) opens the port after tINIT3. Project contract: the entry
        // window closes at the first CK edge since reset; later is not
        // modeled.
        if matches!(
            event,
            PortEvent::Falling {
                select_wir: true,
                update: true
            }
        ) && matches!(
            port.instruction,
            Instruction::ExtestRx { .. } | Instruction::ExtestTx { .. }
        ) && port.selected()
            && (self.lifecycle.state() == crate::lifecycle::InitState::Ready
                || self.lifecycle.clock_started())
        {
            decision.coverage.unsupported_command = true;
            decision.blockers.push(Blocker {
                facts: vec![],
                status: S::Unsupported,
                scope: Scope::Channel,
                rule: RuleRef::new("EXTEST after first CK", "JESD238B.01 sections 4.4/13.8"),
                at: SimTime(at),
                conditional_earliest_start: None,
                evidence: Evidence::References(vec![Cause::Fact(self.test_port.evidence_ref())]),
                detail: "boundary scan entry after CK started toggling is outside the modeled window (tINIT3 to first CK)".into(),
            });
        }
        let mut interrupted: Vec<_> = if matches!(event, PortEvent::Reset) {
            self.wrst_cut_lanes(at).into_iter().collect()
        } else {
            vec![]
        };
        let lanes =
            self.prepare_wrapper_lanes(at, &before_port, &port, event, &reference, &mut decision)?;
        let mut rows =
            self.prepare_wrapper_rows(at, &before_port, &port, event, &reference, &mut decision)?;
        if let Some(rows) = &mut rows {
            interrupted.append(&mut rows.interrupted);
        }
        let loopback = self.prepare_wrapper_loopback(at, &before_port, &port, event, &mut decision)?;
        let misc = self.prepare_wrapper_misc(at, &before_port, &port, event, &mut decision)?;
        if misc.disable {
            port.disabled = true;
        }
        // Section 13.5.16: RESET_n and WRST_n both LOW re-enable the
        // channel, whichever falls first.
        if matches!(event, PortEvent::Reset) && self.lifecycle.reset_n_asserted() {
            port.disabled = false;
        }
        let mut lifecycle = self.lifecycle.clone();
        let mut constraints = vec![RuleRef::new(
            "wrapper event interpretation",
            "JESD238B.01 section 13; Tables 108/111/112/118/122/133/134",
        )];
        let mut reset_started = false;
        let mut dependencies = vec![
            self.test_port.evidence_ref(),
            self.lifecycle.configuration_origin(),
        ];
        if let Some(asserted) = report.functional_reset {
            let preparation = lifecycle.prepare_test_reset(at, asserted, reference.clone());
            decision.blockers.extend(preparation.decision.blockers);
            decision
                .coverage
                .evaluated_domains
                .push(Domain::Initialization);
            dependencies.extend(preparation.dependencies);
            constraints.extend(preparation.rules);
            if let Some(next) = preparation.successor {
                reset_started =
                    asserted && lifecycle.state() != crate::lifecycle::InitState::ResetHeld;
                lifecycle = next;
                if asserted {
                    port.reset_required = None;
                }
            }
        }
        decision.finish();
        if decision.status != S::Allowed {
            return Ok((decision, None));
        }
        let fact = ControlFact {
            reference,
            at: SimTime(at),
            scope: Scope::Channel,
            event: ControlEvent::TestPort(event.clone()),
            input: input_source,
            dependencies,
            constraints,
            evidence: RuleRef::new(
                "accepted wrapper event",
                "JESD238B.01 section 13; Tables 108/112/133/134",
            ),
        };
        Ok((
            decision,
            Some(PreparedPort {
                port,
                lifecycle,
                modes,
                lanes,
                rows,
                interrupted,
                loopback,
                misc,
                report,
                reset_started,
                fact,
            }),
        ))
    }
}
