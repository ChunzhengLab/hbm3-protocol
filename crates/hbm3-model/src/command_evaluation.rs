//! Shared command assessment used by read-only queries and real preparation.
use super::*;
use crate::{
    contracts::{EvaluationStatus, FactRef, RuleRef, Scope, StateSubject, Status},
    decision::{
        BankPredicate, Blocker, CommandDecision, CommandEvaluation, DecisionStatus as S, Domain,
        Evidence, StateCheck,
    },
    timing_bindings::Family,
};
#[path = "control_evaluation.rs"]
mod control;

pub(super) fn migrated(command: &Command) -> bool {
    matches!(
        command,
        Command::Activate { .. }
            | Command::Read { .. }
            | Command::Write { .. }
            | Command::Precharge { .. }
            | Command::PrechargeAll { .. }
            | Command::PowerDownEnter
            | Command::PowerDownExit
            | Command::RowNop
            | Command::ColumnNop
            | Command::ModeRegisterSet { .. }
            | Command::RefreshBank { .. }
            | Command::RefreshAll { .. }
            | Command::RefreshManagementAll { .. }
            | Command::RefreshManagementBank { .. }
            | Command::SelfRefreshEnter
            | Command::SelfRefreshExit
            | Command::SelfRefreshHold
            | Command::Initialize { .. }
            | Command::TestPort { .. }
    )
}
/// Records a blocker and returns it, for the caller to refine.
fn gate<'a>(
    out: &'a mut CommandDecision,
    status: S,
    rule: &str,
    source: &str,
    earliest: Option<u64>,
    detail: impl Into<String>,
    causes: Vec<Cause>,
) -> &'a mut Blocker {
    out.blockers.push_mut(Blocker {
        facts: vec![],
        status,
        scope: Scope::Channel,
        rule: RuleRef::new(rule, source),
        at: out.candidate_start,
        conditional_earliest_start: earliest.map(SimTime),
        evidence: Evidence::References(causes),
        detail: detail.into(),
    })
}
fn fact_cause(plan: &OperationPlan, key: FactKey) -> Cause {
    Cause::Fact(FactRef {
        operation: plan.id.clone(),
        fact: key,
    })
}
impl Simulator {
    /// Content identity of the legality view. Draining observations does not
    /// invalidate it; input, evidence, modes, frontier and failure policy do.
    /// Payload memory is excluded: values do not determine command legality.
    pub fn state_version(&self) -> Result<String> {
        use sha2::{Digest, Sha256};
        let mut hash = Sha256::new();
        hash.update(b"hbm3-command-view-36");
        hash.update(bincode::serialize(&self.test_port).map_err(|e| e.to_string())?);
        hash.update(bincode::serialize(&self.ecs.modes_locked).map_err(|e| e.to_string())?);
        hash.update(bincode::serialize(&self.ecc_test.pairs).map_err(|e| e.to_string())?);
        hash.update(
            bincode::serialize(&(
                &self.config,
                &self.registers,
                &self.lifecycle,
                &self.banks,
                &self.idle_since,
                &self.queue,
                self.closed,
                self.now,
                &self.ids,
                &self.batches,
                &self.slots,
            ))
            .map_err(|e| e.to_string())?,
        );
        hash.update(
            bincode::serialize(&(
                &self.raa,
                &self.history,
                &self.contracts,
                self.stopped,
                self.paused_after_report,
                self.report_policy,
                &self.auto_ids,
                &self.refresh_rounds,
                &self
                    .project_refresh_accounting(self.now)
                    .expect("valid committed refresh projection"),
                &self.mrs_windows,
                &self.wrapper_mode_update,
                self.self_refresh_entered,
                self.self_refresh_exited,
                self.power_down_entered,
                self.power_down_exited,
            ))
            .map_err(|e| e.to_string())?,
        );
        Ok(format!("{:x}", hash.finalize()))
    }
    /// Reject a stale query view before registering any input. Accepted input
    /// is still assessed at decode against the then-current common snapshot.
    pub fn enqueue_if_version(&mut self, batch: InputBatch, version: &str) -> Result<()> {
        if self.state_version()? != version {
            return Err("stale command evaluation state version".into());
        }
        self.enqueue_batch(batch)
    }
    /// Composite single-candidate query for the migrated logical path. Future
    /// queued commands are not silently executed. Missing evidence is explicit;
    /// initialization actions use their own shared transaction. Same-time
    /// peer compatibility is checked at group commit.
    pub fn evaluate(&self, at: SimTime, input: &CommandInput) -> Result<CommandEvaluation> {
        if at.0 < self.now {
            return Err("candidate precedes inspection frontier".into());
        }
        self.validate_command_address(&input.command, &Catalog::embedded()?)?;
        let automatic = matches!(
            input.command,
            Command::ReadAuto { .. } | Command::WriteAuto { .. }
        );
        let mut normalized = input.clone();
        normalized.command = match normalized.command {
            Command::ReadAuto { bank, column } => Command::Read { bank, column },
            Command::WriteAuto { bank, column } => Command::Write { bank, column },
            other => other,
        };
        let unsupported = self
            .validate_command_feature(&input.command)
            .err()
            .or_else(|| {
                (!migrated(&normalized.command))
                    .then(|| "command family has not migrated to composite evaluation".into())
            });
        let mut decision = if let Some(reason) = unsupported {
            let mut out = CommandDecision::new(at.0);
            out.coverage.unsupported_command = true;
            out.coverage.logical_fixed_clock = false;
            gate(
                &mut out,
                S::Unsupported,
                "command coverage",
                "docs/standards-and-limits.md and docs/architecture.md",
                None,
                reason,
                vec![],
            );
            out
        } else if matches!(
            normalized.command,
            Command::Initialize { .. } | Command::TestPort { .. }
        ) {
            let mut out = match &normalized.command {
                Command::Initialize { action } => {
                    self.prepare_initialization(at.0, &normalized, action, false)?
                        .0
                }
                Command::TestPort { event } => {
                    self.prepare_test_port(at.0, &normalized, event, false)
                        .map_err(|f| f.message)?
                        .0
                }
                _ => unreachable!(),
            };
            self.assess_pending_control(at.0, &mut out);
            out
        } else {
            self.assess_command(&self.issued_at(at.0, &normalized), automatic, true)?
                .0
        };
        if self.stopped || self.paused_after_report.is_some() {
            gate(
                &mut decision,
                S::NeedsAction,
                "session frontier",
                "docs/architecture.md; host policy",
                None,
                "session is stopped or paused",
                vec![],
            );
        }
        if input.id.is_empty() || self.ids.contains(&input.id) {
            gate(
                &mut decision,
                S::NeedsAction,
                "command identity",
                "docs/architecture.md and docs/profiles-and-adaptation.md; input contract",
                None,
                "empty or duplicate command ID",
                vec![],
            );
        }
        if self.closed.is_some_and(|t| at.0 <= t) || self.batches.contains(&at.0) {
            gate(
                &mut decision,
                S::NeedsAction,
                "input frontier",
                "docs/profiles-and-adaptation.md; one batch per timestamp",
                None,
                "closed or already queued input timestamp",
                vec![],
            );
        }
        decision.request = Some(self.request_fact(at.0, input));
        decision
            .coverage
            .evaluated_domains
            .push(Domain::InputAdmission);
        decision.finish();
        Ok(CommandEvaluation {
            state_version: self.state_version()?,
            observed_at: SimTime(self.now),
            candidate: input.clone(),
            decision,
        })
    }

    fn assess_pending_control(&self, at: u64, out: &mut CommandDecision) {
        out.coverage.evaluated_domains.push(Domain::PendingCommands);
        for (key, event) in self.queue.iter().take_while(|(k, _)| k.at.0 <= at) {
            let time = key.at.0;
            let pending: Vec<_> = match event {
                Event::Batch(batch) | Event::PinBatch(batch) => batch
                    .commands
                    .iter()
                    .map(|i| (i.id.clone(), batch.at))
                    .collect(),
                Event::SampledPort { at, input } | Event::SampledInitialization { at, input } => {
                    vec![(input.id.clone(), *at)]
                }
                Event::Decode(i) => vec![(i.id.clone(), SimTime(i.start))],
                _ => vec![],
            };
            for (id, start) in pending {
                gate(
                    out,
                    S::Indeterminate,
                    "pending input before control",
                    "docs/profiles-and-adaptation.md and docs/architecture.md; query does not execute queued inputs",
                    None,
                    format!("queued input {id} at {time} may change the control view"),
                    vec![
                        Cause::Command {
                            operation: id.clone(),
                            start,
                        },
                        self.input_cause(&id),
                    ],
                );
            }
        }
    }

    pub(super) fn assess_command(
        &self,
        issued: &Issued,
        automatic: bool,
        forecast: bool,
    ) -> Result<(CommandDecision, PreparedCommand)> {
        self.assess_command_with(issued, automatic, forecast, true)
    }
    /// `pending_inputs = false` judges only facts that already happened:
    /// queued, not-yet-accepted inputs are not state (low-power entry at its
    /// first edge, where the pin path has not sampled later inputs either).
    pub(super) fn assess_command_with(
        &self,
        issued: &Issued,
        automatic: bool,
        forecast: bool,
        pending_inputs: bool,
    ) -> Result<(CommandDecision, PreparedCommand)> {
        let mut out = CommandDecision::new(issued.start);
        self.bind_request(issued, &mut out);
        if let Some(access) = &self.test_port.reset_required {
            out.coverage.evaluated_domains.push(Domain::Initialization);
            gate(
                &mut out,
                S::NeedsAction,
                &format!("{} requires functional reset", access.instruction),
                "JESD238B.01 section 13.6; Table 133",
                None,
                format!(
                    "interface state is undefined after {}; perform functional reset before mission-mode commands",
                    access.instruction
                ),
                vec![
                    Cause::Command {
                        operation: access.operation.clone(),
                        start: access.at,
                    },
                    Cause::Fact(FactRef {
                        operation: access.operation.clone(),
                        fact: FactKey::TestPortAction,
                    }),
                ],
            );
            out.finish();
            return Ok((out, PreparedCommand::default()));
        }
        // Section 13.5.16: a disabled channel does not respond to commands.
        if self.test_port.disabled {
            gate(
                &mut out,
                S::NeedsAction,
                "channel disabled",
                "JESD238B.01 section 13.5.16",
                None,
                "the channel was disabled by CHANNEL_DISABLE; RESET_n and WRST_n LOW re-enable it",
                vec![Cause::Fact(self.test_port.evidence_ref())],
            );
            out.finish();
            return Ok((out, PreparedCommand::default()));
        }
        // Table 133 note 4: after a hard or self repair is used on any
        // channel, no channel operates normally before an external RESET_n.
        if let Some(access) = self
            .row_repair
            .reset_required
            .as_ref()
            .or(self.device_repair_lock.as_ref())
            .filter(|lock| {
                // From the repair's own protocol time; earlier work confirmed
                // later is not retroactively barred.
                issued.start >= lock.at.0
                    && !matches!(issued.command, Command::RowNop | Command::ColumnNop)
            })
        {
            out.coverage.evaluated_domains.push(Domain::Initialization);
            let (source, fact) = access.lock_rule();
            gate(
                &mut out,
                S::NeedsAction,
                &format!("{} requires external RESET_n", access.instruction),
                source,
                None,
                format!(
                    "normal operation on any channel is not supported after {}; RESET_n LOW is required",
                    access.instruction
                ),
                vec![Cause::Fact(FactRef {
                    operation: access.operation.clone(),
                    fact,
                })],
            );
            out.finish();
            return Ok((out, PreparedCommand::default()));
        }
        // An interrupted lane repair left the AWORD/DWORD routing unknown:
        // which bump carries each CA bit is not certified (section 6.7).
        if let Some(reset) = &self.lane_repair.routing_unknown
            && !matches!(issued.command, Command::RowNop | Command::ColumnNop)
        {
            gate(
                &mut out,
                S::Indeterminate,
                "lane routing after WRST_n interruption",
                "JESD238B.01 sections 6.7/13.5.15; Table 134 notes 17/18",
                None,
                "an interrupted lane repair left the I/O lane routing unknown",
                vec![Cause::Fact(reset.clone())],
            );
            out.finish();
            return Ok((out, PreparedCommand::default()));
        }
        // The channel stays in bank idle while SOFT_REPAIR (selected),
        // HARD_REPAIR (every channel) or SELF_REP (selected) is loaded.
        let repair_loaded = match self.test_port.instruction {
            crate::ieee1500::Instruction::SoftRepair { .. }
            | crate::ieee1500::Instruction::SelfRep { .. } => self.test_port.selected(),
            crate::ieee1500::Instruction::HardRepair { .. } => true,
            _ => false,
        };
        // Banks leave the idle state on ACT, REF/RFM (idle again only after
        // completion) and self refresh.
        if repair_loaded
            && matches!(
                issued.command,
                Command::Activate { .. }
                    | Command::RefreshBank { .. }
                    | Command::RefreshAll { .. }
                    | Command::RefreshManagementBank { .. }
                    | Command::RefreshManagementAll { .. }
                    | Command::SelfRefreshEnter
            )
        {
            gate(
                &mut out,
                S::NeedsAction,
                "bank idle while repair instruction is loaded",
                "JESD238B.01 sections 6.12/13.5.5/13.5.6; Table 133 note 5",
                None,
                "the command would leave the bank idle state the loaded repair instruction requires",
                vec![Cause::Fact(self.test_port.evidence_ref())],
            );
        }
        if matches!(
            self.test_port.instruction,
            crate::ieee1500::Instruction::ChannelId { .. }
        ) && self.test_port.selected()
        {
            gate(
                &mut out,
                S::NeedsAction,
                "CHANNEL_ID is active",
                "JESD238B.01 sections 13.5.9,13.6; Table 133",
                None,
                "unload CHANNEL_ID before mission-mode operation",
                vec![Cause::Fact(self.test_port.evidence_ref())],
            );
            out.finish();
            return Ok((out, PreparedCommand::default()));
        }
        if let Some(deadline) = self.test_port.channel_id_output.deadline
            && issued.start < deadline.0
        {
            gate(
                &mut out,
                S::BlockedUntil,
                "CHANNEL_ID outputs returning to default",
                "JESD238B.01 section 13.5.9; Table 134 tOZCHN",
                Some(deadline.0),
                "DWORD outputs have not returned to functional mode",
                vec![Cause::Fact(self.test_port.evidence_ref())],
            );
        }
        out.coverage.evaluated_domains.extend([
            Domain::Initialization,
            Domain::BankState,
            Domain::CommandIntervals,
            Domain::DataFactsAndResources,
        ]);
        if !automatic
            && !matches!(issued.command, Command::RowNop | Command::ColumnNop)
            && let Some(update) = &self.wrapper_mode_update
        {
            let parameter = &self
                .config
                .raw()
                .mode_register_port
                .as_ref()
                .ok_or("internal: wrapper mode update without a mode_register_port profile")?
                .update_delay;
            let ready = Self::add(update.start.0, parameter.value)?;
            if issued.start >= update.start.0 && issued.start < ready {
                gate(
                    &mut out,
                    S::BlockedUntil,
                    "tUPDMRS",
                    "JESD238B.01 section 13.5.13; Table 134 note 14",
                    Some(ready),
                    "mode-register WDR update not yet valid for mission commands",
                    vec![
                        Cause::Command {
                            operation: update.operation.clone(),
                            start: update.start,
                        },
                        Cause::Fact(FactRef {
                            operation: update.operation.clone(),
                            fact: FactKey::ModeProgramming,
                        }),
                    ],
                )
                .rule
                .parameters
                .push(crate::contracts::ParameterBinding {
                    name: "tUPDMRS".into(),
                    value: parameter.value,
                    unit: parameter.unit,
                    origin: crate::contracts::ParameterOrigin::Profile {
                        field: "mode_register_port.update_delay".into(),
                        evidence: Some(parameter.evidence.clone()),
                    },
                });
            }
        }
        self.assess_lifecycle(issued, &mut out);
        self.assess_bus(issued, !forecast, &mut out)?;
        self.assess_power(issued, &mut out)?;
        self.assess_latency_applicability(issued, automatic, &mut out)?;
        self.assess_ap_across_stop(issued, &mut out);
        out.timing = self.assess_intervals(
            issued,
            &self.history,
            &[Family::Core, Family::Mrs, Family::Refresh],
        )?;
        let states = self.state_contract(issued)?;
        // Both MR8 training modes declare the same command families, with
        // their own exit bit and source. Automatic PRE is an already committed
        // internal effect; an incoming RD/WR with AP is still a column command.
        for (bit, rule, source) in [
            (2, "DCM command set", "JESD238B.01 section 6.11.2"),
            (
                8,
                "WDQS alignment command set",
                "JESD238B.01 section 6.1.1 step 1",
            ),
        ] {
            if issued.mr8.is_none_or(|v| v & bit == 0) {
                continue;
            }
            let allowed = (automatic && matches!(issued.command, Command::Precharge { .. }))
                || matches!(
                    issued.command,
                    Command::RowNop
                        | Command::ColumnNop
                        | Command::RefreshAll { .. }
                        | Command::RefreshBank { .. }
                        | Command::RefreshManagementAll { .. }
                        | Command::RefreshManagementBank { .. }
                )
                || matches!(issued.command,Command::ModeRegisterSet {address:8,value} if value&bit==0);
            if !allowed {
                gate(
                    &mut out,
                    S::NeedsAction,
                    rule,
                    source,
                    None,
                    "training permits REF/RFM, RNOP/CNOP and MRS to clear its mode bit",
                    vec![self.source_cause(StateSubject::Mode(8))],
                );
            }
        }
        let test_mode = crate::ecc_test::enabled(issued.mr9);
        if test_mode {
            // RNOP is the inactive row bus in pin mode, not an additional test operation.
            let allowed = matches!(
                issued.command,
                Command::ColumnNop | Command::RowNop | Command::Read { .. } | Command::Write { .. }
            ) || matches!(issued.command,Command::ModeRegisterSet {address:9,value} if value&4==0);
            if !allowed || automatic {
                gate(
                    &mut out,
                    S::NeedsAction,
                    "ECC test command set",
                    "JESD238B.01 section 6.9.6; Figure 77 notes 1-3,13",
                    None,
                    "ECC test allows plain WR/RD, CNOP and MRS to disable ECCTM; row bus remains RNOP",
                    vec![self.source_cause(StateSubject::Mode(9))],
                );
            }
        }
        // Section 6.8.2 c and Table 18 OP0: in DWORD loopback, READ/WRITE
        // reach the MISR without row activation; the column is ignored. The
        // column bus carries only RD, WR, CNOP and MRS to MR7/MR15.
        let loopback = crate::loopback::enabled(issued.mr7);
        // Section 6.8.2 d: command decode is disabled in the AWORD MISR
        // modes; AWORD traffic is test data (AwordLoopbackCycle), and leaving
        // the modes needs Disable first (section 6.8.2 b step 5).
        if self.loopback.aword_config.enabled {
            gate(
                &mut out,
                S::NeedsAction,
                "AWORD MISR modes: command decode disabled",
                "JESD238B.01 section 6.8.2 b/d",
                None,
                "disable the AWORD MISR modes before issuing commands",
                vec![self.source_cause(StateSubject::Mode(7))],
            );
        }
        if loopback
            && self.lifecycle.state() != crate::lifecycle::InitState::Ready
            && matches!(issued.command, Command::Read { .. } | Command::Write { .. })
        {
            out.coverage.unsupported_command = true;
            gate(
                &mut out,
                S::Unsupported,
                "DWORD loopback during initialization",
                "JESD238B.01 section 6.8.2 c",
                None,
                "initialization-time DWORD loopback is not modeled",
                vec![self.source_cause(StateSubject::Mode(7))],
            );
        }
        if matches!(issued.command, Command::ModeRegisterSet { address: 7, value } if value & 1 != 0)
            && self.loopback.aword_config.enabled
        {
            gate(
                &mut out,
                S::NeedsAction,
                "AWORD and DWORD MISR modes exclusive",
                "JESD238B.01 section 6.8.2 a",
                None,
                "the AWORD MISR modes are enabled",
                vec![self.source_cause(StateSubject::Mode(7))],
            );
        }
        // Section 13.1.1 / Table 20: MR8 OP0 (DA lockout) exists only on
        // channels a and e.
        if matches!(issued.command, Command::ModeRegisterSet { address: 8, value } if value & 1 != 0)
            && !matches!(self.test_port.channel(), 0 | 4)
        {
            gate(
                &mut out,
                S::NeedsAction,
                "MR8 OP0 channel",
                "JESD238B.01 section 13.1.1; Table 20",
                None,
                "MR8 OP0 (DA lockout) is defined only on channels a and e",
                vec![self.source_cause(StateSubject::Mode(8))],
            );
        }
        if loopback {
            let allowed = matches!(
                issued.command,
                Command::ColumnNop
                    | Command::RowNop
                    | Command::Read { .. }
                    | Command::Write { .. }
                    | Command::PowerDownEnter
                    | Command::PowerDownExit
                    | Command::SelfRefreshEnter
                    | Command::SelfRefreshExit
                    | Command::SelfRefreshHold
                    | Command::ModeRegisterSet { .. }
            );
            // RDA/WRA arrive as READ/WRITE marked automatic.
            if matches!(
                issued.command,
                Command::ReadAuto { .. } | Command::WriteAuto { .. }
            ) || (automatic
                && matches!(issued.command, Command::Read { .. } | Command::Write { .. }))
            {
                out.coverage.unsupported_command = true;
                gate(
                    &mut out,
                    S::Unsupported,
                    "DWORD loopback auto precharge",
                    "JESD238B.01 section 6.8.2 c",
                    None,
                    "the loopback column command set lists RD/WR only; RDA/WRA are not modeled",
                    vec![self.source_cause(StateSubject::Mode(7))],
                );
            } else if !allowed {
                gate(
                    &mut out,
                    S::NeedsAction,
                    "DWORD loopback command set",
                    "JESD238B.01 section 6.8.2 c",
                    None,
                    "DWORD loopback allows RD, WR, CNOP, MRS and the power-down/self-refresh entry and exit",
                    vec![self.source_cause(StateSubject::Mode(7))],
                );
            }
            if (self.power_down_entered.is_some() || self.self_refresh_entered.is_some())
                && matches!(issued.command, Command::ModeRegisterSet { address, .. } if address != 7 && address != 15)
            {
                gate(
                    &mut out,
                    S::NeedsAction,
                    "DWORD loopback MRS in low power",
                    "JESD238B.01 section 6.8.2 c",
                    None,
                    "only MR7 and MR15 may be set while in power-down or self refresh loopback",
                    vec![self.source_cause(StateSubject::PowerDown)],
                );
            }
        }
        let mut active_row = (test_mode || loopback).then_some(0);
        for requirement in states.requirements {
            let (state, projected, certain) =
                self.project_bank(requirement.bank, requirement.at, forecast, &mut out)?;
            if let BankState::Active { row } = state
                && certain
            {
                active_row = Some(row);
            }
            let idle_after_reference = (!forecast && state == BankState::Idle)
                .then(|| self.idle_since.get(&requirement.bank).copied())
                .flatten()
                .filter(|t| *t > requirement.at.0)
                .map(SimTime);
            let satisfied =
                certain && requirement.predicate.accepts(&state) && idle_after_reference.is_none();
            let check = StateCheck {
                bank: requirement.bank,
                at: requirement.at,
                predicate: requirement.predicate,
                observed: state.clone(),
                projected,
                certain,
                idle_after_reference,
                satisfied,
                rule: requirement.source.clone(),
                facts: vec![self.source(crate::contracts::StateSubject::Bank(requirement.bank))],
            };
            if certain && !satisfied {
                let promised_idle = if requirement.predicate == BankPredicate::Idle {
                    self.pending_idle(requirement.bank)?
                } else {
                    None
                };
                let until = match state {
                    BankState::Precharging { until } | BankState::Refreshing { until } => {
                        Some(until)
                    }
                    _ => idle_after_reference
                        .map(|t| t.0)
                        .or(promised_idle.map(|v| v.0)),
                };
                let status = if let Some((_, status)) = promised_idle
                    && status != EvaluationStatus::Allowed
                {
                    if status == EvaluationStatus::NeedsAction {
                        S::NeedsAction
                    } else {
                        S::Indeterminate
                    }
                } else if requirement.predicate != BankPredicate::Active && until.is_some() {
                    S::BlockedUntil
                } else {
                    S::NeedsAction
                };
                out.blockers.push(Blocker {
                    facts: check.facts.clone(),
                    status,
                    scope: Scope::Bank(requirement.bank),
                    rule: requirement.source,
                    at: requirement.at,
                    conditional_earliest_start: until
                        .map(|t| SimTime(t.saturating_sub(requirement.at.0 - issued.start))),
                    evidence: Evidence::State(check.clone()),
                    detail: format!("observed {state:?}; required {:?}", requirement.predicate),
                });
            }
            out.states.push(check);
        }
        // A scheduled AP owns availability until its own completion; explicit
        // PRE may coexist but cannot shorten that independent recovery.
        if !matches!(
            issued.command,
            Command::Precharge { .. }
                | Command::PrechargeAll { .. }
                | Command::PowerDownEnter
                | Command::PowerDownExit
                | Command::SelfRefreshExit
                | Command::SelfRefreshHold
        ) {
            for bank in self.affected_banks(&issued.command)? {
                let reference = if matches!(issued.command, Command::Activate { .. }) {
                    Self::add(issued.start, self.ck())?
                } else {
                    issued.start
                };
                for plan in self.contracts.plans().filter(|p| p.cancellation.is_none()) {
                    if let Some(close) = &plan.scheduled_close
                        && close.bank == bank
                    {
                        let done = plan.fact(close.completion);
                        let failed = matches!(done.status, Status::Failed { .. });
                        if done.status != Status::Confirmed
                            && (failed || !forecast || reference < done.at.0)
                        {
                            gate(
                                &mut out,
                                if failed {
                                    S::NeedsAction
                                } else {
                                    S::BlockedUntil
                                },
                                "auto precharge availability",
                                "JESD238B.01 Table 33 notes 3,8",
                                if failed {
                                    None
                                } else {
                                    Some(done.at.0.saturating_sub(reference - issued.start))
                                },
                                if failed {
                                    "auto precharge failed; protocol availability cannot recover by waiting"
                                } else {
                                    "bank unavailable until auto precharge completes"
                                },
                                vec![fact_cause(plan, close.completion)],
                            ).scope = Scope::Bank(bank);
                        }
                    }
                }
            }
        }
        let mut plan = if matches!(issued.command, Command::Read { .. } | Command::Write { .. }) {
            active_row
                .map(|row| self.compile_column(issued, row, automatic && !test_mode && !loopback))
                .transpose()?
        } else {
            None
        };
        let hold = matches!(issued.command, Command::PowerDownEnter)
            && (self.power_down_entered.is_some() || self.self_refresh_entered.is_some());
        let requirements = if hold {
            vec![]
        } else {
            self.command_data_requirements(issued, plan.as_ref())?
        };
        out.data = self.contracts.evaluate(
            &issued.id,
            SimTime(issued.start),
            SimTime(self.now),
            &requirements,
            plan.as_ref().map_or(&[], |p| &p.resources),
            plan.as_ref(),
        )?;
        if let Some(close) = plan.as_mut().and_then(|p| p.scheduled_close.as_mut()) {
            close.dependencies.clone_from(&out.data.checked_facts);
        }
        if matches!(
            issued.command,
            Command::PowerDownEnter | Command::ModeRegisterSet { .. } | Command::SelfRefreshEnter
        ) && !hold
        {
            let requirement = match issued.command {
                Command::PowerDownEnter => "PDE requires data complete",
                Command::ModeRegisterSet { .. } => {
                    "MRS requires idle banks and completed data on both PCs"
                }
                _ => "SRE requires both PCs fully precharged and data complete",
            };
            for old in self.contracts.plans().filter(|p| {
                p.cancellation.is_none()
                    && (p.fact(FactKey::DataEnd).status != Status::Confirmed
                        || p.fact(FactKey::DataEnd).at.0 > issued.start)
            }) {
                let reference = FactRef {
                    operation: old.id.clone(),
                    fact: FactKey::DataEnd,
                };
                let end = old.fact(FactKey::DataEnd);
                let readiness = self
                    .contracts
                    .projection_status(&reference, SimTime(self.now))?;
                if !forecast || end.at.0 > issued.start || readiness != EvaluationStatus::Allowed {
                    let status = match readiness {
                        EvaluationStatus::NeedsAction => S::NeedsAction,
                        EvaluationStatus::Indeterminate => S::Indeterminate,
                        _ => S::BlockedUntil,
                    };
                    gate(
                        &mut out,
                        status,
                        requirement,
                        "JESD238B.01 sections 6.3.3.4,6.3.4.1,6.3.4.2; Table 93",
                        Some(end.at.0),
                        requirement,
                        vec![Cause::Fact(reference)],
                    );
                }
            }
        }
        let mut proposed = PreparedCommand {
            data: plan,
            ..PreparedCommand::default()
        };
        if test_mode && let Some(plan) = &proposed.data {
            let mut test = self.ecc_test.clone();
            if let Err(detail) = test.accept(
                &issued.id,
                plan.address,
                plan.is_write(),
                issued
                    .mr9
                    .ok_or("internal: ECC test access without an MR9 snapshot")?,
            ) {
                gate(
                    &mut out,
                    S::NeedsAction,
                    "ECC test WR-RD pairing",
                    "JESD238B.01 section 6.9.6; Figure 77 note 1",
                    None,
                    detail,
                    vec![
                        self.source_cause(StateSubject::EccPair(plan.address.pc)),
                        self.source_cause(StateSubject::Mode(9)),
                    ],
                );
            } else {
                proposed.ecc_test = Some(test);
            }
        }
        self.assess_control(issued, &mut out, &mut proposed)?;
        if forecast {
            self.assess_pending(
                issued,
                &mut out,
                proposed.refresh_accounting.as_ref(),
                pending_inputs,
            )?;
        }
        for blocker in &mut out.blockers {
            if let Evidence::References(causes) = &mut blocker.evidence {
                let references: Vec<_> = causes
                    .iter()
                    .filter_map(|c| {
                        if let Cause::Fact(r) = c {
                            Some(r.clone())
                        } else {
                            None
                        }
                    })
                    .collect();
                for reference in references {
                    for fault in self.contracts.fact_failures(&reference)? {
                        let cause = Cause::WriteFault(fault);
                        if !causes.contains(&cause) {
                            causes.push(cause);
                        }
                    }
                    for fault in self.contracts.fact_physical_failures(&reference)? {
                        let cause = Cause::PhysicalWrite(fault);
                        if !causes.contains(&cause) {
                            causes.push(cause);
                        }
                    }
                }
            }
        }
        out.finish();
        Ok((out, proposed))
    }

    fn project_bank(
        &self,
        bank: BankKey,
        at: SimTime,
        forecast: bool,
        out: &mut CommandDecision,
    ) -> Result<(BankState, bool, bool)> {
        let mut state = self.bank(bank);
        if !forecast {
            return Ok((state, false, true));
        }
        let original = state.clone();
        let mut certain = true;
        let explicit_until = match state {
            BankState::Precharging { until } => until,
            _ => 0,
        };
        if matches!(state, BankState::Precharging { until } | BankState::Refreshing { until } if until <= at.0)
        {
            state = BankState::Idle;
        }
        for plan in self.contracts.plans().filter(|p| p.cancellation.is_none()) {
            if let Some(close) = &plan.scheduled_close
                && close.bank == bank
                && plan.fact(close.completion).status != Status::Confirmed
                && plan.fact(close.start).at <= at
            {
                let reference = FactRef {
                    operation: plan.id.clone(),
                    fact: close.completion,
                };
                let status = self
                    .contracts
                    .projection_status(&reference, SimTime(self.now))?;
                if status != EvaluationStatus::Allowed {
                    certain = false;
                    gate(
                        out,
                        if status == EvaluationStatus::NeedsAction {
                            S::NeedsAction
                        } else {
                            S::Indeterminate
                        },
                        "future bank state",
                        "docs/architecture.md; JESD238B.01 Table 33",
                        None,
                        "auto precharge depends on unconfirmed or failed evidence",
                        vec![Cause::Fact(reference)],
                    );
                } else {
                    let until = explicit_until.max(plan.fact(close.completion).at.0);
                    state = if at.0 >= until {
                        BankState::Idle
                    } else {
                        BankState::Precharging { until }
                    };
                }
            }
        }
        Ok((state.clone(), state != original, certain))
    }
    fn pending_idle(&self, bank: BankKey) -> Result<Option<(u64, EvaluationStatus)>> {
        let mut bound = None;
        let mut status = EvaluationStatus::Allowed;
        for plan in self.contracts.plans().filter(|p| p.cancellation.is_none()) {
            if let Some(close) = &plan.scheduled_close
                && close.bank == bank
                && plan.fact(close.completion).status != Status::Confirmed
            {
                let until = plan.fact(close.completion).at.0;
                bound = Some(bound.map_or(until, |b: u64| b.max(until)));
                let readiness = self.contracts.projection_status(
                    &FactRef {
                        operation: plan.id.clone(),
                        fact: close.completion,
                    },
                    SimTime(self.now),
                )?;
                if readiness == EvaluationStatus::NeedsAction
                    || status != EvaluationStatus::NeedsAction
                        && readiness != EvaluationStatus::Allowed
                {
                    status = readiness;
                }
            }
        }
        Ok(bound.map(|at| (at, status)))
    }

    pub(super) fn command_grid(&self, command: &Command) -> u64 {
        if matches!(
            command,
            Command::Precharge { .. } | Command::PrechargeAll { .. } | Command::RowNop
        ) {
            self.ck() / 2
        } else {
            self.ck()
        }
    }
    pub(super) fn assess_bus(
        &self,
        issued: &Issued,
        own_slots: bool,
        out: &mut CommandDecision,
    ) -> Result<()> {
        out.coverage.evaluated_domains.push(Domain::CommandBus);
        // Perceived RNOP changes effects, not the received opcode's edge rule.
        let received = issued.received_command.as_ref().unwrap_or(&issued.command);
        let grid = self.command_grid(received);
        // A stopped CK carries no edge to register any command (docs/architecture.md).
        if !self.clock_edges.running_at(issued.start) {
            gate(
                out,
                S::NeedsAction,
                "CK running",
                "JESD238B.01 sections 6.3.4.1/6.3.4.2; docs/architecture.md clock epochs",
                None,
                "CK stopped: restart it before issuing commands",
                vec![Cause::Fact(self.lifecycle.configuration_origin())],
            );
            return Ok(());
        }
        if !self.grid().on(issued.start, grid) {
            gate(
                out,
                S::BlockedUntil,
                "command edge",
                "JESD238B.01 Tables 29,30,32",
                Some(self.grid().next(issued.start, grid)?),
                "command on invalid CK edge",
                vec![Cause::Fact(self.lifecycle.configuration_origin())],
            );
            return Ok(());
        }
        let (column, slots) = self.command_slots(received, issued.start)?;
        if matches!(issued.command, Command::ModeRegisterSet { .. }) {
            for &at in &slots {
                if let Some(claim) = self.slots.get(&(false, at))
                    && !claim.row_nop
                {
                    out.blockers.push(Blocker {
                        facts: vec![FactRef {
                            operation: claim.owner.clone(),
                            fact: FactKey::InputObserved,
                        }],
                        status: S::BlockedUntil,
                        scope: Scope::Channel,
                        rule: RuleRef::new(
                            "MRS requires RNOP on row bus",
                            "JESD238B.01 section 6.3.3.4",
                        ),
                        at: SimTime(at),
                        conditional_earliest_start: Some(SimTime(Self::add(
                            issued.start,
                            self.ck(),
                        )?)),
                        evidence: Evidence::CommandSlot {
                            column: false,
                            at: SimTime(at),
                            owner: claim.owner.clone(),
                        },
                        detail: "MRS overlaps occupied row bus".into(),
                    });
                }
            }
        }
        for at in slots {
            if let Some(claim) = self.slots.get(&(column, at))
                && !(own_slots && claim.owner == issued.id)
            {
                out.blockers.push(Blocker {
                    facts: vec![FactRef {
                        operation: claim.owner.clone(),
                        fact: FactKey::InputObserved,
                    }],
                    status: S::BlockedUntil,
                    scope: Scope::Channel,
                    rule: RuleRef::new(
                        "shared R/C command slot conflict",
                        "JESD238B.01 Tables 29,30; Figure 18",
                    ),
                    at: SimTime(at),
                    conditional_earliest_start: Some(SimTime(Self::add(issued.start, grid)?)),
                    evidence: Evidence::CommandSlot {
                        column,
                        at: SimTime(at),
                        owner: claim.owner.clone(),
                    },
                    detail: "command edge already reserved".into(),
                });
            }
        }
        if !column && !matches!(issued.command, Command::RowNop) {
            for &start in &self.mrs_windows {
                if issued.start >= start && issued.start < Self::add(start, self.ck())? {
                    gate(
                        out,
                        S::BlockedUntil,
                        "MRS row window",
                        "JESD238B.01 section 6.3.3.4",
                        Some(Self::add(start, self.ck())?),
                        "MRS requires RNOP for full row command cycle",
                        self.slots.get(&(true, start)).map_or_else(
                            || vec![self.source_cause(StateSubject::Mode(0))],
                            |claim| vec![self.input_cause(&claim.owner)],
                        ),
                    );
                }
            }
        }
        if !self.grid().rising(issued.start) {
            for prior in &self.history {
                let reference = if matches!(prior.command, Command::Activate { .. }) {
                    Self::add(prior.start, self.ck())?
                } else {
                    prior.start
                };
                if Self::add(reference, self.ck() / 2)? != issued.start {
                    continue;
                }
                // Table 32 rows PDX/SRX: no PRE on the falling edge after
                // them, whichever PC (tXP/tXS block it as well, separately).
                // Rows PDE/SRE need no rule: they occupy both edges of their
                // cycle (Table 30).
                let exit = matches!(
                    prior.command,
                    Command::PowerDownExit | Command::SelfRefreshExit
                );
                // Table 32 row PREab: no PRE to its PC. Accepted PREab is
                // also recorded per bank; this keeps the rule explicit.
                let target_pc = match issued.command {
                    Command::PrechargeAll { pc } => Some(pc),
                    Command::Precharge { bank } => Some(bank.pc),
                    _ => None,
                };
                let prior_all =
                    matches!(prior.command, Command::PrechargeAll { pc } if Some(pc) == target_pc);
                let disallowed = target_pc.is_some() && (exit || prior_all)
                    || match issued.command {
                        Command::PrechargeAll { pc } => {
                            matches!(
                                prior.command,
                                Command::Activate { .. }
                                    | Command::Precharge { .. }
                                    | Command::RefreshBank { .. }
                                    | Command::RefreshAll { .. }
                                    | Command::RefreshManagementAll { .. }
                                    | Command::RefreshManagementBank { .. }
                            ) && (bank_of(&prior.command).is_some_and(|b| b.pc == pc)
                                || matches!(prior.command, Command::RefreshAll { pc: p } | Command::RefreshManagementAll { pc: p } if pc == p))
                        }
                        Command::Precharge { bank } => {
                            bank_of(&prior.command) == Some(bank)
                                || matches!(prior.command, Command::RefreshAll { pc } | Command::RefreshManagementAll { pc } if pc == bank.pc)
                        }
                        _ => false,
                    };
                if disallowed {
                    gate(
                        out,
                        S::BlockedUntil,
                        "Table 32 PRE edge",
                        "JESD238B.01 Table 32",
                        Some(Self::add(issued.start, self.ck() / 2)?),
                        "Table 32 disallows same-bank PRE on following falling edge; PREab following a row command, and any PRE after PREab, require other PC; no PRE follows PDX/SRX",
                        vec![
                            Cause::Command {
                                operation: prior.id.clone(),
                                start: SimTime(prior.start),
                            },
                            self.command_cause(&prior.id),
                        ],
                    );
                }
            }
        }
        Ok(())
    }

    /// Section 6.5: after a frequency change the MR configuration must suit
    /// the new tCK. RL/WL are applicable only where the profile declares the
    /// speed-bin range for this period; the profile's own period keeps its
    /// configured latencies unless a range is declared for it. AP cycle
    /// fields must still cover tWR/tRAS at this tCK (Tables 14/15, 93).
    /// Undeclared applicability is Indeterminate; a known misfit needs MRS.
    /// `automatic`: the column command carries AP (queries normalize
    /// RDA/WRA to READ/WRITE and pass AP separately).
    /// A bank whose auto precharge a CK stop cut short (see `execute_clock_stop`)
    /// is not certified idle until the conservative bound after the restart.
    fn assess_ap_across_stop(&self, issued: &Issued, out: &mut CommandDecision) {
        let affected = |bank: &BankKey| match issued.command {
            Command::Activate { bank: b, .. }
            | Command::RefreshBank { bank: b }
            | Command::RefreshManagementBank { bank: b } => b == *bank,
            Command::RefreshAll { pc } | Command::RefreshManagementAll { pc } => pc == bank.pc,
            Command::SelfRefreshEnter => true,
            _ => false,
        };
        for (bank, (_, certain)) in &self.ap_across_stop {
            if affected(bank) && certain.is_none_or(|t| issued.start < t) {
                gate(
                    out,
                    S::Indeterminate,
                    "auto precharge across a CK stop",
                    "JESD238B.01 Table 93 notes 7/19;",
                    None,
                    format!(
                        "{bank:?}: the CK stop cut its MR4 RAS count short; completion certain only {}",
                        certain.map_or("after CK restarts".into(), |t| format!("from {t} fs"))
                    ),
                    vec![],
                );
            }
        }
    }
    pub(super) fn assess_latency_applicability(
        &self,
        issued: &Issued,
        automatic: bool,
        out: &mut CommandDecision,
    ) -> Result<()> {
        let (read, auto) = match issued.command {
            Command::Read { .. } => (true, automatic),
            Command::ReadAuto { .. } => (true, true),
            Command::Write { .. } => (false, automatic),
            Command::WriteAuto { .. } => (false, true),
            _ => return Ok(()),
        };
        let ck = self.ck();
        let source = "JESD238B.01 sections 6.3.4.2, 6.5; Tables 12-16, 93; profile clock_epochs.latency_ranges";
        let (latency, name, register) = if read {
            (issued.read_latency, "RL", 2)
        } else {
            (issued.write_latency, "WL", 1)
        };
        let declared = self
            .config
            .raw()
            .clock_epochs
            .as_ref()
            .and_then(|e| e.latency_ranges.iter().find(|r| r.period_fs == ck));
        match declared {
            Some(range) => {
                let [min, max] = if read {
                    range.read_latency
                } else {
                    range.write_latency
                };
                if !(min..=max).contains(&latency) {
                    gate(
                        out,
                        S::NeedsAction,
                        "MR latency applicability",
                        source,
                        None,
                        format!(
                            "{name} {latency} outside the declared {min}..={max} at tCK {ck} fs; reprogram with MRS"
                        ),
                        vec![self.source_cause(StateSubject::Mode(register))],
                    );
                }
                // Section 6.4.3: PL "may be interface speed specific"; with
                // data parity on for this direction it must be a supported one.
                let parity_on = self
                    .registers
                    .read(0)?
                    .is_some_and(|mr0| crate::data_parity::enabled(mr0, !read));
                let own = self.config.raw().profile_ck_fs.is_none_or(|p| p == ck);
                let pl = if parity_on {
                    self.registers.parity_latency()?
                } else {
                    0
                };
                match range.parity_latency {
                    Some([min, max]) if parity_on && !(min..=max).contains(&pl) => {
                        gate(
                            out,
                            S::NeedsAction,
                            "MR latency applicability",
                            source,
                            None,
                            format!(
                                "PL {pl} outside the declared {min}..={max} at tCK {ck} fs; reprogram with MRS"
                            ),
                            vec![self.source_cause(StateSubject::Mode(1))],
                        );
                    }
                    // The data_parity PL range is certified at the profile's
                    // own tCK only.
                    None if parity_on && !own && pl != 0 => {
                        gate(
                            out,
                            S::Indeterminate,
                            "MR latency applicability",
                            source,
                            None,
                            format!(
                                "PL {pl} at tCK {ck} fs: the profile declares no PL range for this period"
                            ),
                            vec![self.source_cause(StateSubject::Mode(1))],
                        );
                    }
                    _ => {}
                }
            }
            None if self.config.raw().profile_ck_fs.is_some_and(|p| p != ck) => {
                gate(
                    out,
                    S::Indeterminate,
                    "MR latency applicability",
                    source,
                    None,
                    format!(
                        "{name} {latency} at tCK {ck} fs: the profile declares no speed-bin range for this period"
                    ),
                    vec![self.source_cause(StateSubject::Mode(register))],
                );
            }
            None => {}
        }
        if auto {
            let mut fields = vec![(4u8, issued.ap_ras, Timing::Ras, "MR4 RAS")];
            if !read {
                fields.push((3, issued.ap_wr, Timing::Wr, "MR3 WR"));
            }
            for (register, cycles, timing, name) in fields {
                let bound = self.config.timing(timing)?.0;
                if cycles.checked_mul(ck).ok_or("MR duration overflow")? < bound {
                    gate(
                        out,
                        S::NeedsAction,
                        "MR latency applicability",
                        source,
                        None,
                        format!(
                            "{name} {cycles} x tCK {ck} fs below {timing:?} {bound} fs; reprogram with MRS"
                        ),
                        vec![self.source_cause(StateSubject::Mode(register))],
                    );
                }
            }
        }
        Ok(())
    }
    pub(super) fn assess_power(&self, issued: &Issued, out: &mut CommandDecision) -> Result<()> {
        out.coverage.evaluated_domains.push(Domain::Power);
        let command = &issued.command;
        // Section 6.8.2 c: DWORD loopback runs RD/WR and MR7/MR15 MRS in
        // precharge power-down or self refresh.
        let loopback_access = crate::loopback::enabled(issued.mr7)
            && (matches!(command, Command::Read { .. } | Command::Write { .. })
                || matches!(
                    command,
                    Command::ModeRegisterSet {
                        address: 7 | 15,
                        ..
                    }
                ));
        if self.power_down_entered.is_some()
            && !loopback_access
            && !matches!(
                command,
                Command::PowerDownEnter | Command::PowerDownExit | Command::ColumnNop
            )
        {
            gate(
                out,
                S::NeedsAction,
                "power-down state",
                "JESD238B.01 section 6.3.4.1",
                None,
                "command not permitted during power-down; requires PDX",
                vec![self.source_cause(StateSubject::PowerDown)],
            );
        }
        if let Some(exit) = self.power_down_exited
            && !matches!(
                command,
                Command::RowNop | Command::ColumnNop | Command::PowerDownExit
            )
        {
            let until = Self::add(
                exit,
                self.config
                    .raw()
                    .power_down
                    .as_ref()
                    .ok_or("PD config missing")?
                    .exit(self.power_down_exit_ck.unwrap_or(self.ck()))?,
            )?;
            if issued.start < until {
                gate(
                    out,
                    S::BlockedUntil,
                    "tXP",
                    "JESD238B.01 Figure 18 note 4; section 6.3.4.1",
                    Some(until),
                    "tXP not satisfied at command FIRST edge",
                    vec![self.source_cause(StateSubject::PowerDown)],
                );
            }
        }
        if self.self_refresh_entered.is_some()
            && !loopback_access
            && !matches!(
                command,
                Command::PowerDownEnter
                    | Command::SelfRefreshExit
                    | Command::SelfRefreshHold
                    | Command::ColumnNop
            )
        {
            gate(
                out,
                S::NeedsAction,
                "self refresh state",
                "JESD238B.01 section 6.3.4.2",
                None,
                "command not permitted during self refresh; requires SRX",
                vec![self.source_cause(StateSubject::SelfRefresh)],
            );
        }
        if let Some(exit) = self.self_refresh_exited
            && !matches!(command, Command::RowNop | Command::ColumnNop)
        {
            let c = self
                .config
                .raw()
                .self_refresh
                .as_ref()
                .ok_or("self refresh config missing")?;
            let mrs = matches!(command, Command::ModeRegisterSet { .. });
            let delay = if mrs && self.self_refresh_frequency_changed {
                // Table 93 tXSMRSF has no standard value.
                c.exit_mrs_delay_after_frequency_change
                    .as_ref()
                    .map(|p| p.value)
            } else if mrs {
                Some(c.exit_mrs(self.self_refresh_exit_ck.unwrap_or(self.ck()))?)
            } else {
                Some(c.exit(self.self_refresh_exit_ck.unwrap_or(self.ck()))?)
            };
            match delay {
                None => {
                    gate(
                        out,
                        S::Indeterminate,
                        "tXSMRSF",
                        "JESD238B.01 section 6.3.4.2 Figure 56 note 1; Table 41; Table 93",
                        None,
                        "MRS after a self-refresh frequency change needs vendor tXSMRSF, which the profile does not declare",
                        vec![self.source_cause(StateSubject::SelfRefresh)],
                    );
                }
                Some(delay) => {
                    let until = Self::add(exit, delay)?;
                    if issued.start < until {
                        gate(
                            out,
                            S::BlockedUntil,
                            if mrs && self.self_refresh_frequency_changed {
                                "tXSMRSF"
                            } else {
                                "tXS/tXSMRS"
                            },
                            "JESD238B.01 Figure 18 note 4; section 6.3.4.2",
                            Some(until),
                            "tXS/tXSMRS(F) not satisfied at command FIRST edge",
                            vec![self.source_cause(StateSubject::SelfRefresh)],
                        );
                    }
                }
            }
        }
        // A CK restarted during the stay must have run tCKPDX/tCKSRX = 5
        // valid cycles before the exit (Table 93; Figures 48/56). The pin
        // monitor counts edges; the command-level ideal clock compiles them.
        if matches!(command, Command::PowerDownExit | Command::SelfRefreshExit)
            && let Some(origin) = self.low_power_restart
        {
            let until = Self::add(
                origin,
                self.ck()
                    .checked_mul(crate::clock_monitor::EXIT_STABLE_CYCLES)
                    .ok_or("tCKSRX overflow")?,
            )?;
            if issued.start < until {
                gate(
                    out,
                    S::BlockedUntil,
                    "tCKPDX/tCKSRX",
                    "JESD238B.01 sections 6.3.4.1/6.3.4.2; Table 93; Figures 48/56",
                    Some(until),
                    "restarted CK needs 5 stable cycles before low-power exit",
                    vec![
                        self.source_cause(if matches!(command, Command::PowerDownExit) {
                            StateSubject::PowerDown
                        } else {
                            StateSubject::SelfRefresh
                        }),
                    ],
                );
            }
        }
        if matches!(command, Command::PowerDownExit) {
            if let Some(entry) = self.power_down_entered {
                let until = Self::add(
                    entry,
                    self.config
                        .raw()
                        .power_down
                        .as_ref()
                        .ok_or("PD config missing")?
                        .stay(self.ck())?,
                )?;
                if issued.start < until {
                    gate(
                        out,
                        S::BlockedUntil,
                        "tPD",
                        "JESD238B.01 section 6.3.4.1; Table 93",
                        Some(until),
                        "tPD minimum stay not met",
                        vec![self.source_cause(StateSubject::PowerDown)],
                    );
                }
            } else if self.power_down_exited.is_none() {
                gate(
                    out,
                    S::NeedsAction,
                    "PDX entry",
                    "JESD238B.01 section 6.3.4.1",
                    None,
                    "PDX without PDE",
                    vec![self.source_cause(StateSubject::PowerDown)],
                );
            }
        }
        if matches!(command, Command::PowerDownEnter)
            && self.power_down_entered.is_none()
            && self.self_refresh_entered.is_none()
        {
            for prior in &self.history {
                let (reference, delay) = match prior.command {
                    Command::Activate { .. } => (Self::add(prior.start, self.ck())?, self.ck()),
                    Command::Precharge { .. } => (
                        prior.start,
                        if self.grid().rising(prior.start) {
                            self.ck()
                        } else {
                            self.ck() + self.ck() / 2
                        },
                    ),
                    Command::RefreshAll { .. }
                    | Command::RefreshBank { .. }
                    | Command::RefreshManagementAll { .. }
                    | Command::RefreshManagementBank { .. } => (prior.start, self.ck()),
                    _ => continue,
                };
                let until = Self::add(reference, delay)?;
                if issued.start < until {
                    gate(
                        out,
                        S::BlockedUntil,
                        "PDE entry timing",
                        "JESD238B.01 Table 93 tACTPDE/tPRPDER/tPRPDEF/tREFPDE",
                        Some(until),
                        "row operation entry interval",
                        vec![
                            Cause::Command {
                                operation: prior.id.clone(),
                                start: SimTime(prior.start),
                            },
                            self.command_cause(&prior.id),
                        ],
                    );
                }
            }
        }
        Ok(())
    }

    fn assess_pending(
        &self,
        issued: &Issued,
        out: &mut CommandDecision,
        refresh_after: Option<&crate::refresh::RefreshAccounting>,
        pending_inputs: bool,
    ) -> Result<()> {
        out.coverage.evaluated_domains.push(Domain::PendingCommands);
        let grid = self.command_grid(&issued.command);
        if !self.grid().on(issued.start, grid) {
            return Ok(());
        }
        let (column, slots) = self.command_slots(&issued.command, issued.start)?;
        let end = *slots.last().ok_or("command without slots")?;
        let targets = self.affected_banks(&issued.command)?;
        for (key, event) in self.queue.iter().take_while(|(k, _)| k.at.0 <= end) {
            let time = key.at.0;
            let inputs: Vec<_> = match event {
                Event::Batch(_) | Event::Decode(_) if !pending_inputs => vec![],
                Event::Batch(batch) => batch
                    .commands
                    .iter()
                    .map(|i| (batch.at.0, i.id.as_str(), &i.command))
                    .collect(),
                Event::Decode(i) => vec![(i.start, i.id.as_str(), &i.command)],
                Event::RefreshAudit => {
                    let refresh_current = self.project_refresh_accounting(time)?;
                    let accounting = if time == end {
                        refresh_after.or(refresh_current.as_ref())
                    } else {
                        refresh_current.as_ref()
                    };
                    if accounting.is_some_and(|a| a.check(time).is_err()) {
                        gate(
                            out,
                            S::Indeterminate,
                            "refresh obligation",
                            "JESD238B.01 section 6.3.2.7; refresh accounting",
                            None,
                            "pending refresh audit precedes candidate",
                            vec![],
                        );
                    }
                    vec![]
                }
                _ => vec![],
            };
            for (start, id, command) in inputs {
                // A queued decode of the candidate itself (its first-edge
                // entry check, Event::PowerEntryCheck) is not a dependency.
                if id == issued.id {
                    continue;
                }
                let other_targets = self.affected_banks(command)?;
                let global = |c: &Command| {
                    matches!(
                        c,
                        Command::ModeRegisterSet { .. }
                            | Command::Initialize { .. }
                            | Command::TestPort { .. }
                            | Command::PowerDownEnter
                            | Command::PowerDownExit
                            | Command::SelfRefreshEnter
                            | Command::SelfRefreshExit
                            | Command::SelfRefreshHold
                    )
                };
                let other_slots = if matches!(
                    command,
                    Command::Initialize { .. } | Command::TestPort { .. }
                ) {
                    None
                } else {
                    self.command_slots(command, start).ok()
                };
                let shares_bus = other_slots
                    .as_ref()
                    .is_some_and(|(c, s)| *c == column && s.iter().any(|t| slots.contains(t)));
                let related = shares_bus
                    || (!matches!(command, Command::RowNop | Command::ColumnNop)
                        && (global(command)
                            || global(&issued.command)
                            || targets.iter().any(|b| {
                                other_targets.iter().any(|p| {
                                    p == b
                                        || (p.pc == b.pc
                                            && other_slots
                                                .as_ref()
                                                .is_some_and(|(c, _)| *c == column))
                                })
                            })));
                if related {
                    gate(
                        out,
                        S::Indeterminate,
                        "queued command dependency",
                        "docs/architecture.md; unaccepted input is not a fact",
                        None,
                        "relevant queued command has not committed",
                        vec![
                            Cause::Command {
                                operation: id.into(),
                                start: SimTime(start),
                            },
                            self.input_cause(id),
                        ],
                    );
                }
            }
        }
        Ok(())
    }
}
