//! Command-mode execution with ideal logical data beats. Physical strobe timing is not modeled here.
use crate::{
    Result,
    act::Catalog,
    config::{Timing, TransferFailurePolicy, ValidatedConfig, ViolationPolicy},
    contracts::{Evaluation, FactKey, Ledger, ModeSnapshot, OperationPlan},
    data_trust::DataEvidence,
    memory::{Beat, BurstAddress, SparseMemory},
    response::{
        Cause, DIAGNOSTIC_SCHEMA, DataRegion, DeviceConsequence, Diagnostic, DiagnosticKind,
        ExecutionResult, Failure, FailureKind, HostAction, ObligationRef, ReportPolicy,
    },
    types::{Address, SimTime},
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
#[path = "command_evaluation.rs"]
mod command_evaluation;
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct BankKey {
    pub pc: u8,
    pub sid: u8,
    pub bank: u8,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum BankState {
    Idle,
    Active { row: u32 },
    Precharging { until: u64 },
    Refreshing { until: u64 },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Command {
    Activate {
        bank: BankKey,
        row: u32,
    },
    Read {
        bank: BankKey,
        column: u8,
    },
    Write {
        bank: BankKey,
        column: u8,
    },
    Precharge {
        bank: BankKey,
    },
    PrechargeAll {
        pc: u8,
    },
    ReadAuto {
        bank: BankKey,
        column: u8,
    },
    WriteAuto {
        bank: BankKey,
        column: u8,
    },
    RefreshAll {
        pc: u8,
    },
    RefreshBank {
        bank: BankKey,
    },
    ModeRegisterSet {
        address: u8,
        value: u8,
    },
    Initialize {
        action: crate::lifecycle::InitAction,
    },
    TestPort {
        event: crate::ieee1500::PortEvent,
    },
    SelfRefreshEnter,
    SelfRefreshExit,
    SelfRefreshHold,
    PowerDownEnter,
    PowerDownExit,
    RowNop,
    ColumnNop,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CommandInput {
    pub id: String,
    pub command: Command,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WriteInput {
    pub transfer: String,
    pub index: u8,
    pub beat: Beat,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InputBatch {
    pub at: SimTime,
    pub commands: Vec<CommandInput>,
    pub writes: Vec<WriteInput>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandRecord {
    pub command: Command,
    pub start: SimTime,
    pub read_latency_cycles: u64,
    pub write_latency_cycles: u64,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Observation {
    pub command: Option<CommandRecord>,
    pub at: SimTime,
    pub kind: String,
    pub id: String,
    pub detail: String,
    pub beat: Option<Beat>,
    #[serde(default)]
    pub data_evidence: Option<DataEvidence>,
    pub index: Option<u8>,
}
/// Read-only view of the current frontier. A fatal stop or report pause can be
/// inside a physical timestamp; `closed_through` marks completed timestamps.
/// Unlisted banks are idle.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Inspection {
    pub initialization: crate::lifecycle::InitState,
    pub now: SimTime,
    pub closed_through: Option<SimTime>,
    pub next_event_at: Option<SimTime>,
    pub queued_events: usize,
    pub stopped: bool,
    pub paused_after_report: Option<u64>,
    pub report_policy: ReportPolicy,
    pub transfer_failure_policy: TransferFailurePolicy,
    pub diagnostics: Vec<Diagnostic>,
    pub banks: Vec<(BankKey, BankState)>,
    pub transfers: Vec<String>,
    pub mode_registers: Vec<Option<u8>>,
    pub self_refresh: bool,
    pub power_down: bool,
    pub last_violation: Option<Observation>,
    pub operations: Vec<OperationPlan>,
    pub physical_edges: Vec<crate::contracts::PhysicalEdgeObligation>,
    pub physical_samples: Vec<crate::contracts::PhysicalWriteSampleView>,
    pub test_port: crate::ieee1500::PortState,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Issued {
    ca_parity_enabled: bool,
    read_latency: u64,
    ap_wr: u64,
    ap_ras: u64,
    ap_rtp: u64,
    write_latency: u64,
    id: String,
    start: u64,
    command: Command,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct SlotClaim {
    owner: String,
    row_nop: bool,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
enum Event {
    Batch(InputBatch),
    SampledWrites {
        at: SimTime,
        beats: Vec<crate::write_strobe::ReceivedWriteBeat>,
    },
    Decode(Issued),
    ObligationDue {
        operation: String,
        index: u8,
    },
    Milestone {
        operation: String,
        fact: FactKey,
    },
    PrechargeDone {
        bank: BankKey,
        until: u64,
    },
    RefreshAudit,
    RefreshDone {
        bank: BankKey,
        until: u64,
    },
}
impl Event {
    fn causes(&self) -> Vec<Cause> {
        match self {
            Self::Batch(batch) => batch
                .commands
                .iter()
                .map(|c| Cause::Command {
                    operation: c.id.clone(),
                    start: batch.at,
                })
                .chain(batch.writes.iter().map(|w| {
                    Cause::InputBeat(ObligationRef {
                        operation: w.transfer.clone(),
                        index: w.index,
                    })
                }))
                .collect(),
            Self::SampledWrites { beats, .. } => beats
                .iter()
                .map(|b| {
                    Cause::InputBeat(ObligationRef {
                        operation: b.input.transfer.clone(),
                        index: b.input.index,
                    })
                })
                .collect(),
            Self::Decode(issued) => vec![Cause::Command {
                operation: issued.id.clone(),
                start: SimTime(issued.start),
            }],
            Self::ObligationDue { operation, index } => vec![Cause::Obligation(ObligationRef {
                operation: operation.clone(),
                index: *index,
            })],
            Self::Milestone { operation, fact } => vec![Cause::Fact(crate::contracts::FactRef {
                operation: operation.clone(),
                fact: *fact,
            })],
            _ => vec![],
        }
    }
}
/// Proposed effects, compiled against one immutable simulator view. Nothing in
/// this value changes the live model until the entire decode group validates.
#[derive(Debug, Default)]
struct PreparedCommand {
    banks: Vec<(BankKey, BankState)>,
    events: Vec<(u64, u8, Event)>,
    registers: Option<crate::registers::ModeRegisters>,
    lifecycle: Option<crate::lifecycle::Lifecycle>,
    refresh_rounds: Option<crate::refresh::RefreshRounds>,
    refresh_accounting: Option<crate::refresh::RefreshAccounting>,
    discard_refresh_audits: bool,
    power_down: Option<(Option<u64>, Option<u64>)>,
    self_refresh: Option<(Option<u64>, Option<u64>)>,
    data: Option<OperationPlan>,
    history: Vec<Issued>,
    observations: Vec<Observation>,
}
impl PreparedCommand {
    fn observe(&mut self, at: u64, kind: &str, id: &str, detail: String) {
        self.observations.push(Observation {
            command: None,
            at: SimTime(at),
            kind: kind.into(),
            id: id.into(),
            detail,
            beat: None,
            data_evidence: None,
            index: None,
        });
    }
    fn precharge(&mut self, bank: BankKey, until: u64) {
        self.banks.push((bank, BankState::Precharging { until }));
        self.events
            .push((until, 0, Event::PrechargeDone { bank, until }));
    }
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Simulator {
    config: ValidatedConfig,
    registers: crate::registers::ModeRegisters,
    lifecycle: crate::lifecycle::Lifecycle,
    test_port: crate::ieee1500::PortState,
    banks: BTreeMap<BankKey, BankState>,
    idle_since: BTreeMap<BankKey, u64>,
    memory: SparseMemory,
    queue: BTreeMap<(u64, u8, u64), Event>,
    sequence: u64,
    closed: Option<u64>,
    now: u64,
    ids: BTreeSet<String>,
    batches: BTreeSet<u64>,
    slots: BTreeMap<(bool, u64), SlotClaim>,
    history: Vec<Issued>,
    contracts: Ledger,
    observations: Vec<Observation>,
    last_violation: Option<Observation>,
    stopped: bool,
    paused_after_report: Option<u64>,
    report_policy: ReportPolicy,
    diagnostics: Vec<Diagnostic>,
    auto_ids: BTreeSet<String>,
    refresh_rounds: crate::refresh::RefreshRounds,
    refresh_accounting: Option<crate::refresh::RefreshAccounting>,
    mrs_windows: BTreeSet<u64>,
    self_refresh_entered: Option<u64>,
    self_refresh_exited: Option<u64>,
    power_down_entered: Option<u64>,
    power_down_exited: Option<u64>,
}
impl Simulator {
    pub(crate) fn config(&self) -> &ValidatedConfig {
        &self.config
    }
    pub fn new(config: ValidatedConfig) -> Self {
        let catalog = Catalog::embedded().expect("validated embedded catalog");
        let geometry = catalog
            .profile(&config.raw().density_code)
            .expect("validated density");
        let supported_sids = (0..(1 << geometry.sid_bits))
            .filter(|sid| !geometry.invalid_sid_values.contains(sid))
            .fold(0, |mask, sid| mask | (1 << sid));
        let mut simulator = Self {
            registers: if config.raw().startup == crate::config::Startup::Reset {
                crate::registers::ModeRegisters::reset()
            } else {
                crate::registers::ModeRegisters::preinitialized(&config)
            },
            lifecycle: crate::lifecycle::Lifecycle::new(
                config.raw().startup == crate::config::Startup::Preinitialized,
            ),
            config,
            test_port: crate::ieee1500::PortState::with_supported_sids(supported_sids),
            banks: BTreeMap::new(),
            idle_since: BTreeMap::new(),
            memory: SparseMemory::default(),
            queue: BTreeMap::new(),
            sequence: 0,
            closed: None,
            now: 0,
            ids: BTreeSet::new(),
            batches: BTreeSet::new(),
            slots: BTreeMap::new(),
            history: Vec::new(),
            contracts: Ledger::default(),
            observations: Vec::new(),
            last_violation: None,
            stopped: false,
            paused_after_report: None,
            report_policy: ReportPolicy::Continue,
            diagnostics: vec![],
            auto_ids: BTreeSet::new(),
            refresh_rounds: crate::refresh::RefreshRounds::default(),
            refresh_accounting: None,
            mrs_windows: BTreeSet::new(),
            self_refresh_entered: None,
            self_refresh_exited: None,
            power_down_entered: None,
            power_down_exited: None,
        };
        if simulator.config.raw().startup == crate::config::Startup::Preinitialized {
            simulator
                .start_refresh_accounting(0)
                .expect("validated accounting");
        }
        simulator
    }
    pub fn initialization_state(&self) -> crate::lifecycle::InitState {
        self.lifecycle.state()
    }
    pub fn mode_register(&self, address: u8) -> Result<Option<u8>> {
        self.registers.read(address)
    }
    pub fn bank(&self, key: BankKey) -> BankState {
        self.banks.get(&key).cloned().unwrap_or(BankState::Idle)
    }
    pub fn read_memory(&self, address: BurstAddress) -> [Beat; 8] {
        self.memory.read(address)
    }
    pub fn read_memory_evidence(&self, address: BurstAddress) -> [DataEvidence; 8] {
        self.memory.read_evidence(address)
    }
    pub fn snapshot(&self) -> Self {
        self.clone()
    }
    /// Persist all command-core state. The caller supplies a build compatibility
    /// identity, which must match on restore (the CLI uses its full build identity).
    pub fn snapshot_bytes(&self, compatibility: &str) -> Result<Vec<u8>> {
        crate::snapshot::encode(b"HBM3-SNAPSHOT-01\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let model: Self = crate::snapshot::decode(b"HBM3-SNAPSHOT-01\0", bytes, compatibility)?;
        model.validate_snapshot_frontier()?;
        Ok(model)
    }
    pub(crate) fn validate_snapshot_frontier(&self) -> Result<()> {
        if self.closed.is_some_and(|closed| closed > self.now)
            || self
                .queue
                .keys()
                .any(|(at, _, seq)| *at < self.now || *seq >= self.sequence)
        {
            return Err("invalid snapshot event frontier".into());
        }
        Ok(())
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    /// Host debugging policy only; it cannot change a device consequence.
    pub fn set_report_policy(&mut self, policy: ReportPolicy) {
        self.report_policy = policy;
    }
    pub fn diagnostics(&self) -> &[Diagnostic] {
        &self.diagnostics
    }
    /// Resume only a non-rejecting report pause. Fatal protocol/model failures
    /// cannot be resumed through this API.
    pub fn resume_after_report(&mut self) -> Result<()> {
        if self.stopped || self.paused_after_report.is_none() {
            return Err("simulation is not paused after a non-rejecting report".into());
        }
        self.paused_after_report = None;
        Ok(())
    }
    pub fn next_event_at(&self) -> Option<SimTime> {
        self.queue.first_key_value().map(|(key, _)| SimTime(key.0))
    }
    pub fn inspect(&self) -> Inspection {
        Inspection {
            initialization: self.lifecycle.state(),
            now: SimTime(self.now),
            closed_through: self.closed.map(SimTime),
            next_event_at: self.next_event_at(),
            queued_events: self.queue.len(),
            stopped: self.stopped,
            paused_after_report: self.paused_after_report,
            report_policy: self.report_policy,
            transfer_failure_policy: self.config.raw().transfer_failure_policy,
            diagnostics: self.diagnostics.clone(),
            banks: self
                .banks
                .iter()
                .map(|(key, state)| (*key, state.clone()))
                .collect(),
            transfers: self.contracts.active_data(),
            mode_registers: (0..=6)
                .map(|address| self.registers.read(address).expect("implemented register"))
                .collect(),
            self_refresh: self.self_refresh_entered.is_some(),
            power_down: self.power_down_entered.is_some(),
            last_violation: self.last_violation.clone(),
            operations: self.contracts.plans().cloned().collect(),
            physical_edges: self.contracts.physical_edges().cloned().collect(),
            physical_samples: self.contracts.physical_sample_views(),
            test_port: self.test_port.clone(),
        }
    }
    /// Complete the next timestamp, keeping simultaneous decode atomic, unless
    /// a fatal error or report pause retains its unfinished work. Empty queues
    /// do not advance time.
    pub fn step(&mut self) -> Result<Option<SimTime>> {
        if self.stopped {
            return Err("simulation stopped after violation".into());
        }
        if self.paused_after_report.is_some() {
            return Err("simulation paused after non-rejecting diagnostic".into());
        }
        let Some(at) = self.next_event_at() else {
            return Ok(None);
        };
        self.run_until(at)?;
        Ok(Some(at))
    }
    pub fn drain_observations(&mut self) -> Vec<Observation> {
        std::mem::take(&mut self.observations)
    }
    fn ck(&self) -> u64 {
        self.config.raw().ck_period_fs
    }
    fn delay(&self, t: Timing) -> Result<u64> {
        Ok(self.config.timing(t)?.0)
    }
    fn add(a: u64, b: u64) -> Result<u64> {
        a.checked_add(b).ok_or("time overflow".into())
    }
    fn schedule(&mut self, at: u64, phase: u8, event: Event) -> Result<()> {
        let next = self
            .sequence
            .checked_add(1)
            .ok_or("event sequence overflow")?;
        self.queue.insert((at, phase, self.sequence), event);
        self.sequence = next;
        Ok(())
    }
    fn observe(
        &mut self,
        kind: &str,
        id: &str,
        detail: String,
        beat: Option<Beat>,
        index: Option<u8>,
    ) {
        self.observations.push(Observation {
            command: None,
            at: SimTime(self.now),
            kind: kind.into(),
            id: id.into(),
            detail,
            beat,
            data_evidence: None,
            index,
        });
        if kind == "Violation" {
            self.last_violation = self.observations.last().cloned();
        }
    }
    fn record_diagnostic(&mut self, mut diagnostic: Diagnostic) -> Result<()> {
        diagnostic.id = self.diagnostics.len() as u64;
        let detail = serde_json::to_string(&diagnostic).map_err(|e| e.to_string())?;
        self.observe(
            "Diagnostic",
            &format!("diagnostic:{}", diagnostic.id),
            detail,
            None,
            None,
        );
        if diagnostic.host_action == HostAction::Pause {
            self.paused_after_report = Some(diagnostic.id);
        }
        self.diagnostics.push(diagnostic);
        Ok(())
    }
    fn report_unknown_data(
        &mut self,
        operation: &str,
        index: u8,
        address: BurstAddress,
        mask: u32,
    ) -> Result<()> {
        let plan = self.contracts.get(operation)?;
        let reference = ObligationRef {
            operation: operation.into(),
            index,
        };
        let mut causes = vec![
            Cause::Command {
                operation: operation.into(),
                start: plan.start,
            },
            Cause::InputBeat(reference.clone()),
            Cause::Obligation(reference.clone()),
        ];
        let mut rules = vec![crate::contracts::RuleRef::new(
            "model.write.unknown-data",
            "SPEC sections 8 and 10: separate value certainty, input evidence and protocol confidence",
        )];
        for unknown in &self.memory.read_evidence(address)[index as usize].unknown {
            if let crate::data_trust::UnknownCause::Sampling(report) = &unknown.cause {
                let cause = Cause::Sampling(report.clone());
                if !causes.contains(&cause) {
                    causes.push(cause);
                }
                let rule = crate::contracts::RuleRef::new(&report.rule, &report.source);
                if !rules.contains(&rule) {
                    rules.push(rule);
                }
            }
        }
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(), id: 0, at: SimTime(self.now),
            kind: DiagnosticKind::DataUncertainty,
            causes,
            rules,
            evidence_complete: true,
            timing: vec![],
            decision: None,
            consequence: DeviceConsequence::DataCommitted { obligation: reference, unknown: DataRegion { address, index, mask } },
            host_action: match self.report_policy { ReportPolicy::Continue => HostAction::Continue, ReportPolicy::Pause => HostAction::Pause },
            message: format!("WRITE data committed with unknown bits 0x{mask:08x}; remaining operation effects retained; not a parity/AERR report"),
        })
    }
    /// The physical adapter owns WDQS timing. The core consumes its typed
    /// failure against accepted plans, without recomputing a strobe formula or
    /// pretending to roll its logical confirmation frontier back or forward.
    pub(crate) fn next_physical_write_edge(&self, pc: u8) -> Option<(SimTime, crate::pins::Edge)> {
        self.contracts.next_physical_edge(pc)
    }
    pub(crate) fn next_physical_write_deadline(&self) -> Option<SimTime> {
        self.contracts.next_physical_deadline()
    }
    pub(crate) fn declare_physical_write(
        &mut self,
        pc: u8,
        declaration: crate::write_strobe::WriteEdgeDeclaration,
    ) -> Result<()> {
        self.contracts.declare_physical_edges(pc, declaration)
    }
    pub(crate) fn confirm_physical_write_edge(
        &mut self,
        pc: u8,
        at: SimTime,
        edge: crate::pins::Edge,
    ) -> Result<()> {
        self.contracts.confirm_physical_edge(pc, at, edge)
    }
    pub(crate) fn fail_physical_write(
        &mut self,
        fault: crate::write_strobe::PhysicalWriteFault,
    ) -> Result<()> {
        self.stopped = true;
        let (failed, dependent_facts) = match self.contracts.fail_physical(&fault) {
            Ok(effects) => effects,
            Err(error) => {
                return self
                    .handle_failure(Failure::internal(error), vec![Cause::PhysicalWrite(fault)]);
            }
        };
        let mut causes = vec![Cause::PhysicalWrite(fault.clone())];
        let mut invalidated_data = vec![];
        let mut failed_obligations = vec![];
        for id in &fault.operations {
            let plan = self.contracts.get(id)?;
            causes.push(Cause::Command {
                operation: id.clone(),
                start: plan.start,
            });
            let address = plan.address;
            let values = self.memory.read(address);
            let evidence = self.memory.read_evidence(address);
            // Value certainty is preserved for confirmed beats, including a
            // postamble failure discovered after all data has been committed.
            for obligation in &plan.obligations {
                if obligation.status == crate::contracts::Status::Confirmed {
                    let mut metadata = evidence[obligation.index as usize].clone();
                    if !metadata.physical_failures.contains(&fault) {
                        metadata.physical_failures.push(fault.clone());
                    }
                    self.memory.write_with_evidence(
                        address,
                        obligation.index,
                        values[obligation.index as usize],
                        metadata,
                    )?;
                }
            }
        }
        for failure in failed {
            let address = self.contracts.get(&failure.obligation.operation)?.address;
            causes.push(Cause::Obligation(failure.obligation.clone()));
            failed_obligations.push(failure.obligation.clone());
            let region = DataRegion {
                address,
                index: failure.obligation.index,
                mask: u32::MAX,
            };
            self.memory.write_with_evidence(
                address,
                region.index,
                Beat::default(),
                DataEvidence::failed(failure),
            )?;
            invalidated_data.push(region);
        }
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(), id: 0, at: fault.detected_at,
            kind: DiagnosticKind::ExternalObligationFailed, causes,
            rules: vec![crate::contracts::RuleRef::new("WRITE.WDQS", &fault.source),
                crate::contracts::RuleRef::new("model.write.abort-physical-train", "SPEC section 10: stop at physical WRITE fault; preserve confirmed effects, fail unfinished scoped work; no physical continuation contract")],
            evidence_complete: true,
            consequence: DeviceConsequence::PhysicalWriteFailed { fault: fault.clone(), failed_obligations, dependent_facts, invalidated_data },
            host_action: HostAction::Stop,
            message: format!("physical WRITE {:?} at {} fs; accepted train effects retained and unfinished work failed", fault.kind, fault.detected_at.0),
            timing: vec![], decision: None,
        })?;
        self.observations.last_mut().unwrap().at = fault.detected_at;
        Ok(())
    }
    fn handle_failure(&mut self, failure: Failure, mut causes: Vec<Cause>) -> Result<()> {
        let continue_transfer = matches!(
            failure.kind,
            FailureKind::MissingInput
                | FailureKind::InvalidWriteInput
                | FailureKind::TerminalWriteInput
        ) && self.config.raw().transfer_failure_policy
            == TransferFailurePolicy::InvalidateBeatAndContinue;
        let continue_candidate = matches!(
            failure.kind,
            FailureKind::Candidate | FailureKind::Input | FailureKind::TerminalWriteInput
        ) && self.config.raw().violation_policy
            == ViolationPolicy::RejectAndContinue;
        let host_action = if !self.stopped && (continue_transfer || continue_candidate) {
            HostAction::Continue
        } else {
            HostAction::Stop
        };
        // Set the fatal state before processing its diagnostic. A secondary
        // internal error cannot leave a seemingly runnable failed simulator.
        self.stopped = host_action == HostAction::Stop;
        let mut rules = vec![crate::contracts::RuleRef::new(
            "model.failure-policy",
            "SPEC section 10: separate rejected candidates, accepted obligations, internal errors and host policy",
        )];
        let mut evidence_complete = false;
        let (kind, consequence) = match failure.kind {
            FailureKind::Candidate => (
                DiagnosticKind::CandidateRejected,
                DeviceConsequence::CandidatesRejected {
                    operations: causes
                        .iter()
                        .filter_map(|c| match c {
                            Cause::Command { operation, .. } => Some(operation.clone()),
                            _ => None,
                        })
                        .collect(),
                },
            ),
            FailureKind::Input | FailureKind::TerminalWriteInput => (
                DiagnosticKind::InputError,
                DeviceConsequence::InputEvidenceRejected,
            ),
            FailureKind::UnboundInput => (
                DiagnosticKind::InputError,
                DeviceConsequence::NoRecoveryContract,
            ),
            FailureKind::Internal => (
                DiagnosticKind::InternalError,
                DeviceConsequence::InternalFailure,
            ),
            FailureKind::Refresh => (
                DiagnosticKind::RefreshObligationFailed,
                DeviceConsequence::NoRecoveryContract,
            ),
            FailureKind::MissingInput | FailureKind::InvalidWriteInput => {
                let fault = failure
                    .write_fault
                    .as_deref()
                    .cloned()
                    .ok_or("internal: WRITE failure without bound evidence")?;
                let reference = fault.obligation.clone();
                let plan = self.contracts.get(&reference.operation)?;
                let address = plan.address;
                if !plan.is_write() {
                    return Err(
                        "internal: external failure refers to a device-owned transfer".into(),
                    );
                }
                rules.push(plan.obligations[reference.index as usize].evidence.clone());
                rules.push(crate::contracts::RuleRef::new(
                    "model.write.invalidate-beat",
                    "SPEC section 10: digital WRITE fault contract; only known target beat is invalidated; dependent facts remain failed",
                ));
                causes.push(Cause::Command {
                    operation: plan.id.clone(),
                    start: plan.start,
                });
                causes.push(Cause::Obligation(reference.clone()));
                if failure.kind == FailureKind::InvalidWriteInput {
                    causes.push(Cause::InputBeat(reference.clone()));
                }
                causes.push(Cause::WriteFault(fault.clone()));
                let dependent_facts = self
                    .contracts
                    .fail_obligation(fault.clone(), &failure.message)?;
                for report in &fault.sampling {
                    causes.push(Cause::Sampling(report.clone()));
                    let rule = crate::contracts::RuleRef::new(&report.rule, &report.source);
                    if !rules.contains(&rule) {
                        rules.push(rule);
                    }
                }
                let (beat, metadata) = failure
                    .confirmed_data
                    .as_deref()
                    .cloned()
                    .unwrap_or_else(|| (Beat::default(), DataEvidence::failed(fault)));
                self.memory
                    .write_with_evidence(address, reference.index, beat, metadata)?;
                let invalidated_data = Some(DataRegion {
                    address,
                    index: reference.index,
                    mask: !beat.known_mask,
                });
                self.observe(
                    "ObligationFailed",
                    &reference.operation,
                    failure.message.clone(),
                    None,
                    Some(reference.index),
                );
                evidence_complete = true;
                (
                    DiagnosticKind::ExternalObligationFailed,
                    DeviceConsequence::ObligationFailed {
                        obligation: reference,
                        dependent_facts,
                        invalidated_data,
                    },
                )
            }
        };
        for violation in &failure.timing {
            let rule = crate::contracts::RuleRef::new(&violation.rule, &violation.source);
            if !rules.contains(&rule) {
                rules.push(rule);
            }
            for reference in &violation.references {
                let cause = Cause::TimingReference(reference.clone());
                if !causes.contains(&cause) {
                    causes.push(cause);
                }
            }
        }
        if let Some(decision) = &failure.decision {
            for blocker in &decision.blockers {
                if !rules.contains(&blocker.rule) {
                    rules.push(blocker.rule.clone());
                }
                if let crate::decision::Evidence::References(references) = &blocker.evidence {
                    for cause in references {
                        if !causes.contains(cause) {
                            causes.push(cause.clone());
                        }
                    }
                }
            }
            for blocker in &decision.data.blockers {
                for rule in [&blocker.rule, &blocker.producer_rule] {
                    if !rules.contains(rule) {
                        rules.push(rule.clone());
                    }
                }
                let cause = Cause::Fact(blocker.producer.clone());
                if !causes.contains(&cause) {
                    causes.push(cause);
                }
                for fault in &blocker.failures {
                    let cause = Cause::WriteFault(fault.clone());
                    if !causes.contains(&cause) {
                        causes.push(cause);
                    }
                }
                for fault in &blocker.physical_failures {
                    let cause = Cause::PhysicalWrite(fault.clone());
                    if !causes.contains(&cause) {
                        causes.push(cause);
                    }
                }
                for pending in &blocker.pending_inputs {
                    let cause = Cause::PendingInput(pending.clone());
                    if !causes.contains(&cause) {
                        causes.push(cause);
                    }
                }
            }
        }
        evidence_complete |= !failure.timing.is_empty() || failure.decision.is_some();
        let diagnostic_at = failure
            .write_fault
            .as_ref()
            .filter(|f| f.kind == crate::data_trust::WriteFaultKind::Sampling)
            .map_or(SimTime(self.now), |f| f.detected_at);
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(),
            id: 0,
            at: diagnostic_at,
            kind,
            causes,
            rules,
            evidence_complete,
            consequence,
            host_action,
            message: failure.message.clone(),
            timing: failure.timing,
            decision: failure.decision,
        })?;
        self.observations.last_mut().unwrap().at = diagnostic_at;
        self.observe("Violation", "", failure.message.clone(), None, None);
        if self.stopped {
            Err(failure.message)
        } else {
            Ok(())
        }
    }
    pub fn enqueue_batch(&mut self, mut batch: InputBatch) -> Result<()> {
        if self.stopped
            || self.paused_after_report.is_some()
            || self.closed.is_some_and(|t| batch.at.0 <= t)
            || self.batches.contains(&batch.at.0)
        {
            return Err("closed, duplicate timestamp or stopped session".into());
        }
        let mut automatic = BTreeSet::new();
        for input in &mut batch.commands {
            self.validate_command_feature(&input.command)?;
            input.command = match input.command {
                Command::ReadAuto { bank, column } => {
                    automatic.insert(input.id.clone());
                    Command::Read { bank, column }
                }
                Command::WriteAuto { bank, column } => {
                    automatic.insert(input.id.clone());
                    Command::Write { bank, column }
                }
                _ => input.command.clone(),
            };
            if matches!(input.command,Command::PrechargeAll{pc}|Command::RefreshAll{pc} if pc>1) {
                return Err("PC out of range".into());
            }
        }
        let mut ids = BTreeSet::new();
        let catalog = Catalog::embedded()?;
        for input in &batch.commands {
            if input.id.is_empty() || self.ids.contains(&input.id) || !ids.insert(input.id.clone())
            {
                return Err("empty or duplicate command ID".into());
            }
            self.validate_command_address(&input.command, &catalog)?;
        }
        batch.commands.sort_by(|a, b| a.id.cmp(&b.id));
        self.schedule(batch.at.0, 1, Event::Batch(batch.clone()))?;
        self.ids.extend(ids);
        self.auto_ids.extend(automatic);
        self.batches.insert(batch.at.0);
        Ok(())
    }
    /// Trusted pin adapter entry. ACT fields are already sampled and checked;
    /// the adapter keeps the protocol frontier behind the hold window.
    pub(crate) fn enqueue_sampled_act(
        &mut self,
        id: String,
        act: &crate::act_assembler::SampledAct,
    ) -> Result<()> {
        let complete = act.actual_activation.0;
        if self.stopped
            || self.closed.is_some_and(|t| complete <= t)
            || id.is_empty()
            || self.ids.contains(&id)
            || act.decode_complete != act.actual_activation
            || complete != Self::add(act.start_rise.0, self.ck())?
            || act.confirmed_at.0 < complete
            || !act.start_rise.0.is_multiple_of(self.ck())
        {
            return Err("invalid sampled ACT or closed protocol frontier".into());
        }
        Catalog::embedded()?.validate_address(&self.config.raw().density_code, act.address)?;
        for i in 0..3 {
            let at = Self::add(act.start_rise.0, i * (self.ck() / 2))?;
            if self.slots.contains_key(&(false, at)) {
                return Err("sampled ACT row slot conflict".into());
            }
        }
        let issued = Issued {
            read_latency: self.registers.cycles(2).unwrap_or(0),
            write_latency: self.registers.cycles(1).unwrap_or(0),
            ap_wr: self.registers.cycles(3).unwrap_or(0),
            ap_ras: self.registers.cycles(4).unwrap_or(0),
            ap_rtp: self.registers.cycles(5).unwrap_or(0),
            ca_parity_enabled: self
                .registers
                .read(0)
                .ok()
                .flatten()
                .is_some_and(|v| v & 0x40 != 0),
            id: id.clone(),
            start: act.start_rise.0,
            command: Command::Activate {
                bank: BankKey {
                    pc: act.address.pc,
                    sid: act.address.sid,
                    bank: act.address.bank,
                },
                row: act.address.row,
            },
        };
        self.schedule(complete, 2, Event::Decode(issued))?;
        for i in 0..3 {
            self.slots.insert(
                (false, act.start_rise.0 + i * (self.ck() / 2)),
                SlotClaim {
                    owner: id.clone(),
                    row_nop: false,
                },
            );
        }
        self.ids.insert(id);
        Ok(())
    }
    pub(crate) fn enqueue_sampled_column(
        &mut self,
        id: String,
        mut column: crate::column_assembler::SampledColumn,
    ) -> Result<()> {
        if self.stopped
            || self.closed.is_some_and(|t| column.decode_complete.0 <= t)
            || id.is_empty()
            || self.ids.contains(&id)
            || !column.start_rise.0.is_multiple_of(self.ck())
            || column.decode_complete.0 != Self::add(column.start_rise.0, self.ck() / 2)?
            || column.confirmed_at < column.decode_complete
        {
            return Err("invalid sampled column command or closed frontier".into());
        }
        let automatic = matches!(
            column.command,
            Command::ReadAuto { .. } | Command::WriteAuto { .. }
        );
        if automatic && self.config.raw().auto_precharge.is_none() {
            return Err("auto precharge feature not enabled".into());
        }
        column.command = match column.command {
            Command::ReadAuto { bank, column } => Command::Read { bank, column },
            Command::WriteAuto { bank, column } => Command::Write { bank, column },
            other => other,
        };
        match column.command {
            Command::Read { bank, column } | Command::Write { bank, column } => {
                if column >= 32 {
                    return Err("column out of range".into());
                }
                Catalog::embedded()?.validate_address(
                    &self.config.raw().density_code,
                    Address {
                        channel: 0,
                        pc: bank.pc,
                        sid: bank.sid,
                        bank: bank.bank,
                        row: 0,
                    },
                )?;
            }
            Command::ColumnNop => {}
            Command::ModeRegisterSet { .. } if self.config.raw().mrs.is_some() => {}
            _ => return Err("sampled column operation not yet enabled in pin session".into()),
        }
        for slot in [column.start_rise.0, column.decode_complete.0] {
            if self.slots.contains_key(&(true, slot)) {
                return Err("sampled column slot conflict".into());
            }
        }
        let is_mrs = matches!(column.command, Command::ModeRegisterSet { .. });
        let issued = Issued {
            id: id.clone(),
            start: column.start_rise.0,
            command: column.command,
            read_latency: self.registers.cycles(2).unwrap_or(0),
            write_latency: self.registers.cycles(1).unwrap_or(0),
            ap_wr: self.registers.cycles(3).unwrap_or(0),
            ap_ras: self.registers.cycles(4).unwrap_or(0),
            ap_rtp: self.registers.cycles(5).unwrap_or(0),
            ca_parity_enabled: self
                .registers
                .read(0)
                .ok()
                .flatten()
                .is_some_and(|v| v & 0x40 != 0),
        };
        self.schedule(column.decode_complete.0, 2, Event::Decode(issued))?;
        if is_mrs {
            self.mrs_windows.insert(column.start_rise.0);
        }
        if automatic {
            self.auto_ids.insert(id.clone());
        }
        for slot in [column.start_rise.0, column.decode_complete.0] {
            self.slots.insert(
                (true, slot),
                SlotClaim {
                    owner: id.clone(),
                    row_nop: false,
                },
            );
        }
        self.ids.insert(id);
        Ok(())
    }
    pub(crate) fn enqueue_sampled_writes(
        &mut self,
        at: SimTime,
        beats: Vec<crate::write_strobe::ReceivedWriteBeat>,
    ) -> Result<()> {
        if self.stopped || self.closed.is_some_and(|t| at.0 <= t) {
            return Err("sampled data at closed frontier".into());
        }
        self.schedule(at.0, 1, Event::SampledWrites { at, beats })
    }
    pub fn run_until(&mut self, at: SimTime) -> Result<()> {
        if self.stopped {
            return Err("simulation stopped after violation".into());
        }
        if self.paused_after_report.is_some() {
            return Err("simulation paused after non-rejecting diagnostic".into());
        }
        if at.0 < self.now || self.closed.is_some_and(|t| at.0 < t) {
            return Err("cannot run backwards".into());
        }
        while self
            .queue
            .first_key_value()
            .is_some_and(|(k, _)| k.0 <= at.0)
        {
            let ((time, phase, _), event) = self.queue.pop_first().unwrap();
            let mut events = vec![event];
            if phase == 2 {
                while self
                    .queue
                    .first_key_value()
                    .is_some_and(|(k, _)| k.0 == time && k.1 == phase)
                {
                    events.push(self.queue.pop_first().unwrap().1);
                }
            }
            self.now = time;
            // Failed candidates roll back their own proposed effects. Input
            // evidence for already accepted operations has a separate commit
            // boundary, so an unrelated new command cannot erase a valid beat.
            let causes = events.iter().flat_map(Event::causes).collect();
            let input_result = match events.as_slice() {
                [Event::Batch(batch)] => self.contracts.receive_batch(
                    SimTime(time),
                    batch
                        .writes
                        .iter()
                        .map(|w| (w.transfer.as_str(), w.index, w.beat)),
                    self.config.raw().transfer_failure_policy,
                ),
                [Event::SampledWrites { at, beats }] => self.contracts.receive_sampled_batch(
                    *at,
                    beats,
                    self.config.raw().transfer_failure_policy,
                ),
                _ => Ok(vec![]),
            };
            // Accepted-transfer failures commit before candidate rollback,
            // just like valid evidence for already accepted operations.
            let input_result = match input_result {
                Ok(failures) => {
                    let mut fatal = None;
                    for failure in failures {
                        if let Err(error) = self.handle_failure(failure, vec![])
                            && fatal.is_none()
                        {
                            fatal = Some(error);
                        }
                    }
                    if let Some(error) = fatal {
                        return Err(error);
                    }
                    Ok(())
                }
                Err(failure) => Err(failure),
            };
            let backup = self.clone();
            let result = (|| {
                input_result?;
                if phase == 2 {
                    let commands = events
                        .into_iter()
                        .map(|event| match event {
                            Event::Decode(issued) => Ok(issued),
                            _ => Err(Failure::internal("internal: non-command in decode region")),
                        })
                        .collect::<ExecutionResult<Vec<_>>>()?;
                    return self.commit_decodes(commands);
                }
                for event in events {
                    self.execute(event)?;
                }
                Ok::<(), Failure>(())
            })();
            if let Err(failure) = result {
                *self = backup;
                self.handle_failure(failure, causes)?;
            }
            // Reports reach this boundary only after their effects committed.
            // Pausing the host neither rolls back nor rejects the operation.
            if self.paused_after_report.is_some() {
                return Err("simulation paused after non-rejecting diagnostic".into());
            }
        }
        self.closed = Some(at.0);
        self.now = at.0;
        Ok(())
    }
    fn execute(&mut self, event: Event) -> ExecutionResult<()> {
        match event {
            Event::Batch(batch) => self.accept_input(batch),
            Event::SampledWrites { .. } => Ok(()),
            Event::Decode(issued) => self.commit_decodes(vec![issued]),
            Event::PrechargeDone { bank, until } => {
                if self.bank(bank) == (BankState::Precharging { until }) {
                    self.banks.insert(bank, BankState::Idle);
                    self.idle_since.insert(bank, until);
                }
                Ok(())
            }
            Event::RefreshDone { bank, until } => {
                if self.bank(bank) == (BankState::Refreshing { until }) {
                    self.banks.insert(bank, BankState::Idle);
                    self.idle_since.insert(bank, until);
                }
                Ok(())
            }
            Event::RefreshAudit => {
                let Some(accounting) = &self.refresh_accounting else {
                    return Ok(());
                };
                accounting.check(self.now).map_err(Failure::refresh)?;
                if let Some(next) = accounting.next_deadline() {
                    self.schedule(next, 4, Event::RefreshAudit)
                        .map_err(Failure::internal)?;
                }
                Ok(())
            }
            Event::ObligationDue { operation, index } => {
                let plan = self.contracts.get(&operation).map_err(Failure::internal)?;
                let (address, write) = (plan.address, plan.is_write());
                let obligation = plan
                    .obligations
                    .get(index as usize)
                    .ok_or_else(|| Failure::internal("internal: invalid obligation index"))?;
                if matches!(obligation.status, crate::contracts::Status::Failed { .. }) {
                    if obligation.at != SimTime(self.now) || obligation.failure.is_none() {
                        return Err(Failure::internal(
                            "internal: failed obligation audit has invalid evidence",
                        ));
                    }
                    return Ok(());
                }
                let input_evidence = obligation.input_evidence.clone();
                let supplied = self
                    .contracts
                    .fulfill(&operation, index, SimTime(self.now))?;
                // Read visibility remains beat-time memory lookup at the bound
                // row/address, independent of a subsequently closed bank.
                let beat = if write {
                    let beat = supplied.ok_or_else(|| {
                        Failure::internal("internal: confirmed write without data")
                    })?;
                    let mut evidence = input_evidence.unwrap_or_else(|| {
                        DataEvidence::input(
                            !beat.known_mask,
                            Some(ObligationRef {
                                operation: operation.clone(),
                                index,
                            }),
                            vec![],
                        )
                    });
                    evidence.protocol_failures = self
                        .contracts
                        .operation_failures(&operation)
                        .map_err(Failure::internal)?;
                    self.memory
                        .write_with_evidence(address, index, beat, evidence)
                        .map_err(Failure::internal)?;
                    beat
                } else {
                    self.memory.read(address)[index as usize]
                };
                self.observe(
                    if write {
                        "WriteBeatCommitted"
                    } else {
                        "ReadBeatProduced"
                    },
                    &operation,
                    format!("obligation={operation}:beat{index}"),
                    Some(beat),
                    Some(index),
                );
                let evidence = self.memory.read_evidence(address)[index as usize].clone();
                self.observations.last_mut().unwrap().data_evidence = Some(evidence);
                if write && beat.known_mask != u32::MAX {
                    self.report_unknown_data(&operation, index, address, !beat.known_mask)
                        .map_err(Failure::internal)?;
                }
                Ok(())
            }
            Event::Milestone { operation, fact } => {
                let plan = self.contracts.get(&operation).map_err(Failure::internal)?;
                if matches!(
                    plan.fact(fact).status,
                    crate::contracts::Status::Failed { .. }
                ) {
                    if plan.fact(fact).at != SimTime(self.now) {
                        return Err(Failure::internal("internal: invalid failed milestone time"));
                    }
                    let reference = crate::contracts::FactRef {
                        operation: operation.clone(),
                        fact,
                    };
                    let roots = self
                        .contracts
                        .fact_failures(&reference)
                        .map_err(Failure::internal)?;
                    if roots.is_empty() {
                        return Err(Failure::internal(
                            "internal: failed milestone without a causal obligation",
                        ));
                    }
                    let detail = serde_json::to_string(&(reference, &plan.fact(fact), roots))
                        .map_err(|e| Failure::internal(e.to_string()))?;
                    self.observe("FactEffectSuppressed", &operation, detail, None, None);
                    return Ok(());
                }
                self.contracts
                    .confirm(&operation, fact, SimTime(self.now))
                    .map_err(Failure::internal)?;
                let plan = self.contracts.get(&operation).map_err(Failure::internal)?;
                let detail = serde_json::to_string(&(fact, plan.fact(fact)))
                    .map_err(|e| Failure::internal(e.to_string()))?;
                let close = plan.scheduled_close.clone();
                if let Some(close) = close
                    && fact == close.start
                {
                    let planned_until = plan.fact(close.completion).at.0;
                    let until = match self.bank(close.bank) {
                        BankState::Precharging { until } => until.max(planned_until),
                        _ => planned_until,
                    };
                    self.begin_precharge(close.bank, until)
                        .map_err(Failure::internal)?;
                    self.observe(
                        "AutoPrechargeStarted",
                        &operation,
                        format!("{:?}; until_fs={until}", close.bank),
                        None,
                        None,
                    );
                }
                self.observe("FactConfirmed", &operation, detail, None, None);
                Ok(())
            }
        }
    }
    fn reset_mission_state(&mut self, reason: &str) {
        self.registers = crate::registers::ModeRegisters::reset();
        self.banks.clear();
        self.idle_since.clear();
        self.history.clear();
        self.slots.clear();
        for id in self.contracts.cancel_pending(SimTime(self.now), reason) {
            self.observe(
                "OperationCancelled",
                &id,
                "device reset cancels pending data/recovery/AP; confirmed history retained".into(),
                None,
                None,
            );
        }
        self.mrs_windows.clear();
        self.refresh_rounds = Default::default();
        self.refresh_accounting = None;
        self.self_refresh_entered = None;
        self.self_refresh_exited = None;
        self.power_down_entered = None;
        self.power_down_exited = None;
        self.memory = SparseMemory::default(); // Explicit reset fault policy: contents become unknown.
        self.queue.retain(|_, e| matches!(e, Event::Batch(_)));
    }
    fn accept_input(&mut self, batch: InputBatch) -> ExecutionResult<()> {
        if batch
            .commands
            .iter()
            .any(|i| matches!(i.command, Command::TestPort { .. }))
        {
            if batch.commands.len() != 1 || !batch.writes.is_empty() {
                return Err("normalized IEEE1500 event requires its own timestamp batch".into());
            }
            let input = &batch.commands[0];
            let Command::TestPort { event } = &input.command else {
                unreachable!()
            };
            let mut port = self.test_port.clone();
            let mut lifecycle = self.lifecycle.clone();
            let mut report = port.apply(SimTime(self.now), &input.id, event)?;
            let mut reset_started = false;
            if let Some(asserted) = report.functional_reset {
                reset_started = lifecycle.test_reset(self.now, asserted)?;
                if asserted {
                    port.reset_required = None;
                }
            }
            self.test_port = port;
            self.lifecycle = lifecycle;
            if reset_started {
                self.reset_mission_state(
                    "HBM_RESET; JESD238B.01 section 13.5.3; SPEC section 10 reset policy",
                );
            }
            report.state = self.test_port.clone();
            if report.destructive {
                self.memory
                    .invalidate_for_mbist(&input.id, SimTime(self.now));
                for id in self.contracts.cancel_pending(
                    SimTime(self.now),
                    "MBIST: interface state and memory undefined; JESD238B.01 Table 133",
                ) {
                    self.observe(
                        "OperationCancelled",
                        &id,
                        "MBIST invalidates unfinished mission-mode work; JESD238B.01 Table 133"
                            .into(),
                        None,
                        None,
                    );
                }
                self.queue
                    .retain(|_, event| matches!(event, Event::Batch(_)));
                self.refresh_accounting = None;
            }
            self.observe(
                "TestPortEvent",
                &input.id,
                serde_json::to_string(&report).map_err(|e| e.to_string())?,
                None,
                None,
            );
            return Ok(());
        }
        if batch
            .commands
            .iter()
            .any(|i| matches!(i.command, Command::Initialize { .. }))
        {
            if batch.commands.len() != 1 || !batch.writes.is_empty() {
                return Err("initialization control must have its own timestamp batch".into());
            }
            let input = &batch.commands[0];
            let Command::Initialize { action } = &input.command else {
                unreachable!()
            };
            if self.config.raw().mrs.is_none() {
                return Err("initialization requires MRS timings".into());
            }
            self.lifecycle.apply_with_test_reset(
                self.now,
                action,
                self.ck(),
                self.config.raw().mrs.as_ref().unwrap().mode_delay.value,
                self.test_port.hbm_reset,
            )?;
            if matches!(
                action,
                crate::lifecycle::InitAction::PowerStable { .. }
                    | crate::lifecycle::InitAction::FunctionalReset { .. }
            ) {
                self.reset_mission_state("device reset; SPEC section 10 reset fault policy");
                self.test_port.functional_reset(SimTime(self.now));
            }
            if matches!(action, crate::lifecycle::InitAction::Complete) {
                self.start_refresh_accounting(self.now)?;
            }
            self.observe(
                "InitializationStateChanged",
                &input.id,
                format!("{:?}", self.lifecycle.state()),
                None,
                None,
            );
            return Ok(());
        }
        if batch
            .commands
            .iter()
            .any(|i| matches!(i.command, Command::ModeRegisterSet { .. }))
            && batch
                .commands
                .iter()
                .any(|i| !matches!(i.command, Command::ModeRegisterSet { .. } | Command::RowNop))
        {
            return Err("MRS requires RNOP on row bus".into());
        }
        if batch
            .commands
            .iter()
            .any(|i| matches!(i.command, Command::ModeRegisterSet { .. }))
        {
            self.mrs_windows.insert(self.now);
        }
        for input in &batch.commands {
            let mut decision = crate::decision::CommandDecision::new(self.now);
            self.assess_lifecycle(&self.issued_at(self.now, input), &mut decision);
            self.assess_bus(&self.issued_at(self.now, input), false, &mut decision)?;
            decision.finish();
            if decision.status != crate::decision::DecisionStatus::Allowed {
                return Err(Failure::decision(decision));
            }
        }
        let mut claimed = BTreeSet::new();
        let slots = batch
            .commands
            .iter()
            .map(|input| {
                let (column, slots) = self.command_slots(&input.command, self.now)?;
                for at in &slots {
                    if self.slots.contains_key(&(column, *at)) || !claimed.insert((column, *at)) {
                        return Err("shared R/C command slot conflict".into());
                    }
                }
                Ok((column, slots))
            })
            .collect::<Result<Vec<_>>>()?;
        self.check_input_peers(&batch.commands)?;
        for (input, (column, slots)) in batch.commands.into_iter().zip(slots) {
            let complete = *slots.last().ok_or("internal: command without slots")?;
            for slot in slots {
                self.slots.insert(
                    (column, slot),
                    SlotClaim {
                        owner: input.id.clone(),
                        row_nop: matches!(input.command, Command::RowNop),
                    },
                );
            }
            let issued = self.issued_at(self.now, &input);
            self.schedule(complete, 2, Event::Decode(issued))?;
        }
        Ok(())
    }
    fn compile_column(&self, issued: &Issued, row: u32, automatic: bool) -> Result<OperationPlan> {
        let (bank, column, write) = match issued.command {
            Command::Read { bank, column } => (bank, column, false),
            Command::Write { bank, column } => (bank, column, true),
            _ => return Err("not a column data operation".into()),
        };
        let activation = self
            .history
            .iter()
            .rev()
            .find_map(|p| match p.command {
                Command::Activate { bank: b, .. } if b == bank => Some(p.start),
                _ => None,
            })
            .map(|at| Self::add(at, self.ck()))
            .transpose()?;
        crate::column_plan::compile(
            crate::column_plan::ColumnInput {
                id: issued.id.clone(),
                start: issued.start,
                decode_complete: Self::add(issued.start, self.ck() / 2)?,
                address: BurstAddress {
                    channel: 0,
                    pc: bank.pc,
                    sid: bank.sid,
                    bank: bank.bank,
                    row,
                    column,
                },
                write,
                automatic,
                activation,
                mode: ModeSnapshot {
                    ck_fs: self.ck(),
                    clock_epoch: 0,
                    pl_cycles: 0,
                    wl_cycles: issued.write_latency,
                    rl_cycles: issued.read_latency,
                    wr_cycles: issued.ap_wr,
                    ras_cycles: issued.ap_ras,
                    rtp_cycles: issued.ap_rtp,
                },
            },
            &self.config,
        )
    }
    fn issued_at(&self, at: u64, input: &CommandInput) -> Issued {
        Issued {
            id: input.id.clone(),
            start: at,
            command: input.command.clone(),
            write_latency: self.registers.cycles(1).unwrap_or(0),
            read_latency: self.registers.cycles(2).unwrap_or(0),
            ap_wr: self.registers.cycles(3).unwrap_or(0),
            ap_ras: self.registers.cycles(4).unwrap_or(0),
            ap_rtp: self.registers.cycles(5).unwrap_or(0),
            ca_parity_enabled: self
                .registers
                .read(0)
                .ok()
                .flatten()
                .is_some_and(|v| v & 0x40 != 0),
        }
    }
    fn command_slots(&self, command: &Command, start: u64) -> Result<(bool, Vec<u64>)> {
        let column = matches!(
            command,
            Command::Read { .. }
                | Command::Write { .. }
                | Command::ColumnNop
                | Command::ModeRegisterSet { .. }
        );
        let half = self.ck() / 2;
        let edge = self.command_grid(command);
        if !start.is_multiple_of(edge) {
            return Err("command on invalid CK edge".into());
        }
        let count = if matches!(command, Command::Activate { .. }) {
            3
        } else if column {
            2
        } else {
            1
        };
        Ok((
            column,
            (0..count)
                .map(|i| Self::add(start, i * half))
                .collect::<Result<Vec<_>>>()?,
        ))
    }
    fn state_contract(&self, issued: &Issued) -> Result<crate::transaction::StateContract> {
        use crate::contracts::RuleRef;
        use crate::transaction::{BankPredicate, StateContract, StateEffect, StateRequirement};
        let mut contract = StateContract {
            id: issued.id.clone(),
            ..StateContract::default()
        };
        let (targets, predicate, at, effect, rule, source) = match issued.command {
            Command::Activate { bank, row } => (
                vec![bank],
                BankPredicate::Idle,
                Self::add(issued.start, self.ck())?,
                Some(BankState::Active { row }),
                "ACT requires idle bank",
                "JESD238B.01 section 6.3.2.2; Figure 18",
            ),
            Command::Read { bank, .. } | Command::Write { bank, .. } => (
                vec![bank],
                BankPredicate::Active,
                issued.start,
                None,
                "READ/WRITE requires active bank",
                "JESD238B.01 sections 6.3.2.2,6.3.3.2,6.3.3.3",
            ),
            Command::Precharge { .. } | Command::PrechargeAll { .. } => (
                self.affected_banks(&issued.command)?,
                BankPredicate::NotRefreshing,
                issued.start,
                Some(BankState::Precharging {
                    until: Self::add(issued.start, self.delay(Timing::Rp)?)?,
                }),
                "PRE target bank still refreshing",
                "JESD238B.01 sections 6.3.2.3,6.3.2.5,6.3.2.6; Table 33",
            ),
            Command::RefreshBank { .. } | Command::RefreshAll { .. } => {
                let config = self
                    .config
                    .raw()
                    .refresh
                    .as_ref()
                    .ok_or("refresh not enabled")?;
                let duration = if matches!(issued.command, Command::RefreshAll { .. }) {
                    config.rfc_ab.value
                } else {
                    config.rfc_pb.value
                };
                (
                    self.affected_banks(&issued.command)?,
                    BankPredicate::Idle,
                    issued.start,
                    Some(BankState::Refreshing {
                        until: Self::add(issued.start, duration)?,
                    }),
                    "refresh requires precharged idle banks",
                    "JESD238B.01 sections 6.3.2.5,6.3.2.6",
                )
            }
            Command::ModeRegisterSet { .. } | Command::SelfRefreshEnter => (
                [self.pc_banks(0)?, self.pc_banks(1)?].concat(),
                BankPredicate::Idle,
                issued.start,
                None,
                if matches!(issued.command, Command::ModeRegisterSet { .. }) {
                    "MRS requires idle banks and completed data on both PCs"
                } else {
                    "SRE requires both PCs fully precharged and data complete"
                },
                "JESD238B.01 sections 6.3.3.4,6.3.4.2",
            ),
            _ => return Ok(contract),
        };
        for bank in targets {
            let source = RuleRef::new(rule, source);
            contract.requirements.push(StateRequirement {
                bank,
                at: SimTime(at),
                predicate,
                source: source.clone(),
            });
            if let Some(state) = &effect {
                contract.effects.push(StateEffect {
                    bank,
                    at: SimTime(at),
                    state: state.clone(),
                    source,
                });
            }
        }
        Ok(contract)
    }
    fn command_data_requirements(
        &self,
        issued: &Issued,
        data: Option<&OperationPlan>,
    ) -> Result<Vec<crate::contracts::Requirement>> {
        if let Some(plan) = data {
            return Ok(plan.requirements.clone());
        }
        match issued.command {
            Command::Precharge { .. } | Command::PrechargeAll { .. } => Ok(self
                .affected_banks(&issued.command)?
                .into_iter()
                .map(|bank| {
                    crate::column_plan::close_requirement(
                        bank,
                        issued.start,
                        self.ck(),
                        "PRE recovery",
                        "JESD238B.01 Table 33; Figure 44; Table 93 note 32",
                    )
                })
                .collect()),
            Command::PowerDownEnter => Ok(vec![crate::column_plan::power_down_requirement(
                issued.start,
            )]),
            Command::SelfRefreshEnter => Ok(vec![crate::column_plan::self_refresh_requirement(
                issued.start,
            )]),
            _ => Ok(vec![]),
        }
    }
    /// Pairwise interaction checks use peer declarations, never peer state
    /// mutations. Existing explicit timing rules also see the peer references.
    fn check_command_peers(
        &self,
        commands: &[Issued],
        data: &[Option<OperationPlan>],
    ) -> ExecutionResult<()> {
        let states = commands
            .iter()
            .map(|i| self.state_contract(i))
            .collect::<Result<Vec<_>>>()?;
        crate::transaction::check_peers(&states)?;
        for (index, issued) in commands.iter().enumerate() {
            let mut peers = Ledger::default();
            let mut history = vec![];
            for (j, peer) in commands.iter().enumerate() {
                if j == index {
                    continue;
                }
                if let Some(plan) = &data[j] {
                    peers.commit(plan.clone())?;
                }
                if let Command::PrechargeAll { pc } = peer.command {
                    for bank in self.pc_banks(pc)? {
                        history.push(Issued {
                            command: Command::Precharge { bank },
                            ..peer.clone()
                        });
                    }
                } else {
                    history.push(peer.clone());
                }
            }
            let requirements = self.command_data_requirements(issued, data[index].as_ref())?;
            let claims = data[index].as_ref().map_or(&[][..], |p| &p.resources);
            peers
                .evaluate(
                    &issued.id,
                    SimTime(issued.start),
                    SimTime(self.now),
                    &requirements,
                    claims,
                    data[index].as_ref(),
                )?
                .require_allowed()?;
            // These are the remaining explicit JEDEC interval bindings. They
            // consume a shared set of references, not a sequentially changed model.
            if let Command::PrechargeAll { pc } = issued.command {
                for bank in self.pc_banks(pc)? {
                    self.check_timings_against(
                        &Issued {
                            command: Command::Precharge { bank },
                            ..issued.clone()
                        },
                        &history,
                    )?;
                }
            } else {
                self.check_timings_against(issued, &history)?;
            }
            self.check_refresh_timings_against(issued, &history)?;
            self.check_mrs_timings_against(issued, &history)?;
        }
        Ok(())
    }
    fn check_input_peers(&self, inputs: &[CommandInput]) -> ExecutionResult<()> {
        if inputs.len() < 2 {
            return Ok(());
        }
        let commands: Vec<_> = inputs.iter().map(|i| self.issued_at(self.now, i)).collect();
        let mut data = vec![];
        for issued in &commands {
            self.state_contract(issued)?
                .check_snapshot(SimTime(self.now), |bank| self.bank(bank))?;
            data.push(match issued.command {
                Command::Read { bank, .. } | Command::Write { bank, .. } => {
                    let BankState::Active { row } = self.bank(bank) else {
                        return Err("READ/WRITE requires active bank".into());
                    };
                    // This is only an input consistency preview. It registers
                    // no facts/IDs/events; the decoded operation owns its plan.
                    Some(self.compile_column(issued, row, self.auto_ids.contains(&issued.id))?)
                }
                _ => None,
            });
        }
        self.check_command_peers(&commands, &data)
    }
    fn commit_decodes(&mut self, mut commands: Vec<Issued>) -> ExecutionResult<()> {
        commands.sort_by(|a, b| a.id.cmp(&b.id));
        // Prepare every candidate against exactly this view before committing
        // any effect. Failure leaves all plans, events and state unregistered.
        let prepared = commands
            .iter()
            .map(|i| self.prepare_decode(i.clone()))
            .collect::<ExecutionResult<Vec<_>>>()?;
        let data: Vec<_> = prepared.iter().map(|p| p.data.clone()).collect();
        self.check_command_peers(&commands, &data)?;
        let count = prepared.iter().try_fold(0u64, |n, p| {
            n.checked_add(p.events.len() as u64)
                .ok_or_else(|| Failure::internal("event count overflow"))
        })?;
        self.sequence
            .checked_add(count)
            .ok_or_else(|| Failure::internal("event sequence overflow"))?;
        for (issued, prepared) in commands.into_iter().zip(prepared) {
            self.apply_prepared(prepared).map_err(Failure::internal)?;
            let command = if self.auto_ids.contains(&issued.id) {
                match issued.command {
                    Command::Read { bank, column } => Command::ReadAuto { bank, column },
                    Command::Write { bank, column } => Command::WriteAuto { bank, column },
                    other => other,
                }
            } else {
                issued.command
            };
            self.observe("CommandCommitted", &issued.id, String::new(), None, None);
            self.observations.last_mut().unwrap().command = Some(CommandRecord {
                command,
                start: SimTime(issued.start),
                read_latency_cycles: issued.read_latency,
                write_latency_cycles: issued.write_latency,
            });
        }
        Ok(())
    }
    fn apply_prepared(&mut self, prepared: PreparedCommand) -> Result<()> {
        self.banks.extend(prepared.banks);
        if let Some(value) = prepared.registers {
            self.registers = value;
        }
        if let Some(value) = prepared.lifecycle {
            self.lifecycle = value;
        }
        if let Some(value) = prepared.refresh_rounds {
            self.refresh_rounds = value;
        }
        if let Some(value) = prepared.refresh_accounting {
            self.refresh_accounting = Some(value);
        }
        if let Some((entered, exited)) = prepared.power_down {
            self.power_down_entered = entered;
            self.power_down_exited = exited;
        }
        if let Some((entered, exited)) = prepared.self_refresh {
            self.self_refresh_entered = entered;
            self.self_refresh_exited = exited;
        }
        if prepared.discard_refresh_audits {
            self.queue.retain(|_, e| !matches!(e, Event::RefreshAudit));
        }
        if let Some(plan) = prepared.data {
            self.contracts.commit(plan)?;
        }
        for (at, phase, event) in prepared.events {
            self.schedule(at, phase, event)?;
        }
        self.history.extend(prepared.history);
        self.observations.extend(prepared.observations);
        Ok(())
    }
    /// Read-only query of the migrated data/recovery constraints. Other state,
    /// slot, initialization and timing checks are NOT covered by this API.
    /// The returned earliest time is only a conditional lower bound.
    pub fn evaluate_data_constraints(
        &self,
        at: SimTime,
        input: &CommandInput,
    ) -> Result<Evaluation> {
        if at.0 < self.now {
            return Err("candidate precedes inspection frontier".into());
        }
        self.validate_command_feature(&input.command)?;
        self.validate_command_address(&input.command, &Catalog::embedded()?)?;
        let automatic = matches!(
            input.command,
            Command::ReadAuto { .. } | Command::WriteAuto { .. }
        );
        let command = match input.command.clone() {
            Command::ReadAuto { bank, column } => Command::Read { bank, column },
            Command::WriteAuto { bank, column } => Command::Write { bank, column },
            other => other,
        };
        let mut requirements = vec![];
        let plan = match command {
            Command::Read { bank, .. } | Command::Write { bank, .. } => {
                let BankState::Active { row } = self.bank(bank) else {
                    return Err("READ/WRITE requires active bank".into());
                };
                Some(
                    self.compile_column(
                        &Issued {
                            id: input.id.clone(),
                            start: at.0,
                            command,
                            write_latency: self.registers.cycles(1)?,
                            read_latency: self.registers.cycles(2)?,
                            ap_wr: self.registers.cycles(3).unwrap_or(0),
                            ap_ras: self.registers.cycles(4).unwrap_or(0),
                            ap_rtp: self.registers.cycles(5).unwrap_or(0),
                            ca_parity_enabled: self
                                .registers
                                .read(0)
                                .ok()
                                .flatten()
                                .is_some_and(|v| v & 0x40 != 0),
                        },
                        row,
                        automatic,
                    )?,
                )
            }
            Command::Precharge { .. } | Command::PrechargeAll { .. } => {
                for bank in self.affected_banks(&command)? {
                    requirements.push(crate::column_plan::close_requirement(
                        bank,
                        at.0,
                        self.ck(),
                        "PRE recovery",
                        "JESD238B.01 Table 33; Figure 44; Table 93 note 32",
                    ));
                }
                None
            }
            Command::PowerDownEnter if self.config.raw().power_down.is_some() => {
                requirements.push(crate::column_plan::power_down_requirement(at.0));
                None
            }
            _ => return Err("unsupported by data/recovery constraint query".into()),
        };
        if let Some(plan) = &plan {
            self.contracts.evaluate(
                &input.id,
                at,
                SimTime(self.now),
                &plan.requirements,
                &plan.resources,
                Some(plan),
            )
        } else {
            self.contracts
                .evaluate(&input.id, at, SimTime(self.now), &requirements, &[], None)
        }
    }
    fn begin_precharge(&mut self, bank: BankKey, explicit_until: u64) -> Result<()> {
        // A newer explicit PRE replaces the prior explicit deadline, but must
        // preserve the independently committed AP completion (Table 33 note 8).
        let until = explicit_until.max(self.contracts.pending_close_until(bank).unwrap_or(0));
        self.banks.insert(bank, BankState::Precharging { until });
        self.schedule(until, 0, Event::PrechargeDone { bank, until })
    }
    fn prepare_decode(&self, issued: Issued) -> ExecutionResult<PreparedCommand> {
        let (decision, mut prepared) =
            self.assess_command(&issued, self.auto_ids.contains(&issued.id), false)?;
        if decision.status != crate::decision::DecisionStatus::Allowed {
            return Err(Failure::decision(decision));
        }
        let mut compiled_plan = prepared.data.take();
        if self.prepare_power_down(&issued, &mut prepared)? {
            return Ok(prepared);
        }
        let control_observation = match issued.command {
            Command::ModeRegisterSet { address, value } => {
                Some(("ModeRegisterChanged", format!("MR{address}={value}")))
            }
            Command::RefreshBank { .. } | Command::RefreshAll { .. } => Some((
                "CommandAccepted",
                format!("{:?}; start_fs={}", issued.command, issued.start),
            )),
            Command::SelfRefreshEnter | Command::SelfRefreshExit | Command::SelfRefreshHold => {
                Some(("PowerStateChanged", format!("{:?}", issued.command)))
            }
            _ => None,
        };
        if let Some((kind, detail)) = control_observation {
            prepared.observe(self.now, kind, &issued.id, detail);
            prepared.history.push(issued);
            return Ok(prepared);
        }
        if let Command::PrechargeAll { pc } = issued.command {
            let banks = self.pc_banks(pc)?;
            let expanded: Vec<_> = banks
                .iter()
                .map(|&bank| Issued {
                    write_latency: issued.write_latency,
                    read_latency: issued.read_latency,
                    ap_wr: issued.ap_wr,
                    ap_ras: issued.ap_ras,
                    ap_rtp: issued.ap_rtp,
                    ca_parity_enabled: issued.ca_parity_enabled,
                    id: issued.id.clone(),
                    start: issued.start,
                    command: Command::Precharge { bank },
                })
                .collect();
            for bank in banks {
                let until = Self::add(self.now, self.delay(Timing::Rp)?)?;
                prepared.precharge(
                    bank,
                    until.max(self.contracts.pending_close_until(bank).unwrap_or(0)),
                );
            }
            prepared.history.extend(expanded);
            prepared.observe(
                self.now,
                "CommandAccepted",
                &issued.id,
                format!("PREab PC{pc}; start_fs={}", issued.start),
            );
            return Ok(prepared);
        }
        match issued.command {
            Command::Activate { bank, row } => {
                prepared.banks.push((bank, BankState::Active { row }));
            }
            Command::Precharge { bank } => {
                let until = Self::add(self.now, self.delay(Timing::Rp)?)?;
                prepared.precharge(
                    bank,
                    until.max(self.contracts.pending_close_until(bank).unwrap_or(0)),
                );
            }
            Command::Read { .. } | Command::Write { .. } => {
                let plan = compiled_plan
                    .take()
                    .ok_or_else(|| Failure::internal("allowed column without compiled plan"))?;
                for (&fact, value) in &plan.facts {
                    prepared.events.push((
                        value.at.0,
                        0,
                        Event::Milestone {
                            operation: plan.id.clone(),
                            fact,
                        },
                    ));
                }
                for obligation in &plan.obligations {
                    prepared.events.push((
                        obligation.at.0,
                        3,
                        Event::ObligationDue {
                            operation: plan.id.clone(),
                            index: obligation.index,
                        },
                    ));
                }
                let detail = serde_json::to_string(&plan).map_err(|e| e.to_string())?;
                prepared.data = Some(plan);
                prepared.observe(self.now, "OperationPlanned", &issued.id, detail);
            }
            Command::RowNop | Command::ColumnNop => {}
            Command::PowerDownEnter
            | Command::PowerDownExit
            | Command::SelfRefreshEnter
            | Command::SelfRefreshExit
            | Command::SelfRefreshHold
            | Command::Initialize { .. }
            | Command::TestPort { .. }
            | Command::ModeRegisterSet { .. }
            | Command::RefreshAll { .. }
            | Command::RefreshBank { .. }
            | Command::PrechargeAll { .. }
            | Command::ReadAuto { .. }
            | Command::WriteAuto { .. } => {
                return Err("unnormalized command".into());
            }
        }
        prepared.observe(
            self.now,
            "CommandAccepted",
            &issued.id,
            format!("{:?}; start_fs={}", issued.command, issued.start),
        );
        prepared.history.push(issued);
        Ok(prepared)
    }
    fn assess_intervals(
        &self,
        current: &Issued,
        history: &[Issued],
        families: &[crate::timing_bindings::Family],
    ) -> Result<crate::timing::Assessment> {
        let events = crate::timing_bindings::events(
            &current.id,
            current.start,
            &current.command,
            self.ck(),
            &self.affected_banks(&current.command)?,
        )?;
        if events.is_empty() {
            return Ok(crate::timing::Assessment::default());
        }
        let references = history
            .iter()
            .map(|i| {
                crate::timing_bindings::events(
                    &i.id,
                    i.start,
                    &i.command,
                    self.ck(),
                    &self.affected_banks(&i.command)?,
                )
            })
            .collect::<Result<Vec<_>>>()?
            .into_iter()
            .flatten()
            .collect::<Vec<_>>();
        let mut assessment = crate::timing::Assessment::default();
        for &family in families {
            let rules = crate::timing_bindings::rules(&self.config, family)?;
            for event in &events {
                let result = crate::timing::evaluate(&rules, &references, event)?;
                assessment.checks.extend(result.checks);
                assessment.violations.extend(result.violations);
            }
        }
        if matches!(current.command, Command::ModeRegisterSet { address: 0, value } if value & 0x40 == 0)
            && self.registers.read(0)?.is_some_and(|mr| mr & 0x40 != 0)
            && let Some(rule) = crate::timing_bindings::ca_disable_rule(&self.config)
        {
            use crate::timing::{EventKind, Scope, TimingEvent};
            let scope = Scope {
                channel: 0,
                pc: 0,
                sid: 0,
                bank: 0,
            };
            let references: Vec<_> = history
                .iter()
                .filter(|i| {
                    i.ca_parity_enabled
                        && !matches!(
                            i.command,
                            Command::ModeRegisterSet { .. }
                                | Command::RowNop
                                | Command::ColumnNop
                                | Command::Initialize { .. }
                                | Command::TestPort { .. }
                        )
                })
                .map(|i| TimingEvent {
                    id: i.id.clone(),
                    at: SimTime(i.start),
                    kind: EventKind::CaAccess,
                    scope,
                })
                .collect();
            let event = TimingEvent {
                id: current.id.clone(),
                at: SimTime(current.start),
                kind: EventKind::CaParityDisable,
                scope,
            };
            let result = crate::timing::evaluate(&[rule], &references, &event)?;
            assessment.checks.extend(result.checks);
            assessment.violations.extend(result.violations);
        }
        Ok(assessment)
    }
    fn check_interval_family(
        &self,
        current: &Issued,
        history: &[Issued],
        family: crate::timing_bindings::Family,
    ) -> ExecutionResult<()> {
        let assessment = self.assess_intervals(current, history, &[family])?;
        if assessment.violations.is_empty() {
            Ok(())
        } else {
            Err(Failure::timing(assessment.violations))
        }
    }
    fn check_timings_against(&self, current: &Issued, history: &[Issued]) -> ExecutionResult<()> {
        self.check_interval_family(current, history, crate::timing_bindings::Family::Core)
    }
    /// Read-only assessment of the migrated command interval/count families.
    /// This deliberately does not claim complete legality: state, command slots,
    /// data capability/interval facts, low-power gates and queued future inputs
    /// are outside this subset. No simulation or speculative event commit runs.
    pub fn evaluate_timing_constraints(
        &self,
        at: SimTime,
        input: &CommandInput,
    ) -> Result<crate::timing::IntervalQuery> {
        use crate::timing_bindings::Family;
        if at.0 < self.now {
            return Err("candidate precedes inspection frontier".into());
        }
        self.validate_command_feature(&input.command)?;
        self.validate_command_address(&input.command, &Catalog::embedded()?)?;
        let mut input = input.clone();
        input.command = match input.command {
            Command::ReadAuto { bank, column } => Command::Read { bank, column },
            Command::WriteAuto { bank, column } => Command::Write { bank, column },
            other => other,
        };
        let issued = self.issued_at(at.0, &input);
        let assessment = self.assess_intervals(
            &issued,
            &self.history,
            &[Family::Core, Family::Mrs, Family::Refresh],
        )?;
        let conditional_earliest_start = assessment
            .violations
            .iter()
            .map(|v| SimTime(v.earliest.0 - (v.candidate_at.0 - at.0)))
            .max();
        Ok(crate::timing::IntervalQuery {
            candidate_start: at,
            observed_at: SimTime(self.now),
            assessment,
            conditional_earliest_start,
        })
    }
    fn start_refresh_accounting(&mut self, epoch: u64) -> Result<()> {
        if let Some(config) = &self.config.raw().refresh_accounting {
            let keys = [self.pc_banks(0)?, self.pc_banks(1)?].concat();
            let ledger =
                crate::refresh::RefreshAccounting::new(epoch, config.interval.value, keys)?;
            if let Some(deadline) = ledger.next_deadline() {
                self.schedule(deadline, 4, Event::RefreshAudit)?;
            }
            self.refresh_accounting = Some(ledger);
            self.observe(
                "RefreshEpochStarted",
                "",
                format!("epoch_fs={epoch}"),
                None,
                None,
            );
        }
        Ok(())
    }
    fn prepare_power_down(&self, issued: &Issued, prepared: &mut PreparedCommand) -> Result<bool> {
        if !matches!(
            issued.command,
            Command::PowerDownEnter | Command::PowerDownExit
        ) {
            return Ok(false);
        }
        if self.self_refresh_entered.is_some() && matches!(issued.command, Command::PowerDownEnter)
        {
            prepared.observe(
                self.now,
                "PowerStateHeld",
                &issued.id,
                "PDE acts as hold during self refresh".into(),
            );
            return Ok(true);
        }
        match issued.command {
            Command::PowerDownEnter => {
                if self.power_down_entered.is_some() {
                    prepared.observe(self.now, "PowerStateHeld", &issued.id, "PDE hold".into());
                    return Ok(true);
                }
                prepared.power_down = Some((Some(issued.start), None));
            }
            Command::PowerDownExit => {
                if self.power_down_entered.is_some() {
                    prepared.power_down = Some((None, Some(issued.start)));
                }
            }
            _ => unreachable!(),
        }
        prepared.observe(
            self.now,
            "PowerStateChanged",
            &issued.id,
            format!("{:?}", issued.command),
        );
        prepared.history.push(issued.clone());
        Ok(true)
    }
    fn check_mrs_timings_against(
        &self,
        current: &Issued,
        history: &[Issued],
    ) -> ExecutionResult<()> {
        self.check_interval_family(current, history, crate::timing_bindings::Family::Mrs)
    }
    fn check_refresh_timings_against(
        &self,
        current: &Issued,
        history: &[Issued],
    ) -> ExecutionResult<()> {
        self.check_interval_family(current, history, crate::timing_bindings::Family::Refresh)
    }
    fn validate_command_feature(&self, command: &Command) -> Result<()> {
        let c = self.config.raw();
        let (message, enabled) = match command {
            Command::ReadAuto { .. } | Command::WriteAuto { .. } => (
                "auto precharge feature not enabled",
                c.auto_precharge.is_some(),
            ),
            Command::RefreshAll { .. } | Command::RefreshBank { .. } => {
                ("refresh feature not enabled", c.refresh.is_some())
            }
            Command::ModeRegisterSet { .. } => ("MRS feature not enabled", c.mrs.is_some()),
            Command::TestPort { .. } => (
                "MBIST/IEEE1500 feature not enabled",
                c.features.iter().any(|f| f == "mbist"),
            ),
            Command::SelfRefreshEnter | Command::SelfRefreshExit | Command::SelfRefreshHold => {
                ("self refresh not enabled", c.self_refresh.is_some())
            }
            Command::PowerDownEnter | Command::PowerDownExit => {
                ("power-down feature not enabled", c.power_down.is_some())
            }
            _ => return Ok(()),
        };
        if enabled { Ok(()) } else { Err(message.into()) }
    }
    fn validate_command_address(&self, command: &Command, catalog: &Catalog) -> Result<()> {
        if matches!(command, Command::PrechargeAll { pc } | Command::RefreshAll { pc } if *pc > 1) {
            return Err("PC out of range".into());
        }
        let bank = match command {
            Command::ReadAuto { bank, .. } | Command::WriteAuto { bank, .. } => Some(*bank),
            _ => bank_of(command),
        };
        if let Some(bank) = bank {
            let row = if let Command::Activate { row, .. } = command {
                *row
            } else {
                0
            };
            catalog.validate_address(
                &self.config.raw().density_code,
                Address {
                    channel: 0,
                    pc: bank.pc,
                    sid: bank.sid,
                    bank: bank.bank,
                    row,
                },
            )?;
        }
        if matches!(command, Command::Read { column, .. } | Command::Write { column, .. } | Command::ReadAuto { column, .. } | Command::WriteAuto { column, .. } if *column >= 32)
        {
            return Err("column out of range".into());
        }
        Ok(())
    }
    fn affected_banks(&self, command: &Command) -> Result<Vec<BankKey>> {
        if matches!(
            command,
            Command::ModeRegisterSet { .. }
                | Command::PowerDownEnter
                | Command::PowerDownExit
                | Command::SelfRefreshEnter
                | Command::SelfRefreshExit
                | Command::SelfRefreshHold
        ) {
            return Ok([self.pc_banks(0)?, self.pc_banks(1)?].concat());
        }
        if let Command::PrechargeAll { pc } | Command::RefreshAll { pc } = command {
            return self.pc_banks(*pc);
        }
        Ok(bank_of(command).into_iter().collect())
    }
    fn pc_banks(&self, pc: u8) -> Result<Vec<BankKey>> {
        let catalog = Catalog::embedded()?;
        let profile = catalog.profile(&self.config.raw().density_code)?;
        let mut out = Vec::new();
        for sid in 0..(1 << profile.sid_bits) {
            if !profile.invalid_sid_values.contains(&sid) {
                for bank in 0..16 {
                    out.push(BankKey { pc, sid, bank });
                }
            }
        }
        Ok(out)
    }
}
fn bank_of(command: &Command) -> Option<BankKey> {
    match command {
        Command::Activate { bank, .. }
        | Command::Read { bank, .. }
        | Command::Write { bank, .. }
        | Command::Precharge { bank }
        | Command::RefreshBank { bank } => Some(*bank),
        _ => None,
    }
}

#[cfg(test)]
mod response_tests {
    use super::*;
    use crate::contracts::Status;
    #[test]
    fn internal_deadline_errors_never_blame_the_controller_or_fail_a_valid_obligation() {
        const CK: u64 = 1_000_000;
        for policy in [
            ViolationPolicy::StrictStop,
            ViolationPolicy::RejectAndContinue,
        ] {
            for unknown_operation in [false, true] {
                let mut config: crate::config::Config =
                    serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json"))
                        .unwrap();
                config.violation_policy = policy;
                let mut s = Simulator::new(config.validate().unwrap());
                let bank = BankKey {
                    pc: 0,
                    sid: 0,
                    bank: 0,
                };
                for (at, id, command) in [
                    (70 * CK, "act", Command::Activate { bank, row: 7 }),
                    (100 * CK, "write", Command::Write { bank, column: 0 }),
                ] {
                    s.enqueue_batch(InputBatch {
                        at: SimTime(at),
                        commands: vec![CommandInput {
                            id: id.into(),
                            command,
                        }],
                        writes: vec![],
                    })
                    .unwrap();
                }
                s.enqueue_batch(InputBatch {
                    at: SimTime(104 * CK),
                    commands: vec![],
                    writes: vec![WriteInput {
                        transfer: "write".into(),
                        index: 0,
                        beat: Beat {
                            value: 0x1234,
                            known_mask: u32::MAX,
                        },
                    }],
                })
                .unwrap();
                s.run_until(SimTime(101 * CK)).unwrap();
                // Corrupt an internal event, not a controller input. Its audit
                // runs after the legitimate beat0 at the same timestamp.
                s.schedule(
                    104 * CK,
                    3,
                    Event::ObligationDue {
                        operation: if unknown_operation {
                            "nonexistent"
                        } else {
                            "write"
                        }
                        .into(),
                        index: 8,
                    },
                )
                .unwrap();
                assert!(s.run_until(SimTime(104 * CK)).is_err());
                let d = s.diagnostics().last().unwrap();
                assert_eq!(d.kind, DiagnosticKind::InternalError);
                assert_eq!(d.consequence, DeviceConsequence::InternalFailure);
                assert_eq!(d.host_action, HostAction::Stop);
                assert!(s.stopped());
                assert!(s.resume_after_report().is_err());
                let plan = s.contracts.get("write").unwrap();
                assert_eq!(plan.obligations[0].status, Status::Confirmed);
                assert!(
                    plan.obligations[1..]
                        .iter()
                        .all(|o| o.status == Status::Planned)
                );
                assert!(
                    !plan
                        .facts
                        .values()
                        .any(|f| matches!(f.status, Status::Failed { .. }))
                );
                assert_eq!(
                    s.read_memory(plan.address)[0],
                    Beat {
                        value: 0x1234,
                        known_mask: u32::MAX
                    }
                );
                assert!(
                    !s.drain_observations()
                        .iter()
                        .any(|o| o.kind == "ObligationFailed")
                );
            }
        }
    }
}
