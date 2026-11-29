//! Device consequences and host policy are independent. These records describe
//! implemented logical behavior; a data-uncertainty report is not CA parity/AERR.
use crate::{
    contracts::{FactRef, RuleRef},
    memory::BurstAddress,
    types::SimTime,
};
use serde::{Deserialize, Serialize};

pub const DIAGNOSTIC_SCHEMA: &str = "hbm3-diagnostic-0.37";

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReportPolicy {
    #[default]
    Continue,
    Pause,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HostAction {
    Continue,
    Pause,
    Stop,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DiagnosticKind {
    CandidateRejected,
    InputError,
    ExternalObligationFailed,
    InternalError,
    RefreshObligationFailed,
    DataUncertainty,
    DataParity,
    EcsSupply,
    /// A cross-channel coupling of the stack (docs/architecture.md).
    DeviceCoupling,
    /// A CA parity error, unknown result or invalid APAR (section 6.4.1).
    CaParity,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ObligationRef {
    pub operation: String,
    pub index: u8,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Cause {
    EcsScan(crate::ecs::ScanAssessment),
    Command {
        operation: String,
        start: SimTime,
    },
    InputBeat(ObligationRef),
    Obligation(ObligationRef),
    Fact(FactRef),
    /// A fact a same-time peer candidate would produce. It exists only in the
    /// peer's proposed plan; the peer's receipt is the resolvable reference.
    ProposedFact(FactRef),
    WriteFault(crate::data_trust::WriteFault),
    Sampling(crate::sampling::SampleReport),
    PhysicalWrite(crate::write_strobe::PhysicalWriteFault),
    Clock(crate::clock_monitor::ClockFault),
    PendingInput(crate::contracts::PendingInput),
    TimingReference(crate::timing::TimingEvent),
    RefreshAccounting(crate::refresh::AccountingViolation),
    RefreshManagement(crate::rfm::RaaViolation),
    RefreshManagementLevelChange(crate::rfm::RaaLevelChangeViolation),
    EcsInput(crate::ecs::Cycle),
    /// A fact recorded in one channel's ledger, cited by a stack diagnostic.
    ChannelFact {
        channel: u8,
        fact: FactRef,
    },
    /// The sampled CA cycle (both edges) a parity result was computed from.
    CaCycle {
        cycle: SimTime,
        confirmed_at: SimTime,
    },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DataRegion {
    pub address: BurstAddress,
    pub index: u8,
    pub mask: u32,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeviceConsequence {
    EcsSupplyInsufficient {
        assessment: crate::ecs::ScanAssessment,
    },
    CandidatesRejected {
        operations: Vec<String>,
    },
    ObligationFailed {
        obligation: ObligationRef,
        dependent_facts: Vec<FactRef>,
        invalidated_data: Option<DataRegion>,
    },
    /// The beat and its known mask were committed; neither the operation nor
    /// its future work is rejected or cancelled by this diagnostic.
    DataCommitted {
        obligation: ObligationRef,
        unknown: DataRegion,
    },
    PhysicalWriteFailed {
        fault: crate::write_strobe::PhysicalWriteFault,
        failed_obligations: Vec<ObligationRef>,
        dependent_facts: Vec<FactRef>,
        invalidated_data: Vec<DataRegion>,
    },
    /// The channel CK contract failed; execution stops. Accepted effects are
    /// retained; incomplete pin-level commands never reached the core.
    ClockFailed {
        fault: crate::clock_monitor::ClockFault,
    },
    MetadataCommitted {
        obligation: ObligationRef,
        unknown_mask: u8,
    },
    ParityReported {
        obligation: ObligationRef,
        expected: crate::pins::Logic,
        received: crate::pins::Logic,
    },
    InputEvidenceRejected,
    NoRecoveryContract,
    InternalFailure,
    /// Channels' known ARFM levels disagreed when a level-dependent command
    /// executed (section 6.3.2.8). The command executed with its own level.
    ArfmLevelMismatch {
        channel: u8,
        operation: String,
        levels: Vec<(u8, u8)>,
    },
    /// The cycle's commands executed regardless (section 6.4.1). `output` is
    /// the planned AERR interval; none when only APAR validity failed while
    /// the checker was disabled.
    CaParityReported {
        cycle: SimTime,
        value: crate::pins::Logic,
        checked: bool,
        invalid_apar: bool,
        output: Option<(SimTime, SimTime)>,
    },
    /// WRST_n LOW reset the wrapper before a repair's minimum time or a
    /// running self repair ended. The reset executed; the repair's outcome is
    /// unknown and its completion never happens.
    RepairInterrupted(RepairInterruption),
    /// A tRAS(max) or tPD(max) bound (Table 93) was not ended in time. The
    /// row or power-down state itself is unchanged.
    DurationLimitExceeded(crate::duration_bounds::DurationBound),
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum InterruptedRepair {
    SoftRow,
    HardRow,
    SoftLane,
    HardLane,
    SelfRepair,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RepairInterruption {
    pub repair: InterruptedRepair,
    /// The UpdateWR that started the repair.
    pub origin: FactRef,
    /// The completion that no longer happens.
    pub cancelled_until: SimTime,
    /// The uncertainty survives an external RESET_n and a power cycle
    /// (fuses); otherwise a chip reset reverts it.
    pub persistent: bool,
    pub detail: String,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Diagnostic {
    pub schema: String,
    pub id: u64,
    pub at: SimTime,
    pub kind: DiagnosticKind,
    pub causes: Vec<Cause>,
    pub rules: Vec<RuleRef>,
    /// True only when every cause resolves to a recorded fact (or the typed
    /// evidence it names) and every rule carries its source. Otherwise
    /// `evidence_limit` names why the explanation is partial.
    pub evidence_complete: bool,
    #[serde(default)]
    pub evidence_limit: Option<EvidenceLimit>,
    pub consequence: DeviceConsequence,
    pub host_action: HostAction,
    pub message: String,
    pub timing: Vec<crate::timing::Violation>,
    pub decision: Option<Box<crate::decision::CommandDecision>>,
}

/// Why a diagnostic cannot carry a complete fact-causal explanation. A limit
/// is never a pass: the failure stands, only its explanation is partial.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EvidenceLimit {
    /// A rule still reported as text: it names its source in the message but
    /// carries no structured parameters or producing facts.
    UnstructuredRule,
    /// Rejected host evidence (beat, metadata, ECC/ECS outcome). Rejected
    /// input never becomes a ledger fact; the input item itself is the cause.
    InputEvidence,
    /// A broken model invariant. It has no protocol cause by definition.
    Internal,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FailureKind {
    Candidate,
    Input,
    MissingInput,
    InvalidWriteInput,
    UnboundInput,
    TerminalWriteInput,
    Internal,
    Refresh,
}
#[derive(Debug)]
pub(crate) struct Failure {
    pub kind: FailureKind,
    pub message: String,
    pub write_fault: Option<Box<crate::data_trust::WriteFault>>,
    pub refresh_violations: Vec<crate::refresh::AccountingViolation>,
    pub confirmed_data: Option<Box<(crate::memory::Beat, crate::data_trust::DataEvidence)>>,
    pub timing: Vec<crate::timing::Violation>,
    pub decision: Option<Box<crate::decision::CommandDecision>>,
    pub conflict: Option<Box<ConflictEvidence>>,
}
/// Structured evidence of a rejection that has no command decision, such as a
/// same-time peer conflict: its rules, resolvable facts, and facts proposed by
/// peers that were never committed.
#[derive(Debug)]
pub(crate) struct ConflictEvidence {
    pub rules: Vec<RuleRef>,
    pub facts: Vec<FactRef>,
    pub proposed: Vec<FactRef>,
}
impl Failure {
    /// A candidate rejected by a structured rule outside a command decision.
    pub fn conflict(
        message: impl Into<String>,
        rules: Vec<RuleRef>,
        facts: Vec<FactRef>,
        proposed: Vec<FactRef>,
    ) -> Self {
        Self {
            conflict: Some(Box::new(ConflictEvidence {
                rules,
                facts,
                proposed,
            })),
            ..Self::candidate(message)
        }
    }
    pub fn decision(decision: crate::decision::CommandDecision) -> Self {
        Self {
            write_fault: None,
            refresh_violations: vec![],
            confirmed_data: None,
            kind: FailureKind::Candidate,
            message: decision.message(),
            timing: decision.timing.violations.clone(),
            decision: Some(Box::new(decision)),
            conflict: None,
        }
    }

    pub fn candidate(message: impl Into<String>) -> Self {
        Self {
            write_fault: None,
            refresh_violations: vec![],
            confirmed_data: None,
            kind: FailureKind::Candidate,
            message: message.into(),
            timing: vec![],
            decision: None,
            conflict: None,
        }
    }
    pub fn input(message: impl Into<String>) -> Self {
        Self {
            write_fault: None,
            refresh_violations: vec![],
            confirmed_data: None,
            kind: FailureKind::Input,
            message: message.into(),
            timing: vec![],
            decision: None,
            conflict: None,
        }
    }
    pub fn missing_input(message: impl Into<String>) -> Self {
        Self {
            write_fault: None,
            refresh_violations: vec![],
            confirmed_data: None,
            kind: FailureKind::MissingInput,
            message: message.into(),
            timing: vec![],
            decision: None,
            conflict: None,
        }
    }
    pub fn invalid_write(message: impl Into<String>, fault: crate::data_trust::WriteFault) -> Self {
        Self {
            kind: FailureKind::InvalidWriteInput,
            write_fault: Some(Box::new(fault)),
            ..Self::input(message)
        }
    }
    pub fn unbound_input(message: impl Into<String>) -> Self {
        Self {
            kind: FailureKind::UnboundInput,
            ..Self::input(message)
        }
    }
    pub fn terminal_write(
        message: impl Into<String>,
        fault: Option<crate::data_trust::WriteFault>,
    ) -> Self {
        Self {
            kind: FailureKind::TerminalWriteInput,
            write_fault: fault.map(Box::new),
            ..Self::input(message)
        }
    }
    pub fn internal(message: impl Into<String>) -> Self {
        Self {
            write_fault: None,
            refresh_violations: vec![],
            confirmed_data: None,
            kind: FailureKind::Internal,
            message: message.into(),
            timing: vec![],
            decision: None,
            conflict: None,
        }
    }
    pub fn refresh(violations: Vec<crate::refresh::AccountingViolation>) -> Self {
        let message = format!(
            "refresh obligation overdue; {}",
            violations
                .iter()
                .map(|v| format!("{:?}: {}", v.bank, v.message()))
                .collect::<Vec<_>>()
                .join("; ")
        );
        Self {
            kind: FailureKind::Refresh,
            refresh_violations: violations,
            ..Self::input(message)
        }
    }
    pub fn timing(violations: Vec<crate::timing::Violation>) -> Self {
        Self {
            write_fault: None,
            refresh_violations: vec![],
            confirmed_data: None,
            kind: FailureKind::Candidate,
            message: violations
                .iter()
                .map(|v| {
                    format!(
                        "{}: {} reference={} earliest_fs={} candidate_fs={}; {}",
                        v.rule,
                        v.event_id,
                        v.reference_ids.join(","),
                        v.earliest.0,
                        v.candidate_at.0,
                        v.source
                    )
                })
                .collect::<Vec<_>>()
                .join("; "),
            timing: violations,
            decision: None,
            conflict: None,
        }
    }
}
impl From<String> for Failure {
    fn from(message: String) -> Self {
        Self::candidate(message)
    }
}
impl From<&str> for Failure {
    fn from(message: &str) -> Self {
        Self::candidate(message)
    }
}
pub(crate) type ExecutionResult<T> = std::result::Result<T, Failure>;
