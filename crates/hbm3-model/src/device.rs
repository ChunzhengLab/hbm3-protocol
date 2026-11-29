//! Command-mode execution with ideal logical data beats. Physical strobe timing is not modeled here.
use crate::sim::Region;
use crate::{
    Result,
    act::Catalog,
    config::{Timing, TransferFailurePolicy, ValidatedConfig, ViolationPolicy},
    contracts::{Evaluation, FactKey, Ledger, ModeSnapshot, OperationPlan},
    data_trust::DataEvidence,
    memory::{Beat, BurstAddress, SparseMemory},
    response::{
        Cause, DIAGNOSTIC_SCHEMA, DataRegion, DeviceConsequence, Diagnostic, DiagnosticKind,
        EvidenceLimit, ExecutionResult, Failure, FailureKind, HostAction, ObligationRef,
        ReportPolicy,
    },
    types::{Address, SimTime},
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
#[path = "command_evaluation.rs"]
mod command_evaluation;
#[path = "decision_sources.rs"]
mod decision_sources;
#[path = "ecs_execution.rs"]
mod ecs_execution;
#[path = "initialization_evaluation.rs"]
mod initialization_evaluation;
#[path = "lane_repair_port.rs"]
mod lane_repair_port;
#[path = "loopback_port.rs"]
mod loopback_port;
#[path = "misc_port.rs"]
mod misc_port;
#[path = "mode_register_port.rs"]
mod mode_register_port;
#[path = "row_repair_port.rs"]
mod row_repair_port;
#[path = "test_port_evaluation.rs"]
mod test_port_evaluation;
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
/// Same-time event order (docs/architecture.md), as kernel regions: an asynchronous
/// RESET_n or supply assertion precedes every device effect of its timestamp;
/// completions, mission inputs (Sample), decode (Evaluate), obligation audits
/// and outputs (Commit) and refresh/DERR audits (Audit) follow;
/// wrapper-sourced operations come last. A
/// same-time WRST_n assertion is resolved inside the WSP receiver, which
/// samples no WRCK edge at a timestamp where WRST_n is LOW.
pub(crate) const PHASE_ASYNC_RESET: Region = Region::AsyncReset;
pub(crate) const PHASE_WRAPPER: Region = Region::Wrapper;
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
    RefreshManagementAll {
        pc: u8,
    },
    RefreshManagementBank {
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
    /// One CK cycle on the AWORD while the AWORD MISR modes are enabled
    /// (section 6.8.2 d: no command decode). Rise and fall samples of the
    /// 19 logical lanes in Table 117 order (R1, R2, R3, R0, R4..R9, ARFU,
    /// C7..C0).
    AwordLoopbackCycle {
        rise: Vec<crate::pins::Logic>,
        fall: Vec<crate::pins::Logic>,
    },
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
    /// DWORD loopback only (section 6.8.2 f): the raw DBI and SEV lanes of
    /// this pseudo channel, which carry pure data in the MISR modes. `beat`
    /// then holds the undecoded DQ lanes and the ECC lanes as metadata.
    #[serde(default)]
    pub raw: Option<crate::loopback::RawLanes>,
}
/// One timestamp of host input. `Default` is an empty batch at time 0, for
/// `InputBatch { at, commands, ..Default::default() }`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InputBatch {
    pub at: SimTime,
    pub commands: Vec<CommandInput>,
    pub writes: Vec<WriteInput>,
    #[serde(default)]
    pub parities: Vec<crate::data_parity::WriteParityInput>,
    #[serde(default)]
    pub ecc_reads: Vec<crate::ecc::ReadOutcome>,
    #[serde(default)]
    pub ecs_cycles: Vec<crate::ecs::Cycle>,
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
    /// Valid CK runs still within retention (docs/architecture.md clock epochs).
    pub clock_runs: Vec<crate::clock_edges::Segment>,
    pub last_violation: Option<Observation>,
    pub operations: Vec<OperationPlan>,
    pub control_facts: Vec<crate::contracts::ControlFact>,
    pub physical_edges: Vec<crate::contracts::PhysicalEdgeObligation>,
    pub physical_samples: Vec<crate::contracts::PhysicalWriteSampleView>,
    pub refresh_obligations: Vec<crate::refresh::RefreshObligation>,
    /// REFpb bank counts and relative refresh counters per (PC, SID).
    pub refresh_rounds: Vec<crate::refresh::RoundView>,
    pub background_facts: Vec<crate::contracts::BackgroundFact>,
    pub ecs_effects: Vec<crate::contracts::EcsEffectFact>,
    pub raa: Option<crate::rfm::RaaView>,
    pub test_port: crate::ieee1500::PortState,
    pub derr: [crate::pins::Logic; 2],
    pub ecs: crate::ecs::EcsView,
    pub ecc_test_pairs: [Option<crate::ecc_test::TestPair>; 2],
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Issued {
    received_command: Option<Command>,
    mode_parameters: Vec<crate::contracts::ParameterBinding>,
    ca_parity_enabled: bool,
    parity_latency: u64,
    mr0: u8,
    /// MR7 at issue: OP0 selects DWORD loopback (section 6.8, Table 18).
    #[serde(default)]
    mr7: u8,
    mr9: Option<u8>,
    mr8: Option<u8>,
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
    PinBatch(InputBatch),
    SampledInitialization {
        at: SimTime,
        input: CommandInput,
    },
    SampledPort {
        at: SimTime,
        input: CommandInput,
    },
    EccReads(Vec<crate::ecc::ReadOutcome>),
    EcsCycles(Vec<crate::ecs::Cycle>),
    EcsPeriod,
    EcsScanDue {
        scan: String,
    },
    BackgroundDone {
        operation: String,
    },
    SampledWrites {
        at: SimTime,
        beats: Vec<crate::write_strobe::ReceivedWriteBeat>,
    },
    SampledParities {
        at: SimTime,
        inputs: Vec<crate::write_strobe::ReceivedWriteParity>,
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
    ChannelIdOutput,
    /// A new CK epoch (phase reference and period) from this time on.
    ClockEpoch {
        origin: u64,
        period_fs: u64,
    },
    /// CK carries no edge from `end` on until a new epoch starts.
    ClockStop {
        end: u64,
        /// Reported by the pin monitor, which already judged the level and
        /// the stop permission edge by edge.
        #[serde(default)]
        observed: bool,
    },
    DerrBoundary,
    RefreshAudit,
    /// A tRAS(max)/tPD(max) bound reaches its first failing instant.
    DurationBoundDue {
        id: u64,
    },
    RefreshDone {
        bank: BankKey,
        until: u64,
    },
    /// Table 30: PDE/SRE eligibility is judged at the first of their two
    /// edges, after every same-time effect, exactly as the pin path does.
    PowerEntryCheck(Issued),
    /// External Table 44 band evidence (section 6.6.1).
    RefreshBand {
        band: crate::thermal::RefreshBand,
        source: String,
    },
}
impl Event {
    /// Whether the event carries host input (or is a command decode), so a
    /// failure in it can be a rejection. Every other event is the device's
    /// own scheduled work: its failure cannot be "rejected and continued",
    /// because the rollback restores a state in which the event is gone.
    fn is_host_input(&self) -> bool {
        matches!(
            self,
            Self::Batch(_)
                | Self::PinBatch(_)
                | Self::SampledInitialization { .. }
                | Self::SampledPort { .. }
                | Self::EccReads(_)
                | Self::EcsCycles(_)
                | Self::SampledWrites { .. }
                | Self::SampledParities { .. }
                | Self::Decode(_)
                | Self::PowerEntryCheck(_)
                | Self::ClockEpoch { .. }
                | Self::ClockStop { .. }
                | Self::RefreshBand { .. }
        )
    }
    fn causes(&self) -> Vec<Cause> {
        match self {
            Self::Batch(batch) | Self::PinBatch(batch) => batch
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
                .chain(batch.parities.iter().map(|p| {
                    Cause::InputBeat(ObligationRef {
                        operation: p.transfer.clone(),
                        index: p.index.saturating_add(8),
                    })
                }))
                .chain(batch.ecs_cycles.iter().cloned().map(Cause::EcsInput))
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
            Self::SampledPort { at, input } | Self::SampledInitialization { at, input } => {
                vec![Cause::Command {
                    operation: input.id.clone(),
                    start: *at,
                }]
            }
            Self::EcsCycles(cycles) => cycles.iter().cloned().map(Cause::EcsInput).collect(),
            Self::Decode(issued) | Self::PowerEntryCheck(issued) => vec![Cause::Command {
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
    source: Option<crate::contracts::FactRef>,
    source_subjects: Vec<crate::contracts::StateSubject>,
    control_facts: Vec<crate::contracts::ControlFact>,
    raa: Option<crate::rfm::RaaState>,
    ecc_test: Option<crate::ecc_test::TestState>,
    ecc_test_entry: Option<String>,
    ecs_reset: bool,
    retain_ecc_outcomes: bool,
    background: Option<crate::contracts::BackgroundFact>,
    background_exit: Option<(String, String, SimTime)>,
    banks: Vec<(BankKey, BankState)>,
    events: Vec<(u64, Region, Event)>,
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
        self.events.push((
            until,
            Region::Completion,
            Event::PrechargeDone { bank, until },
        ));
    }
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Simulator {
    raa: crate::rfm::RaaState,
    read_dbi: [crate::dbi::DbiEncoder; 2],
    ecc_reads: BTreeMap<String, crate::ecc::ReadOutcome>,
    ecc_test: crate::ecc_test::TestState,
    ecs: crate::ecs::EcsState,
    derr: [crate::pins::Logic; 2],
    derr_windows: BTreeMap<(String, u8), (u64, u64)>,
    config: ValidatedConfig,
    registers: crate::registers::ModeRegisters,
    lifecycle: crate::lifecycle::Lifecycle,
    test_port: crate::ieee1500::PortState,
    banks: BTreeMap<BankKey, BankState>,
    idle_since: BTreeMap<BankKey, u64>,
    memory: SparseMemory,
    queue: crate::sim::Kernel<Event>,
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
    /// The Table 44 band currently reported by external evidence and the
    /// committed band changes (time, multiplier) the accounting replays.
    refresh_band: Option<crate::thermal::RefreshBand>,
    refresh_rates: Vec<(u64, u64)>,
    /// Lane remapping (section 6.7): the hard image survives power-off.
    lane_repair: crate::lane_repair::LaneRepairState,
    /// Memory array repair (sections 13.5.5/13.5.6/6.12).
    row_repair: crate::row_repair::RowRepairState,
    /// Loopback test modes (section 6.8).
    loopback: crate::loopback::LoopbackState,
    /// The physical bump levels in WBR order the pin layer last observed
    /// (EXTEST_RX capture evidence, section 13.5.2).
    #[serde(default)]
    boundary_views: BTreeMap<SimTime, Vec<crate::pins::Logic>>,
    /// The end of the last EXTEST_RX capture's tHEXT window: a bump change
    /// before it uncertifies that bump's captured bit.
    #[serde(default)]
    boundary_capture_hold: Option<SimTime>,
    /// WDQS oscillator (section 6.10.1); every channel's copy sees the same
    /// global WOSC instructions.
    #[serde(default)]
    wosc: crate::wosc::WoscState,
    duration_bounds: crate::duration_bounds::DurationBounds,
    /// Auto precharges whose MR4 RAS count a CK stop cut short (Table 93
    /// note 19): bank -> (operation, certain-done time
    /// once CK has restarted).
    #[serde(default)]
    ap_across_stop: BTreeMap<BankKey, (String, Option<u64>)>,
    /// An instruction other than BYPASS/DEVICE_ID was loaded since the last
    /// reset (all-channel CHANNEL_DISABLE, section 13.5.16).
    #[serde(default)]
    non_bypass_loaded: bool,
    /// MR8 OP0 DA lockout (section 13.1.1): survives every reset until power
    /// is removed.
    #[serde(default)]
    da_locked: bool,
    /// Table 133 note 4 raised by another channel's hard or self repair:
    /// set by the device container before each step.
    device_repair_lock: Option<crate::ieee1500::DestructiveAccess>,
    /// Protocol time of the latest normal-operation work: a command other
    /// than a NOP (which only keeps the bus idle, sections 6.3.2.1/6.3.3.1)
    /// or entry to Ready. Device containers check it against note 4.
    last_mission_at: Option<SimTime>,
    mrs_windows: BTreeSet<u64>,
    wrapper_mode_update: Option<crate::registers::ProgrammingEvent>,
    self_refresh_entered: Option<u64>,
    self_refresh_exited: Option<u64>,
    power_down_entered: Option<u64>,
    power_down_exited: Option<u64>,
    /// tCK of the clock epoch in which the current PDE/SRE was registered;
    /// entry-bound quantities (tCPDED, tCKPDE/tCKSRE, tPD/tCKSR) keep it.
    #[serde(default)]
    low_power_ck: Option<u64>,
    /// A CK period change happened in the current or last self refresh
    /// (MRS after its SRX then needs tXSMRSF).
    #[serde(default)]
    self_refresh_frequency_changed: bool,
    /// Clock epochs started since the profile's initial one.
    #[serde(default)]
    clock_epoch: u64,
    /// Origin of a clock epoch started during the current low-power stay:
    /// PDX/SRX needs tCKPDX/tCKSRX cycles of it (Table 93).
    #[serde(default)]
    low_power_restart: Option<u64>,
    /// tCK of the epoch in which the last PDX / SRX was registered; its
    /// tXP / tXS / tXSMRS recovery keeps that tCK.
    #[serde(default)]
    power_down_exit_ck: Option<u64>,
    #[serde(default)]
    self_refresh_exit_ck: Option<u64>,
    /// Valid CK runs: cycle-counted intervals count their actual edges.
    clock_edges: crate::clock_edges::ClockEdges,
}
impl Simulator {
    fn rfm_level(&self) -> u8 {
        self.registers
            .read(8)
            .expect("valid MR8 address")
            .unwrap_or(0)
            >> 4
            & 3
    }
    fn rfm_required(&self) -> bool {
        self.config.raw().rfm.is_some()
            && (self.rfm_level() != 0
                || self
                    .config
                    .raw()
                    .device_identity
                    .as_ref()
                    .is_some_and(|d| d.rfm == Some(true)))
    }
    fn ignores_rfm(&self, command: &Command) -> bool {
        matches!(
            command,
            Command::RefreshManagementAll { .. } | Command::RefreshManagementBank { .. }
        ) && !self.rfm_required()
    }
    /// The current ARFM level's parameters when RFM is required. A level
    /// without declared parameters is an internal error, never a skipped
    /// RAA check (validation declares level 0, and A/B/C with ARFM).
    fn rfm_parameters(&self) -> Result<Option<&crate::device_id::RfmParameters>> {
        if !self.rfm_required() {
            return Ok(None);
        }
        let level = self.rfm_level();
        self.config
            .raw()
            .device_identity
            .as_ref()
            .and_then(|identity| identity.rfm_levels.get(usize::from(level))?.as_ref())
            .map(Some)
            .ok_or_else(|| format!("internal: RFM level {level} has no DEVICE_ID parameters"))
    }
    fn rfm_rule(&self) -> crate::contracts::RuleRef {
        let evidence = &self
            .config
            .raw()
            .device_identity
            .as_ref()
            .expect("validated RFM identity")
            .evidence;
        crate::contracts::RuleRef::new(
            &format!("RFM/RAA level {}", self.rfm_level()),
            &format!(
                "JESD238B.01 sections 6.3.2.7-6.3.2.8; Tables 36/37; Table 120 RAAIMT/RAAMMT/RAADEC; {:?}: {} / {}",
                evidence.kind, evidence.document, evidence.locator,
            ),
        )
    }
    pub(crate) fn config(&self) -> &ValidatedConfig {
        &self.config
    }
    pub fn new(config: ValidatedConfig) -> Self {
        let refresh_band = config
            .raw()
            .refresh_accounting
            .as_ref()
            .and_then(|a| a.temperature.as_ref())
            .map(|t| t.initial);
        let catalog = Catalog::embedded().expect("validated embedded catalog");
        let geometry = catalog
            .profile(&config.raw().density_code)
            .expect("validated density");
        let supported_sids = (0..(1 << geometry.sid_bits))
            .filter(|sid| !geometry.invalid_sid_values.contains(sid))
            .fold(0, |mask, sid| mask | (1 << sid));
        let mut test_port = crate::ieee1500::PortState::configured(
            supported_sids,
            u8::from_str_radix(&config.raw().density_code, 2).expect("validated density code"),
            config.raw().device_identity.as_ref(),
        );
        test_port.configure_channel_id(config.raw().channel_id.clone());
        if config.raw().ecs.is_some() {
            test_port.set_ecs_log(crate::ecs::EcsState::new().bits(supported_sids));
        }
        let clock_edges = crate::clock_edges::ClockEdges::new(
            config.raw().ck_origin_fs,
            config.raw().ck_period_fs,
        )
        .expect("validated CK period");
        let mut simulator = Self {
            raa: Default::default(),
            read_dbi: Default::default(),
            ecc_reads: BTreeMap::new(),
            ecc_test: Default::default(),
            ecs: crate::ecs::EcsState::new(),
            derr: [crate::pins::Logic::Zero; 2],
            derr_windows: BTreeMap::new(),
            registers: if config.raw().startup == crate::config::Startup::Reset {
                crate::registers::ModeRegisters::reset()
            } else {
                crate::registers::ModeRegisters::preinitialized(&config)
            },
            lifecycle: crate::lifecycle::Lifecycle::new(
                config.raw().startup == crate::config::Startup::Preinitialized,
            ),
            config,
            test_port,
            banks: BTreeMap::new(),
            idle_since: BTreeMap::new(),
            memory: SparseMemory::default(),
            queue: crate::sim::Kernel::default(),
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
            refresh_band,
            refresh_rates: vec![],
            lane_repair: Default::default(),
            row_repair: Default::default(),
            loopback: Default::default(),
            boundary_views: BTreeMap::new(),
            boundary_capture_hold: None,
            wosc: Default::default(),
            duration_bounds: Default::default(),
            ap_across_stop: BTreeMap::new(),
            non_bypass_loaded: false,
            da_locked: false,
            device_repair_lock: None,
            last_mission_at: None,
            mrs_windows: BTreeSet::new(),
            wrapper_mode_update: None,
            self_refresh_entered: None,
            self_refresh_exited: None,
            power_down_entered: None,
            power_down_exited: None,
            low_power_ck: None,
            self_refresh_frequency_changed: false,
            clock_epoch: 0,
            low_power_restart: None,
            power_down_exit_ck: None,
            self_refresh_exit_ck: None,
            clock_edges,
        };
        // Resources each bank reports before any hard repair (Table 130);
        // a vendor value, so only a declared profile makes it known.
        if let Some(count) = simulator
            .config
            .raw()
            .row_repair
            .as_ref()
            .and_then(|r| r.resources_per_bank.as_ref())
            .map(|r| r.count)
        {
            for pc in 0..2 {
                for bank in simulator.pc_banks(pc).expect("validated density") {
                    simulator
                        .row_repair
                        .capacity
                        .insert(crate::row_repair::bank_index(bank), count);
                }
            }
        }
        simulator
            .contracts
            .commit_control(crate::contracts::ControlFact {
                reference: crate::contracts::FactRef {
                    operation: "$configuration".into(),
                    fact: FactKey::Configuration,
                },
                at: SimTime(0),
                scope: crate::contracts::Scope::Channel,
                event: crate::contracts::ControlEvent::Configuration {
                    startup: simulator.config.raw().startup,
                },
                input: crate::contracts::ControlInputSource::Configuration,
                constraints: vec![],
                evidence: crate::contracts::RuleRef::new(
                    "initial configuration",
                    "project configuration contract; explicit startup assumption",
                ),
                dependencies: vec![],
            })
            .expect("unique initial configuration fact");
        if simulator.config.raw().startup == crate::config::Startup::Preinitialized {
            simulator
                .start_refresh_accounting(0)
                .expect("validated accounting");
            simulator.synchronize_ecs_scan().expect("validated ECS");
        }
        simulator
    }
    /// One channel of a stack: its IEEE1500 wrapper acts only on instructions
    /// that select this channel (Table 108, section 13.2.3).
    pub fn with_channel(config: ValidatedConfig, channel: u8) -> Self {
        let mut simulator = Self::new(config);
        simulator.test_port.set_channel(channel);
        simulator
    }
    pub(crate) fn set_channel(&mut self, channel: u8) {
        self.test_port.set_channel(channel);
    }
    pub(crate) fn set_channel_available(&mut self, mask: u16) {
        self.test_port.set_channel_available(mask);
    }
    pub fn test_port(&self) -> &crate::ieee1500::PortState {
        &self.test_port
    }
    /// The fact that last set mode register `address` (MRS, reset or the
    /// configuration root), for causes cited outside this channel.
    pub fn mode_source(&self, address: u8) -> crate::contracts::FactRef {
        self.contracts
            .state_source(crate::contracts::StateSubject::Mode(address))
    }
    /// A receipt whose hold window a reset ended must name a functional reset
    /// actually queued at that time, strictly after the sample.
    fn verify_reset_truncation(
        &self,
        sampled_at: SimTime,
        resets: impl Iterator<Item = Option<SimTime>>,
    ) -> ExecutionResult<()> {
        for reset in resets.flatten() {
            let queued = self.queue.iter().any(|(key, event)| {
                key.at == reset
                    && matches!(
                        event,
                        Event::SampledInitialization {
                            input: CommandInput {
                                command: Command::Initialize {
                                    action: crate::lifecycle::InitAction::FunctionalReset { .. }
                                },
                                ..
                            },
                            ..
                        }
                    )
            });
            if sampled_at >= reset || !queued {
                return Err(Failure::internal(format!(
                    "internal: sample at {} fs claims a reset at {} fs that is not queued after it",
                    sampled_at.0, reset.0
                )));
            }
        }
        Ok(())
    }
    /// When a recorded fact took effect; None once it has been retired.
    pub(crate) fn fact_time(&self, reference: &crate::contracts::FactRef) -> Option<SimTime> {
        self.contracts
            .control_fact(reference)
            .map(|fact| fact.at)
            .or_else(|| {
                self.contracts
                    .get(&reference.operation)
                    .ok()
                    .map(|plan| plan.fact(reference.fact).at)
            })
    }
    /// Whether `reference` is recorded in this channel's ledger.
    pub fn has_fact(&self, reference: &crate::contracts::FactRef) -> bool {
        self.contracts.contains_fact(reference)
    }
    pub fn initialization_state(&self) -> crate::lifecycle::InitState {
        self.lifecycle.state()
    }
    pub(crate) fn validate_initialization_exit_drive(&self, at: SimTime) -> Result<()> {
        self.lifecycle
            .validate_exit_drive(at.0, self.config.raw().ck_period_fs)
    }
    pub fn mode_register(&self, address: u8) -> Result<Option<u8>> {
        self.registers.read(address)
    }
    pub fn bank(&self, key: BankKey) -> BankState {
        self.banks.get(&key).cloned().unwrap_or(BankState::Idle)
    }
    fn transfer_memory(&self, operation: &str) -> Result<&SparseMemory> {
        if crate::ecc_test::enabled(self.contracts.get(operation)?.mode.mr9) {
            self.ecc_test.memory(operation)
        } else {
            Ok(&self.memory)
        }
    }
    fn transfer_memory_mut(&mut self, operation: &str) -> Result<&mut SparseMemory> {
        if crate::ecc_test::enabled(self.contracts.get(operation)?.mode.mr9) {
            self.ecc_test.memory_mut(operation)
        } else {
            Ok(&mut self.memory)
        }
    }
    fn ecc_evidence(
        &self,
        operation: &str,
        outcome: &crate::ecc::ReadOutcome,
    ) -> Result<crate::ecc::EccEvidence> {
        let mut evidence = outcome.evidence();
        if crate::ecc_test::enabled(self.contracts.get(operation)?.mode.mr9)
            && matches!(
                outcome.severity,
                crate::ecc::Severity::Ne | crate::ecc::Severity::Ces | crate::ecc::Severity::Cem
            )
        {
            evidence.returned_data = crate::ecc::DataOrigin::TestBaseline;
        }
        Ok(evidence)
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
        crate::snapshot::encode(b"HBM3-SNAPSHOT-39\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let model: Self = crate::snapshot::decode(b"HBM3-SNAPSHOT-39\0", bytes, compatibility)?;
        model.validate_snapshot_frontier()?;
        Ok(model)
    }
    pub(crate) fn validate_snapshot_frontier(&self) -> Result<()> {
        if self.closed.is_some_and(|closed| closed > self.now)
            || !self.queue.frontier_valid(SimTime(self.now))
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
    pub fn paused_after_report(&self) -> Option<u64> {
        self.paused_after_report
    }
    pub fn resume_after_report(&mut self) -> Result<()> {
        if self.stopped || self.paused_after_report.is_none() {
            return Err("simulation is not paused after a non-rejecting report".into());
        }
        self.paused_after_report = None;
        Ok(())
    }
    /// Whether wrapper events before `at` wait in the queue (their effect on
    /// the active instruction is not yet known).
    pub(crate) fn port_events_queued_before(&self, at: SimTime) -> bool {
        self.queue
            .iter()
            .take_while(|(k, _)| k.at < at)
            .any(|(_, e)| matches!(e, Event::SampledPort { .. }))
    }
    pub fn next_event_at(&self) -> Option<SimTime> {
        self.queue.next_at()
    }
    /// When a pending lane repair completes by time alone (13.5.15); a
    /// container with no other work must still advance the channel there.
    pub(crate) fn next_lane_repair_at(&self) -> Option<SimTime> {
        self.lane_repair
            .pending
            .as_ref()
            .map(|p| p.until)
            .filter(|t| t.0 > self.now)
            .into_iter()
            .chain(self.row_repair.next_completion(self.now))
            .min()
    }
    fn invalidate_row_group(
        &mut self,
        group: crate::row_repair::RowGroup,
        cause: &str,
        operation: &str,
    ) {
        self.memory.invalidate_rows(
            crate::memory::RowMask {
                pc: group.bank.pc,
                sid: group.bank.sid,
                bank: group.bank.bank,
                row: group.row,
                ignored: group.ignored,
            },
            cause,
            operation,
            SimTime(self.now),
        );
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
            mode_registers: (0..=15)
                .map(|address| self.registers.read(address).expect("implemented register"))
                .collect(),
            self_refresh: self.self_refresh_entered.is_some(),
            power_down: self.power_down_entered.is_some(),
            clock_runs: self.clock_edges.segments().to_vec(),
            last_violation: self.last_violation.clone(),
            operations: self.contracts.plans().cloned().collect(),
            control_facts: self.contracts.control_facts().cloned().collect(),
            physical_edges: self.contracts.physical_edges().cloned().collect(),
            physical_samples: self.contracts.physical_sample_views(),
            refresh_rounds: self.refresh_rounds.views(),
            refresh_obligations: self
                .project_refresh_accounting(self.now)
                .expect("valid committed refresh projection")
                .as_ref()
                .map_or_else(Vec::new, |ledger| {
                    ledger.obligations(self.now, &self.refresh_obligation_rule())
                }),
            test_port: self.test_port.clone(),
            derr: self.derr,
            ecc_test_pairs: self.ecc_test.pairs.clone(),
            background_facts: self.contracts.background_facts().cloned().collect(),
            ecs_effects: self.contracts.ecs_effects().cloned().collect(),
            ecs: self.ecs.view(&self.contracts, SimTime(self.now)),
            raa: self.config.raw().rfm.as_ref().map(|_| {
                self.raa.view(
                    self.rfm_level(),
                    self.rfm_required(),
                    // A report: an inconsistent level fails the next RFM
                    // decision instead.
                    self.rfm_parameters().ok().flatten(),
                    self.rfm_rule(),
                )
            }),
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
    fn grid(&self) -> crate::config::CkGrid {
        self.config.raw().ck_grid()
    }
    /// The rising edge after a command's first edge (an ACT's actual
    /// activation), in the run that carried the command: an accepted ACT
    /// keeps its own epoch's tCK.
    fn next_rising(&self, start: u64) -> Result<u64> {
        let grid = self.grid();
        let start_rising = if self.clock_edges.running_at(start) {
            self.clock_edges.after_ticks(start, 1)?
        } else {
            None
        };
        match start_rising {
            Some(t) => Ok(t),
            None => Self::add(start, grid.ck),
        }
    }
    fn delay(&self, t: Timing) -> Result<u64> {
        Ok(self.config.timing(t)?.0)
    }
    fn add(a: u64, b: u64) -> Result<u64> {
        a.checked_add(b).ok_or("time overflow".into())
    }
    fn schedule(&mut self, at: u64, region: Region, event: Event) -> Result<()> {
        self.schedule_with_inputs(at, region, event, None)
    }
    fn schedule_with_inputs(
        &mut self,
        at: u64,
        region: Region,
        event: Event,
        receipts: Option<(
            SimTime,
            &[CommandInput],
            crate::contracts::ControlInputSource,
        )>,
    ) -> Result<()> {
        self.queue
            .next_sequence()
            .checked_add(1)
            .ok_or("event sequence overflow")?;
        use crate::contracts::ControlInputSource as I;
        if let Some((requested_at, inputs, source)) = receipts {
            for input in inputs {
                self.observe_input(requested_at, input, source)?;
            }
        } else {
            match &event {
                Event::Batch(batch) | Event::PinBatch(batch) => {
                    let source = if matches!(event, Event::PinBatch(_)) {
                        I::SampledMission
                    } else {
                        I::Normalized
                    };
                    for input in &batch.commands {
                        self.observe_input(batch.at, input, source)?;
                    }
                }
                Event::SampledPort { at, input } => {
                    self.observe_input(*at, input, I::SampledWrapper)?;
                }
                Event::SampledInitialization { at, input } => {
                    self.observe_input(*at, input, I::SampledInitialization)?;
                }
                Event::Decode(i) => self.observe_input(
                    SimTime(i.start),
                    &CommandInput {
                        id: i.id.clone(),
                        command: i.received_command.as_ref().unwrap_or(&i.command).clone(),
                    },
                    I::SampledMission,
                )?,
                _ => {}
            }
        }
        self.queue.schedule(SimTime(at), region, event)?;
        Ok(())
    }
    /// Records an observation at the current time and returns it, for the
    /// caller to complete.
    fn observe(
        &mut self,
        kind: &str,
        id: &str,
        detail: String,
        beat: Option<Beat>,
        index: Option<u8>,
    ) -> &mut Observation {
        let observation = Observation {
            command: None,
            at: SimTime(self.now),
            kind: kind.into(),
            id: id.into(),
            detail,
            beat,
            data_evidence: None,
            index,
        };
        if kind == "Violation" {
            self.last_violation = Some(observation.clone());
        }
        self.observations.push_mut(observation)
    }
    fn record_diagnostic(&mut self, mut diagnostic: Diagnostic) -> Result<&mut Observation> {
        diagnostic.id = self.diagnostics.len() as u64;
        // A8: an explanation is either complete (causes and sourced rules) or
        // names its typed limit; never both, never neither.
        if diagnostic.evidence_complete == diagnostic.evidence_limit.is_some()
            || diagnostic.evidence_complete
                && (diagnostic.causes.is_empty()
                    || diagnostic.rules.is_empty()
                    || diagnostic.rules.iter().any(|r| r.source.is_empty()))
        {
            return Err(format!(
                "internal: diagnostic evidence invariant ({:?}, limit {:?})",
                diagnostic.kind, diagnostic.evidence_limit
            ));
        }
        let detail = serde_json::to_string(&diagnostic).map_err(|e| e.to_string())?;
        let id = format!("diagnostic:{}", diagnostic.id);
        if diagnostic.host_action == HostAction::Pause {
            self.paused_after_report = Some(diagnostic.id);
        }
        self.diagnostics.push(diagnostic);
        // Returned so a caller can date it at the fault rather than now.
        Ok(self.observe("Diagnostic", &id, detail, None, None))
    }
    fn report_unknown_metadata(
        &mut self,
        operation: &str,
        index: u8,
        address: BurstAddress,
        mask: u8,
    ) -> Result<()> {
        let reference = ObligationRef {
            operation: operation.into(),
            index,
        };
        let plan = self.contracts.get(operation)?;
        let mut causes = vec![
            Cause::InputBeat(reference.clone()),
            Cause::Obligation(reference.clone()),
        ];
        causes.extend(
            self.transfer_memory(operation)?.read_evidence(address)[index as usize]
                .metadata_unknown
                .iter()
                .filter_map(|u| {
                    if let crate::data_trust::UnknownCause::Sampling(r) = &u.cause {
                        Some(Cause::Sampling(r.clone()))
                    } else {
                        None
                    }
                }),
        );
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(),
            id: 0,
            at: SimTime(self.now),
            kind: DiagnosticKind::DataUncertainty,
            causes,
            rules: vec![
                crate::contracts::RuleRef::new(
                    "MD.unknown-input",
                    "JESD238B.01 §6.9.2; Table 21 MR9 OP0; docs/architecture.md unknown input policy",
                )
                .with_parameters(
                    plan.mode
                        .parameters
                        .iter()
                        .filter(|p| p.name == "MD")
                        .cloned()
                        .collect(),
                ),
            ],
            evidence_complete: true,
            evidence_limit: None,
            consequence: DeviceConsequence::MetadataCommitted {
                obligation: reference,
                unknown_mask: mask,
            },
            host_action: match self.report_policy {
                ReportPolicy::Continue => HostAction::Continue,
                ReportPolicy::Pause => HostAction::Pause,
            },
            message: "WRITE metadata unknown; known DQ data retained".into(),
            timing: vec![],
            decision: None,
        })?;
        Ok(())
    }
    /// A pin-level CA parity report enters the common diagnostics as a
    /// report-type response: nothing is rejected or cancelled.
    pub(crate) fn record_ca_parity(
        &mut self,
        report: &crate::ca_parity::CaParityReport,
    ) -> Result<HostAction> {
        let output = report.output_from.zip(report.output_until);
        let host_action = match self.report_policy {
            ReportPolicy::Continue => HostAction::Continue,
            ReportPolicy::Pause => HostAction::Pause,
        };
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(),
            id: 0,
            at: report.confirmed_at,
            kind: DiagnosticKind::CaParity,
            causes: vec![Cause::CaCycle {
                cycle: report.cycle,
                confirmed_at: report.confirmed_at,
            }],
            rules: vec![crate::contracts::RuleRef::new(
                "CA parity report",
                &report.source,
            )],
            evidence_complete: true,
            evidence_limit: None,
            consequence: DeviceConsequence::CaParityReported {
                cycle: report.cycle,
                value: report.value,
                checked: report.checked,
                invalid_apar: report.invalid_apar,
                output,
            },
            host_action,
            message: format!(
                "CA parity {:?} for cycle {} fs{}; commands executed",
                report.value,
                report.cycle.0,
                if report.invalid_apar {
                    ", APAR not valid"
                } else {
                    ""
                }
            ),
            timing: vec![],
            decision: None,
        })?;
        Ok(host_action)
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
            "docs/architecture.md: separate value certainty, input evidence and protocol confidence",
        )];
        for unknown in
            &self.transfer_memory(operation)?.read_evidence(address)[index as usize].unknown
        {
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
            evidence_limit: None,
            timing: vec![],
            decision: None,
            consequence: DeviceConsequence::DataCommitted { obligation: reference, unknown: DataRegion { address, index, mask } },
            host_action: match self.report_policy { ReportPolicy::Continue => HostAction::Continue, ReportPolicy::Pause => HostAction::Pause },
            message: format!("WRITE data committed with unknown bits 0x{mask:08x}; remaining operation effects retained; not a parity/AERR report"),
        })?;
        Ok(())
    }
    /// The adapter produces timing declarations and observed evidence; common
    /// obligations own deadline/phase assessment and accepted operation scope.
    pub(crate) fn assess_physical_write_edge(
        &self,
        pc: u8,
        at: SimTime,
        edge: Option<crate::pins::Edge>,
        invalid: bool,
    ) -> Result<Option<crate::write_strobe::PhysicalWriteFault>> {
        self.contracts.assess_physical_edge(pc, at, edge, invalid)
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
    /// Stage-5 retention horizon. Every timing rule binds over a bounded span
    /// (MinimumInterval/RollingCount, CA-parity disable window); a command's own
    /// events trail its start by at most its latency, AP and recovery cycles
    /// (RL ≤ 90 nCK, WL ≤ 19, PL ≤ 4, BL/4, RAS ≤ 63), bounded here by 256 nCK.
    fn retention_horizon(&self) -> Result<(u64, u64)> {
        use crate::timing::Operator;
        let mut span = 0u64;
        let mut cycles = 0u64;
        for family in [
            crate::timing_bindings::Family::Core,
            crate::timing_bindings::Family::Mrs,
            crate::timing_bindings::Family::Refresh,
        ] {
            let Ok(rules) = crate::timing_bindings::rules(&self.config, family) else {
                continue;
            };
            for rule in rules
                .iter()
                .chain(crate::timing_bindings::ca_disable_rule(&self.config).iter())
            {
                span = span.max(match &rule.operator {
                    Operator::MinimumInterval { minimum, .. } => minimum.0,
                    Operator::RollingCount { window, .. } => window.0,
                });
                cycles = cycles.max(rule.cycle_count().unwrap_or(0));
            }
        }
        let time = self
            .ck()
            .checked_mul(256)
            .and_then(|margin| span.checked_add(margin))
            .ok_or("retention horizon overflow")?;
        Ok((
            time,
            cycles
                .checked_add(256)
                .ok_or("retention horizon overflow")?,
        ))
    }
    /// Keep only state that a later decision can consult: commands inside the
    /// horizon plus the latest ACT of each bank (it anchors the open row for
    /// AP/RAS and recovery regardless of age), and ledger entries that are
    /// active, dominant, current state sources, recent, or their dependencies.
    /// Retired entries leave bounded causal summaries in the ledger.
    fn retain_bounded(&mut self) -> Result<()> {
        let (horizon, cycles) = self.retention_horizon()?;
        let Some(time_cut) = self.now.checked_sub(horizon) else {
            return Ok(());
        };
        // Cycle-counted intervals span valid edges, not time: a stopped CK
        // stretches them, so keep what the last `cycles` edges can reach.
        let Some(edge_cut) = self.clock_edges.before_rising(self.now, cycles) else {
            return Ok(());
        };
        let cut = time_cut.min(edge_cut);
        let mut latest_act = BTreeMap::<BankKey, usize>::new();
        for (index, issued) in self.history.iter().enumerate() {
            if let Command::Activate { bank, .. } = issued.command {
                latest_act.insert(bank, index);
            }
        }
        let keep: BTreeSet<usize> = latest_act.into_values().collect();
        let mut index = 0usize;
        self.history.retain(|issued| {
            let kept = keep.contains(&index) || issued.start >= cut;
            index += 1;
            kept
        });
        self.contracts.compact(SimTime(cut));
        // Admission bookkeeping for closed time can never bind again: inputs
        // at or before the closed frontier are rejected, and new commands
        // cannot claim past bus slots or fall in past MRS row windows.
        self.batches.retain(|at| *at >= cut);
        self.slots.retain(|(_, at), _| *at >= cut);
        self.mrs_windows.retain(|at| *at >= cut);
        self.clock_edges.compact(cut);
        Ok(())
    }
    /// Measurable retained state live sizes and retired summaries.
    /// `input_ids` is the one deliberately linear residual: run-wide command
    /// ID uniqueness is part of the replay contract.
    pub fn retention(&self) -> crate::contracts::RetentionView {
        let mut view = self.contracts.retention_view(self.history.len());
        view.input_ids = self.ids.len();
        view.batches = self.batches.len();
        view.slots = self.slots.len();
        view
    }
    /// Whether accepted physical WRITE obligations remain unresolved on a PC.
    pub(crate) fn physical_write_pending(&self, pc: u8) -> bool {
        self.contracts.physical_write_pending(pc)
    }
    /// §6.3.4.1/6.3.4.2, Table 93: after an accepted PDE/SRE the CK may stop
    /// once tCKPDE/tCKSRE (RU(tCPDED/tCK)+1 cycles) has elapsed. Derived from
    /// the core's own low-power entry fact; None while CK is required.
    pub(crate) fn clock_stop_permitted_after(&self) -> Result<Option<SimTime>> {
        let Some((start, cycles)) = self.clock_stop_rule()? else {
            return Ok(None);
        };
        let ck = self.low_power_ck.unwrap_or(self.ck());
        let after = cycles
            .checked_mul(ck)
            .and_then(|span| start.checked_add(span))
            .ok_or("tCKPDE/tCKSRE overflow")?;
        Ok(Some(SimTime(after)))
    }
    /// The registered low-power entry and its tCKPDE/tCKSRE valid-cycle count
    /// in the entry epoch. The pin monitor counts these edges; the
    /// command-level ideal clock compiles them to time (docs/architecture.md).
    pub(crate) fn clock_stop_rule(&self) -> Result<Option<(u64, u64)>> {
        let ck = self.low_power_ck.unwrap_or(self.ck());
        let (start, disable) = if let Some(start) = self.self_refresh_entered {
            (
                start,
                self.config
                    .raw()
                    .self_refresh
                    .as_ref()
                    .ok_or("missing SRE config")?
                    .command_disable
                    .value,
            )
        } else if let Some(start) = self.power_down_entered {
            (
                start,
                self.config
                    .raw()
                    .power_down
                    .as_ref()
                    .ok_or("missing PDE config")?
                    .command_disable
                    .value,
            )
        } else {
            return Ok(None);
        };
        Ok(Some((
            start,
            crate::config::clock_stop_cycles(disable, ck)?,
        )))
    }
    /// The controller (re)starts CK at the rising edge `at` with `period_fs`
    /// (command-level ideal clock). Only a declared period is accepted as
    /// input; whether the new epoch is legal is decided when it executes.
    pub fn start_clock_epoch(&mut self, at: SimTime, period_fs: u64) -> Result<()> {
        self.enqueue_clock_epoch(at, at, period_fs)
    }
    /// The controller stops CK: no edge occurs at or after `end`, the first
    /// edge it omits (command-level ideal clock; without this declaration CK
    /// keeps running until a new epoch starts). Legal once CK may stop after
    /// a low-power entry; power-down must rest at CK_t LOW, so its `end` is a
    /// rising edge (Table 40); in self refresh CK is Don't Care (Table 41).
    pub fn stop_clock(&mut self, end: SimTime) -> Result<()> {
        if !self.grid().on(end.0, self.ck() / 2) {
            return Err("CK stop must name an edge of the current epoch".into());
        }
        self.enqueue_clock_stop(end, end, false)
    }
    /// A valid CK run that carries no edge from `end` on, known at `at` (the
    /// pin monitor learns it once the edge is overdue or a new run began).
    pub(crate) fn enqueue_clock_stop(
        &mut self,
        at: SimTime,
        end: SimTime,
        observed: bool,
    ) -> Result<()> {
        if self.stopped || self.closed.is_some_and(|t| at.0 <= t) || end > at {
            return Err(
                "clock stop at closed frontier, after its detection or in a stopped session".into(),
            );
        }
        self.schedule(
            at.0,
            Region::Sample,
            Event::ClockStop {
                end: end.0,
                observed,
            },
        )
    }
    /// A clock epoch with rising-edge reference `origin`, known at `at` (the
    /// pin path learns a restart's period at its first falling edge).
    /// External evidence that the stack now reports `band` (Table 44). The
    /// model never derives it from a temperature (section 6.6.1).
    pub fn enqueue_refresh_band(
        &mut self,
        at: SimTime,
        band: crate::thermal::RefreshBand,
        source: &str,
    ) -> Result<()> {
        if self.stopped || self.closed.is_some_and(|t| at.0 <= t) {
            return Err("refresh band at closed frontier or in a stopped session".into());
        }
        if source.trim().is_empty() {
            return Err("refresh band evidence requires a source".into());
        }
        if self
            .config
            .raw()
            .refresh_accounting
            .as_ref()
            .is_some_and(|a| a.temperature.is_none())
        {
            return Err(
                "fixed-temperature refresh profile cannot take band evidence; declare refresh_accounting.temperature"
                    .into(),
            );
        }
        self.schedule(
            at.0,
            Region::Completion,
            Event::RefreshBand {
                band,
                source: source.into(),
            },
        )
    }
    /// A mode-register bit as currently known, including documented reset
    /// defaults of unprogrammed fields (Tables 10-27).
    pub fn known_mode_bit(&self, address: u8, bit: u8) -> Option<bool> {
        self.wrapper_mode_bits()
            .get(usize::from(address) * 8 + usize::from(bit))
            .and_then(|logic| logic.known())
    }
    /// The mode registers as MODE_REGISTER_DUMP_SET reads them. Table 20
    /// note 3: the DA lockout bit reads 1 until power-off, also while MR8 is
    /// otherwise unprogrammed after a reset.
    pub(crate) fn wrapper_mode_bits(&self) -> Vec<crate::pins::Logic> {
        let mut bits = self.registers.wrapper_bits(&self.config);
        if self.da_locked
            && let Some(op0) = bits.get_mut(64)
        {
            *op0 = crate::pins::Logic::One;
        }
        bits
    }
    pub fn lane_repair(&self) -> &crate::lane_repair::LaneRepairState {
        &self.lane_repair
    }
    /// Vendor evidence for the running SELF_REP (section 6.12, Table 68);
    /// applied when the run completes. Without it the outcome stays unknown.
    pub fn declare_self_repair_outcome(
        &mut self,
        outcome: crate::row_repair::SelfRepairOutcome,
    ) -> Result<()> {
        self.declare_self_repair_outcome_at(outcome, SimTime(self.now))
    }
    /// The same evidence delivered at a container's time `at` (a pin
    /// channel's core trails its inputs by the confirmation hold).
    pub(crate) fn declare_self_repair_outcome_at(
        &mut self,
        outcome: crate::row_repair::SelfRepairOutcome,
        at: SimTime,
    ) -> Result<()> {
        self.row_repair
            .declare_self_repair(outcome, SimTime(at.0.max(self.now)))
    }
    /// Vendor evidence for a hard fuse store that WRST_n cut (Table 134
    /// notes 10/18 leave the result undefined): resolves that uncertainty
    /// only. Without it the fuses stay unknown.
    pub fn declare_fuse_outcome(&mut self, evidence: FuseOutcome) -> Result<()> {
        if evidence.source.trim().is_empty() {
            return Err("a fuse outcome needs its vendor source".into());
        }
        match evidence.fuse {
            FuseTarget::Lane {
                interrupted_by,
                image,
            } => self.lane_repair.declare_fuses(&interrupted_by, image),
            FuseTarget::Row {
                group,
                interrupted_at,
                blown,
            } => self.row_repair.declare_fuse(group, interrupted_at, blown),
        }
    }
    pub fn row_repair(&self) -> &crate::row_repair::RowRepairState {
        &self.row_repair
    }
    /// Power cycle: stored hard repairs and the reported resources they
    /// consumed are fuses and persist (section 13.5.6).
    pub(crate) fn restore_hard_rows(&mut self, old: &crate::row_repair::RowRepairState) {
        self.row_repair
            .hard_interrupted
            .clone_from(&old.hard_interrupted);
        self.row_repair.hard.clone_from(&old.hard);
        self.row_repair.capacity.clone_from(&old.capacity);
        self.row_repair
            .capacity_unknown
            .clone_from(&old.capacity_unknown);
        self.row_repair.hard_unknown.clone_from(&old.hard_unknown);
    }
    /// Bump levels from `at` on; a CaptureWR reads the view at its own
    /// protocol time, not the pin layer's later confirmation time.
    pub(crate) fn set_boundary_view(&mut self, at: SimTime, view: Vec<crate::pins::Logic>) {
        if let Some(previous) = self.boundary_views.values().next_back()
            && previous != &view
            && self.boundary_capture_hold.is_some_and(|end| at < end)
        {
            let changed: Vec<usize> = (0..view.len().min(previous.len()))
                .filter(|&i| view[i] != previous[i])
                .collect();
            self.test_port.invalidate_boundary_bits(&changed);
        }
        if self.boundary_views.values().next_back() != Some(&view) {
            self.boundary_views.insert(at, view);
        }
        // Keep the views a later capture's tSEXT window can still reach:
        // the capture is evaluated at its WRCK edge, up to the WSP hold lag
        // after the pin layer recorded later views.
        let reach = self
            .config
            .raw()
            .extest
            .as_ref()
            .and_then(super::config::ExtestConfig::input_window)
            .map_or(0, |(setup, _)| setup)
            .saturating_add(self.config.raw().wsp.as_ref().map_or(0, |w| w.lag().0));
        if let Some(keep) = self
            .boundary_views
            .range(..=SimTime(self.now.saturating_sub(reach)))
            .next_back()
            .map(|(k, _)| *k)
        {
            self.boundary_views = self.boundary_views.split_off(&keep);
        }
    }
    /// The bump levels an EXTEST_RX CaptureWR at WRCK rising edge `at`
    /// captures (section 13.5.2, Table 134 note 6): a bump that changed
    /// inside (at - tSEXT, at + tHEXT) is X; without declared tSEXT/tHEXT
    /// no bump value is certified. Reserved bits keep their 0.
    pub(crate) fn boundary_capture_view(&self, at: SimTime) -> Vec<crate::pins::Logic> {
        let mut view = self
            .boundary_views
            .range(..=at)
            .next_back()
            .map(|(_, v)| v.clone())
            .unwrap_or_else(|| vec![crate::pins::Logic::X; crate::boundary::WBR_BITS]);
        let pins = crate::boundary::wbr_pins(self.test_port.channel());
        let Some((setup, hold)) = self
            .config
            .raw()
            .extest
            .as_ref()
            .and_then(super::config::ExtestConfig::input_window)
        else {
            for (value, pin) in view.iter_mut().zip(&pins) {
                if pin.is_some() {
                    *value = crate::pins::Logic::X;
                }
            }
            return view;
        };
        let start = at.0.saturating_sub(setup);
        let end = at.0.saturating_add(hold);
        for (time, changed) in self.boundary_views.range((
            std::ops::Bound::Excluded(SimTime(start)),
            std::ops::Bound::Excluded(SimTime(end)),
        )) {
            let previous = self
                .boundary_views
                .range(..*time)
                .next_back()
                .map(|(_, v)| v);
            for (bit, value) in view.iter_mut().enumerate() {
                if pins[bit].is_some() && previous.is_none_or(|p| p.get(bit) != changed.get(bit)) {
                    *value = crate::pins::Logic::X;
                }
            }
        }
        view
    }
    /// Open tRAS(max)/tPD(max) bounds (Table 93).
    pub fn duration_bounds(&self) -> &[crate::duration_bounds::DurationBound] {
        self.duration_bounds.open()
    }
    pub fn wosc(&self) -> &crate::wosc::WoscState {
        &self.wosc
    }
    pub fn da_locked(&self) -> bool {
        self.da_locked
    }
    pub fn channel_disabled(&self) -> bool {
        self.test_port.disabled
    }
    pub(crate) fn last_mission_at(&self) -> Option<SimTime> {
        self.last_mission_at
    }
    pub(crate) fn frontier(&self) -> u64 {
        self.now
    }
    pub(crate) fn set_device_repair_lock(
        &mut self,
        lock: Option<crate::ieee1500::DestructiveAccess>,
    ) {
        self.device_repair_lock = lock;
    }
    /// Power cycle (a re-created channel): fused repairs persist (6.7);
    /// `hard` is the stored image after `LaneRepairState::settle`.
    pub(crate) fn restore_hard_lanes(&mut self, old: &crate::lane_repair::LaneRepairState) {
        self.lane_repair.hard = old.hard;
        self.lane_repair.hard_unknown.clone_from(&old.hard_unknown);
        self.lane_repair.hard_interrupted = old.hard_interrupted;
        self.lane_repair.reload_shadow();
    }
    pub fn refresh_band(&self) -> Option<crate::thermal::RefreshBand> {
        self.refresh_band
    }
    pub(crate) fn enqueue_clock_epoch(
        &mut self,
        at: SimTime,
        origin: SimTime,
        period_fs: u64,
    ) -> Result<()> {
        if self.stopped || self.closed.is_some_and(|t| at.0 <= t) || origin > at {
            return Err(
                "clock epoch at closed frontier, before its origin or in a stopped session".into(),
            );
        }
        self.config.with_clock_epoch(origin.0, period_fs)?;
        self.schedule(
            at.0,
            Region::Sample,
            Event::ClockEpoch {
                origin: origin.0,
                period_fs,
            },
        )
    }
    /// A new epoch is legal once CK may stop after a low-power entry
    /// (tCKPDE/tCKSRE, sections 6.3.4.1/2); a different period additionally
    /// needs self refresh (section 6.5). The same grid is no change.
    fn execute_clock_epoch(&mut self, origin: u64, period_fs: u64) -> Result<()> {
        let from = self.ck();
        let grid = self.grid();
        // The same grid continues a running CK; after a stop it is a restart.
        if period_fs == from && grid.rising(origin) && self.clock_edges.stopped().is_none() {
            return Ok(());
        }
        let permitted = self.clock_stop_permitted_after()?;
        let low_power = self.self_refresh_entered.is_some() || self.power_down_entered.is_some();
        let frequency_ok = period_fs == from || self.self_refresh_entered.is_some();
        if !low_power || !frequency_ok || permitted.is_none_or(|t| origin < t.0) {
            return self.fail_clock(crate::clock_monitor::ClockFault {
                kind: crate::clock_monitor::ClockFaultKind::FrequencyChange,
                expected_at: permitted,
                expected_edge: None,
                actual_edge: None,
                detected_at: SimTime(self.now),
                half_period_fs: period_fs / 2,
                source:
                    "JESD238B.01 section 6.5 (self refresh only); section 6.3.4.2 (after tCKSRE)"
                        .into(),
            });
        }
        self.config = self.config.with_clock_epoch(origin, period_fs)?;
        self.clock_edges.restart(origin, period_fs)?;
        let rp = self.config.timing(Timing::Rp)?.0;
        for (operation, certain) in self.ap_across_stop.values_mut() {
            if certain.is_none() {
                let ras = self.contracts.get(operation)?.mode.ras_cycles;
                *certain = Some(
                    ras.checked_mul(period_fs)
                        .and_then(|d| d.checked_add(origin))
                        .and_then(|d| d.checked_add(rp))
                        .ok_or("AP certainty overflow")?,
                );
            }
        }
        self.clock_epoch = self
            .clock_epoch
            .checked_add(1)
            .ok_or("clock epoch overflow")?;
        self.low_power_restart = Some(origin);
        if period_fs != from {
            self.self_refresh_frequency_changed = true;
        }
        self.observe(
            "ClockEpochStarted",
            "CK",
            format!(
                "epoch {} from {origin} fs: CK period {from} fs -> {period_fs} fs; later commands use the new epoch; JESD238B.01 sections 6.3.4.1/6.3.4.2/6.5",
                self.clock_epoch
            ),
            None,
            None,
        );
        Ok(())
    }
    /// CK stops with its first missing edge at `end`: legal once CK may stop
    /// after the low-power entry (tCKPDE/tCKSRE); power-down rests at CK_t
    /// LOW, so the missing edge is a rising one (Table 40).
    fn execute_clock_stop(&mut self, end: u64, observed: bool) -> Result<()> {
        if observed {
            self.clock_edges.stop(end)?;
            return Ok(());
        }
        let permitted = self.clock_stop_permitted_after()?;
        let power_down_level = self.self_refresh_entered.is_none() && !self.grid().rising(end);
        if permitted.is_none_or(|t| end < t.0) || power_down_level {
            return self.fail_clock(crate::clock_monitor::ClockFault {
                kind: crate::clock_monitor::ClockFaultKind::MissingEdge,
                expected_at: Some(SimTime(end)),
                expected_edge: None,
                actual_edge: None,
                detected_at: SimTime(self.now),
                half_period_fs: self.ck() / 2,
                source: "JESD238B.01 sections 6.3.4.1/6.3.4.2; Tables 40/41/93 (tCKPDE/tCKSRE)"
                    .into(),
            });
        }
        self.clock_edges.stop(end)?;
        // An auto precharge not yet started has an MR4 RAS count the stop
        // cuts short (note 19); whether the device counts on without CK is
        // not defined (decision #6), so its completion is not certified until
        // a full RAS count plus tRP after CK restarts.
        let cut: Vec<(BankKey, String)> = self
            .contracts
            .plans()
            .filter(|p| p.cancellation.is_none())
            .filter_map(|p| {
                let close = p.scheduled_close.as_ref()?;
                let start = p.fact(close.start);
                (start.status == crate::contracts::Status::Planned && start.at.0 >= end)
                    .then(|| (close.bank, p.id.clone()))
            })
            .collect();
        for (bank, operation) in cut {
            self.ap_across_stop.insert(bank, (operation, None));
        }
        self.observe(
            "ClockStopped",
            "CK",
            format!(
                "no CK edge from {end} fs until a new epoch; cycle-counted intervals pause; docs/architecture.md"
            ),
            None,
            None,
        );
        Ok(())
    }
    /// Record a channel CK fault reported by the pin monitor as a typed
    /// external obligation failure and stop execution.
    pub(crate) fn fail_clock(&mut self, fault: crate::clock_monitor::ClockFault) -> Result<()> {
        self.stopped = true;
        let at = fault.detected_at;
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(),
            id: 0,
            at,
            kind: DiagnosticKind::ExternalObligationFailed,
            causes: vec![Cause::Clock(fault.clone())],
            rules: vec![
                crate::contracts::RuleRef::new("CK", &fault.source),
                crate::contracts::RuleRef::new(
                    "model.clock.stop",
                    "docs/architecture.md (clock epochs) and 10: stop at a CK fault, retain accepted effects; no clock continuation contract",
                ),
            ],
            evidence_complete: true,
            evidence_limit: None,
            timing: vec![],
            decision: None,
            consequence: DeviceConsequence::ClockFailed {
                fault: fault.clone(),
            },
            host_action: HostAction::Stop,
            message: fault.message(),
        })?
        .at = at;
        Ok(())
    }
    pub(crate) fn read_wdqs_owed_from(&self, pc: u8, at: SimTime) -> bool {
        self.contracts.read_wdqs_owed_from(pc, at)
    }
    /// Whether a READ on a PC still owes WDQS edges or drives device outputs.
    pub(crate) fn physical_read_pending(&self, pc: u8, at: SimTime) -> bool {
        self.contracts.physical_read_pending(pc, at)
    }
    pub(crate) fn declare_physical_read(
        &mut self,
        declaration: crate::read_strobe::ReadEdgeDeclaration,
    ) -> Result<()> {
        self.contracts.declare_physical_read_edges(declaration)
    }
    /// Adjudicate a physical WRITE fault against common facts. Returns false
    /// when the fault is superseded by an earlier cancellation and therefore
    /// has no effect; otherwise the fault is applied and execution stops.
    pub(crate) fn fail_physical_write(
        &mut self,
        fault: crate::write_strobe::PhysicalWriteFault,
    ) -> Result<bool> {
        if self.contracts.physical_fault_superseded(&fault)? {
            return Ok(false);
        }
        self.apply_physical_write_fault(fault)?;
        Ok(true)
    }
    fn apply_physical_write_fault(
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
        let read = fault.direction == crate::write_strobe::StrobeDirection::Read;
        for id in &fault.operations {
            let plan = self.contracts.get(id)?.clone();
            causes.push(Cause::Command {
                operation: id.clone(),
                start: plan.start,
            });
            // A READ fault never rewrites stored data: the array is intact and
            // only the device outputs that depend on the missing input fail.
            if read {
                continue;
            }
            let address = plan.address;
            let values = self.transfer_memory(id)?.read(address);
            let evidence = self.transfer_memory(id)?.read_evidence(address);
            // Value certainty is preserved for confirmed beats, including a
            // postamble failure discovered after all data has been committed.
            for obligation in plan.obligations.iter().filter(|o| o.parity.is_none()) {
                if obligation.status == crate::contracts::Status::Confirmed {
                    let mut metadata = evidence[obligation.index as usize].clone();
                    if !metadata.physical_failures.contains(&fault) {
                        metadata.physical_failures.push(fault.clone());
                    }
                    self.transfer_memory_mut(id)?.write_with_evidence(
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
            if read || failure.obligation.index >= 8 {
                continue;
            }
            let region = DataRegion {
                address,
                index: failure.obligation.index,
                mask: u32::MAX,
            };
            self.transfer_memory_mut(&failure.obligation.operation)?
                .write_with_evidence(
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
            rules: if read {
                vec![crate::contracts::RuleRef::new("READ.WDQS", &fault.source),
                    crate::contracts::RuleRef::new("model.read.abort-physical-train", "docs/architecture.md: stop at physical READ WDQS fault; array and delivered outputs retained, undelivered dependent outputs failed; no physical continuation contract")]
            } else {
                vec![crate::contracts::RuleRef::new("WRITE.WDQS", &fault.source),
                    crate::contracts::RuleRef::new("model.write.abort-physical-train", "docs/architecture.md: stop at physical WRITE fault; preserve confirmed effects, fail unfinished scoped work; no physical continuation contract")]
            },
            evidence_complete: true,
            evidence_limit: None,
            consequence: DeviceConsequence::PhysicalWriteFailed { fault: fault.clone(), failed_obligations, dependent_facts, invalidated_data },
            host_action: HostAction::Stop,
            message: if read {
                format!("physical READ WDQS {:?} at {} fs; array retained, undelivered outputs failed", fault.kind, fault.detected_at.0)
            } else {
                format!("physical WRITE {:?} at {} fs; accepted train effects retained and unfinished work failed", fault.kind, fault.detected_at.0)
            },
            timing: vec![], decision: None,
        })?
        .at = fault.detected_at;
        Ok(())
    }
    fn handle_failure(&mut self, failure: Failure, causes: Vec<Cause>) -> Result<()> {
        self.handle_failure_in(failure, causes, true)
    }
    /// `continuable` is false for a failure in the device's own scheduled
    /// work: it cannot be "rejected and continued" (the rollback drops the
    /// event). A failed transfer still follows the transfer-failure policy.
    fn handle_failure_in(
        &mut self,
        failure: Failure,
        mut causes: Vec<Cause>,
        continuable: bool,
    ) -> Result<()> {
        let continue_transfer = matches!(
            failure.kind,
            FailureKind::MissingInput
                | FailureKind::InvalidWriteInput
                | FailureKind::TerminalWriteInput
        ) && self.config.raw().transfer_failure_policy
            == TransferFailurePolicy::InvalidateBeatAndContinue;
        let continue_candidate = continuable
            && matches!(
                failure.kind,
                FailureKind::Candidate | FailureKind::Input | FailureKind::TerminalWriteInput
            )
            && self.config.raw().violation_policy == ViolationPolicy::RejectAndContinue;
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
            "docs/architecture.md: separate rejected candidates, accepted obligations, internal errors and host policy",
        )];
        let mut evidence_complete = false;
        if !failure.refresh_violations.is_empty() {
            rules.push(self.refresh_obligation_rule());
            causes.extend(
                failure
                    .refresh_violations
                    .iter()
                    .cloned()
                    .map(Cause::RefreshAccounting),
            );
            evidence_complete = true;
        }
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
                let loopback_mr7 = Some(plan.mode.mr7).filter(|m| crate::loopback::enabled(*m));
                rules.push(plan.obligations[reference.index as usize].evidence.clone());
                let parity_failure = plan.obligations[reference.index as usize].parity.is_some();
                rules.push(crate::contracts::RuleRef::new(
                    if parity_failure { "model.write.parity-obligation" } else { "model.write.invalidate-beat" },
                    if parity_failure { "JESD238B.01 section 6.4.2; missing parity evidence fails its obligation, preserving array data" } else { "docs/architecture.md: digital WRITE fault contract; only known target beat is invalidated; dependent facts remain failed" },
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
                let invalidated_data = if parity_failure {
                    None
                } else if let Some(mr7) = loopback_mr7 {
                    // DWORD loopback data go to the MISR, never the array.
                    self.loopback_lose_write(
                        &reference.operation,
                        address.pc,
                        reference.index,
                        mr7,
                    );
                    None
                } else {
                    self.transfer_memory_mut(&reference.operation)?
                        .write_with_evidence(address, reference.index, beat, metadata)?;
                    Some(DataRegion {
                        address,
                        index: reference.index,
                        mask: !beat.known_mask,
                    })
                };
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
            let rule = crate::contracts::RuleRef::new(&violation.rule, &violation.source)
                .with_parameters(violation.parameters.clone());
            if !rules.contains(&rule) {
                rules.push(rule);
            }
            for reference in &violation.facts {
                let cause = Cause::Fact(reference.clone());
                if !causes.contains(&cause) {
                    causes.push(cause);
                }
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
                for reference in &blocker.facts {
                    let cause = Cause::Fact(reference.clone());
                    if !causes.contains(&cause) {
                        causes.push(cause);
                    }
                }
                if !rules.contains(&blocker.rule) {
                    rules.push(blocker.rule.clone());
                }
                if let crate::decision::Evidence::RefreshAccounting(v) = &blocker.evidence {
                    let cause = Cause::RefreshAccounting(v.clone());
                    if !causes.contains(&cause) {
                        causes.push(cause);
                    }
                }
                if let crate::decision::Evidence::RefreshManagementLevelChange(v) =
                    &blocker.evidence
                {
                    let cause = Cause::RefreshManagementLevelChange(v.clone());
                    if !causes.contains(&cause) {
                        causes.push(cause);
                    }
                }
                if let crate::decision::Evidence::RefreshManagement(v) = &blocker.evidence {
                    let cause = Cause::RefreshManagement(v.clone());
                    if !causes.contains(&cause) {
                        causes.push(cause);
                    }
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
        let resolves = |reference: &crate::contracts::FactRef| {
            self.contracts.contains_fact(reference)
                || failure
                    .decision
                    .as_ref()
                    .and_then(|d| d.request.as_ref())
                    .is_some_and(|r| r.reference == *reference)
        };
        let timing_complete = !failure.timing.is_empty()
            && failure.timing.iter().all(|v| {
                !v.source.is_empty()
                    && !v.parameters.is_empty()
                    && !v.facts.is_empty()
                    && v.facts.iter().all(&resolves)
            });
        let decision_complete = failure.decision.as_ref().is_some_and(|d| {
            d.blockers.iter().all(|b| {
                !b.rule.source.is_empty() && !b.facts.is_empty() && b.facts.iter().all(&resolves)
            }) && d.data.blockers.iter().all(|b| {
                !b.rule.source.is_empty()
                    && !b.producer_rule.source.is_empty()
                    && resolves(&b.producer)
            }) && d.timing.violations.iter().all(|v| {
                !v.source.is_empty()
                    && !v.parameters.is_empty()
                    && !v.facts.is_empty()
                    && v.facts.iter().all(&resolves)
            })
        });
        let structured_complete = failure.conflict.as_deref().is_some_and(|conflict| {
            !conflict.rules.is_empty()
                && conflict.rules.iter().all(|r| !r.source.is_empty())
                && !conflict.facts.is_empty()
                && conflict.facts.iter().all(&resolves)
        });
        if let Some(conflict) = failure.conflict.as_deref() {
            for rule in &conflict.rules {
                if !rules.contains(rule) {
                    rules.push(rule.clone());
                }
            }
            for reference in &conflict.facts {
                let cause = Cause::Fact(reference.clone());
                if !causes.contains(&cause) {
                    causes.push(cause);
                }
            }
            causes.extend(conflict.proposed.iter().cloned().map(Cause::ProposedFact));
        }
        evidence_complete |= timing_complete || decision_complete || structured_complete;
        let evidence_limit = (!evidence_complete).then_some(match failure.kind {
            FailureKind::Internal => EvidenceLimit::Internal,
            FailureKind::Input | FailureKind::UnboundInput | FailureKind::TerminalWriteInput => {
                rules.push(crate::contracts::RuleRef::new(
                    "model.input-evidence",
                    "docs/architecture.md and docs/profiles-and-adaptation.md: rejected input evidence never becomes a ledger fact; the input item is the cause",
                ));
                EvidenceLimit::InputEvidence
            }
            _ => EvidenceLimit::UnstructuredRule,
        });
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
            evidence_limit,
            consequence,
            host_action,
            message: failure.message.clone(),
            timing: failure.timing,
            decision: failure.decision,
        })?
        .at = diagnostic_at;
        self.observe("Violation", "", failure.message.clone(), None, None);
        if self.stopped {
            Err(failure.message)
        } else {
            Ok(())
        }
    }
    pub fn enqueue_batch(&mut self, batch: InputBatch) -> Result<()> {
        self.enqueue_input_batch(batch, false)
    }
    pub(crate) fn enqueue_pin_batch(&mut self, batch: InputBatch) -> Result<()> {
        self.enqueue_input_batch(batch, true)
    }
    fn enqueue_input_batch(&mut self, mut batch: InputBatch, pins: bool) -> Result<()> {
        if self.stopped {
            return Err("the session has stopped".into());
        }
        if self.paused_after_report.is_some() {
            return Err("the session is paused after a report; resume it first".into());
        }
        // A batch before the executing time could not be scheduled; reject it
        // before any input receipt is recorded (as enqueue_ecs_cycles does).
        if self.closed.is_some_and(|t| batch.at.0 <= t) || batch.at.0 < self.now {
            return Err(format!(
                "batch at {} fs is not after the closed protocol frontier ({} fs)",
                batch.at.0,
                self.closed.unwrap_or(self.now).max(self.now)
            ));
        }
        if self.batches.contains(&batch.at.0) {
            return Err(format!(
                "a batch at {} fs was already submitted",
                batch.at.0
            ));
        }
        let submitted = batch.commands.clone();
        let mut automatic = BTreeSet::new();
        for input in &mut batch.commands {
            // The same message a timing query gives for this candidate.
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
            if let Command::PrechargeAll { pc }
            | Command::RefreshAll { pc }
            | Command::RefreshManagementAll { pc } = input.command
                && pc > 1
            {
                return Err(format!(
                    "command {}: PC {pc} out of range (0..=1)",
                    input.id
                ));
            }
        }
        let mut ids = BTreeSet::new();
        let catalog = Catalog::embedded()?;
        for input in &batch.commands {
            if input.id.is_empty() {
                return Err("command with an empty ID".into());
            }
            if self.ids.contains(&input.id) || !ids.insert(input.id.clone()) {
                return Err(format!("command ID {} is already used", input.id));
            }
            self.validate_command_address(&input.command, &catalog)?;
        }
        batch.commands.sort_by(|a, b| a.id.cmp(&b.id));
        // docs/standards-and-limits.md same-time policy, identical for normalized and
        // sampled inputs: an asynchronous reset or supply assertion precedes
        // every same-time device effect; a wrapper event follows them all.
        // Initialization controls and port events are independent inputs, so
        // a mixed timestamp is split into one event per control (the core
        // evaluates each in its own region) and the mission remainder.
        let releasing = batch.commands.iter().any(|i| {
            matches!(
                i.command,
                Command::Initialize {
                    action: crate::lifecycle::InitAction::ReleaseReset
                }
            )
        });
        let (mut controls, mission): (Vec<_>, Vec<_>) = std::mem::take(&mut batch.commands)
            .into_iter()
            .partition(|i| {
                matches!(
                    i.command,
                    Command::Initialize { .. }
                        | Command::TestPort { .. }
                        | Command::AwordLoopbackCycle { .. }
                )
            });
        // The release goes first among the controls it brings along.
        controls.sort_by_key(|i| {
            !matches!(
                i.command,
                Command::Initialize {
                    action: crate::lifecycle::InitAction::ReleaseReset
                }
            )
        });
        let mut parts: Vec<(Region, InputBatch)> = controls
            .into_iter()
            .map(|input| {
                let region = match input.command {
                    Command::Initialize {
                        action:
                            crate::lifecycle::InitAction::PowerStable { .. }
                            | crate::lifecycle::InitAction::FunctionalReset { .. },
                    } => PHASE_ASYNC_RESET,
                    Command::TestPort { .. } | Command::AwordLoopbackCycle { .. } => PHASE_WRAPPER,
                    Command::Initialize {
                        action: crate::lifecycle::InitAction::ReleaseReset,
                    } => Region::Release,
                    // Initialization levels established at the release are
                    // evaluated right after it.
                    Command::Initialize { .. } if releasing => Region::Release,
                    _ => Region::Sample,
                };
                (
                    region,
                    InputBatch {
                        at: batch.at,
                        commands: vec![input],
                        writes: vec![],
                        parities: vec![],
                        ecc_reads: vec![],
                        ecs_cycles: vec![],
                    },
                )
            })
            .collect();
        batch.commands = mission;
        if parts.is_empty()
            || !batch.commands.is_empty()
            || !batch.writes.is_empty()
            || !batch.parities.is_empty()
            || !batch.ecc_reads.is_empty()
            || !batch.ecs_cycles.is_empty()
        {
            parts.push((Region::Sample, batch.clone()));
        }
        parts.sort_by_key(|(region, _)| *region);
        for (region, part) in parts {
            let receipts: Vec<_> = submitted
                .iter()
                .filter(|s| part.commands.iter().any(|c| c.id == s.id))
                .cloned()
                .collect();
            self.schedule_with_inputs(
                batch.at.0,
                region,
                if pins {
                    Event::PinBatch(part)
                } else {
                    Event::Batch(part)
                },
                Some((
                    batch.at,
                    &receipts,
                    if pins {
                        crate::contracts::ControlInputSource::SampledMission
                    } else {
                        crate::contracts::ControlInputSource::Normalized
                    },
                )),
            )?;
        }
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
            || !self.grid().rising(act.start_rise.0)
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
            parity_latency: self.registers.parity_latency().unwrap_or(0),
            mr0: self.registers.read(0).ok().flatten().unwrap_or(0),
            mr7: self.registers.read(7).ok().flatten().unwrap_or(0),
            mr9: self.registers.read(9).ok().flatten(),
            mr8: self.registers.read(8).ok().flatten(),
            received_command: None,
            mode_parameters: self.registers.column_parameters(&self.config),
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
        self.schedule(complete, Region::Evaluate, Event::Decode(issued))?;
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
            || !self.grid().rising(column.start_rise.0)
            || column.decode_complete.0 != Self::add(column.start_rise.0, self.ck() / 2)?
            || column.confirmed_at < column.decode_complete
        {
            return Err("invalid sampled column command or closed frontier".into());
        }
        let submitted = CommandInput {
            id: id.clone(),
            command: column.command.clone(),
        };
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
            parity_latency: self.registers.parity_latency().unwrap_or(0),
            mr0: self.registers.read(0).ok().flatten().unwrap_or(0),
            mr7: self.registers.read(7).ok().flatten().unwrap_or(0),
            mr9: self.registers.read(9).ok().flatten(),
            mr8: self.registers.read(8).ok().flatten(),
            received_command: None,
            mode_parameters: self.registers.column_parameters(&self.config),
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
        self.schedule_with_inputs(
            column.decode_complete.0,
            Region::Evaluate,
            Event::Decode(issued),
            Some((
                column.start_rise,
                &[submitted],
                crate::contracts::ControlInputSource::SampledMission,
            )),
        )?;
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
    pub(crate) fn validate_sampled_power_start(
        &mut self,
        start: SimTime,
        command: &Command,
    ) -> Result<()> {
        self.run_until(start)?;
        let issued = self.issued_at(
            start.0,
            &CommandInput {
                id: "pin-power-entry-check".into(),
                command: command.clone(),
            },
        );
        if let Some(failure) = self.power_entry_failure(&issued)? {
            let message = failure.message.clone();
            // The same structured rejection the command path records.
            self.handle_failure(
                failure,
                vec![Cause::Command {
                    operation: issued.id.clone(),
                    start,
                }],
            )?;
            return Err(message);
        }
        Ok(())
    }
    /// Entry eligibility at the first edge, before the command owns its
    /// slots; shared by the command and pin paths.
    fn power_entry_failure(&self, issued: &Issued) -> Result<Option<Failure>> {
        let decision = self.assess_command_with(issued, false, true, false)?.0;
        if decision.status == crate::decision::DecisionStatus::Allowed {
            return Ok(None);
        }
        let mut failure = Failure::decision(decision);
        failure.message = format!(
            "low-power entry rejected at its first edge: {}",
            failure.message
        );
        Ok(Some(failure))
    }
    /// Table 30 PDE/SRE occupy both row edges, but bind their requirements
    /// and effects to the first edge. No independently rebuilt power timing.
    pub(crate) fn enqueue_sampled_power(
        &mut self,
        id: String,
        start: SimTime,
        decoded: SimTime,
        confirmed: SimTime,
        command: Command,
    ) -> Result<()> {
        if self.stopped
            || self.closed.is_some_and(|t| decoded.0 <= t)
            || id.is_empty()
            || self.ids.contains(&id)
            || !self.grid().rising(start.0)
            || decoded.0 != Self::add(start.0, self.ck() / 2)?
            || confirmed < decoded
            || !matches!(
                command,
                Command::PowerDownEnter | Command::SelfRefreshEnter | Command::SelfRefreshHold
            )
        {
            return Err("invalid sampled PDE/SRE or closed frontier".into());
        }
        self.validate_command_feature(&command)?;
        for slot in [start.0, decoded.0] {
            if self.slots.contains_key(&(false, slot)) {
                return Err("sampled power row slot conflict".into());
            }
        }
        let issued = self.issued_at(
            start.0,
            &CommandInput {
                id: id.clone(),
                command,
            },
        );
        self.schedule(decoded.0, Region::Evaluate, Event::Decode(issued))?;
        for slot in [start.0, decoded.0] {
            self.slots.insert(
                (false, slot),
                SlotClaim {
                    owner: id.clone(),
                    row_nop: false,
                },
            );
        }
        self.ids.insert(id);
        Ok(())
    }
    /// Confirmed WSP sampling, independent of R/C command slots. docs/architecture.md
    /// same-time policy: WSP-sourced operations follow every same-time mission
    /// effect (inputs, decode, milestones, outputs and audits), never ties with
    /// them by queue sequence.
    pub(crate) fn enqueue_sampled_port(
        &mut self,
        at: SimTime,
        id: String,
        event: crate::ieee1500::PortEvent,
    ) -> Result<()> {
        if self.stopped
            || self.closed.is_some_and(|t| at.0 <= t)
            || id.is_empty()
            || self.ids.contains(&id)
        {
            return Err("sampled WSP event at closed frontier or duplicate ID".into());
        }
        let input = CommandInput {
            id: id.clone(),
            command: Command::TestPort { event },
        };
        self.validate_command_feature(&input.command)?;
        self.schedule(at.0, PHASE_WRAPPER, Event::SampledPort { at, input })?;
        self.ids.insert(id);
        Ok(())
    }
    pub(crate) fn enqueue_sampled_initialization(
        &mut self,
        at: SimTime,
        id: String,
        action: crate::lifecycle::InitAction,
    ) -> Result<()> {
        if self.stopped || self.closed.is_some_and(|t| at.0 <= t) || self.ids.contains(&id) {
            return Err("sampled initialization at closed frontier or duplicate ID".into());
        }
        // A release is evaluated after every same-time effect; actions
        // sampled with it (PDE/CNOP, static CK) follow it.
        let releasing = self.queue.iter().any(|(k, e)| {
            k.at == at
                && matches!(
                    e,
                    Event::SampledInitialization {
                        input: CommandInput {
                            command: Command::Initialize {
                                action: crate::lifecycle::InitAction::ReleaseReset
                            },
                            ..
                        },
                        ..
                    }
                )
        });
        let region = match action {
            crate::lifecycle::InitAction::PowerStable { .. }
            | crate::lifecycle::InitAction::FunctionalReset { .. } => PHASE_ASYNC_RESET,
            crate::lifecycle::InitAction::ReleaseReset => Region::Release,
            _ if releasing => Region::Release,
            _ => Region::Sample,
        };
        let input = CommandInput {
            id: id.clone(),
            command: Command::Initialize { action },
        };
        self.schedule(at.0, region, Event::SampledInitialization { at, input })?;
        self.ids.insert(id);
        Ok(())
    }
    pub(crate) fn next_initialization_ready_at(&self) -> Result<Option<SimTime>> {
        if (self.config.raw().ecs.is_some() && self.registers.read(9)?.is_none())
            || self.lane_repair.reset_required
        {
            return Ok(None);
        }
        self.lifecycle
            .initialization_complete_at(
                self.config
                    .raw()
                    .mrs
                    .as_ref()
                    .map_or(0, |m| m.mode_delay.value),
                crate::lifecycle::SUPPORTED_MRS_MASK,
            )
            .map(|t| {
                // Section 4.4: a lane repair's minimum time also holds back
                // normal operation.
                t.map(|t| {
                    SimTime(
                        self.lane_repair
                            .pending
                            .as_ref()
                            .map(|p| p.until.0)
                            .into_iter()
                            .chain(self.row_repair.pending.as_ref().map(|p| p.until.0))
                            .fold(t, u64::max),
                    )
                })
                // Table 133 note 4 bars a Ready at or after a repair's start.
                .filter(|ready| {
                    !self
                        .row_repair
                        .reset_required
                        .iter()
                        .chain(self.device_repair_lock.iter())
                        .any(|lock| *ready >= lock.at)
                })
            })
    }
    pub(crate) fn enqueue_sampled_writes(
        &mut self,
        at: SimTime,
        beats: Vec<crate::write_strobe::ReceivedWriteBeat>,
    ) -> Result<()> {
        if self.stopped || self.closed.is_some_and(|t| at.0 <= t) {
            return Err("sampled data at closed frontier".into());
        }
        self.schedule(at.0, Region::Sample, Event::SampledWrites { at, beats })
    }
    pub(crate) fn enqueue_sampled_parities(
        &mut self,
        at: SimTime,
        inputs: Vec<crate::write_strobe::ReceivedWriteParity>,
    ) -> Result<()> {
        if self.stopped || self.closed.is_some_and(|t| at.0 <= t) {
            return Err("sampled parity at closed frontier".into());
        }
        self.schedule(at.0, Region::Sample, Event::SampledParities { at, inputs })
    }
    pub(crate) fn enqueue_ecc_reads(
        &mut self,
        at: SimTime,
        outcomes: Vec<crate::ecc::ReadOutcome>,
    ) -> Result<()> {
        if outcomes.is_empty() {
            return Ok(());
        }
        if self.stopped
            || self.paused_after_report.is_some()
            || self.closed.is_some_and(|t| at.0 <= t)
        {
            return Err("ECC evidence at closed frontier".into());
        }
        for outcome in &outcomes {
            outcome.validate()?;
        }
        self.schedule(at.0, Region::Sample, Event::EccReads(outcomes))
    }
    fn receive_ecc_reads(
        &mut self,
        at: SimTime,
        outcomes: &[crate::ecc::ReadOutcome],
    ) -> ExecutionResult<()> {
        if outcomes.is_empty() {
            return Ok(());
        }
        if !self.config.raw().has(crate::config::Feature::OnDieEcc) {
            return Err("vendor ECC outcomes require on_die_ecc support".into());
        }
        let mut incoming = BTreeSet::new();
        let mut accepted = vec![];
        for outcome in outcomes {
            outcome.validate()?;
            let plan = self.contracts.get(&outcome.transfer)?;
            // A valid outcome for a READ already cancelled, delivered no later
            // than its first data UI, is ignored like other evidence for
            // cancelled work (docs/standards-and-limits.md same-time policy).
            if !plan.is_write()
                && plan.cancellation.is_some()
                && at <= plan.obligations[0].at
                && !self.ecc_reads.contains_key(&outcome.transfer)
                && incoming.insert(&outcome.transfer)
            {
                self.observe(
                    "InputIgnoredAfterCancellation",
                    &outcome.transfer,
                    "ECC outcome for a cancelled READ; no output remains".into(),
                    None,
                    None,
                );
                continue;
            }
            if plan.is_write()
                || plan.cancellation.is_some()
                || plan.obligations[0].status != crate::contracts::Status::Planned
                || at > plan.obligations[0].at
            {
                return Err(
                    "ECC evidence requires an accepted READ before its first data UI".into(),
                );
            }
            if crate::ecc_test::enabled(plan.mode.mr9) {
                self.ecc_test.resolve(&outcome.transfer, Some(outcome))?;
            }
            if self.ecc_reads.contains_key(&outcome.transfer) || !incoming.insert(&outcome.transfer)
            {
                return Err("duplicate ECC outcome for READ".into());
            }
            accepted.push(outcome);
        }
        for outcome in accepted {
            self.ecc_reads
                .insert(outcome.transfer.clone(), outcome.clone());
            self.observe(
                "EccReadOutcomeReceived",
                &outcome.transfer,
                serde_json::to_string(outcome).map_err(|e| Failure::internal(e.to_string()))?,
                None,
                None,
            );
        }
        Ok(())
    }
    pub fn run_until(&mut self, at: SimTime) -> Result<()> {
        self.open_through(at)?;
        self.seal(at)
    }
    fn ensure_running(&self) -> Result<()> {
        if self.stopped {
            return Err("simulation stopped after violation".into());
        }
        if self.paused_after_report.is_some() {
            return Err("simulation paused after non-rejecting diagnostic".into());
        }
        Ok(())
    }
    /// Co-simulation step (internal): run every event through `at` but keep
    /// `at` open, so a peer's zero-delay reaction can still enter later
    /// deltas of the same time. `run_until` is `open_through` then `seal`.
    pub(crate) fn open_through(&mut self, at: SimTime) -> Result<()> {
        self.ensure_running()?;
        if at.0 < self.now || self.closed.is_some_and(|t| at.0 < t) {
            return Err("cannot run backwards".into());
        }
        while self.queue.next_at().is_some_and(|t| t.0 <= at.0) {
            self.step_group()?;
        }
        Ok(())
    }
    /// Close every time through `at`; later input must be strictly after it.
    pub(crate) fn seal(&mut self, at: SimTime) -> Result<()> {
        self.ensure_running()?;
        if at.0 < self.now || self.closed.is_some_and(|t| at.0 < t) {
            return Err("cannot seal before the current frontier".into());
        }
        if self.queue.next_at().is_some_and(|t| t <= at) {
            return Err("cannot seal a time with pending events".into());
        }
        self.closed = Some(at.0);
        self.queue.seal(at);
        self.now = at.0;
        // A repair's minimum time elapsing is itself the completion
        // (13.5.15): the stored image never waits for a later input.
        self.lane_repair.settle(at);
        self.row_repair.settle(at);
        self.contracts
            .retire_completed(SimTime(at.0.saturating_sub(self.ck())));
        self.retain_bounded()?;
        Ok(())
    }
    /// Execute the earliest event group: one event, or a whole decode
    /// region of one delta (its commands share one snapshot).
    pub(crate) fn step_group(&mut self) -> Result<()> {
        self.ensure_running()?;
        let (key, event) = self.queue.pop().ok_or("no pending event")?;
        let time = key.at.0;
        let mut events = vec![event];
        // A decode region is one group: its commands share one snapshot.
        if key.region == Region::Evaluate {
            while let Some(peer) = self.queue.pop_peer(&key) {
                events.push(peer);
            }
        }
        self.now = time;
        self.lane_repair.settle(SimTime(time));
        self.row_repair.settle(SimTime(time));
        self.contracts
            .retire_completed(SimTime(time.saturating_sub(self.ck())));
        self.retain_bounded()?;
        // Failed candidates roll back their own proposed effects. Input
        // evidence for already accepted operations has a separate commit
        // boundary, so an unrelated new command cannot erase a valid beat.
        // Evidence for work the device already cancelled (reset or a
        // destructive wrapper access) is ignored, as the pin receivers
        // ignore the rest of an old train (docs/standards-and-limits.md same-time
        // policy; section 4.3 lets inputs be undefined during reset).
        // Only well-formed evidence at the cancelled slot's own time
        // qualifies, so the rule does not depend on plan retention and
        // never hides a malformed, mistimed or misdirected input.
        if let [Event::Batch(batch) | Event::PinBatch(batch)] = events.as_mut_slice() {
            let cancelled_slot = |id: &str, index: u8, parity: bool| {
                self.contracts.get(id).is_ok_and(|plan| {
                    plan.is_write()
                        && plan.cancellation.is_some()
                        && plan.obligations.get(index as usize).is_some_and(|o| {
                            o.parity.is_some() == parity
                                && o.at.0 == time
                                && matches!(o.status, crate::contracts::Status::Cancelled { .. })
                        })
                })
            };
            let mut ignored = vec![];
            batch.writes.retain(|w| {
                let ignore = w.beat.metadata.is_none_or(|md| md.validate().is_ok())
                    && cancelled_slot(&w.transfer, w.index, false);
                if ignore {
                    ignored.push((w.transfer.clone(), w.index));
                }
                !ignore
            });
            batch.parities.retain(|p| {
                let index = p.index.saturating_add(8);
                let ignore = cancelled_slot(&p.transfer, index, true);
                if ignore {
                    ignored.push((p.transfer.clone(), index));
                }
                !ignore
            });
            for (transfer, index) in ignored {
                self.now = time;
                self.observe(
                    "InputIgnoredAfterCancellation",
                    &transfer,
                    "evidence at a cancelled slot's own time; no obligation remains".into(),
                    None,
                    Some(index),
                );
            }
        }
        let causes = events.iter().flat_map(Event::causes).collect();
        let host_input = events.iter().all(Event::is_host_input);
        let input_result = match events.as_slice() {
            [Event::Batch(batch) | Event::PinBatch(batch)] => self.contracts.receive_batch(
                SimTime(time),
                batch
                    .writes
                    .iter()
                    .map(|w| (w.transfer.as_str(), w.index, w.beat)),
                self.config.raw().transfer_failure_policy,
            ),
            [Event::SampledParities { at, inputs }] => self
                .verify_reset_truncation(*at, inputs.iter().map(|p| p.reset_at))
                .and_then(|()| self.contracts.receive_sampled_parities(*at, inputs))
                .map(|()| vec![]),
            [Event::SampledWrites { at, beats }] => self
                .verify_reset_truncation(*at, beats.iter().map(|b| b.reset_at))
                .and_then(|()| {
                    self.contracts.receive_sampled_batch(
                        *at,
                        beats,
                        self.config.raw().transfer_failure_policy,
                    )
                })
                .inspect(|_| {
                    // Sampled DWORD loopback lanes reach the MISR like
                    // normalized ones (section 6.8.2 f).
                    for beat in beats {
                        if let Some(raw) = beat.input.raw {
                            self.loopback.raw_inputs.insert(
                                format!("{}#{}", beat.input.transfer, beat.input.index),
                                raw,
                            );
                        }
                    }
                }),
            _ => Ok(vec![]),
        };
        let input_result = input_result.and_then(|failures| {
            if let [Event::Batch(batch) | Event::PinBatch(batch)] = events.as_slice() {
                // Each kind of evidence is all-or-nothing on its own and
                // independent of the others, so every kind is received and the
                // first error reported: a bad parity must not drop a valid ECC
                // outcome for an already accepted READ, whatever the order.
                let parities = self
                    .contracts
                    .receive_parities(SimTime(time), &batch.parities);
                let raw: Vec<_> = batch
                    .writes
                    .iter()
                    .filter_map(|w| w.raw.map(|raw| (w, raw)))
                    .collect();
                let raw_lanes = if raw.iter().all(|(write, _)| {
                    self.contracts
                        .get(&write.transfer)
                        .is_ok_and(|plan| crate::loopback::enabled(plan.mode.mr7))
                }) {
                    for (write, lanes) in raw {
                        self.loopback
                            .raw_inputs
                            .insert(format!("{}#{}", write.transfer, write.index), lanes);
                    }
                    Ok(())
                } else {
                    Err(Failure::input(
                        "raw DBI/SEV lanes are only defined for DWORD loopback writes; section 6.8.2 f",
                    ))
                };
                let ecc = self.receive_ecc_reads(SimTime(time), &batch.ecc_reads);
                let ecs = self.receive_ecs_cycles(SimTime(time), &batch.ecs_cycles);
                parities.and(raw_lanes).and(ecc).and(ecs)?;
            }
            Ok(failures)
        });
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
        // A low-power entry rejected at its first edge must not decode later.
        let entry_checks: Vec<String> = events
            .iter()
            .filter_map(|event| match event {
                Event::PowerEntryCheck(issued) => Some(issued.id.clone()),
                _ => None,
            })
            .collect();
        let backup = self.clone();
        let result = (|| {
            input_result?;
            if key.region == Region::Evaluate {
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
        if let Err(mut failure) = result {
            *self = backup;
            if !host_input {
                // A string error raised in the device's own work arrives as
                // Candidate through `?`; it is a model error. Explicit input
                // contradictions keep their kind but cannot continue.
                if failure.kind == FailureKind::Candidate {
                    failure.kind = FailureKind::Internal;
                }
            }
            if failure.kind == FailureKind::Candidate {
                for id in &entry_checks {
                    self.queue
                        .retain(|_, event| !matches!(event, Event::Decode(i) if &i.id == id));
                    self.slots.retain(|_, claim| &claim.owner != id);
                }
            }
            self.handle_failure_in(failure, causes, host_input)?;
        }
        // Reports reach this boundary only after their effects committed.
        // Pausing the host neither rolls back nor rejects the operation.
        if self.paused_after_report.is_some() {
            return Err("simulation paused after non-rejecting diagnostic".into());
        }
        // An event that recorded its own stopping fault (a clock epoch the
        // device cannot accept) reports that fault, not a generic stop.
        if self.stopped {
            return Err(self.diagnostics.last().map_or_else(
                || "simulation stopped after violation".into(),
                |d| d.message.clone(),
            ));
        }
        Ok(())
    }
    fn execute(&mut self, event: Event) -> ExecutionResult<()> {
        match event {
            Event::RefreshBand { band, source } => {
                self.refresh_band = Some(band);
                let limit = self.duration_limit();
                for bound in self
                    .duration_bounds
                    .set_rate(self.now, band.multiplier(), limit)
                {
                    self.schedule_duration_audit(&bound)
                        .map_err(Failure::internal)?;
                }
                if self.refresh_accounting.is_some() {
                    self.refresh_rates.push((self.now, band.multiplier()));
                    // Re-project from the committed facts and band changes;
                    // a cache can lag a rebuild done elsewhere (ECC test).
                    let ledger = self
                        .project_refresh_accounting(self.now)?
                        .ok_or_else(|| Failure::internal("refresh accounting vanished"))?;
                    // The next deadline moves with the rate.
                    self.queue.retain(|_, e| !matches!(e, Event::RefreshAudit));
                    if let Some(deadline) = ledger.next_deadline() {
                        self.schedule(deadline.max(self.now), Region::Audit, Event::RefreshAudit)?;
                    }
                    self.refresh_accounting = Some(ledger);
                }
                self.observe(
                    "RefreshBandChanged",
                    "",
                    serde_json::json!({ "band": band, "source": source }).to_string(),
                    None,
                    None,
                );
                Ok(())
            }
            Event::PowerEntryCheck(issued) => {
                // Judge as a not-yet-claimed candidate, like the pin path.
                let (column, slots) = self.command_slots(&issued.command, issued.start)?;
                let claims: Vec<_> = slots
                    .iter()
                    .filter_map(|at| self.slots.remove(&(column, *at)).map(|c| (*at, c)))
                    .collect();
                let failure = self.power_entry_failure(&issued);
                for (at, claim) in claims {
                    self.slots.insert((column, at), claim);
                }
                match failure? {
                    Some(failure) => Err(failure),
                    None => Ok(()),
                }
            }
            Event::Batch(batch) | Event::PinBatch(batch) => self.accept_input(batch),
            Event::SampledInitialization { input, .. } => {
                let Command::Initialize { action } = &input.command else {
                    return Err(Failure::internal("non-initialization event"));
                };
                self.accept_initialization(&input, action, true)
            }
            Event::SampledPort { input, .. } => {
                let Command::TestPort { event } = &input.command else {
                    return Err(Failure::internal("non-port in wrapper region"));
                };
                self.accept_test_port(&input, event, true)
            }
            Event::EccReads(outcomes) => self.receive_ecc_reads(SimTime(self.now), &outcomes),
            Event::EcsCycles(cycles) => self.receive_ecs_cycles(SimTime(self.now), &cycles),
            Event::EcsScanDue { scan } => self.audit_ecs_scan(&scan).map_err(Failure::internal),
            Event::BackgroundDone { operation } => {
                if self
                    .contracts
                    .finish_background(&operation, SimTime(self.now), None)?
                {
                    self.observe("BackgroundCompleted", &operation, String::new(), None, None);
                }
                Ok(())
            }
            Event::EcsPeriod => {
                let config = self
                    .config
                    .raw()
                    .ecs
                    .as_ref()
                    .ok_or("internal ECS period without config")?;
                self.ecs.rollover(SimTime(self.now), config)?;
                self.sync_ecs_log();
                if let Some(next) = self.ecs.next_period() {
                    self.schedule(next.0, Region::Completion, Event::EcsPeriod)?;
                }
                self.observe(
                    "EcsCounterPeriod",
                    "ECS",
                    "current ERRCNT moved to previous; JESD238B.01 section 6.9.4".into(),
                    None,
                    None,
                );
                Ok(())
            }
            Event::SampledWrites { .. } | Event::SampledParities { .. } => Ok(()),
            Event::ClockEpoch { origin, period_fs } => {
                Ok(self.execute_clock_epoch(origin, period_fs)?)
            }
            Event::ClockStop { end, observed } => Ok(self.execute_clock_stop(end, observed)?),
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
            Event::DerrBoundary => self.update_derr().map_err(Failure::internal),
            Event::ChannelIdOutput => {
                if self.test_port.confirm_channel_id_output(SimTime(self.now)) {
                    self.observe(
                        "ChannelIdOutputChanged",
                        "",
                        serde_json::to_string(&self.test_port.channel_id_output)
                            .map_err(|e| e.to_string())?,
                        None,
                        None,
                    );
                }
                Ok(())
            }
            Event::DurationBoundDue { id } => {
                if let Some(bound) = self.duration_bounds.due(id, self.now) {
                    self.report_duration_bound(bound)
                        .map_err(Failure::internal)?;
                }
                Ok(())
            }
            Event::RefreshAudit => {
                let Some(accounting) = self.project_refresh_accounting(self.now)? else {
                    return Ok(());
                };
                let violations = accounting
                    .assess_deadlines(self.now)
                    .map_err(Failure::internal)?;
                if !violations.is_empty() {
                    return Err(Failure::refresh(violations));
                }
                if let Some(next) = accounting.next_deadline() {
                    self.schedule(next, Region::Audit, Event::RefreshAudit)
                        .map_err(Failure::internal)?;
                }
                Ok(())
            }
            Event::ObligationDue { operation, index } => {
                let plan = self.contracts.get(&operation).map_err(Failure::internal)?;
                let (address, write) = (plan.address, plan.is_write());
                let loopback = crate::loopback::enabled(plan.mode.mr7);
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
                    if loopback && write {
                        // Missing input never completes a MISR update.
                        let mr7 = self
                            .contracts
                            .get(&operation)
                            .map_err(Failure::internal)?
                            .mode
                            .mr7;
                        self.loopback_lose_write(&operation, address.pc, index, mr7);
                    }
                    return Ok(());
                }
                if obligation.parity.is_some() {
                    return self.complete_parity(&operation, index);
                }
                let input_evidence = obligation.input_evidence.clone();
                let supplied = self
                    .contracts
                    .fulfill(&operation, index, SimTime(self.now))?;
                // Read visibility remains beat-time memory lookup at the bound
                // row/address, independent of a subsequently closed bank.
                let mode = self
                    .contracts
                    .get(&operation)
                    .map_err(Failure::internal)?
                    .mode
                    .clone();
                if loopback {
                    // Section 6.8.2 h: in Register, MISR and LFSR
                    // Compare modes the WRITE parity logic stays active over
                    // the received (raw) lanes; elsewhere the write data, and
                    // with it the parity result, is not defined (X).
                    use crate::loopback::DwordMode;
                    if write
                        && mode.mr7 & 2 == 0
                        && matches!(
                            DwordMode::from_mr7(mode.mr7),
                            Some(DwordMode::Register | DwordMode::Misr | DwordMode::Compare)
                        )
                        && let Some(mut beat) = supplied
                    {
                        // Table 43: ECC counts only with MD on; SEV never
                        // (the MISR still takes every raw lane).
                        if mode.mr9.is_none_or(|m| m & 1 == 0) {
                            beat.metadata = None;
                        }
                        self.contracts
                            .capture_parity_data(&operation, index, beat, None);
                    }
                    return self
                        .commit_loopback_beat(&operation, index, write, supplied, address.pc, &mode)
                        .map_err(Failure::internal);
                }
                let md_enabled = mode.mr9.is_some_and(|m| m & 1 != 0);
                let ecc = if !write && self.config.raw().has(crate::config::Feature::OnDieEcc) {
                    if index == 0 && crate::ecc_test::enabled(mode.mr9) {
                        let result = self
                            .ecc_test
                            .resolve(&operation, self.ecc_reads.get(&operation))?;
                        self.ecc_reads.insert(operation.clone(), result);
                    }
                    if index == 0
                        && !crate::ecc_test::enabled(mode.mr9)
                        && let Some(config) = &self.config.raw().ecs
                        && let Some(outcome) = self.ecc_reads.get_mut(&operation)
                        && outcome.severity == crate::ecc::Severity::Ces
                    {
                        let threshold = self.ecs.threshold(address, config.threshold.value);
                        if outcome
                            .ces_above_threshold
                            .is_some_and(|supplied| supplied != threshold)
                        {
                            return Err(Failure::input(
                                "READ CEs threshold evidence contradicts modeled ECS counters",
                            ));
                        }
                        outcome.ces_above_threshold = Some(threshold);
                        outcome.source.push_str(
                            "; ECS current/previous ERRCNT > configured ERRTH, Tables 59/60",
                        );
                    }
                    Some(
                        self.ecc_reads
                            .entry(operation.clone())
                            .or_insert_with(|| crate::ecc::ReadOutcome::unavailable(&operation))
                            .clone(),
                    )
                } else {
                    None
                };
                let beat = if write {
                    let mut beat = supplied.ok_or_else(|| {
                        Failure::internal("internal: confirmed write without data")
                    })?;
                    beat.metadata = if md_enabled {
                        Some(beat.metadata.unwrap_or_default())
                    } else {
                        None
                    };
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
                    // Absent metadata (never with MD enabled) counts as both
                    // bits unknown.
                    if self.config.raw().has(crate::config::Feature::Metadata)
                        && evidence.metadata_samples.is_empty()
                    {
                        evidence.set_metadata_unknown(
                            if md_enabled {
                                beat.metadata.map_or(3, |m| u32::from(!m.known_mask & 3))
                            } else {
                                3
                            },
                            if md_enabled {
                                crate::data_trust::UnknownCause::InputUnknown {
                                    obligation: Some(ObligationRef {
                                        operation: operation.clone(),
                                        index,
                                    }),
                                }
                            } else {
                                crate::data_trust::UnknownCause::MetadataDisabled
                            },
                        );
                    }
                    evidence.protocol_failures = self
                        .contracts
                        .operation_failures(&operation)
                        .map_err(Failure::internal)?;
                    self.transfer_memory_mut(&operation)?
                        .write_with_evidence(address, index, beat, evidence)
                        .map_err(Failure::internal)?;
                    beat
                } else {
                    let array = if crate::ecc_test::enabled(mode.mr9) {
                        self.ecc_test.baseline(&operation)?
                    } else {
                        self.memory.read(address)[index as usize]
                    };
                    let mut beat = ecc
                        .as_ref()
                        .map_or(array, |outcome| outcome.beat(index, array));
                    beat.metadata = if md_enabled {
                        Some(beat.metadata.unwrap_or_default())
                    } else {
                        None
                    };
                    beat
                };
                let expected = if write {
                    None
                } else {
                    let (encoded, dbi) = self.read_dbi[usize::from(address.pc)]
                        .encode(beat, mode.mr0 & 1 != 0)
                        .map_err(Failure::internal)?;
                    Some(crate::data_parity::generate(
                        encoded,
                        (mode.mr0 & 1 != 0).then_some(dbi),
                    ))
                };
                self.contracts
                    .capture_parity_data(&operation, index, beat, expected);
                let mut evidence = self.transfer_memory(&operation)?.read_evidence(address)
                    [index as usize]
                    .clone();
                if let Some(outcome) = &ecc {
                    let result = self.ecc_evidence(&operation, outcome)?;
                    if outcome.severity != crate::ecc::Severity::Ne
                        || crate::ecc_test::enabled(mode.mr9)
                    {
                        let cause = crate::data_trust::UnknownCause::OnDieEcc {
                            operation: operation.clone(),
                            outcome: result.clone(),
                        };
                        evidence.unknown = if beat.known_mask == u32::MAX {
                            vec![]
                        } else {
                            vec![crate::data_trust::UnknownBits {
                                mask: !beat.known_mask,
                                cause: cause.clone(),
                            }]
                        };
                        evidence.metadata_samples.clear();
                        evidence.set_metadata_unknown(
                            u32::from(!beat.metadata.unwrap_or_default().known_mask & 3),
                            cause,
                        );
                    }
                    evidence.ecc = Some(result);
                }
                if !md_enabled {
                    evidence.metadata_unknown.clear();
                    evidence.metadata_samples.clear();
                } else if beat.metadata.is_some_and(|m| m.known_mask != 3)
                    && evidence.metadata_unknown.is_empty()
                {
                    evidence.set_metadata_unknown(
                        beat.metadata.map_or(3, |m| u32::from(!m.known_mask & 3)),
                        evidence
                            .unknown
                            .first()
                            .map_or(crate::data_trust::UnknownCause::Uninitialized, |u| {
                                u.cause.clone()
                            }),
                    );
                }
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
                )
                .data_evidence = Some(evidence);
                if let Some(outcome) = &ecc {
                    let enabled = mode.mr9.is_some_and(|m| m & 2 != 0);
                    let output = crate::ecc::SeverityOutput {
                        pc: address.pc,
                        index,
                        enabled,
                        value: outcome.pins(index, enabled),
                        outcome: self.ecc_evidence(&operation, outcome)?,
                        source: "JESD238B.01 section 6.9.5 Tables 59/60; MR9 OP1 (Table 21)".into(),
                    };
                    self.observe(
                        "ReadSeverityProduced",
                        &operation,
                        serde_json::to_string(&output)
                            .map_err(|e| Failure::internal(e.to_string()))?,
                        None,
                        Some(index),
                    );
                    if index == 7 {
                        self.ecc_reads.remove(&operation);
                    }
                }
                if write && md_enabled && beat.metadata.is_some_and(|m| m.known_mask != 3) {
                    self.report_unknown_metadata(
                        &operation,
                        index,
                        address,
                        beat.metadata.map_or(3, |m| !m.known_mask & 3),
                    )
                    .map_err(Failure::internal)?;
                }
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
                    self.contracts.bind_state_source(
                        crate::contracts::StateSubject::Bank(close.bank),
                        crate::contracts::FactRef {
                            operation: operation.clone(),
                            fact,
                        },
                    );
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
    fn accept_initialization(
        &mut self,
        input: &CommandInput,
        action: &crate::lifecycle::InitAction,
        physical: bool,
    ) -> ExecutionResult<()> {
        let (decision, prepared) =
            self.prepare_initialization(self.now, input, action, physical)?;
        if decision.status != crate::decision::DecisionStatus::Allowed {
            return Err(Failure::decision(decision));
        }
        let prepared = prepared
            .ok_or_else(|| Failure::internal("allowed initialization has no prepared successor"))?;
        let reference = prepared.fact.reference.clone();
        self.contracts
            .commit_control(prepared.fact)
            .map_err(Failure::internal)?;
        self.lifecycle = prepared.lifecycle;
        self.test_port = prepared.port;
        self.contracts
            .bind_state_source(crate::contracts::StateSubject::Lifecycle, reference.clone());
        if prepared.external_reset {
            // A chip reset copies the hard lane register into the shadow
            // (section 13.5.15) and satisfies a hard repair's reset, also
            // while HBM_RESET already holds the device in reset. A hard
            // store still in progress was rejected in preparation.
            self.lane_repair.settle(SimTime(self.now));
            self.lane_repair.pending = None;
            self.lane_repair.reset_required = false;
            self.lane_repair.reload_shadow();
            // Soft row repairs revert and unlock; the original rows were not
            // refreshed while mapped out (section 13.5.5). Hard and self
            // repair in progress were rejected in preparation.
            // Section 13.5.16: RESET_n and WRST_n both LOW re-enable a
            // disabled channel. RESET_n invalidates a running oscillator.
            if matches!(
                action,
                crate::lifecycle::InitAction::PowerStable { wrst_low: true, .. }
                    | crate::lifecycle::InitAction::FunctionalReset { wrst_low: true }
            ) || self.test_port.reset_asserted
            {
                self.test_port.disabled = false;
            }
            self.wosc.reset();
            self.non_bypass_loaded = false;
            // Loopback MISR contents are not defined after a reset; only
            // WRST_n disables the AWORD MISR modes (section 13.3.4).
            let aword_config = self.loopback.aword_config;
            self.loopback.wrapper_reset();
            if !matches!(
                action,
                crate::lifecycle::InitAction::PowerStable { wrst_low: true, .. }
                    | crate::lifecycle::InitAction::FunctionalReset { wrst_low: true }
            ) {
                self.loopback.aword_config = aword_config;
            }
            self.row_repair.settle(SimTime(self.now));
            for group in self.row_repair.chip_reset() {
                self.invalidate_row_group(group, "SOFT_REPAIR reverted by RESET_n", &input.id);
            }
        }
        if let Some(source) = prepared.reset_source {
            self.contracts.reset_state_sources(reference);
            self.reset_mission_state("device reset; docs/architecture.md reset fault policy");
            self.observe_reset_started(&input.id, source)?;
        }
        if matches!(action, crate::lifecycle::InitAction::Complete) {
            self.last_mission_at = Some(SimTime(self.now));
            self.start_refresh_accounting(self.now)?;
            self.synchronize_ecs_scan()?;
        }
        self.observe(
            "InitializationAction",
            &input.id,
            serde_json::to_string(action).map_err(|e| Failure::internal(e.to_string()))?,
            None,
            None,
        );
        self.observe(
            "InitializationStateChanged",
            &input.id,
            format!("{:?}", self.lifecycle.state()),
            None,
            None,
        );
        Ok(())
    }
    fn observe_reset_started(
        &mut self,
        id: &str,
        source: crate::lifecycle::ResetSource,
    ) -> ExecutionResult<()> {
        self.observe(
            "FunctionalResetStarted",
            id,
            serde_json::to_string(&source).map_err(|e| Failure::internal(e.to_string()))?,
            None,
            None,
        );
        Ok(())
    }
    fn reset_mission_state(&mut self, reason: &str) {
        self.registers = crate::registers::ModeRegisters::reset();
        self.read_dbi = Default::default();
        self.ecc_reads.clear();
        self.ecc_test = Default::default();
        // No reset result can revive a cancelled scan or its scheduled audit.
        self.cancel_ecs_scan(reason)
            .expect("serializable ECS cancellation");
        self.ecs = crate::ecs::EcsState::new();
        self.contracts.reset_ecs_assessment();
        self.sync_ecs_log();
        self.derr_windows.clear();
        self.reset_derr();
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
        self.wrapper_mode_update = None;
        self.refresh_rounds = Default::default();
        self.refresh_accounting = None;
        self.duration_bounds.cancel_all();
        self.ap_across_stop.clear();
        self.raa.clear();
        self.self_refresh_entered = None;
        self.self_refresh_exited = None;
        self.power_down_entered = None;
        self.power_down_exited = None;
        self.low_power_ck = None;
        self.low_power_restart = None;
        self.self_refresh_frequency_changed = false;
        self.memory = SparseMemory::default(); // Explicit reset fault policy: contents become unknown.
        self.queue.retain(|_, e| {
            matches!(
                e,
                Event::Batch(_)
                    | Event::SampledPort { .. }
                    | Event::SampledInitialization { .. }
                    | Event::ChannelIdOutput
                    // External environment evidence, not mission work.
                    | Event::RefreshBand { .. }
            )
        });
    }
    fn accept_test_port(
        &mut self,
        input: &CommandInput,
        event: &crate::ieee1500::PortEvent,
        ac_checked: bool,
    ) -> ExecutionResult<()> {
        let previous_output_deadline = self.test_port.channel_id_output.deadline;
        let (decision, prepared) = self.prepare_test_port(self.now, input, event, ac_checked)?;
        if decision.status != crate::decision::DecisionStatus::Allowed {
            return Err(Failure::decision(decision));
        }
        let prepared = prepared
            .ok_or_else(|| Failure::internal("allowed port event has no prepared successor"))?;
        self.contracts
            .commit_control(prepared.fact)
            .map_err(Failure::internal)?;
        self.test_port = prepared.port;
        self.lifecycle = prepared.lifecycle;
        // An EXTEST_RX capture stays open to bump changes until tHEXT.
        if matches!(
            event,
            crate::ieee1500::PortEvent::Rising {
                select_wir: false,
                capture: true,
                ..
            }
        ) && matches!(
            self.test_port.instruction,
            crate::ieee1500::Instruction::ExtestRx { .. }
        ) && self.test_port.selected()
            && !self.test_port.reset_asserted
        {
            self.boundary_capture_hold = self
                .config
                .raw()
                .extest
                .as_ref()
                .and_then(super::config::ExtestConfig::input_window)
                .map(|(_, hold)| SimTime(self.now.saturating_add(hold)));
        }
        let mut report = prepared.report;
        let reset_started = prepared.reset_started;
        let interrupted = prepared.interrupted;
        if let Some(lanes) = prepared.lanes {
            let started = lanes.pending != self.lane_repair.pending && lanes.pending.is_some();
            self.lane_repair = lanes;
            if started {
                self.observe(
                    "LaneRepairUpdated",
                    &input.id,
                    serde_json::to_string(&self.lane_repair)
                        .map_err(|e| Failure::internal(e.to_string()))?,
                    None,
                    None,
                );
            }
        }
        if let Some(rows) = prepared.rows {
            let changed = rows.state != self.row_repair;
            self.row_repair = rows.state;
            for (group, cause) in rows.invalidate {
                self.invalidate_row_group(group, cause, &input.id);
            }
            if changed {
                self.observe(
                    "RowRepairUpdated",
                    &input.id,
                    serde_json::to_string(&self.row_repair)
                        .map_err(|e| Failure::internal(e.to_string()))?,
                    None,
                    None,
                );
            }
        }
        self.wosc = prepared.misc.wosc;
        self.non_bypass_loaded = prepared.misc.non_bypass_loaded;
        if prepared.misc.disable {
            self.observe(
                "ChannelDisabled",
                &input.id,
                "CHANNEL_DISABLE: AWORD/DWORD buffers off, WSO LOW; section 13.5.16".into(),
                None,
                None,
            );
        }
        if let Some(loopback) = prepared.loopback {
            if loopback.memory_loss {
                self.memory.invalidate_for_ieee1500(
                    "AWORD_MISR_CONFIG",
                    &input.id,
                    SimTime(self.now),
                );
            }
            if loopback.state != self.loopback {
                self.loopback = loopback.state;
                self.observe(
                    "LoopbackUpdated",
                    &input.id,
                    serde_json::to_string(&self.loopback)
                        .map_err(|e| Failure::internal(e.to_string()))?,
                    None,
                    None,
                );
            }
        }
        if let Some(prepared) = prepared.modes {
            let before = self.registers.values();
            self.apply_prepared(prepared).map_err(Failure::internal)?;
            let delay = self
                .config
                .raw()
                .mode_register_port
                .as_ref()
                .ok_or_else(|| {
                    Failure::internal(
                        "mode registers set through a wrapper the profile does not declare",
                    )
                })?
                .update_delay
                .value;
            self.lifecycle.record_wrapper_origin(
                self.now,
                delay,
                crate::contracts::FactRef {
                    operation: input.id.clone(),
                    fact: FactKey::ModeProgramming,
                },
            );
            self.wrapper_mode_update = Some(crate::registers::ProgrammingEvent {
                operation: input.id.clone(),
                start: SimTime(self.now),
                applied_at: SimTime(self.now),
            });
            let update = crate::registers::WrapperModeUpdate {
                before,
                after: self.registers.values(),
                update_delay_fs: delay,
            };
            self.observe(
                "ModeRegistersUpdated",
                &input.id,
                serde_json::to_string(&update).map_err(|e| Failure::internal(e.to_string()))?,
                None,
                None,
            );
        }
        if reset_started {
            self.contracts
                .reset_state_sources(crate::contracts::FactRef {
                    operation: input.id.clone(),
                    fact: FactKey::TestPortAction,
                });
            self.reset_mission_state(
                "HBM_RESET; JESD238B.01 section 13.5.3; docs/architecture.md reset policy",
            );
            // HBM_RESET is a functional reset (13.5.3) and reloads the
            // shadow; a hard repair's reset must still be RESET_n (Table 133
            // note 4 names it), so `reset_required` stays.
            self.lane_repair.reload_shadow();
            self.wosc.hbm_reset();
            // A RESET reverts soft row repairs (section 13.5.5); a locked
            // one is released only by RESET_n or a power cycle (design
            // decision #20). The reset requirement of Table 133 note 4 stays.
            let (kept, reverted): (Vec<_>, Vec<_>) = std::mem::take(&mut self.row_repair.soft)
                .into_iter()
                .partition(|s| s.locked);
            self.row_repair.soft = kept;
            for soft in reverted {
                self.invalidate_row_group(
                    soft.group,
                    "SOFT_REPAIR reverted by HBM_RESET",
                    &input.id,
                );
            }
            // A soft mapping left unknown by WRST_n may revert now, or (if
            // locked) not; it stays unknown until RESET_n.
            for group in self.row_repair.soft_unknown.clone() {
                self.invalidate_row_group(group, "unknown SOFT_REPAIR at HBM_RESET", &input.id);
            }
            self.observe_reset_started(&input.id, crate::lifecycle::ResetSource::HbmReset)?;
        }
        if matches!(
            self.test_port.instruction,
            crate::ieee1500::Instruction::EcsErrorLog { .. }
        ) && self.test_port.selected()
            && matches!(
                event,
                crate::ieee1500::PortEvent::Rising {
                    select_wir: false,
                    capture: true,
                    ..
                }
            )
            && self.registers.read(8)?.is_some_and(|v| v & 4 != 0)
            && !self.test_port.reset_asserted
        {
            self.ecs.clear_captured(self.test_port.captured_ecs_valid());
            self.sync_ecs_log();
        }
        report.state = self.test_port.clone();
        if report.destructive {
            self.ecc_reads.clear();
            self.ecc_test = Default::default();
            self.cancel_ecs_scan("destructive IEEE1500 access")?;
            self.ecs.invalidate();
            self.sync_ecs_log();
            let instruction = self
                .test_port
                .reset_required
                .as_ref()
                .expect("destructive instruction origin")
                .instruction
                .clone();
            if instruction == "MBIST" {
                self.memory
                    .invalidate_for_mbist(&input.id, SimTime(self.now));
            } else {
                self.memory
                    .invalidate_for_ieee1500(&instruction, &input.id, SimTime(self.now));
            }
            let reason = format!(
                "{instruction}: interface state and memory undefined; JESD238B.01 Table 133"
            );
            for id in self.contracts.cancel_pending(SimTime(self.now), &reason) {
                self.observe(
                        "OperationCancelled",
                        &id,
                        format!("{instruction} invalidates unfinished mission-mode work; JESD238B.01 Table 133"),
                        None,
                        None,
                    );
            }
            self.queue.retain(|_, event| {
                matches!(
                    event,
                    Event::Batch(_)
                        | Event::SampledPort { .. }
                        | Event::SampledInitialization { .. }
                        | Event::ChannelIdOutput
                        | Event::RefreshBand { .. }
                )
            });
            self.derr_windows.clear();
            if self.config.raw().data_parity.is_some() && instruction != "CHANNEL_ID" {
                self.drive_derr(
                    crate::pins::Logic::X,
                    "IEEE1500 destructive instruction; interface undefined; Table 133",
                );
            } else {
                self.reset_derr();
            }
            self.refresh_accounting = None;
            self.duration_bounds.cancel_all();
            self.ap_across_stop.clear();
            self.raa.clear();
        }
        if let Some(deadline) = self.test_port.channel_id_output.deadline
            && previous_output_deadline != Some(deadline)
        {
            self.schedule(deadline.0, Region::Completion, Event::ChannelIdOutput)?;
        }
        self.observe(
            "TestPortEvent",
            &input.id,
            serde_json::to_string(&report).map_err(|e| e.to_string())?,
            None,
            None,
        );
        // Reported after the reset and its consequences committed: a stop
        // keeps the reset state, never the old WIR.
        for interruption in interrupted {
            self.report_repair_interruption(&input.id, interruption)?;
        }
        Ok(())
    }
    /// 9 x base tREFI (Table 93 tRAS(max)/tPD(max)); None without a declared
    /// tREFI.
    fn duration_limit(&self) -> Option<u64> {
        self.config
            .raw()
            .refresh_accounting
            .as_ref()
            .and_then(|c| c.interval.value.checked_mul(9))
    }
    fn schedule_duration_audit(
        &mut self,
        bound: &crate::duration_bounds::DurationBound,
    ) -> Result<()> {
        if let Some(deadline) = bound.deadline {
            // The bound may be met exactly at the deadline; one fs later it
            // has failed whatever arrives afterwards.
            let due = deadline.0.checked_add(1).ok_or("duration bound overflow")?;
            self.schedule(
                due.max(self.now),
                Region::Audit,
                Event::DurationBoundDue { id: bound.id },
            )?;
        }
        Ok(())
    }
    fn start_duration_bound(
        &mut self,
        kind: crate::duration_bounds::BoundKind,
        origin: &str,
        at: u64,
    ) -> Result<()> {
        let rate = self
            .refresh_band
            .map_or(1, super::thermal::RefreshBand::multiplier);
        let limit = self.duration_limit();
        if let Some(bound) = self.duration_bounds.start(kind, origin, at, rate, limit) {
            self.schedule_duration_audit(&bound)?;
        }
        Ok(())
    }
    fn end_duration_bound(
        &mut self,
        kind: crate::duration_bounds::BoundKind,
        at: u64,
    ) -> Result<()> {
        if let Some(late) = self.duration_bounds.end(kind, at) {
            self.report_duration_bound(late)?;
        }
        Ok(())
    }
    /// A tRAS(max)/tPD(max) bound expired. Only the obligation fails: the
    /// standard defines no data consequence, so none is invented.
    fn report_duration_bound(
        &mut self,
        bound: crate::duration_bounds::DurationBound,
    ) -> Result<()> {
        let strict = self.config.raw().violation_policy == ViolationPolicy::StrictStop;
        let host_action = if strict {
            HostAction::Stop
        } else {
            HostAction::Continue
        };
        self.stopped |= strict;
        let (rule, what) = match bound.kind {
            crate::duration_bounds::BoundKind::RowOpen(_) => ("tRAS(max)", "row open"),
            crate::duration_bounds::BoundKind::PowerDown => ("tPD(max)", "power-down"),
        };
        let deadline = bound.deadline.map_or(0, |d| d.0);
        let message = format!(
            "{what} from {} fs ({:?}) not ended by {deadline} fs; {rule} = 9 x tREFI",
            bound.started.0, bound.kind
        );
        let mut limit = crate::contracts::RuleRef::new(rule, "JESD238B.01 Table 93 (9 x tREFI)");
        if let Some(config) = &self.config.raw().refresh_accounting {
            limit.parameters.push(crate::contracts::ParameterBinding {
                name: "tREFI".into(),
                value: config.interval.value,
                unit: config.interval.unit,
                origin: crate::contracts::ParameterOrigin::Profile {
                    field: "refresh_accounting.interval".into(),
                    evidence: Some(config.interval.evidence.clone()),
                },
            });
        }
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(),
            id: 0,
            at: SimTime(self.now),
            kind: DiagnosticKind::ExternalObligationFailed,
            causes: vec![Cause::Command {
                operation: bound.origin.clone(),
                start: bound.started,
            }],
            rules: vec![
                limit,
                crate::contracts::RuleRef::new(
                    "model.duration-bound",
                    "docs/profiles-and-adaptation.md: the bound accrues base tREFI at the Table 44 rate in force; only the obligation fails, no data consequence",
                ),
            ],
            evidence_complete: true,
            evidence_limit: None,
            timing: vec![],
            decision: None,
            consequence: DeviceConsequence::DurationLimitExceeded(bound),
            host_action,
            message: message.clone(),
        })?;
        self.observe("Violation", "", message, None, None);
        Ok(())
    }
    /// An asynchronous WRST_n LOW cut a repair's minimum time or a running
    /// self repair short. The reset already executed; host policy decides
    /// whether to stop (StrictStop) or continue with the unknowns.
    fn report_repair_interruption(
        &mut self,
        reset: &str,
        interruption: crate::response::RepairInterruption,
    ) -> Result<()> {
        use crate::response::InterruptedRepair as R;
        let strict = self.config.raw().violation_policy == ViolationPolicy::StrictStop;
        let host_action = if strict {
            HostAction::Stop
        } else {
            HostAction::Continue
        };
        self.stopped |= strict;
        let (rule, source) = match interruption.repair {
            R::SoftRow => ("tSREP", "JESD238B.01 Table 134 note 9"),
            R::HardRow => ("tHREP", "JESD238B.01 Table 134 note 10"),
            R::SoftLane => ("tSLREP", "JESD238B.01 section 13.5.15; Table 134 note 17"),
            R::HardLane => ("tHLREP", "JESD238B.01 section 13.5.15; Table 134 note 18"),
            R::SelfRepair => ("SELF_REP kept in WIR", "JESD238B.01 section 6.12; Table 67"),
        };
        let message = format!(
            "WRST_n LOW at {} fs interrupted {:?} before {} fs; {}",
            self.now, interruption.repair, interruption.cancelled_until.0, interruption.detail
        );
        self.record_diagnostic(Diagnostic {
            schema: DIAGNOSTIC_SCHEMA.into(),
            id: 0,
            at: SimTime(self.now),
            kind: DiagnosticKind::ExternalObligationFailed,
            causes: vec![
                Cause::Fact(interruption.origin.clone()),
                Cause::Fact(crate::contracts::FactRef {
                    operation: reset.into(),
                    fact: FactKey::TestPortAction,
                }),
            ],
            rules: vec![
                crate::contracts::RuleRef::new(rule, source),
                crate::contracts::RuleRef::new("WRST_n asynchronous reset", "JESD238B.01 Table 106"),
                crate::contracts::RuleRef::new(
                    "model.repair.interrupted",
                    "docs/architecture.md: the reset executes; the repair's outcome is unknown and never completes",
                ),
            ],
            evidence_complete: true,
            evidence_limit: None,
            timing: vec![],
            decision: None,
            consequence: DeviceConsequence::RepairInterrupted(interruption),
            host_action,
            message: message.clone(),
        })?;
        self.observe("Violation", "", message, None, None);
        Ok(())
    }
    fn accept_input(&mut self, batch: InputBatch) -> ExecutionResult<()> {
        if batch
            .commands
            .iter()
            .any(|i| matches!(i.command, Command::TestPort { .. }))
        {
            if batch.commands.len() != 1
                || !batch.writes.is_empty()
                || !batch.parities.is_empty()
                || !batch.ecs_cycles.is_empty()
                || !batch.ecc_reads.is_empty()
            {
                return Err("normalized IEEE1500 event requires its own timestamp batch".into());
            }
            let input = &batch.commands[0];
            let Command::TestPort { event } = &input.command else {
                unreachable!()
            };
            return self.accept_test_port(input, event, false);
        }
        if batch
            .commands
            .iter()
            .any(|i| matches!(i.command, Command::AwordLoopbackCycle { .. }))
        {
            if batch.commands.len() != 1
                || !batch.writes.is_empty()
                || !batch.parities.is_empty()
                || !batch.ecs_cycles.is_empty()
                || !batch.ecc_reads.is_empty()
            {
                return Err(
                    "normalized AWORD loopback cycle requires its own timestamp batch".into(),
                );
            }
            let input = &batch.commands[0];
            let Command::AwordLoopbackCycle { rise, fall } = &input.command else {
                unreachable!()
            };
            if !self.loopback.aword_config.enabled {
                return Err(
                    "AWORD loopback cycle while the AWORD MISR modes are disabled; section 6.8.2 b"
                        .into(),
                );
            }
            let lanes = |v: &Vec<crate::pins::Logic>| -> ExecutionResult<[crate::pins::Logic; 19]> {
                v.as_slice().try_into().map_err(|_| {
                    Failure::from("AWORD loopback cycle needs 19 lanes; Table 117".to_string())
                })
            };
            let (rise, fall) = (lanes(rise)?, lanes(fall)?);
            self.loopback_aword_cycle(SimTime(self.now), rise, fall);
            self.observe(
                "AwordLoopbackCycle",
                &input.id,
                serde_json::to_string(&self.loopback.aword)
                    .map_err(|e| Failure::internal(e.to_string()))?,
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
            if batch.commands.len() != 1
                || !batch.writes.is_empty()
                || !batch.parities.is_empty()
                || !batch.ecs_cycles.is_empty()
                || !batch.ecc_reads.is_empty()
            {
                return Err("initialization control must have its own timestamp batch".into());
            }
            let input = &batch.commands[0];
            let Command::Initialize { action } = &input.command else {
                unreachable!()
            };
            return self.accept_initialization(input, action, false);
        }
        if batch
            .commands
            .iter()
            .any(|i| matches!(i.command, Command::ModeRegisterSet { .. }))
            && batch.commands.iter().any(|i| {
                !matches!(i.command, Command::ModeRegisterSet { .. } | Command::RowNop)
                    && !self.ignores_rfm(&i.command)
            })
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
            let issued = self.issued_at(self.now, input);
            if crate::loopback::enabled(issued.mr7)
                && self.lifecycle.state() != crate::lifecycle::InitState::Ready
                && matches!(
                    input.command,
                    Command::Read { .. }
                        | Command::Write { .. }
                        | Command::ReadAuto { .. }
                        | Command::WriteAuto { .. }
                )
            {
                decision.coverage.unsupported_command = true;
                decision.blockers.push(crate::decision::Blocker {
                    facts: vec![],
                    status: crate::decision::DecisionStatus::Unsupported,
                    scope: crate::contracts::Scope::Channel,
                    rule: crate::contracts::RuleRef::new(
                        "DWORD loopback during initialization",
                        "JESD238B.01 section 6.8.2 c",
                    ),
                    at: SimTime(self.now),
                    conditional_earliest_start: None,
                    evidence: crate::decision::Evidence::References(vec![]),
                    detail: "initialization-time DWORD loopback is not modeled".into(),
                });
            }
            self.assess_lifecycle(&issued, &mut decision);
            self.assess_bus(&self.issued_at(self.now, input), false, &mut decision)?;
            decision.finish();
            if decision.status != crate::decision::DecisionStatus::Allowed {
                return Err(Failure::decision(decision));
            }
        }
        let mut claimed = BTreeMap::new();
        let mut slots = vec![];
        for input in &batch.commands {
            let (column, edges) = self.command_slots(&input.command, self.now)?;
            for at in &edges {
                let owner = self
                    .slots
                    .get(&(column, *at))
                    .map(|claim| claim.owner.clone())
                    .or_else(|| claimed.get(&(column, *at)).cloned());
                if let Some(owner) = owner {
                    return Err(Failure::conflict(
                        format!(
                            "shared R/C command slot conflict: {} and {} at_fs={}",
                            input.id, owner, at
                        ),
                        vec![crate::contracts::RuleRef::new(
                            "shared R/C command slot conflict",
                            "JESD238B.01 Tables 29,30; Figure 18",
                        )],
                        vec![
                            crate::transaction::receipt(&input.id),
                            crate::transaction::receipt(&owner),
                        ],
                        vec![],
                    ));
                }
                claimed.insert((column, *at), input.id.clone());
            }
            slots.push((column, edges));
        }
        self.check_input_peers(&batch.commands)?;
        for (input, (column, slots)) in batch.commands.into_iter().zip(slots) {
            let complete = *slots.last().ok_or("internal: command without slots")?;
            let issued = self.issued_at(self.now, &input);
            for slot in slots {
                self.slots.insert(
                    (column, slot),
                    SlotClaim {
                        owner: input.id.clone(),
                        row_nop: matches!(issued.command, Command::RowNop),
                    },
                );
            }
            if matches!(
                issued.command,
                Command::PowerDownEnter | Command::SelfRefreshEnter
            ) && self.power_down_entered.is_none()
                && self.self_refresh_entered.is_none()
            {
                self.schedule(
                    self.now,
                    Region::Release,
                    Event::PowerEntryCheck(issued.clone()),
                )?;
            }
            self.schedule(complete, Region::Evaluate, Event::Decode(issued))?;
        }
        Ok(())
    }
    fn compile_column(&self, issued: &Issued, row: u32, automatic: bool) -> Result<OperationPlan> {
        let (bank, column, write) = match issued.command {
            Command::Read { bank, column } => (bank, column, false),
            Command::Write { bank, column } => (bank, column, true),
            _ => return Err("not a column data operation".into()),
        };
        if (crate::data_parity::enabled(issued.mr0, write)
            || (self.config.raw().has(crate::config::Feature::Metadata)
                || self.config.raw().has(crate::config::Feature::OnDieEcc)))
            && issued.mr9.is_none()
        {
            return Err("data/metadata interface requires explicitly initialized MR9".into());
        }
        if crate::ecc_test::enabled(issued.mr9) && automatic {
            return Err("ECC test permits only plain WR/RD; no AP".into());
        }
        let activation_reference = self.history.iter().rev().find_map(|p| match p.command {
            Command::Activate { bank: b, .. } if b == bank => {
                Some((p.id.clone(), SimTime(p.start)))
            }
            _ => None,
        });
        let activation = activation_reference
            .as_ref()
            .map(|(_, at)| Self::add(at.0, self.ck()))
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
                activation_origin: activation_reference,
                mode: ModeSnapshot {
                    mr0: issued.mr0,
                    mr7: issued.mr7,
                    mr9: issued.mr9,
                    parameters: issued.mode_parameters.clone(),
                    ck_fs: self.ck(),
                    clock_epoch: self.clock_epoch,
                    ck_origin_fs: self.config.raw().ck_origin_fs,
                    pl_cycles: issued.parity_latency,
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
        let ignored = self.ignores_rfm(&input.command);
        Issued {
            parity_latency: self.registers.parity_latency().unwrap_or(0),
            mr0: self.registers.read(0).ok().flatten().unwrap_or(0),
            mr7: self.registers.read(7).ok().flatten().unwrap_or(0),
            mr9: self.registers.read(9).ok().flatten(),
            mr8: self.registers.read(8).ok().flatten(),
            received_command: ignored.then(|| input.command.clone()),
            mode_parameters: self.registers.column_parameters(&self.config),
            id: input.id.clone(),
            start: at,
            command: if ignored {
                Command::RowNop
            } else {
                input.command.clone()
            },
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
        if !self.grid().on(start, edge) {
            return Err("command on invalid CK edge".into());
        }
        // Table 30: ACT spans R/F/R; PDE and SRE (and the PDE hold) span R/F
        // with CNOP, like the column commands; the rest one edge.
        let count = if matches!(command, Command::Activate { .. }) {
            3
        } else if column
            || matches!(
                command,
                Command::PowerDownEnter | Command::SelfRefreshEnter | Command::SelfRefreshHold
            )
        {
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
        if (crate::ecc_test::enabled(issued.mr9) || crate::loopback::enabled(issued.mr7))
            && matches!(issued.command, Command::Read { .. } | Command::Write { .. })
        {
            return Ok(contract);
        }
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
            Command::RefreshBank { .. }
            | Command::RefreshAll { .. }
            | Command::RefreshManagementBank { .. }
            | Command::RefreshManagementAll { .. } => {
                let config = self
                    .config
                    .raw()
                    .refresh
                    .as_ref()
                    .ok_or("refresh not enabled")?;
                let duration = if matches!(
                    issued.command,
                    Command::RefreshAll { .. } | Command::RefreshManagementAll { .. }
                ) {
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
                        self.grid(),
                        "PRE recovery",
                        "JESD238B.01 Table 33; section 6.3.2.4; Figure 44",
                    )
                })
                .collect()),
            Command::PowerDownEnter => Ok(vec![crate::column_plan::power_down_requirement(
                issued.start,
            )]),
            Command::ModeRegisterSet { address, value } => {
                let mut requirements = vec![crate::contracts::Requirement {
                    capability: crate::contracts::Capability::ProgramModeRegister,
                    target: None,
                    at: SimTime(issued.start),
                    edge: crate::contracts::Edge::Rising,
                    forecast: false,
                    evidence: crate::contracts::RuleRef::new(
                        "MRS.data-recovery",
                        "JESD238B.01 section 6.3.3.4; Table 93",
                    ),
                }];
                if address == 0 && issued.mr0 & 0x20 != 0 && value & 0x20 == 0 {
                    requirements.push(crate::contracts::Requirement {
                        capability: crate::contracts::Capability::DisableWriteParity,
                        target: None,
                        at: SimTime(issued.start),
                        edge: crate::contracts::Edge::Rising,
                        forecast: false,
                        evidence: crate::contracts::RuleRef::new(
                            "WPAR.disable",
                            "JESD238B.01 section 6.4.2",
                        ),
                    });
                }
                Ok(requirements)
            }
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
                            parity_latency: self.registers.parity_latency().unwrap_or(0),
                            mr0: self.registers.read(0).ok().flatten().unwrap_or(0),
                            mr7: self.registers.read(7).ok().flatten().unwrap_or(0),
                            mr9: self.registers.read(9).ok().flatten(),
                            mr8: self.registers.read(8).ok().flatten(),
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
            let evaluation = peers.evaluate(
                &issued.id,
                SimTime(issued.start),
                SimTime(self.now),
                &requirements,
                claims,
                data[index].as_ref(),
            )?;
            if let Err(message) = evaluation.require_allowed() {
                // The producers are facts peers would create; their receipts
                // and both rules are the resolvable explanation.
                let mut rules = vec![];
                let mut facts = vec![crate::transaction::receipt(&issued.id)];
                for blocker in &evaluation.blockers {
                    for rule in [&blocker.rule, &blocker.producer_rule] {
                        if !rules.contains(rule) {
                            rules.push(rule.clone());
                        }
                    }
                    let peer = crate::transaction::receipt(&blocker.producer.operation);
                    if !facts.contains(&peer) {
                        facts.push(peer);
                    }
                }
                let proposed = evaluation
                    .blockers
                    .iter()
                    .map(|b| b.producer.clone())
                    .collect();
                return Err(Failure::conflict(message, rules, facts, proposed));
            }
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
                    let row = if crate::ecc_test::enabled(issued.mr9)
                        || crate::loopback::enabled(issued.mr7)
                    {
                        0
                    } else if let BankState::Active { row } = self.bank(bank) {
                        row
                    } else {
                        return Err("READ/WRITE requires active bank".into());
                    };
                    // This is only an input consistency preview. It registers
                    // no facts/IDs/events; the decoded operation owns its plan.
                    Some(self.compile_column(
                        issued,
                        row,
                        self.auto_ids.contains(&issued.id) && !crate::ecc_test::enabled(issued.mr9),
                    )?)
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
        self.queue
            .next_sequence()
            .checked_add(count)
            .ok_or_else(|| Failure::internal("event sequence overflow"))?;
        for (issued, prepared) in commands.into_iter().zip(prepared) {
            self.apply_prepared(prepared).map_err(Failure::internal)?;
            let command = if let Some(received) = issued.received_command {
                received
            } else if self.auto_ids.contains(&issued.id) {
                match issued.command {
                    Command::Read { bank, column } => Command::ReadAuto { bank, column },
                    Command::Write { bank, column } => Command::WriteAuto { bank, column },
                    other => other,
                }
            } else {
                issued.command
            };
            self.observe("CommandCommitted", &issued.id, String::new(), None, None)
                .command = Some(CommandRecord {
                command,
                start: SimTime(issued.start),
                read_latency_cycles: issued.read_latency,
                write_latency_cycles: issued.write_latency,
            });
        }
        Ok(())
    }
    fn apply_prepared(&mut self, prepared: PreparedCommand) -> Result<()> {
        for fact in prepared.control_facts {
            if let crate::contracts::ControlEvent::ModeProgramming { values, .. } = &fact.event {
                for (address, value) in values {
                    self.contracts.bind_state_source(
                        crate::contracts::StateSubject::Mode(*address),
                        fact.reference.clone(),
                    );
                    // Section 13.1.1: MR8 OP0 locks the DA port until power-off.
                    if *address == 8 && *value & 1 != 0 {
                        self.da_locked = true;
                    }
                    // Table 18: with loopback enabled, OP[5:3]=000 presets the
                    // DWORD MISR and clears the DWORD sticky bits.
                    if *address == 7 && crate::loopback::enabled(*value) && (*value >> 3) & 7 == 0 {
                        self.loopback.dword_preset();
                    }
                }
            }
            self.contracts.commit_control(fact)?;
        }
        let background = prepared.background;
        let background_exit = prepared.background_exit;
        if prepared.ecs_reset {
            self.ecs.reset_logs();
            self.sync_ecs_log();
            self.observe(
                "EcsLogReset",
                "ECS",
                "MR9 OP7 self-clearing reset of address/type logs; ERRCNT retained; Table 55"
                    .into(),
                None,
                None,
            );
        }
        if let Some(test) = prepared.ecc_test {
            self.ecc_test = test;
        }
        if let Some(operation) = prepared.ecc_test_entry {
            self.ecc_test.enter();
            self.memory
                .invalidate_for_ecc_test(&operation, SimTime(self.now));
            self.observe("EccEngineTestEntered",&operation,
                "array retention not guaranteed; project digital policy invalidates array certainty; JESD238B.01 section 6.9.6".into(),None,None);
        }
        if let Some(raa) = prepared.raa {
            if let Some(reference) = &prepared.source {
                let before: BTreeMap<_, _> = self.raa.nonzero_banks().collect();
                let after: BTreeMap<_, _> = raa.nonzero_banks().collect();
                for bank in before.keys().chain(after.keys()) {
                    if before.get(bank) != after.get(bank) {
                        self.contracts.bind_state_source(
                            crate::contracts::StateSubject::Raa(*bank),
                            reference.clone(),
                        );
                    }
                }
            }
            self.raa = raa;
        }
        if let Some(reference) = &prepared.source {
            for (bank, _) in &prepared.banks {
                self.contracts.bind_state_source(
                    crate::contracts::StateSubject::Bank(*bank),
                    reference.clone(),
                );
            }
            for subject in &prepared.source_subjects {
                self.contracts
                    .bind_state_source(*subject, reference.clone());
            }
        }
        let origin = prepared
            .source
            .as_ref()
            .map_or_else(String::new, |r| r.operation.clone());
        for (bank, state) in &prepared.banks {
            let kind = crate::duration_bounds::BoundKind::RowOpen(*bank);
            match state {
                BankState::Active { .. } => self.start_duration_bound(kind, &origin, self.now)?,
                BankState::Precharging { .. } => self.end_duration_bound(kind, self.now)?,
                _ => {}
            }
        }
        self.banks.extend(prepared.banks);
        if let Some(value) = prepared.registers {
            self.read_dbi = Default::default();
            if !prepared.retain_ecc_outcomes {
                self.ecc_reads.clear();
            }
            self.registers = value;
            if self.da_locked {
                self.registers.keep_da_lockout();
            }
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
            let kind = crate::duration_bounds::BoundKind::PowerDown;
            match (entered, exited) {
                (_, Some(at)) => self.end_duration_bound(kind, at)?,
                (Some(at), None) => self.start_duration_bound(kind, &origin, at)?,
                _ => {}
            }
            if let Some(reference) = &prepared.source {
                self.contracts.bind_state_source(
                    crate::contracts::StateSubject::PowerDown,
                    reference.clone(),
                );
            }
            if entered.is_some() {
                self.low_power_ck = Some(self.ck());
                self.low_power_restart = None;
            }
            if exited.is_some() {
                self.power_down_exit_ck = Some(self.ck());
            }
            self.power_down_entered = entered;
            self.power_down_exited = exited;
        }
        if let Some((entered, exited)) = prepared.self_refresh {
            if let Some(reference) = &prepared.source {
                self.contracts.bind_state_source(
                    crate::contracts::StateSubject::SelfRefresh,
                    reference.clone(),
                );
            }
            if entered.is_some() {
                self.low_power_ck = Some(self.ck());
                self.low_power_restart = None;
                self.self_refresh_frequency_changed = false;
            }
            if exited.is_some() {
                self.self_refresh_exit_ck = Some(self.ck());
                // Section 6.2.1.1: Self Refresh exit resets the
                // internal READ DBIac state to LOW.
                self.read_dbi = Default::default();
            }
            self.self_refresh_entered = entered;
            self.self_refresh_exited = exited;
        }
        if prepared.discard_refresh_audits {
            self.queue.retain(|_, e| !matches!(e, Event::RefreshAudit));
        }
        if let Some(plan) = prepared.data {
            if plan.is_write() {
                self.read_dbi[usize::from(plan.address.pc)] = Default::default();
                if plan.mode.mr0 & 0x20 != 0 {
                    // tPARDQ (n nCK + analog, note 26) and the 1 nCK DERR
                    // pulse bind the WRITE's own tCK.
                    let p =
                        self.config.raw().data_parity.as_ref().ok_or(
                            "internal: WRITE parity enabled without a data_parity profile",
                        )?;
                    let ck = plan.mode.ck_fs;
                    let delay = crate::config::parity_delay_at(
                        p.report_delay_cycles,
                        p.report_delay.value,
                        ck,
                    )?;
                    for group in 0..2 {
                        let start = Self::add(
                            plan.fact(FactKey::ParityStart).at.0,
                            Self::add(u64::from(group) * ck, delay)?,
                        )?;
                        let end = Self::add(start, ck)?;
                        self.derr_windows
                            .insert((plan.id.clone(), group), (start, end));
                        self.schedule(start, Region::Audit, Event::DerrBoundary)?;
                        self.schedule(end, Region::Audit, Event::DerrBoundary)?;
                    }
                }
            }
            self.contracts.commit(plan)?;
        }
        for (at, phase, event) in prepared.events {
            self.schedule(at, phase, event)?;
        }
        if prepared
            .history
            .iter()
            .any(|i| !matches!(i.command, Command::RowNop | Command::ColumnNop))
        {
            self.last_mission_at = Some(SimTime(self.now));
        }
        self.history.extend(prepared.history);
        self.observations.extend(prepared.observations);
        let background_changed = background.is_some() || background_exit.is_some();
        if let Some(fact) = background {
            self.contracts.commit_background(fact.clone())?;
            self.observe(
                "BackgroundStarted",
                &fact.operation,
                serde_json::to_string(&fact).map_err(|e| e.to_string())?,
                None,
                None,
            );
        }
        if let Some((operation, exit, at)) = background_exit {
            self.contracts
                .finish_background(&operation, at, Some(exit))?;
            self.observe("BackgroundCompleted", &operation, String::new(), None, None);
        }
        if background_changed {
            self.queue
                .retain(|_, event| !matches!(event, Event::RefreshAudit));
            if let Some(accounting) = self.project_refresh_accounting(self.now)?
                && let Some(next) = accounting.next_deadline()
            {
                self.schedule(next, Region::Audit, Event::RefreshAudit)?;
            }
        }
        self.synchronize_ecs_scan()?;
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
                let row = if crate::ecc_test::enabled(self.registers.read(9)?) {
                    0
                } else if let BankState::Active { row } = self.bank(bank) {
                    row
                } else {
                    return Err("READ/WRITE requires active bank".into());
                };
                Some(
                    self.compile_column(
                        &Issued {
                            parity_latency: self.registers.parity_latency().unwrap_or(0),
                            mr0: self.registers.read(0).ok().flatten().unwrap_or(0),
                            mr7: self.registers.read(7).ok().flatten().unwrap_or(0),
                            mr9: self.registers.read(9).ok().flatten(),
                            mr8: self.registers.read(8).ok().flatten(),
                            received_command: None,
                            id: input.id.clone(),
                            mode_parameters: self.registers.column_parameters(&self.config),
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
                        self.grid(),
                        "PRE recovery",
                        "JESD238B.01 Table 33; section 6.3.2.4; Figure 44",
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
        self.end_duration_bound(crate::duration_bounds::BoundKind::RowOpen(bank), self.now)?;
        self.banks.insert(bank, BankState::Precharging { until });
        self.schedule(
            until,
            Region::Completion,
            Event::PrechargeDone { bank, until },
        )
    }
    fn prepare_decode(&self, issued: Issued) -> ExecutionResult<PreparedCommand> {
        // Rule rejections come back in the decision's status; an `Err` from
        // these two is a broken model invariant, not a rejected candidate.
        let (decision, mut prepared) = self
            .assess_command(&issued, self.auto_ids.contains(&issued.id), false)
            .map_err(Failure::internal)?;
        if decision.status != crate::decision::DecisionStatus::Allowed {
            return Err(Failure::decision(decision));
        }
        self.prepare_command_source(&issued, &decision, &mut prepared)
            .map_err(Failure::internal)?;
        let mut compiled_plan = prepared.data.take();
        if self.prepare_power_down(&issued, &mut prepared)? {
            return Ok(prepared);
        }
        let control_observation = match issued.command {
            Command::ModeRegisterSet { address, value } => {
                Some(("ModeRegisterChanged", format!("MR{address}={value}")))
            }
            Command::RefreshBank { .. }
            | Command::RefreshAll { .. }
            | Command::RefreshManagementBank { .. }
            | Command::RefreshManagementAll { .. } => Some((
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
                    parity_latency: self.registers.parity_latency().unwrap_or(0),
                    mr0: self.registers.read(0).ok().flatten().unwrap_or(0),
                    mr7: self.registers.read(7).ok().flatten().unwrap_or(0),
                    mr9: self.registers.read(9).ok().flatten(),
                    mr8: self.registers.read(8).ok().flatten(),
                    received_command: None,
                    mode_parameters: issued.mode_parameters.clone(),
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
                        Region::Completion,
                        Event::Milestone {
                            operation: plan.id.clone(),
                            fact,
                        },
                    ));
                }
                for obligation in &plan.obligations {
                    prepared.events.push((
                        obligation.at.0,
                        Region::Commit,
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
            | Command::AwordLoopbackCycle { .. }
            | Command::ModeRegisterSet { .. }
            | Command::RefreshAll { .. }
            | Command::RefreshBank { .. }
            | Command::RefreshManagementAll { .. }
            | Command::RefreshManagementBank { .. }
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
            self.next_rising(current.start)?,
            &self.affected_banks(&current.command)?,
            crate::loopback::enabled(current.mr7),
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
                    self.next_rising(i.start)?,
                    &self.affected_banks(&i.command)?,
                    crate::loopback::enabled(i.mr7),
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
                let result = crate::timing::evaluate_with_clock(
                    &rules,
                    &references,
                    event,
                    Some(&self.clock_edges),
                )?;
                assessment.checks.extend(result.checks);
                assessment.violations.extend(result.violations);
            }
        }
        if let Command::ModeRegisterSet { address: 0, value } = current.command {
            let result = self.ca_disable_assessment(&current.id, current.start, value, history)?;
            assessment.checks.extend(result.checks);
            assessment.violations.extend(result.violations);
        }
        self.bind_interval_sources(&mut assessment);
        Ok(assessment)
    }
    /// Figures 58-60 note 2: MR0 OP6 stays 1 for tPARAC after an access
    /// command. A property of the register, shared by CA MRS (command start)
    /// and IEEE1500 UpdateWR (the WRCK edge that loads the registers).
    pub(in crate::device) fn ca_disable_assessment(
        &self,
        id: &str,
        at: u64,
        mr0: u8,
        history: &[Issued],
    ) -> Result<crate::timing::Assessment> {
        let mut assessment = crate::timing::Assessment::default();
        if mr0 & 0x40 != 0 || self.registers.read(0)?.is_none_or(|mr| mr & 0x40 == 0) {
            return Ok(assessment);
        }
        let Some(rule) = crate::timing_bindings::ca_disable_rule(&self.config) else {
            return Ok(assessment);
        };
        use crate::timing::{EventKind, Scope, TimingEvent};
        let scope = Scope {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            dword_loopback: false,
        };
        let references: Vec<_> = history
            .iter()
            .filter(|i| {
                i.ca_parity_enabled
                    // "Access command": ACT/READ/WRITE (with AP) by the text;
                    // PRE/REF/RFM included as a declared project policy. Low
                    // power entry/exit/hold, MRS, NOPs and port actions are
                    // not accesses.
                    && !matches!(
                        i.command,
                        Command::ModeRegisterSet { .. }
                            | Command::RowNop
                            | Command::ColumnNop
                            | Command::SelfRefreshHold
                            | Command::PowerDownEnter
                            | Command::PowerDownExit
                            | Command::SelfRefreshEnter
                            | Command::SelfRefreshExit
                            | Command::Initialize { .. }
                            | Command::TestPort { .. }
                            | Command::AwordLoopbackCycle { .. }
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
            id: id.into(),
            at: SimTime(at),
            kind: EventKind::CaParityDisable,
            scope,
        };
        let result = crate::timing::evaluate(&[rule], &references, &event)?;
        assessment.checks = result.checks;
        assessment.violations = result.violations;
        self.bind_interval_sources(&mut assessment);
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
    fn project_refresh_accounting(
        &self,
        at: u64,
    ) -> Result<Option<crate::refresh::RefreshAccounting>> {
        self.refresh_accounting
            .as_ref()
            .map(|ledger| ledger.rebuilt(&self.contracts, at, &self.refresh_rates))
            .transpose()
    }
    fn start_refresh_accounting(&mut self, epoch: u64) -> Result<()> {
        if let Some(config) = &self.config.raw().refresh_accounting {
            let keys = [self.pc_banks(0)?, self.pc_banks(1)?].concat();
            // A re-initialization starts from the band in effect now.
            let rate = self
                .refresh_band
                .map_or(1, super::thermal::RefreshBand::multiplier);
            let ledger = crate::refresh::RefreshAccounting::new_with_rate(
                epoch,
                config.interval.value,
                rate,
                keys,
            )?;
            self.refresh_rates.clear();
            if let Some(deadline) = ledger.next_deadline() {
                self.schedule(deadline, Region::Audit, Event::RefreshAudit)?;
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
    fn refresh_obligation_rule(&self) -> crate::contracts::RuleRef {
        let mut rule = crate::contracts::RuleRef::new(
            "refresh.controller-obligation",
            "JESD238B.01 section 6.3.2.5; docs/profiles-and-adaptation.md: fixed-temperature, declared-epoch refresh accounting",
        );
        if let Some(config) = &self.config.raw().refresh_accounting {
            rule.parameters.push(crate::contracts::ParameterBinding {
                name: "tREFI".into(),
                value: config.interval.value,
                unit: config.interval.unit,
                origin: crate::contracts::ParameterOrigin::Profile {
                    field: "refresh_accounting.interval".into(),
                    evidence: Some(config.interval.evidence.clone()),
                },
            });
        }
        rule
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
            Command::RefreshManagementBank { .. } | Command::RefreshManagementAll { .. } => {
                ("RFM feature not enabled", c.rfm.is_some())
            }
            Command::ModeRegisterSet { .. } => ("MRS feature not enabled", c.mrs.is_some()),
            Command::TestPort { .. } => (
                "MBIST/IEEE1500 feature not enabled",
                c.has(crate::config::Feature::Mbist),
            ),
            Command::AwordLoopbackCycle { .. } => {
                ("loopback test modes not configured", c.loopback.is_some())
            }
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
        if matches!(command, Command::PrechargeAll { pc } | Command::RefreshAll { pc } | Command::RefreshManagementAll { pc } if *pc > 1)
        {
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
        if let Command::PrechargeAll { pc }
        | Command::RefreshAll { pc }
        | Command::RefreshManagementAll { pc } = command
        {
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
        | Command::RefreshBank { bank }
        | Command::RefreshManagementBank { bank } => Some(*bank),
        _ => None,
    }
}

impl Simulator {
    fn complete_parity(&mut self, operation: &str, index: u8) -> ExecutionResult<()> {
        let plan = self.contracts.get(operation).map_err(Failure::internal)?;
        let obligation = &plan.obligations[usize::from(index)];
        let parity = obligation.parity.as_ref().expect("parity obligation");
        let write = plan.is_write();
        let rule = obligation.evidence.clone();
        let expected = if write {
            // Complementing a byte flips eight bits, so decoded DQ has the
            // same DWORD parity as wire DQ. The DBI bits themselves still count.
            let dbi = if plan.mode.mr0 & 2 != 0 {
                Some(parity.dbi.unwrap_or([crate::pins::Logic::X; 4]))
            } else {
                None
            };
            parity.data.map_or(crate::pins::Logic::X, |data| {
                crate::data_parity::generate(data, dbi)
            })
        } else {
            parity.expected.unwrap_or(crate::pins::Logic::X)
        };
        let received = parity.received.unwrap_or(crate::pins::Logic::X);
        // The DBI bits received with this UI are input evidence an
        // independent checker needs to recompute the WRITE parity.
        let received_dbi = if write && plan.mode.mr0 & 2 != 0 {
            Some(parity.dbi.unwrap_or([crate::pins::Logic::X; 4]))
        } else {
            None
        };
        let sampling = parity.sampling.clone();
        self.contracts
            .fulfill(operation, index, SimTime(self.now))?;
        self.contracts
            .set_parity_expected(operation, index, expected)?;
        self.observe(
            if write {
                "WriteParityChecked"
            } else {
                "ReadParityProduced"
            },
            operation,
            serde_json::to_string(&(
                index - 8,
                expected,
                if write { Some(received) } else { None },
                received_dbi,
            ))
            .map_err(|e| e.to_string())?,
            None,
            Some(index - 8),
        );
        if write {
            let error = crate::data_parity::mismatch(expected, received);
            if error != crate::pins::Logic::Zero {
                let reference = ObligationRef {
                    operation: operation.into(),
                    index,
                };
                self.record_diagnostic(Diagnostic {
                    schema: DIAGNOSTIC_SCHEMA.into(),
                    id: 0,
                    at: SimTime(self.now),
                    kind: DiagnosticKind::DataParity,
                    causes: vec![
                        Cause::Obligation(reference.clone()),
                        Cause::InputBeat(reference.clone()),
                    ]
                    .into_iter()
                    .chain(sampling.map(Cause::Sampling))
                    .collect(),
                    rules: vec![rule],
                    evidence_complete: true,
                    evidence_limit: None,
                    consequence: DeviceConsequence::ParityReported {
                        obligation: reference,
                        expected,
                        received,
                    },
                    host_action: match self.report_policy {
                        ReportPolicy::Continue => HostAction::Continue,
                        ReportPolicy::Pause => HostAction::Pause,
                    },
                    message: if error == crate::pins::Logic::One {
                        "WRITE parity error; data transaction retained; DERR follows tPARDQ"
                    } else {
                        "WRITE parity result unknown; data transaction retained"
                    }
                    .into(),
                    timing: vec![],
                    decision: None,
                })
                .map_err(Failure::internal)?;
            }
        }
        self.update_derr().map_err(Failure::internal)
    }
    fn reset_derr(&mut self) {
        self.drive_derr(crate::pins::Logic::Zero, "reset");
    }
    fn drive_derr(&mut self, value: crate::pins::Logic, reason: &str) {
        for pc in 0..2 {
            if self.derr[pc] != value {
                self.derr[pc] = value;
                self.observe(
                    "DerrChanged",
                    "",
                    serde_json::to_string(&crate::data_parity::DerrOutput {
                        pc: pc as u8,
                        value,
                        reason: Some(reason.into()),
                    })
                    .expect("serializable DERR transition"),
                    None,
                    None,
                );
            }
        }
    }
    fn update_derr(&mut self) -> Result<()> {
        use crate::pins::Logic;
        self.derr_windows.retain(|_, (_, end)| *end > self.now);
        let mut next = [Logic::Zero; 2];
        for ((id, group), (start, end)) in &self.derr_windows {
            if *start > self.now || self.now >= *end {
                continue;
            }
            let plan = self.contracts.get(id)?;
            let pc = usize::from(plan.address.pc);
            for index in 8 + group * 4..12 + group * 4 {
                let o = plan
                    .obligations
                    .get(usize::from(index))
                    .ok_or("internal: DERR window beyond the plan's obligations")?;
                let parity = o
                    .parity
                    .as_ref()
                    .ok_or("internal: DERR window over a UI without parity")?;
                let error = if o.status == crate::contracts::Status::Confirmed {
                    crate::data_parity::mismatch(
                        parity.expected.unwrap_or(Logic::X),
                        parity.received.unwrap_or(Logic::X),
                    )
                } else {
                    Logic::X
                };
                next[pc] = match (next[pc], error) {
                    (Logic::One, _) | (_, Logic::One) => Logic::One,
                    (Logic::X, _) | (_, Logic::X) => Logic::X,
                    _ => Logic::Zero,
                };
            }
        }
        for (pc, value) in next.into_iter().enumerate() {
            if self.derr[pc] != value {
                self.derr[pc] = value;
                self.observe(
                    "DerrChanged",
                    "",
                    serde_json::to_string(&crate::data_parity::DerrOutput {
                        pc: pc as u8,
                        value,
                        reason: None,
                    })
                    .expect("serializable DERR transition"),
                    None,
                    None,
                );
            }
        }
        Ok(())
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
                s.enqueue_batch(InputBatch {
                    ecc_reads: vec![],
                    ecs_cycles: vec![],
                    parities: vec![],
                    at: SimTime(104 * CK),
                    commands: vec![],
                    writes: vec![WriteInput {
                        transfer: "write".into(),
                        index: 0,
                        beat: Beat {
                            value: 0x1234,
                            known_mask: u32::MAX,
                            ..Default::default()
                        },
                        raw: None,
                    }],
                })
                .unwrap();
                s.run_until(SimTime(101 * CK)).unwrap();
                // Corrupt an internal event, not a controller input. Its audit
                // runs after the legitimate beat0 at the same timestamp.
                s.schedule(
                    104 * CK,
                    Region::Commit,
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
                        known_mask: u32::MAX,
                        ..Default::default()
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

#[cfg(test)]
mod background_tests {
    use super::*;
    #[test]
    fn stale_background_timer_cannot_complete_or_report_cancelled_work() {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap();
        let mut s = Simulator::new(config.validate().unwrap());
        s.enqueue_batch(InputBatch {
            at: SimTime(0),
            commands: vec![CommandInput {
                id: "ref".into(),
                command: Command::RefreshAll { pc: 0 },
            }],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
        s.run_until(SimTime(1_000_000)).unwrap();
        s.contracts.cancel_pending(
            SimTime(s.now),
            "injected device cancellation before timer dispatch",
        );
        s.drain_observations();
        // Deliberately retain the producer's already scheduled timer. The fact
        // lifecycle must enforce cancellation independently of queue cleanup.
        let bytes = s.snapshot_bytes("stale-background").unwrap();
        let mut restored = Simulator::from_snapshot_bytes(&bytes, "stale-background").unwrap();
        for core in [&mut s, &mut restored] {
            core.run_until(SimTime(40_000_000)).unwrap();
            assert!(matches!(
                core.inspect().background_facts[0].status,
                crate::contracts::Status::Cancelled { .. }
            ));
            assert!(
                !core
                    .drain_observations()
                    .iter()
                    .any(|o| o.kind == "BackgroundCompleted")
            );
        }
        assert_eq!(s.inspect(), restored.inspect());
    }
    fn background_input(at: u64, id: &str, command: Command) -> InputBatch {
        InputBatch {
            at: SimTime(at * 1_000_000),
            commands: vec![CommandInput {
                id: id.into(),
                command,
            }],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        }
    }
    #[test]
    fn refresh_cache_loss_cannot_change_shared_supply_or_resume_debt() {
        let mut config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap();
        let accounting: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json"))
                .unwrap();
        config.refresh_accounting = accounting.refresh_accounting;
        let mut s = Simulator::new(config.validate().unwrap());
        s.enqueue_batch(background_input(
            100,
            "service",
            Command::RefreshAll { pc: 0 },
        ))
        .unwrap();
        s.enqueue_batch(background_input(800, "suspend", Command::SelfRefreshEnter))
            .unwrap();
        s.enqueue_batch(background_input(1800, "resume", Command::SelfRefreshExit))
            .unwrap();
        s.run_until(SimTime(802_000_000)).unwrap();
        let before = s.inspect().refresh_obligations;
        let version = s.state_version().unwrap();
        let cache = s.refresh_accounting.as_ref().unwrap();
        // Emulate losing every dedicated consumer update. Only the initial
        // definition remains; committed source facts must still drive behavior.
        s.refresh_accounting = Some(
            crate::refresh::RefreshAccounting::new(
                0,
                cache.interval_value(),
                before.iter().map(|o| o.bank).collect(),
            )
            .unwrap(),
        );
        assert_eq!(s.inspect().refresh_obligations, before);
        assert_eq!(s.state_version().unwrap(), version);
        assert_eq!(s.inspect().ecs.scan.unwrap().refab_count, [1, 0]);
        let bytes = s.snapshot_bytes("lost-consumer-cache").unwrap();
        let mut restored = Simulator::from_snapshot_bytes(&bytes, "lost-consumer-cache").unwrap();
        for core in [&mut s, &mut restored] {
            core.run_until(SimTime(1_899_000_000)).unwrap();
            for obligation in core.inspect().refresh_obligations {
                assert_eq!(obligation.serviced, u64::from(obligation.bank.pc == 0));
                assert_eq!(
                    obligation.deadline,
                    Some(SimTime(if obligation.bank.pc == 0 {
                        2_000_000_000
                    } else {
                        1_900_000_000
                    }))
                );
                assert!(obligation.pause_dependency.is_none());
            }
            assert!(
                core.run_until(SimTime(1_900_000_000))
                    .unwrap_err()
                    .contains("refresh obligation overdue")
            );
        }
        assert_eq!(s.inspect(), restored.inspect());
    }
    #[test]
    fn refab_at_scan_boundary_belongs_to_one_accepted_window() {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap();
        let mut s = Simulator::new(config.validate().unwrap());
        s.enqueue_batch(background_input(
            1000,
            "boundary-supply",
            Command::RefreshAll { pc: 0 },
        ))
        .unwrap();
        s.run_until(SimTime(1_001_000_000)).unwrap();
        let view = s.inspect();
        assert_eq!(
            view.ecs
                .last_scan
                .iter()
                .find(|a| a.pc == 0)
                .unwrap()
                .refab_count,
            1
        );
        assert_eq!(view.ecs.scan.unwrap().refab_count, [0, 0]);
        let fact = &view.background_facts[0];
        assert!(fact.ecs_scan.is_some());
    }
    #[test]
    fn shared_cancellation_closes_scan_without_consumer_notification() {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap();
        let mut s = Simulator::new(config.validate().unwrap());
        s.run_until(SimTime(10_000_000)).unwrap();
        s.contracts.cancel_pending(
            SimTime(s.now),
            "device cancellation without scan consumer callback",
        );
        assert!(s.inspect().ecs.scan.is_none());
        assert!(matches!(
            s.inspect().ecs.last_cancelled_scan.unwrap().status,
            crate::contracts::Status::Cancelled { .. }
        ));
        let bytes = s.snapshot_bytes("stale-scan").unwrap();
        let mut restored = Simulator::from_snapshot_bytes(&bytes, "stale-scan").unwrap();
        s.drain_observations();
        restored.drain_observations();
        for core in [&mut s, &mut restored] {
            core.run_until(SimTime(1_100_000_000)).unwrap();
        }
        assert_eq!(s.inspect(), restored.inspect());
        let observations = s.drain_observations();
        assert_eq!(observations, restored.drain_observations());
        assert!(
            !observations
                .iter()
                .any(|o| matches!(o.kind.as_str(), "EcsScanAssessed" | "EcsScanStarted"))
        );
    }
    #[test]
    fn reset_truncated_receipt_must_name_a_queued_reset_after_its_sample() {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap();
        let mut s = Simulator::new(config.validate().unwrap());
        // No marker: nothing to verify.
        assert!(
            s.verify_reset_truncation(SimTime(10), [None].into_iter())
                .is_ok()
        );
        // A claimed reset that is not queued is rejected.
        assert!(
            s.verify_reset_truncation(SimTime(10), [Some(SimTime(20))].into_iter())
                .is_err()
        );
        s.queue
            .schedule(
                SimTime(20),
                Region::AsyncReset,
                Event::SampledInitialization {
                    at: SimTime(20),
                    input: CommandInput {
                        id: "reset".into(),
                        command: Command::Initialize {
                            action: crate::lifecycle::InitAction::FunctionalReset {
                                wrst_low: false,
                            },
                        },
                    },
                },
            )
            .unwrap();
        assert!(
            s.verify_reset_truncation(SimTime(10), [Some(SimTime(20))].into_iter())
                .is_ok()
        );
        // The sample must precede the reset.
        assert!(
            s.verify_reset_truncation(SimTime(20), [Some(SimTime(20))].into_iter())
                .is_err()
        );
        assert!(
            s.verify_reset_truncation(SimTime(10), [Some(SimTime(21))].into_iter())
                .is_err()
        );
    }
    #[test]
    fn functional_reset_clears_current_assessment_reference_and_keeps_fact_history() {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap();
        let mut s = Simulator::new(config.validate().unwrap());
        s.run_until(SimTime(1_000_000_000)).unwrap();
        assert!(!s.inspect().ecs.last_scan.is_empty());
        let old_scan = s.inspect().ecs.last_scan[0].scan.clone();
        s.reset_mission_state("functional reset");
        assert!(s.inspect().ecs.last_scan.is_empty());
        assert!(s.contracts.ecs_scan(&old_scan).is_some());
    }
    #[test]
    fn lost_ecs_consumer_dedup_cache_cannot_partially_confirm_a_duplicate_group() {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap();
        let mut s = Simulator::new(config.validate().unwrap());
        let address = BurstAddress {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            row: 0,
            column: 3,
        };
        for index in 0..8 {
            s.memory
                .write_beat(
                    address,
                    index,
                    Beat {
                        value: 100 + u32::from(index),
                        known_mask: u32::MAX,
                        ..Default::default()
                    },
                )
                .unwrap();
        }
        s.enqueue_batch(background_input(100, "ref", Command::RefreshAll { pc: 0 }))
            .unwrap();
        s.run_until(SimTime(101_000_000)).unwrap();
        let cycle = |id: &str| crate::ecs::Cycle {
            id: id.into(),
            trigger: "ref".into(),
            started: SimTime(100_000_000),
            address,
            severity: crate::ecc::Severity::Ne,
            corrected: None,
            source: "synthetic observed no-error engine result".into(),
        };
        let mut input = background_input(105, "unused", Command::ColumnNop);
        input.commands.clear();
        input.ecs_cycles = vec![cycle("confirmed")];
        s.enqueue_batch(input).unwrap();
        s.run_until(SimTime(105_000_000)).unwrap();
        s.ecs = crate::ecs::EcsState::new();
        let mut input = background_input(106, "unused", Command::ColumnNop);
        input.commands.clear();
        input.ecs_cycles = vec![cycle("fresh"), cycle("confirmed")];
        s.enqueue_batch(input).unwrap();
        assert!(s.run_until(SimTime(106_000_000)).is_err());
        assert_eq!(s.inspect().ecs_effects.len(), 1);
        assert!(s.contracts.ecs_effect("fresh").is_none());
    }
}

#[cfg(test)]
mod cosim_tests {
    use super::*;
    fn sim() -> Simulator {
        let config: crate::config::Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        Simulator::new(config.validate().unwrap())
    }
    fn activate(at: u64, id: &str) -> InputBatch {
        InputBatch {
            at: SimTime(at),
            commands: vec![CommandInput {
                id: id.into(),
                command: Command::Activate {
                    bank: BankKey {
                        pc: 0,
                        sid: 0,
                        bank: 0,
                    },
                    row: 1,
                },
            }],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        }
    }
    /// An opened time has run its events but still accepts a peer's
    /// zero-delay reaction (in a later delta); sealing closes it exactly as
    /// `run_until` does.
    #[test]
    fn open_then_seal_matches_run_until_and_keeps_the_time_open() {
        let at = 1_000_000;
        let mut opened = sim();
        let mut closed = sim();
        for s in [&mut opened, &mut closed] {
            s.enqueue_batch(activate(at, "act")).unwrap();
        }
        opened.open_through(SimTime(at)).unwrap();
        assert!(
            opened
                .inspect()
                .closed_through
                .is_none_or(|t| t < SimTime(at))
        );
        assert_eq!(opened.inspect().now, SimTime(at));
        let reaction = opened
            .queue
            .schedule(
                SimTime(at),
                Region::Sample,
                Event::Batch(InputBatch {
                    commands: vec![],
                    ..activate(at, "unused")
                }),
            )
            .unwrap();
        // The ACT decoded in Evaluate; a Sample reaction runs in the next delta.
        assert_eq!(reaction.delta, 1);
        assert!(
            opened.seal(SimTime(at)).is_err(),
            "pending events block the seal"
        );
        opened.open_through(SimTime(at)).unwrap();
        opened.seal(SimTime(at)).unwrap();
        closed.run_until(SimTime(at)).unwrap();
        assert_eq!(opened.inspect().closed_through, Some(SimTime(at)));
        assert!(opened.enqueue_batch(activate(at, "late")).is_err());
        assert!(
            opened.seal(SimTime(at - 1)).is_err(),
            "frontiers never move back"
        );
        assert_eq!(
            serde_json::to_value(opened.inspect()).unwrap(),
            serde_json::to_value(closed.inspect()).unwrap()
        );
    }
}
/// Vendor evidence for one cut hard fuse store (see `declare_fuse_outcome`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FuseOutcome {
    pub fuse: FuseTarget,
    pub source: String,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum FuseTarget {
    /// The lane fuse image after the store the `interrupted_by` reset cut.
    Lane {
        interrupted_by: crate::contracts::FactRef,
        image: crate::lane_repair::LaneVector,
    },
    /// Whether the row group's fuse was blown by the store cut at
    /// `interrupted_at`.
    Row {
        group: crate::row_repair::RowGroup,
        interrupted_at: SimTime,
        blown: bool,
    },
}
