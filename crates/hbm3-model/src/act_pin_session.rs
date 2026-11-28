//! Experimental ACT/RNOP/PRE end-to-end row pin session. No mixed command input.
use crate::{
    Result,
    clocked::{ClockedConfig, ClockedSampler},
    config::{Startup, ValidatedConfig, ViolationPolicy},
    device::{BankKey, BankState, Observation, Simulator},
    pins::{Direction, PinBus, PinDrive},
    row_assembler::{RowAssembler, SampledRow},
    types::{SimDuration, SimTime},
};
/// External input time and confirmed protocol time are deliberately distinct.
/// The protocol frontier trails input time by hold, so confirmed commands are
/// never inserted into an already closed protocol timestamp.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ActPinSession {
    /// The last controller level on every physical bump (EXTEST_RX capture
    /// evidence, section 13.5.2), and the EXTEST_TX outputs with the time
    /// they become valid (tOVEXT).
    #[serde(default)]
    controller_levels: std::collections::BTreeMap<String, crate::pins::Logic>,
    /// When each bump's host driver last went from a level to Z: a release
    /// after a protocol edge was still driving at that edge.
    #[serde(default)]
    controller_released: std::collections::BTreeMap<String, SimTime>,
    #[serde(default)]
    boundary_tx: Option<BoundaryDrive>,
    #[serde(default)]
    boundary_active: bool,
    /// CHANNEL_DISABLE (section 13.5.16): when this channel's AWORD/DWORD
    /// buffers are off (UpdateWR + tCHDIS, or the UpdateWR undeclared).
    #[serde(default)]
    buffers_off_at: Option<SimTime>,
    /// The rising-edge half of an AWORD MISR cycle awaiting its falling edge.
    #[serde(default)]
    aword_rise: Option<[crate::pins::Logic; 19]>,
    initialization: crate::pin_initialization::PinInitialization,
    init_output_at: Option<SimTime>,
    power: Option<crate::pin_power::Episode>,
    output_wake: Option<SimTime>,
    duty: Option<crate::duty_cycle::Monitor>,
    alignment: Option<crate::wdqs_alignment::Alignment>,
    training_receivers: [crate::pins::DifferentialReceiver; 2],
    ca_parity: Option<crate::ca_parity::CaParity>,
    ca_reports: Vec<crate::ca_parity::CaParityReport>,
    /// Lane repair routing (section 6.7): the last controller drive of every
    /// governed bump, and the mapping version they were last routed with.
    #[serde(default)]
    lane_physical: std::collections::BTreeMap<String, PinDrive>,
    #[serde(default)]
    lane_version: u64,
    /// Prefix of `ca_reports` already recorded as core diagnostics.
    #[serde(default)]
    ca_recorded: usize,
    output_buses: [crate::read_pins::ReadPinBus; 2],
    output_queue: std::collections::BTreeMap<SimTime, OutputWork>,
    output_snapshots: Vec<(u8, crate::read_pins::ReadPinSnapshot)>,
    read_pc: std::collections::BTreeMap<String, usize>,
    read_config: Option<crate::read_strobe::ReadStrobeConfig>,
    read_receivers: [Option<(String, crate::read_strobe::ReadStrobeReceiver)>; 2],
    write_config: Option<crate::write_strobe::WriteStrobeConfig>,
    write_receivers: [Option<crate::write_strobe::WriteStrobeReceiver>; 2],
    data_buses: [PinBus; 2],
    pending_mrs: Option<SimTime>,
    column: Option<crate::column_assembler::ColumnAssembler>,
    clock: crate::clock_monitor::ClockMonitor,
    pin_observations: Vec<Observation>,
    sampler: ClockedSampler,
    assembler: RowAssembler,
    core: Simulator,
    wsp: Option<crate::wsp::WspPins>,
    mission_until: Option<SimTime>,
    mission_invalidated: Option<SimTime>,
    pending_wsp_faults: Vec<crate::write_strobe::PhysicalWriteFault>,
    /// The AWORD MISR Enable last seen, to check its 0->1 and 1->0 handover.
    #[serde(default)]
    aword_seen: bool,
    hold: SimDuration,
    next_id: u64,
    stopped: bool,
    confirmed_until: Option<SimTime>,
    /// Pin work of the session on the shared kernel (SPEC section 6): drive
    /// batches and the per-timestamp region stages.
    kernel: crate::sim::Kernel<PinWork>,
    /// Data carried between the region stages of the current timestamp.
    stage: Option<StageContext>,
    /// How this session was built, to build it again after power-off.
    #[serde(default)]
    construction: Option<Construction>,
}
/// The public constructor and its inputs (the profile is the core's).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Construction {
    kind: ConstructionKind,
    setup: SimDuration,
    hold: SimDuration,
    source: String,
}
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
enum ConstructionKind {
    Rows,
    Columns,
    WriteData,
    DataStrobes,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
enum PinWork {
    /// One timestamp of controller input (and engine evidence), at its own
    /// mission time; the joint WSP path keeps it pending until the port hold.
    Drive(BufferedPinInput),
    Stage(PinStage),
    /// A component's next due work. `physical` is the physical event time
    /// (edge, deadline, output), `confirm` the end of its confirmation window
    /// when it has one; the wake time is the kernel key.
    Wake {
        source: WakeSource,
        physical: Option<SimTime>,
        confirm: Option<SimTime>,
    },
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum WakeSource {
    CaSampleHold,
    InitializationReady,
    InitializationOutput,
    ClockEdgeDeadline,
    LowPowerOutput,
    LowPowerTransition,
    ReadStrobe(u8),
    WriteSampleHold(u8),
    PhysicalEdgeDeadline,
    WrapperFault,
    DutyCycleOutput,
    AlignmentOutput,
    CoreEvent,
    CaParityOutput,
    BoundaryOutput,
    ChannelDisableBuffers,
}
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
enum PinStage {
    Resolve,
    Sample,
    Evaluate,
    Commit,
    Audit,
}
type PhysicalFaults = Vec<(crate::write_strobe::PhysicalWriteFault, String, usize)>;
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct StageContext {
    at: SimTime,
    scheduled: bool,
    drives: Vec<PinDrive>,
    power_stable: bool,
    data: [Vec<PinDrive>; 2],
    /// The same DWORD drives on their physical bumps (output contention).
    data_physical: [Vec<PinDrive>; 2],
    batch: Option<crate::clocked::ClockBatch>,
    physical_faults: PhysicalFaults,
    physical_declarations: Vec<(u8, crate::write_strobe::WriteEdgeDeclaration)>,
    physical_read_declarations: Vec<crate::read_strobe::ReadEdgeDeclaration>,
}
impl StageContext {
    fn new(at: SimTime) -> Self {
        Self {
            at,
            scheduled: false,
            drives: vec![],
            power_stable: false,
            data: [vec![], vec![]],
            data_physical: [vec![], vec![]],
            batch: None,
            physical_faults: vec![],
            physical_declarations: vec![],
            physical_read_declarations: vec![],
        }
    }
}
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
struct BufferedPinInput {
    drives: Vec<PinDrive>,
    outcomes: Vec<crate::ecc::ReadOutcome>,
    ecs: Vec<crate::ecs::Cycle>,
    power_stable: bool,
}
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
struct OutputWork {
    controller: [Vec<PinDrive>; 2],
    actions: [Vec<crate::read_pins::ReadPinAction>; 2],
    required_data: Vec<(String, u8, usize)>,
    required_parity: Vec<(String, u8, usize)>,
    supplied_parity: std::collections::BTreeMap<(String, u8), crate::pins::Logic>,
    supplied_data: std::collections::BTreeMap<(String, u8), crate::memory::Beat>,
    /// DWORD loopback READ beats: raw DBI/SEV and the DPAR copy.
    #[serde(default)]
    supplied_raw:
        std::collections::BTreeMap<(String, u8), (crate::loopback::RawLanes, crate::pins::Logic)>,
}
impl ActPinSession {
    /// Includes tentative samples, partial commands, active strobe trains and
    /// pending output work, as well as the shared command core.
    pub fn snapshot_bytes(&self, compatibility: &str) -> Result<Vec<u8>> {
        crate::snapshot::encode(b"HBM3-PINSTATE46\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let session: Self = crate::snapshot::decode(b"HBM3-PINSTATE46\0", bytes, compatibility)?;
        session.core.validate_snapshot_frontier()?;
        if session.hold.0 == 0 || session.confirmed_until != session.core.inspect().closed_through {
            return Err("invalid pin snapshot confirmation frontier".into());
        }
        Ok(session)
    }
    /// `setup`/`hold` must equal the profile's CA tIS/tIH (Table 92); the
    /// CA window's source is the profile. `_window_source` names the WRITE
    /// data window where one exists (`with_write_data`).
    pub fn new(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        _window_source: String,
    ) -> Result<Self> {
        Self::build(config, setup, hold, false)
            .map(|s| s.built(ConstructionKind::Rows, setup, hold, _window_source))
    }
    /// Enable C0..C7 alongside the row bus. READ output is still logical beats;
    /// WRITE requires a future WDQS/DQ adapter and will fail if data is absent.
    pub fn with_columns(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        _window_source: String,
    ) -> Result<Self> {
        Self::build(config, setup, hold, true)
            .map(|s| s.built(ConstructionKind::Columns, setup, hold, _window_source))
    }
    pub fn with_write_data(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
    ) -> Result<Self> {
        // Table 93 tDQSS: the profile's declared controller offset, or the
        // figures' nominal zero.
        let dqss_fs = config.raw().pin_timing.as_ref().map_or(0, |p| p.dqss_fs);
        // Table 92 WRITE data input timing: the profile's tWDQS2DQ_I and lane
        // offsets with the standard's tDIVW/tDIPW, not the CA window.
        let input = config
            .raw()
            .write_input
            .as_ref()
            .ok_or("WRITE data pins require the profile's write_input (Table 92 tWDQS2DQ_I)")?;
        let ck = config.raw().ck_period_fs;
        let (data_setup, data_hold, pulse) = crate::config::write_data_window(ck);
        let contract = crate::write_strobe::WriteStrobeConfig {
            ck: SimDuration(ck),
            wl: config.raw().write_latency.value,
            dqss_fs,
            setup: SimDuration(data_setup),
            hold: SimDuration(data_hold),
            source: format!(
                "{source}; write_input: {} ({})",
                input.wdqs2dq_i.evidence.document, input.wdqs2dq_i.evidence.locator
            ),
            pulse_width: SimDuration(pulse),
            latch: SimDuration(input.wdqs2dq_i.value),
            lane_offsets: input.lane_offsets.clone(),
        };
        // Validate the complete window contract before creating a session.
        crate::write_strobe::WriteStrobeReceiver::new(
            "validate".into(),
            SimTime(0),
            contract.clone(),
        )?;
        let mut session = Self::build(config, setup, hold, true)?;
        session.write_config = Some(contract);
        Ok(session.built(ConstructionKind::WriteData, setup, hold, source))
    }
    /// Require READ WDQS and emit nominal RDQS/precondition/data/release events.
    /// DQ values remain logical core beats; this is not the full output PHY.
    pub fn with_data_strobes(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
    ) -> Result<Self> {
        // Table 93 tDQSS and Table 92 tWDQS2DQ_O; without pin_timing the figures'
        // nominal zero offsets.
        let pin = config.raw().pin_timing.as_ref();
        // Table 92 tQH/tQW guaranteed windows per Table 38 lane offset.
        let (classes, windows, parity_window) =
            crate::config::read_window_classes(pin, config.raw().ck_period_fs);
        let read = crate::read_strobe::ReadStrobeConfig {
            ck: SimDuration(config.raw().ck_period_fs),
            rl: config.raw().read_latency.value,
            dqss_fs: pin.map_or(0, |p| p.dqss_fs),
            output_delay: SimDuration(pin.map_or(0, |p| p.read_output.value)),
            data_skew: SimDuration(0),
            release_delay: SimDuration(0),
            classes,
            parity_window: Some(parity_window),
        };
        crate::read_strobe::ReadStrobeReceiver::new(SimTime(0), read.clone())?;
        let mut session = Self::with_write_data(config, setup, hold, source.clone())?.built(
            ConstructionKind::DataStrobes,
            setup,
            hold,
            source,
        );
        session.read_config = Some(read);
        for bus in &mut session.output_buses {
            bus.set_windows(windows.clone());
        }
        Ok(session)
    }
    fn built(
        mut self,
        kind: ConstructionKind,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
    ) -> Self {
        self.construction = Some(Construction {
            kind,
            setup,
            hold,
            source,
        });
        self
    }
    /// Vendor repair evidence (fuse outcome or SELF_REP outcome) for this
    /// channel's core, at the input time `at`.
    pub(crate) fn declare_repair_evidence(
        &mut self,
        at: SimTime,
        evidence: &crate::pin_stack::RepairEvidence,
    ) -> Result<()> {
        match evidence {
            crate::pin_stack::RepairEvidence::Fuse(e) => self.core.declare_fuse_outcome(e.clone()),
            crate::pin_stack::RepairEvidence::SelfRepair(o) => {
                self.core.declare_self_repair_outcome_at(o.clone(), at)
            }
        }
    }
    /// The interface lane repair state (section 6.7), for inspection.
    pub fn lane_repair(&self) -> &crate::lane_repair::LaneRepairState {
        self.core.lane_repair()
    }
    /// The memory array repair state (sections 13.5.5/13.5.6/6.12).
    pub fn row_repair(&self) -> &crate::row_repair::RowRepairState {
        self.core.row_repair()
    }
    /// How long this session waits to confirm an input (its sampling hold).
    pub(crate) fn input_hold(&self) -> SimDuration {
        let wsp = self
            .core
            .config()
            .raw()
            .wsp
            .as_ref()
            .map_or(SimDuration(0), super::wsp::WspConfig::lag);
        SimDuration(self.hold.0.max(wsp.0))
    }
    /// The host's last level on every non-common bump of this channel.
    pub(crate) fn held_channel_levels(&self) -> Vec<PinDrive> {
        self.controller_levels
            .iter()
            .filter(|(pin, _)| !crate::pin_stack::SHARED_PINS.contains(&pin.as_str()))
            .map(|(pin, value)| PinDrive {
                pin: pin.clone(),
                driver: crate::pins::Driver::Controller,
                value: *value,
            })
            .collect()
    }
    /// Fuses survive power removal (sections 6.7, 13.5.6): the hard lane
    /// and row images, their uncertainty and the consumed resources.
    pub(crate) fn restore_fuses(&mut self, old: &Self, at: SimTime) {
        let mut lanes = old.core.lane_repair().clone();
        lanes.settle(at);
        self.core.restore_hard_lanes(&lanes);
        let mut rows = old.core.row_repair().clone();
        rows.settle(at);
        self.core.restore_hard_rows(&rows);
    }
    /// The same session rebuilt from power-up (Reset startup) on the same
    /// channel: supplies were removed. Device-level retention (fuses) is
    /// the container's to restore.
    pub(crate) fn powered_off(&self) -> Result<Self> {
        let c = self
            .construction
            .as_ref()
            .ok_or("pin session has no recorded construction to power-cycle")?;
        let mut config = self.core.config().raw().clone();
        config.startup = crate::config::Startup::Reset;
        let config = config.validate()?;
        let (setup, hold, source) = (c.setup, c.hold, c.source.clone());
        let session = match c.kind {
            ConstructionKind::Rows => Self::new(config, setup, hold, source),
            ConstructionKind::Columns => Self::with_columns(config, setup, hold, source),
            ConstructionKind::WriteData => Self::with_write_data(config, setup, hold, source),
            ConstructionKind::DataStrobes => Self::with_data_strobes(config, setup, hold, source),
        }?;
        Ok(session.on_channel(self.core.test_port().channel()))
    }
    fn build(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        columns: bool,
    ) -> Result<Self> {
        if config.raw().transfer_failure_policy != crate::config::TransferFailurePolicy::Stop
            || config.raw().violation_policy != ViolationPolicy::StrictStop
            || config.raw().features.iter().any(|f| {
                f != "auto_precharge"
                    && f != "refresh"
                    && f != "rfm"
                    && f != "power_down"
                    && f != "self_refresh"
                    && f != "mrs"
                    && f != "write_dbi"
                    && f != "read_dbi"
                    && f != "ca_parity"
                    && f != "data_parity"
                    && f != "metadata"
                    && f != "on_die_ecc"
                    && f != "ecc_engine_test"
                    && !(f == "mbist" && config.raw().wsp.is_some())
            })
        {
            return Err(
                "ACT pin session requires StrictStop; only auto_precharge/refresh/rfm/power_down/self_refresh/mrs/read_dbi/write_dbi/ca_parity/data_parity/metadata/on_die_ecc/ecc_engine_test and physical-WSP mbist optional features supported"
                    .into(),
            );
        }
        if (config.raw().power_down.is_some() || config.raw().self_refresh.is_some()) && !columns {
            return Err("low-power pin commands require column pins for CNOP".into());
        }
        if config.raw().data_parity.is_some() && !columns {
            return Err("data parity requires column pins and data strobes".into());
        }
        if config.raw().ca_parity.is_some() && !columns {
            return Err("CA parity requires both row and column pins".into());
        }
        // Table 92 tIS/tIH are device parameters from the profile; the
        // caller's setup/hold (a pin file header) must agree with them. The
        // same pair still bounds the WRITE data window until that has its
        // own Table 92 parameters.
        let ck = config.raw().ck_period_fs;
        let ca = config
            .raw()
            .ca_input
            .as_ref()
            .and_then(|ca| ca.at(ck, ck))
            .ok_or("pin sessions require the profile's ca_input (Table 92 tIS/tIH/tCIPW)")?;
        // The protocol frontier trails input by the current period's CA
        // confirmation (rebound with the period, never moving backwards).
        let ca_config = config.raw().ca_input.as_ref().expect("checked above");
        let confirm = ca.confirmation();
        if (setup.0, hold.0) != (ca.setup, ca.hold) {
            return Err(format!(
                "pin input setup/hold {}/{} fs differ from the profile's CA tIS/tIH {}/{} fs (Table 92)",
                setup.0, hold.0, ca.setup, ca.hold
            ));
        }
        if config.raw().startup == Startup::Reset && (!columns || config.raw().mrs.is_none()) {
            return Err("Reset pin startup requires columns and MRS".into());
        }
        let preinitialized = config.raw().startup == Startup::Preinitialized;
        let assembler = RowAssembler::new(
            &config.raw().density_code,
            SimDuration(config.raw().ck_period_fs / 2),
        )?;
        let mut definitions = vec![
            ("CK_t".into(), Direction::Input),
            ("CK_c".into(), Direction::Input),
            ("RESET_n".into(), Direction::Input),
            ("WRST_n".into(), Direction::Input),
        ];
        definitions.extend((0..10).map(|i| (format!("R{i}"), Direction::Input)));
        let mut lanes: Vec<String> = (0..10).map(|i| format!("R{i}")).collect();
        let column = if columns {
            definitions.extend((0..8).map(|i| (format!("C{i}"), Direction::Input)));
            lanes.extend((0..8).map(|i| format!("C{i}")));
            Some(crate::column_assembler::ColumnAssembler::new(
                &config.raw().density_code,
                SimDuration(config.raw().ck_period_fs / 2),
            )?)
        } else {
            None
        };
        if columns {
            definitions.extend([
                ("ARFU".into(), Direction::Input),
                ("APAR".into(), Direction::Input),
            ]);
            // ARFU and APAR must be valid with every command (Tables 30/31
            // note 2; REF:1991) whether or not CA parity is supported.
            // ARFU is also an AWORD MISR lane (Table 117).
            lanes.extend(["ARFU".into(), "APAR".into()]);
        }
        let sampler = ClockedSampler::new(
            PinBus::new(definitions)?,
            ClockedConfig {
                positive: "CK_t".into(),
                negative: "CK_c".into(),
                lanes,
                setup,
                hold,
                pulse_width: SimDuration(ca.pulse_width),
                latch: vec![],
                rule: "CA input window (Table 92 tIS/tIH/tCIPW)".into(),
                source: format!(
                    "profile ca_input: {} ({})",
                    ca_config.setup.evidence.document, ca_config.setup.evidence.locator
                ),
            },
        )?;
        let clock = clock_monitor(&config)?;
        let data_bus = PinBus::new(
            [
                ("WDQS_t".into(), Direction::Input),
                ("WDQS_c".into(), Direction::Input),
                ("DPAR".into(), Direction::Bidirectional),
            ]
            .into_iter()
            .chain((0..32).map(|i| (format!("DQ{i}"), Direction::Bidirectional)))
            .chain((0..4).map(|i| (format!("DBI{i}"), Direction::Bidirectional)))
            .chain((0..2).map(|i| (format!("ECC{i}"), Direction::Bidirectional)))
            .chain((0..2).map(|i| (format!("SEV{i}"), Direction::Bidirectional)))
            .chain((0..2).map(|i| (format!("RD{i}"), Direction::Bidirectional))),
        )?;
        let mut ca_parity = config
            .raw()
            .ca_parity
            .as_ref()
            .map(|c| {
                crate::ca_parity::CaParity::new(
                    config.raw().ck_period_fs,
                    c.report_delay.clone(),
                    true,
                )
                .map(|p| p.with_report_cycles(c.report_delay_cycles))
            })
            .transpose()?;
        if ca_parity.is_none() && columns {
            ca_parity = Some(crate::ca_parity::CaParity::monitor(
                config.raw().ck_period_fs,
            )?);
        }
        if !preinitialized && let Some(ca) = ca_parity.as_mut().filter(|ca| !ca.monitor_only()) {
            ca.power_up_undefined();
        }
        let duty = config
            .raw()
            .duty_cycle
            .clone()
            .map(|duty| crate::duty_cycle::Monitor::new(duty, config.raw().ck_period_fs));
        let alignment = config.raw().wdqs_alignment.clone().map(|alignment| {
            crate::wdqs_alignment::Alignment::new(alignment, config.raw().ck_period_fs)
        });
        let wsp = config
            .raw()
            .wsp
            .clone()
            .map(crate::wsp::WspPins::new)
            .transpose()?;
        let mut output_queue = std::collections::BTreeMap::new();
        if !preinitialized {
            let mut work = OutputWork::default();
            for actions in &mut work.actions {
                actions.push(crate::read_pins::ReadPinAction::InterfaceUndefined);
            }
            output_queue.insert(SimTime(0), work);
        }
        Ok(Self {
            aword_rise: None,
            controller_levels: std::collections::BTreeMap::new(),
            controller_released: std::collections::BTreeMap::new(),
            boundary_tx: None,
            boundary_active: false,
            buffers_off_at: None,
            initialization: crate::pin_initialization::PinInitialization::new(preinitialized),
            init_output_at: None,
            wsp,
            mission_until: None,
            mission_invalidated: None,
            pending_wsp_faults: vec![],
            aword_seen: false,
            power: None,
            output_wake: None,
            duty,
            alignment,
            training_receivers: Default::default(),
            ca_parity,
            ca_reports: vec![],
            lane_physical: Default::default(),
            lane_version: 0,
            ca_recorded: 0,
            output_buses: [
                crate::read_pins::ReadPinBus::new()?,
                crate::read_pins::ReadPinBus::new()?,
            ],
            output_queue,
            output_snapshots: Vec::new(),
            read_pc: std::collections::BTreeMap::new(),
            read_config: None,
            read_receivers: [None, None],
            write_config: None,
            write_receivers: [None, None],
            data_buses: [data_bus.clone(), data_bus],
            pending_mrs: None,
            column,
            clock,
            pin_observations: Vec::new(),
            sampler,
            assembler,
            core: Simulator::new(config),
            hold: SimDuration(confirm),
            next_id: 0,
            stopped: false,
            confirmed_until: None,
            kernel: crate::sim::Kernel::default(),
            stage: None,
            construction: None,
        })
    }
    pub fn wso(&self) -> Option<crate::pins::Logic> {
        // A disabled channel drives WSO statically LOW (section 13.5.16).
        if self.core.channel_disabled() && self.wsp.is_some() {
            return Some(crate::pins::Logic::Zero);
        }
        self.wsp.as_ref().map(crate::wsp::WspPins::wso)
    }
    pub fn drain_wso(&mut self) -> Vec<crate::wsp::WsoOutput> {
        self.wsp
            .as_mut()
            .map_or_else(Vec::new, crate::wsp::WspPins::drain_outputs)
    }
    pub fn next_completion(&self) -> Option<SimTime> {
        let Some(wsp) = &self.wsp else {
            return self.kernel.next_at();
        };
        // Mission wakes wait for the port hold only while an edge that may
        // act on this channel is pending.
        let delay = if self.first_affecting_port_edge().is_some() {
            wsp.hold()
        } else {
            SimDuration(0)
        };
        wsp.next_completion()
            .into_iter()
            .chain(
                wsp.next_output_at()
                    .and_then(|at| at.checked_add(self.hold).ok())
                    .and_then(|at| at.checked_add(delay).ok()),
            )
            .chain(
                self.kernel
                    .next_at()
                    .and_then(|at| at.checked_add(delay).ok()),
            )
            .min()
    }
    fn apply_joint(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
        outcomes: &[crate::ecc::ReadOutcome],
        ecs: &[crate::ecs::Cycle],
        power_stable: bool,
    ) -> Result<()> {
        if self.stopped {
            return Err("pin session stopped after violation".into());
        }
        let (port, mut mission): (Vec<_>, Vec<_>) = drives
            .iter()
            .cloned()
            .partition(|d| crate::wsp::is_input(&d.pin));
        mission.extend(port.iter().filter(|d| d.pin == "WRST_n").cloned());
        let waiting_power = self.initialization.state == crate::lifecycle::InitState::Unpowered
            && !power_stable
            && !self
                .kernel
                .iter()
                .any(|(_, work)| matches!(work, PinWork::Drive(input) if input.power_stable));
        let wsp = self.wsp.as_mut().unwrap();
        let received = if waiting_power {
            wsp.observe_unpowered(at, &port)
        } else {
            wsp.advance(at, &port)
        };
        let events = match received {
            Ok(events) => events,
            Err(error) => {
                self.stopped = true;
                self.pin_observations.push(Observation {
                    at,
                    kind: "WspPinViolation".into(),
                    id: String::new(),
                    detail: error.clone(),
                    command: None,
                    beat: None,
                    data_evidence: None,
                    index: None,
                });
                return Err(error);
            }
        };
        self.pin_observations.extend(wsp.drain_observations());
        for event in events {
            // Table 108 NOTE 2: a channel the active instruction does not
            // select ignores WDR Capture/Shift/Update; such an edge is not
            // this channel's input at all.
            // The frontier only passes a WDR edge judged not to act here,
            // so a passed edge stays ignored whatever is queued later.
            let passed = self.confirmed_until.is_some_and(|c| event.at <= c);
            if !event.event.select_wir() && (passed || !self.port_edge_affects(false, event.at)) {
                continue;
            }
            self.core
                .enqueue_sampled_port(event.at, event.id, event.event)?;
        }
        // Mission input waits in the kernel, at its own time, until the port
        // hold confirms the wrapper events that may precede it.
        if !mission.is_empty() || !outcomes.is_empty() || !ecs.is_empty() || power_stable {
            self.kernel.schedule(
                at,
                crate::sim::Region::Drive,
                PinWork::Drive(BufferedPinInput {
                    drives: mission,
                    outcomes: outcomes.to_vec(),
                    ecs: ecs.to_vec(),
                    power_stable,
                }),
            )?;
        }
        // Mission work waits only for port edges that may act on this
        // channel; it runs up to just before the earliest of them.
        let through = match self.first_affecting_port_edge() {
            Some(edge) => edge.0.checked_sub(1).map(SimTime),
            None => Some(at),
        };
        if let Some(through) = through {
            self.run_kernel(through, true)?;
        } else {
            self.register_wakes()?;
        }
        if let Some(confirmed) = self.confirmed_until {
            self.wsp.as_mut().unwrap().flush_outputs(confirmed);
        }
        Ok(())
    }
    /// Whether a WRCK edge may act on this channel's wrapper: WIR operations
    /// reach every channel (Figure 99); WDR operations only the channels the
    /// active instruction selects (Table 108 NOTE 2). Wrapper events queued
    /// before the edge may still change the instruction, so they count as
    /// acting; later ones cannot reach back.
    fn port_edge_affects(&self, select_wir: bool, at: SimTime) -> bool {
        select_wir || self.core.port_events_queued_before(at) || self.core.test_port().selected()
    }
    fn first_affecting_port_edge(&self) -> Option<SimTime> {
        self.wsp
            .as_ref()?
            .pending_edges()
            .into_iter()
            .find_map(|(at, select_wir)| self.port_edge_affects(select_wir, at).then_some(at))
    }
    fn enqueue_initialization(
        &mut self,
        at: SimTime,
        action: crate::lifecycle::InitAction,
    ) -> Result<()> {
        let id = format!("pin-init-{}", self.next_id);
        self.next_id = self
            .next_id
            .checked_add(1)
            .ok_or("initialization ID overflow")?;
        self.core.enqueue_sampled_initialization(at, id, action)
    }
    fn invalidate_mission(&mut self, at: SimTime, functional_reset: bool) -> Result<()> {
        self.mission_invalidated.get_or_insert(at);
        self.read_receivers = [None, None];
        self.write_receivers = [None, None];
        self.pending_mrs = None;
        self.power = None;
        self.output_wake = None;
        if let Some(ca) = &mut self.ca_parity {
            if functional_reset {
                ca.reset(at);
            } else if let Some(report) = ca.cancel(at)? {
                self.ca_reports.push(report);
            }
        }
        self.alignment = self
            .core
            .config()
            .raw()
            .wdqs_alignment
            .clone()
            .map(|config| {
                crate::wdqs_alignment::Alignment::new(config, self.core.config().raw().ck_period_fs)
            });
        self.duty = self.core.config().raw().duty_cycle.clone().map(|config| {
            crate::duty_cycle::Monitor::new(config, self.core.config().raw().ck_period_fs)
        });
        self.assembler.invalidate_clock();
        if let Some(column) = &mut self.column {
            column.invalidate_clock();
        }
        for (_, work) in self.output_queue.range_mut(at..) {
            work.actions = [vec![], vec![]];
            work.required_data.clear();
            work.required_parity.clear();
            work.supplied_data.clear();
            work.supplied_parity.clear();
            work.supplied_raw.clear();
        }

        Ok(())
    }
    /// Rebind period-dependent pin components to a new clock epoch. Strobe
    /// receivers cannot be active: the core admits a period change only in
    /// self refresh, after all bursts completed.
    fn rebind_clock(&mut self, period: u64) -> Result<()> {
        if self.read_receivers.iter().any(Option::is_some)
            || self.write_receivers.iter().any(Option::is_some)
        {
            return Err("CK epoch change with active strobe receivers".into());
        }
        let half = SimDuration(period / 2);
        // Table 92 values are speed-bin data: an undeclared period leaves
        // every later CA sample uncertified.
        let raw = self.core.config().raw();
        let timing = raw
            .ca_input
            .as_ref()
            .and_then(|ca| ca.at(raw.profile_ck_fs.unwrap_or(raw.ck_period_fs), period));
        self.sampler.set_timing(timing.map(|t| {
            (
                SimDuration(t.setup),
                SimDuration(t.hold),
                SimDuration(t.pulse_width),
            )
        }));
        // Earlier-period samples have confirmed before a new period is
        // learned; the frontier itself never moves back (see `confirmed`).
        if let Some(t) = timing {
            self.hold = SimDuration(t.confirmation());
        }
        self.assembler.set_half_period(half)?;
        if let Some(column) = &mut self.column {
            column.set_half_period(half)?;
        }
        if let Some(c) = &mut self.write_config {
            c.ck = SimDuration(period);
            let (setup, hold, pulse) = crate::config::write_data_window(period);
            (c.setup, c.hold, c.pulse_width) =
                (SimDuration(setup), SimDuration(hold), SimDuration(pulse));
            crate::write_strobe::WriteStrobeReceiver::new(
                "validate".into(),
                SimTime(0),
                c.clone(),
            )?;
        }
        if let Some(c) = &mut self.read_config {
            c.ck = SimDuration(period);
            // The lane classes are fixed; their invalid edges follow the UI.
            let (classes, _, parity_window) = crate::config::read_window_classes(
                self.core.config().raw().pin_timing.as_ref(),
                period,
            );
            c.classes = classes;
            c.parity_window = Some(parity_window);
            crate::read_strobe::ReadStrobeReceiver::new(SimTime(0), c.clone())?;
        }
        if let Some(ca) = &mut self.ca_parity {
            ca.set_ck(period)?;
        }
        if let Some(duty) = &mut self.duty {
            duty.set_ck(period);
        }
        if let Some(alignment) = &mut self.alignment {
            alignment.set_ck(period);
        }
        Ok(())
    }
    fn complete_initialization_due(&mut self, at: SimTime) -> Result<()> {
        if self.initialization.ready_at.is_some_and(|t| t <= at) {
            let ready = self.initialization.ready_at.take().unwrap();
            self.initialization.completion_pending = true;
            self.enqueue_initialization(ready, crate::lifecycle::InitAction::Complete)?;
        }
        Ok(())
    }
    fn observe_wrapper(&mut self, observations: &[Observation]) -> Result<()> {
        for observation in observations {
            if let Some(wsp) = &mut self.wsp {
                wsp.observe_core(observation)?;
            }
            if observation.kind == "FunctionalResetStarted" {
                let source: crate::lifecycle::ResetSource =
                    serde_json::from_str(&observation.detail).map_err(|e| e.to_string())?;
                if matches!(source, crate::lifecycle::ResetSource::HbmReset) {
                    self.initialization.reset();
                    self.clock = clock_monitor(self.core.config())?;
                }
                self.invalidate_mission(observation.at, true)?;
                let valid = observation.at.checked_add(SimDuration(100_000_000))?;
                self.init_output_at = Some(valid);
                for pc in 0..2 {
                    self.output_queue.entry(observation.at).or_default().actions[pc]
                        .push(crate::read_pins::ReadPinAction::InterfaceUndefined);
                    self.output_queue.entry(valid).or_default().actions[pc]
                        .push(crate::read_pins::ReadPinAction::InterfaceDefault);
                }
            }
            if observation.kind == "InitializationAction" {
                let action: crate::lifecycle::InitAction =
                    serde_json::from_str(&observation.detail).map_err(|e| e.to_string())?;
                if action == crate::lifecycle::InitAction::ReleaseReset {
                    self.initialization
                        .synchronize(self.core.initialization_state());
                }
                if action == crate::lifecycle::InitAction::Complete {
                    self.initialization
                        .synchronize(crate::lifecycle::InitState::Ready);
                    self.mission_invalidated = None;
                }
            }
            if matches!(
                observation.kind.as_str(),
                "InitializationStateChanged" | "ModeRegistersUpdated" | "CommandCommitted"
            ) && self.initialization.state == crate::lifecycle::InitState::AwaitMrs
                && !self.initialization.completion_pending
            {
                let ready = self.core.next_initialization_ready_at()?;
                // The completion must enter the core at its own time; a ready
                // time the core has already closed cannot be honoured, so it
                // is an explicit error rather than a silently lost milestone.
                if let (Some(ready), Some(closed)) = (ready, self.confirmed_until)
                    && ready <= closed
                {
                    return Err(format!(
                        "initialization ready time {} fs precedes the pin confirmation frontier {} fs; tMOD shorter than decode plus input hold is unsupported",
                        ready.0, closed.0
                    ));
                }
                self.initialization.ready_at = ready;
            }
            if observation.kind == "ModeRegistersUpdated" {
                let update: crate::registers::WrapperModeUpdate =
                    serde_json::from_str(&observation.detail).map_err(|e| e.to_string())?;
                if update.before[0] != update.after[0]
                    && let Some(ca) = &mut self.ca_parity
                {
                    ca.wrapper_mode_change(
                        observation.at,
                        update.after[0].is_some_and(|v| v & 0x40 != 0),
                        update.update_delay_fs,
                    )?;
                }
                if update.before[8] != update.after[8] || update.before[11] != update.after[11] {
                    if let Some(duty) = &mut self.duty {
                        duty.mode(
                            observation.at,
                            update.after[8].is_some_and(|v| v & 2 != 0),
                            update.after[11].unwrap_or(0),
                            observation.id.clone(),
                            update.update_delay_fs,
                        )?;
                    }
                    if update.before[8].map(|v| v & 8) != update.after[8].map(|v| v & 8)
                        && let Some(alignment) = &mut self.alignment
                    {
                        alignment.mode(
                            observation.at,
                            update.after[8].is_some_and(|v| v & 8 != 0),
                            update.update_delay_fs,
                        )?;
                    }
                }
            }
            if observation.kind == "ChannelDisabled" && self.buffers_off_at.is_none() {
                let delay = self
                    .core
                    .config()
                    .raw()
                    .channel_disable
                    .as_ref()
                    .and_then(|c| c.buffer_disable.as_ref())
                    .map_or(0, |p| p.value);
                let off = observation.at.checked_add(SimDuration(delay))?;
                self.buffers_off_at = Some(off);
                for pc in 0..2 {
                    self.output_queue.entry(off).or_default().actions[pc].push(
                        crate::read_pins::ReadPinAction::Boundary(Some(Default::default())),
                    );
                }
            }
            if observation.kind == "ChannelIdOutputChanged" {
                let output: crate::ieee1500::ChannelIdOutput =
                    serde_json::from_str(&observation.detail).map_err(|e| e.to_string())?;
                for pc in 0..2 {
                    self.output_queue.entry(observation.at).or_default().actions[pc].push(
                        crate::read_pins::ReadPinAction::ChannelIdentification(output.drive_high),
                    );
                }
            }
            if observation.kind != "TestPortEvent" {
                continue;
            }
            let report: crate::ieee1500::PortReport =
                serde_json::from_str(&observation.detail).map_err(|e| e.to_string())?;
            // Section 6.8.2 b (REF:5988 steps 2-5): the AWORD MISR modes are
            // entered and left with CK stopped (CK_t LOW, CK_c HIGH) and R0
            // LOW. Checked at the UpdateWR that flips Enable, on the levels
            // the mission receivers held up to it; an asynchronous WRST_n
            // reset is not such a handover.
            let aword = self.core.loopback().aword_config.enabled;
            if aword != self.aword_seen {
                self.aword_seen = aword;
                if matches!(
                    report.event,
                    crate::ieee1500::PortEvent::Falling {
                        update: true,
                        select_wir: false
                    }
                ) {
                    let level = |pin: &str| self.sampler.inspect(pin).map(|p| p.value);
                    if level("CK_t")? != crate::pins::Logic::Zero
                        || level("CK_c")? != crate::pins::Logic::One
                        || level("R0")? != crate::pins::Logic::Zero
                        || !self.clock.stopped()
                    {
                        return Err(format!(
                            "AWORD MISR {} requires CK stopped (CK_t LOW, CK_c HIGH) and R0 LOW; section 6.8.2 b",
                            if aword { "entry" } else { "exit" }
                        ));
                    }
                }
            }
            self.initialization.hbm_reset = report.state.hbm_reset;
            if report.functional_reset.is_some() {
                self.initialization
                    .synchronize(self.core.initialization_state());
            }
            if report.destructive {
                self.invalidate_mission(observation.at, false)?;
                for pc in 0..2 {
                    self.output_queue.entry(observation.at).or_default().actions[pc].push(
                        if report
                            .state
                            .reset_required
                            .as_ref()
                            .is_some_and(|access| access.instruction == "CHANNEL_ID")
                        {
                            crate::read_pins::ReadPinAction::ChannelIdentification(
                                report.state.channel_id_output.drive_high,
                            )
                        } else {
                            crate::read_pins::ReadPinAction::InterfaceUndefined
                        },
                    );
                }
            }
            // EXTEST (section 13.5.2): RX tri-states the device drivers; TX
            // drives the WBR shift stage onto the bumps after tOVEXT.
            let extest = match report.state.instruction {
                crate::ieee1500::Instruction::ExtestRx { .. } => Some(true),
                crate::ieee1500::Instruction::ExtestTx { .. } => Some(false),
                _ => None,
            };
            match extest.filter(|_| report.state.selected() && !report.state.reset_asserted) {
                Some(rx) => {
                    let delay = self
                        .core
                        .config()
                        .raw()
                        .extest
                        .as_ref()
                        .map_or(0, |e| e.output_valid.value);
                    let bits = if rx {
                        vec![crate::pins::Logic::Z; crate::boundary::WBR_BITS]
                    } else {
                        report.state.boundary_bits().to_vec()
                    };
                    let valid = if rx {
                        observation.at
                    } else {
                        observation.at.checked_add(SimDuration(delay))?
                    };
                    // The host has put its AWORD/DWORD drivers into High-Z
                    // before loading EXTEST_TX (REF:13233).
                    // A release confirmed after the UpdateWIR edge was
                    // still a host driver at that edge.
                    if !rx && self.boundary_tx.is_none() {
                        let levels: Vec<_> = self
                            .controller_levels
                            .iter()
                            .map(|(pin, value)| {
                                let released_late = self
                                    .controller_released
                                    .get(pin)
                                    .is_some_and(|t| *t > observation.at);
                                (
                                    pin.clone(),
                                    if released_late {
                                        crate::pins::Logic::X
                                    } else {
                                        *value
                                    },
                                )
                            })
                            .collect();
                        self.check_extest_tx_bumps(levels.iter().map(|(p, v)| (p, *v)))?;
                    }
                    let channel = report.state.channel();
                    if rx {
                        // RX (or TX->RX): outputs tri-state now. Loading
                        // RX is destructive, so the mission invalidation
                        // above already dropped any TX value in flight.
                        if !self.boundary_active || self.boundary_tx.is_some() {
                            self.boundary_active = true;
                            self.boundary_tx = None;
                            self.queue_boundary_outputs(observation.at, channel, &bits);
                        }
                    } else {
                        let entering = self.boundary_tx.is_none();
                        let drive = self.boundary_tx.get_or_insert_with(BoundaryDrive::entering);
                        if entering || drive.latest() != bits.as_slice() {
                            self.boundary_active = true;
                            drive.settle(observation.at);
                            drive.pending.push((observation.at, valid, bits));
                            let times: Vec<SimTime> = std::iter::once(observation.at)
                                .chain(drive.pending.iter().map(|e| e.1))
                                .collect();
                            let values: Vec<_> =
                                times.iter().map(|t| (*t, drive.values_at(*t))).collect();
                            self.cancel_boundary_outputs(observation.at);
                            for (time, values) in values {
                                self.queue_boundary_outputs(time, channel, &values);
                            }
                        }
                    }
                }
                None if self.boundary_active => {
                    self.boundary_active = false;
                    self.boundary_tx = None;
                    // A TX output not yet valid never takes the bus back.
                    self.cancel_boundary_outputs(observation.at);
                    for pc in 0..2 {
                        self.output_queue.entry(observation.at).or_default().actions[pc]
                            .push(crate::read_pins::ReadPinAction::Boundary(None));
                    }
                }
                None => {}
            }
            if matches!(report.event, crate::ieee1500::PortEvent::Reset)
                && !matches!(
                    self.initialization.state,
                    crate::lifecycle::InitState::ResetHeld | crate::lifecycle::InitState::Unpowered
                )
            {
                for pc in 0..2 {
                    self.output_queue.entry(observation.at).or_default().actions[pc]
                        .push(crate::read_pins::ReadPinAction::InterfaceDefault);
                }
            }
        }
        Ok(())
    }
    fn resolve_wrapper_faults(&mut self, at: SimTime) -> Result<()> {
        let mut message = None;
        let mut pending = vec![];
        for fault in std::mem::take(&mut self.pending_wsp_faults) {
            if at < fault.detected_at.checked_add(self.hold)? {
                pending.push(fault);
                continue;
            }
            // The pin only withholds evidence until every earlier input is
            // confirmed; the core decides whether a prior cancellation has
            // superseded the fault.
            let text = fault.message();
            if self.core.fail_physical_write(fault)? {
                message.get_or_insert(text);
            }
        }
        self.pending_wsp_faults = pending;
        message.map_or(Ok(()), Err)
    }
    pub fn alignment(&self) -> Option<&crate::wdqs_alignment::AlignmentView> {
        self.alignment
            .as_ref()
            .map(super::wdqs_alignment::Alignment::view)
    }
    pub fn duty_cycle(&self) -> Option<&crate::duty_cycle::MonitorView> {
        self.duty.as_ref().map(super::duty_cycle::Monitor::view)
    }
    pub fn mode_register(&self, address: u8) -> Result<Option<u8>> {
        self.core.mode_register(address)
    }
    pub fn bank(&self, bank: BankKey) -> BankState {
        self.core.bank(bank)
    }
    /// Maps a core READ output time to its pin time: tDQSS + tWDQS2DQ_O +
    /// data skew of the read strobe contract (zero without one).
    fn read_output_shift(&self) -> Result<impl Fn(SimTime) -> Result<SimTime> + use<>> {
        let shift = self.read_config.as_ref().map_or(Ok(0i64), |c| {
            i64::try_from(c.output_delay.0 + c.data_skew.0)
                .ok()
                .and_then(|v| v.checked_add(c.dqss_fs))
                .and_then(|v| v.checked_add(c.anchor()))
                .ok_or("READ output offset overflow")
        })?;
        Ok(move |at: SimTime| {
            at.0.checked_add_signed(shift)
                .map(SimTime)
                .ok_or_else(|| "READ output time overflow".to_string())
        })
    }
    pub fn drain_read_pins(&mut self) -> Vec<(u8, crate::read_pins::ReadPinSnapshot)> {
        std::mem::take(&mut self.output_snapshots)
    }
    pub fn drain_ca_reports(&mut self) -> Vec<crate::ca_parity::CaParityReport> {
        self.ca_recorded = 0;
        std::mem::take(&mut self.ca_reports)
    }
    /// External Table 44 band evidence for this channel's refresh obligation.
    pub fn enqueue_refresh_band(
        &mut self,
        at: SimTime,
        band: crate::thermal::RefreshBand,
        source: &str,
    ) -> Result<()> {
        self.core.enqueue_refresh_band(at, band, source)?;
        // The core's new work must be visible to next_completion at once.
        self.register_wakes()
    }
    pub fn diagnostics(&self) -> &[crate::response::Diagnostic] {
        self.core.diagnostics()
    }
    pub fn set_report_policy(&mut self, policy: crate::response::ReportPolicy) {
        self.core.set_report_policy(policy);
    }
    /// The host resumes after a pausing report; further advances fail until then.
    pub fn resume_after_report(&mut self) -> Result<()> {
        self.core.resume_after_report()
    }
    /// CA parity reports become core report diagnostics once their advance
    /// has completed, so a Pause takes effect after the commands of that
    /// advance executed and never splits a transactional step.
    fn record_ca_reports(&mut self) -> Result<()> {
        while let Some(report) = self.ca_reports.get_mut(self.ca_recorded) {
            report.host_action = self.core.record_ca_parity(report)?;
            self.ca_recorded += 1;
        }
        Ok(())
    }
    pub fn drain_ca_outputs(&mut self) -> Vec<crate::ca_parity::CaParityOutput> {
        self.ca_parity
            .as_mut()
            .map_or_else(Vec::new, super::ca_parity::CaParity::drain_outputs)
    }
    pub fn aerr(&self) -> Option<crate::pins::Logic> {
        self.ca_parity
            .as_ref()
            .filter(|ca| !ca.monitor_only())
            .map(super::ca_parity::CaParity::level)
    }
    pub fn pending_ca_reports(&self) -> Vec<&crate::ca_parity::CaParityReport> {
        self.ca_parity
            .as_ref()
            .map_or_else(Vec::new, |ca| ca.pending_reports())
    }
    pub fn read_memory(&self, address: crate::memory::BurstAddress) -> [crate::memory::Beat; 8] {
        self.core.read_memory(address)
    }
    pub fn read_memory_evidence(
        &self,
        address: crate::memory::BurstAddress,
    ) -> [crate::data_trust::DataEvidence; 8] {
        self.core.read_memory_evidence(address)
    }

    pub fn confirmed_until(&self) -> Option<SimTime> {
        self.confirmed_until
    }
    /// This session's channel identity for its IEEE1500 wrapper (a = 0).
    pub fn on_channel(mut self, channel: u8) -> Self {
        self.core.set_channel(channel);
        self
    }
    pub(crate) fn set_channel_available(&mut self, mask: u16) {
        self.core.set_channel_available(mask);
    }
    /// The READ output contract now in force (rebound per CK period).
    pub fn read_contract(&self) -> Option<&crate::read_strobe::ReadStrobeConfig> {
        self.read_config.as_ref()
    }
    pub fn config(&self) -> &ValidatedConfig {
        self.core.config()
    }
    pub(crate) fn core(&self) -> &Simulator {
        &self.core
    }
    /// Drops every queued scan drive at or after `from` (a superseded or
    /// ended EXTEST_TX output generation).
    fn cancel_boundary_outputs(&mut self, from: SimTime) {
        for (_, work) in self.output_queue.range_mut(from..) {
            for actions in &mut work.actions {
                actions
                    .retain(|a| !matches!(a, crate::read_pins::ReadPinAction::Boundary(Some(_))));
            }
        }
    }
    /// Queues the WBR bump `values` onto both pseudo channels' buses at `at`.
    fn queue_boundary_outputs(&mut self, at: SimTime, channel: u8, values: &[crate::pins::Logic]) {
        let mut maps: [std::collections::BTreeMap<String, crate::pins::Logic>; 2] =
            Default::default();
        for (pin, bit) in crate::boundary::wbr_pins(channel).into_iter().zip(values) {
            if let Some((pc, local)) = pin.as_deref().and_then(boundary_local) {
                maps[pc].insert(local, *bit);
            }
        }
        for (pc, map) in maps.into_iter().enumerate() {
            self.output_queue.entry(at).or_default().actions[pc]
                .push(crate::read_pins::ReadPinAction::Boundary(Some(map)));
        }
    }
    /// EXTEST_RX/TX is current on this selected channel: the AWORD and
    /// DWORD bumps carry scan data (section 13.5.2).
    fn scanning(&self) -> bool {
        let port = self.core.test_port();
        matches!(
            port.instruction,
            crate::ieee1500::Instruction::ExtestRx { .. }
                | crate::ieee1500::Instruction::ExtestTx { .. }
        ) && port.selected()
            && !port.reset_asserted
    }
    /// A host level other than Z on a WBR bump while EXTEST_TX makes the
    /// bump a device output is a host error.
    fn check_extest_tx_bumps<'a>(
        &self,
        levels: impl Iterator<Item = (&'a String, crate::pins::Logic)>,
    ) -> Result<()> {
        let bumps = crate::boundary::wbr_pins(self.core.test_port().channel());
        for (pin, value) in levels {
            if value != crate::pins::Logic::Z && bumps.iter().flatten().any(|b| b == pin) {
                return Err(format!(
                    "EXTEST_TX: the host drives {pin} {value:?} while the channel's AWORD/DWORD bumps are outputs; the host puts its drivers into High-Z before loading EXTEST_TX (section 13.5.2)"
                ));
            }
        }
        Ok(())
    }
    /// EXTEST_TX outputs on every WBR bump at `at` (Table 110 order, with
    /// the pin name); X before tOVEXT has elapsed; empty outside EXTEST_TX.
    pub fn boundary_outputs(&self, at: SimTime) -> Vec<(Option<String>, crate::pins::Logic)> {
        let Some(drive) = &self.boundary_tx else {
            return vec![];
        };
        crate::boundary::wbr_pins(self.core.test_port().channel())
            .into_iter()
            .zip(drive.values_at(at))
            .collect()
    }
    pub(crate) fn set_device_repair_lock(
        &mut self,
        lock: Option<crate::ieee1500::DestructiveAccess>,
    ) {
        self.core.set_device_repair_lock(lock);
    }
    pub fn inspect_core(&self) -> crate::device::Inspection {
        self.core.inspect()
    }
    /// The core's loopback (MISR/LFSR) state.
    pub fn loopback(&self) -> &crate::loopback::LoopbackState {
        self.core.loopback()
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    /// Every component's next due work as `(wake, source, physical,
    /// confirm)`. A physical event that needs the input hold to be confirmed
    /// wakes at `physical + hold`; receivers and samplers report their own
    /// confirmation time; deadlines wake at the deadline itself.
    fn wake_sources(&self) -> Vec<(SimTime, WakeSource, Option<SimTime>, Option<SimTime>)> {
        let hold = self.hold;
        let held = |source, physical: Option<SimTime>| {
            physical.and_then(|p| {
                p.checked_add(hold)
                    .ok()
                    .map(|wake| (wake, source, Some(p), Some(wake)))
            })
        };
        let confirmed =
            |source, confirm: Option<SimTime>| confirm.map(|c| (c, source, None, Some(c)));
        let deadline = |source, at: Option<SimTime>| at.map(|d| (d, source, Some(d), None));
        let after_confirmed = |wake: &(SimTime, WakeSource, Option<SimTime>, Option<SimTime>)| {
            self.confirmed_until
                .and_then(|c| c.checked_add(hold).ok())
                .is_none_or(|previous| wake.0 > previous)
        };
        let mut wakes = vec![];
        wakes.extend(confirmed(
            WakeSource::CaSampleHold,
            self.sampler.next_completion(),
        ));
        wakes.extend(deadline(
            WakeSource::InitializationReady,
            self.initialization.ready_at,
        ));
        wakes.extend(held(WakeSource::InitializationOutput, self.init_output_at));
        wakes.extend(deadline(
            WakeSource::ClockEdgeDeadline,
            (self.mission_invalidated.is_none() && self.initialization.mission()
                || self.initialization.clock_required())
            .then(|| self.clock.next_deadline())
            .flatten(),
        ));
        wakes.extend(held(WakeSource::LowPowerOutput, self.output_wake));
        wakes.extend(held(
            WakeSource::LowPowerTransition,
            self.power
                .as_ref()
                .and_then(|p| p.next_transition(self.core.config().raw().ck_period_fs)),
        ));
        for (pc, receiver) in self.read_receivers.iter().enumerate() {
            if let Some((_, r)) = receiver {
                wakes.extend(confirmed(
                    WakeSource::ReadStrobe(pc as u8),
                    r.next_completion(),
                ));
            }
        }
        for (pc, receiver) in self.write_receivers.iter().enumerate() {
            if let Some(r) = receiver {
                wakes.extend(confirmed(
                    WakeSource::WriteSampleHold(pc as u8),
                    r.next_sample_completion(),
                ));
            }
        }
        wakes.extend(deadline(
            WakeSource::PhysicalEdgeDeadline,
            (self.pending_wsp_faults.is_empty() && self.initialization.mission())
                .then(|| self.core.next_physical_write_deadline())
                .flatten(),
        ));
        for fault in &self.pending_wsp_faults {
            wakes.extend(held(WakeSource::WrapperFault, Some(fault.detected_at)));
        }
        wakes.extend(
            held(
                WakeSource::DutyCycleOutput,
                self.duty
                    .as_ref()
                    .and_then(super::duty_cycle::Monitor::next_output),
            )
            .filter(after_confirmed),
        );
        wakes.extend(
            held(
                WakeSource::AlignmentOutput,
                self.alignment
                    .as_ref()
                    .and_then(super::wdqs_alignment::Alignment::next_output),
            )
            .filter(after_confirmed),
        );
        wakes.extend(held(WakeSource::CoreEvent, self.core.next_event_at()));
        // EXTEST_TX output becoming valid (tOVEXT) needs no further input.
        wakes.extend(
            held(
                WakeSource::BoundaryOutput,
                self.boundary_tx.as_ref().and_then(|d| {
                    d.pending
                        .iter()
                        .map(|e| e.1)
                        .find(|valid| self.confirmed_until.is_none_or(|c| *valid > c))
                }),
            )
            .filter(after_confirmed),
        );
        // The buffers turning off at tCHDIS needs no further input.
        wakes.extend(
            held(WakeSource::ChannelDisableBuffers, self.buffers_off_at).filter(after_confirmed),
        );
        wakes.extend(held(
            WakeSource::CaParityOutput,
            self.ca_parity
                .as_ref()
                .and_then(super::ca_parity::CaParity::next_output),
        ));
        wakes
    }
    fn advance_power_outputs(&mut self, through: SimTime) -> Result<()> {
        use crate::pin_power::Transition;
        let ck = self.core.config().raw().ck_period_fs;
        let transitions = if let Some(power) = &mut self.power {
            power.transitions(through, ck)?
        } else {
            vec![]
        };
        for transition in transitions {
            match transition {
                Transition::SuspendParity(at) => {
                    if let Some(ca) = &mut self.ca_parity
                        && let Some(report) = ca.suspend(at)?
                    {
                        self.ca_reports.push(report);
                    }
                }
                Transition::DisableOutputs(at) => {
                    for actions in &mut self.output_queue.entry(at).or_default().actions {
                        actions.push(crate::read_pins::ReadPinAction::LowPower);
                    }
                }
                Transition::Resume(_at) => {
                    if let Some(ca) = &mut self.ca_parity {
                        ca.resume();
                    }
                    self.power = None;
                }
            }
        }
        if let Some(at) = self.output_wake.filter(|at| *at <= through) {
            for actions in &mut self.output_queue.entry(at).or_default().actions {
                actions.push(crate::read_pins::ReadPinAction::Wake);
            }
            self.output_wake = None;
        }
        Ok(())
    }
    pub fn drain_observations(&mut self) -> Vec<Observation> {
        let mut observations = self.core.drain_observations();
        observations.append(&mut self.pin_observations);
        observations.sort_by_key(|o| o.at);
        observations
    }
    pub fn advance(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<()> {
        self.advance_with_ecc(at, drives, &[])
    }
    /// Supply vendor-engine evidence alongside external drives, atomically.
    /// Evidence addresses the native READ transfer, not a new pin command.
    pub fn advance_with_ecc(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
        outcomes: &[crate::ecc::ReadOutcome],
    ) -> Result<()> {
        self.advance_with_engine(at, drives, outcomes, &[])
    }
    /// Completed internal ECS observations share the external input boundary;
    /// they are not encoded as controller commands or DQ pin writes.
    pub fn advance_with_engine(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
        outcomes: &[crate::ecc::ReadOutcome],
        ecs: &[crate::ecs::Cycle],
    ) -> Result<()> {
        self.advance_with_power(at, drives, outcomes, ecs, false)
    }
    /// An external assertion of stable supplies, not a fabricated JEDEC pin.
    /// Required for Reset startup; no analog ramp is inferred from RESET_n.
    pub fn advance_with_power(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
        outcomes: &[crate::ecc::ReadOutcome],
        ecs: &[crate::ecs::Cycle],
        power_stable: bool,
    ) -> Result<()> {
        if self.core.paused_after_report().is_some() {
            return Err("pin session paused after non-rejecting diagnostic".into());
        }
        // Delivered outputs only accumulate until the host drains them; keep
        // them out of the transactional copy so a step costs O(state), not
        // O(history), and restore them in front of this step's additions.
        let snapshots = std::mem::take(&mut self.output_snapshots);
        let observations = std::mem::take(&mut self.pin_observations);
        let mut staged = self.clone();
        let result = if staged.wsp.is_some() {
            staged.apply_joint(at, drives, outcomes, ecs, power_stable)
        } else {
            staged.apply(
                at,
                BufferedPinInput {
                    drives: drives.to_vec(),
                    outcomes: outcomes.to_vec(),
                    ecs: ecs.to_vec(),
                    power_stable,
                },
            )
        };
        let committed = result.is_ok() || staged.stopped;
        if committed {
            *self = staged;
        }
        let mut delivered = snapshots;
        delivered.append(&mut self.output_snapshots);
        self.output_snapshots = delivered;
        let mut observed = observations;
        observed.append(&mut self.pin_observations);
        self.pin_observations = observed;
        if committed {
            // Reports detected before a stop still enter the core; the stop
            // dominates any Pause they request.
            self.record_ca_reports()?;
        }
        result
    }
    /// One timestamp of pin input enters the kernel as a Drive event; the
    /// pipeline then runs as region stages (SPEC section 6): Resolve, Sample,
    /// Evaluate, Commit and Audit at the same time and delta.
    fn apply(&mut self, at: SimTime, input: BufferedPinInput) -> Result<()> {
        if self.stopped {
            return Err("ACT pin session stopped after violation".into());
        }
        self.kernel
            .schedule(at, crate::sim::Region::Drive, PinWork::Drive(input))?;
        self.run_kernel(at, false)
    }
    /// Run pin work through `through` in kernel order. Each due wake or
    /// input timestamp runs the region pipeline once at its own time, so the
    /// result does not depend on how often the host polls; same-time input
    /// and wakes share one pipeline. With `frontier`, a pipeline also runs at
    /// `through` itself (the joint WSP path confirms through that time).
    fn run_kernel(&mut self, through: SimTime, frontier: bool) -> Result<()> {
        // The host may have changed component state since the last pipeline
        // (e.g. wrapper operations handed to the core), so wakes are rebuilt
        // from the current state before anything runs.
        self.register_wakes()?;
        let mut frontier_scheduled = false;
        loop {
            if frontier
                && !frontier_scheduled
                && self.kernel.next_at().is_none_or(|t| t > through)
                && self.mission_until.is_none_or(|last| last < through)
            {
                frontier_scheduled = true;
                self.kernel.schedule(
                    through,
                    crate::sim::Region::Drive,
                    PinWork::Drive(BufferedPinInput::default()),
                )?;
            }
            let Some(next) = self.kernel.next_at().filter(|t| *t <= through) else {
                break;
            };
            let (key, work) = self.kernel.pop().expect("kernel nonempty");
            // A malformed batch fails while routing and resolving drives: an
            // input error the host may correct at the same timestamp, not a
            // pipeline violation.
            let input_stage = matches!(work, PinWork::Drive(_) | PinWork::Stage(PinStage::Resolve));
            let result = match work {
                PinWork::Drive(input) => {
                    if self.mission_until.is_some_and(|last| key.at <= last) {
                        Err("pin input at an already processed timestamp".into())
                    } else {
                        self.core.enqueue_ecc_reads(key.at, input.outcomes)?;
                        self.core.enqueue_ecs_cycles(key.at, input.ecs)?;
                        let pending = self.stage.get_or_insert_with(|| StageContext::new(key.at));
                        pending.drives.extend(input.drives);
                        pending.power_stable |= input.power_stable;
                        self.start_pipeline(key.at)
                    }
                }
                PinWork::Wake { .. } => {
                    if self.mission_until.is_some_and(|last| key.at <= last) {
                        Ok(())
                    } else {
                        self.stage.get_or_insert_with(|| StageContext::new(key.at));
                        self.start_pipeline(key.at)
                    }
                }
                PinWork::Stage(stage) => self.run_stage(key.at, stage),
            };
            if let Err(error) = result {
                self.stage = None;
                self.kernel.retain(|_, w| !matches!(w, PinWork::Stage(_)));
                if !input_stage {
                    self.fail_pipeline(next, &error)?;
                }
                return Err(error);
            }
        }
        self.register_wakes()
    }
    fn start_pipeline(&mut self, at: SimTime) -> Result<()> {
        let pending = self
            .stage
            .as_mut()
            .ok_or("internal: pin stage context missing")?;
        if !pending.scheduled {
            pending.scheduled = true;
            self.kernel.schedule(
                at,
                crate::sim::Region::Resolve,
                PinWork::Stage(PinStage::Resolve),
            )?;
        }
        Ok(())
    }
    /// Replace the registered wakes by the components' current next work.
    fn register_wakes(&mut self) -> Result<()> {
        self.kernel
            .retain(|_, w| !matches!(w, PinWork::Wake { .. }));
        let after = self.mission_until;
        for (at, source, physical, confirm) in self.wake_sources() {
            if after.is_some_and(|last| at <= last) {
                continue;
            }
            self.kernel.schedule(
                at,
                crate::sim::Region::Completion,
                PinWork::Wake {
                    source,
                    physical,
                    confirm,
                },
            )?;
        }
        Ok(())
    }
    fn run_stage(&mut self, at: SimTime, stage: PinStage) -> Result<()> {
        let next = match stage {
            PinStage::Resolve => {
                self.stage_resolve(at)?;
                Some((crate::sim::Region::Sample, PinStage::Sample))
            }
            PinStage::Sample => {
                self.stage_sample(at)?;
                Some((crate::sim::Region::Evaluate, PinStage::Evaluate))
            }
            PinStage::Evaluate => {
                self.stage_evaluate(at)?;
                Some((crate::sim::Region::Commit, PinStage::Commit))
            }
            PinStage::Commit => {
                self.stage_commit(at)?;
                Some((crate::sim::Region::Audit, PinStage::Audit))
            }
            PinStage::Audit => {
                self.stage_audit(at)?;
                self.stage = None;
                self.mission_until = Some(at);
                self.register_wakes()?;
                None
            }
        };
        if let Some((region, stage)) = next {
            self.kernel.schedule(at, region, PinWork::Stage(stage))?;
        }
        Ok(())
    }
    fn fail_pipeline(&mut self, at: SimTime, error: &str) -> Result<()> {
        let error = error.to_string();
        self.stopped = true;
        self.assembler.invalidate_clock();
        if let Some(column) = &mut self.column {
            column.invalidate_clock();
        }
        self.pin_observations.push(Observation {
            command: None,
            at,
            kind: "PinViolation".into(),
            id: String::new(),
            detail: error,
            beat: None,
            data_evidence: None,
            index: None,
        });
        // A CK fault is a typed channel obligation failure in the common
        // response, not only a pin-local violation string.
        if let Some(fault) = self.clock.take_fault() {
            self.core.fail_clock(fault)?;
        }
        Ok(())
    }
    /// Drive and Resolve regions: route controller drives and resolve buses;
    /// sample the CA/CK receivers.
    fn stage_resolve(&mut self, at: SimTime) -> Result<()> {
        let pending = self
            .stage
            .as_mut()
            .ok_or("internal: pin stage context missing")?;
        let mut physical_drives = std::mem::take(&mut pending.drives);
        // The host's levels are recorded before any buffer filtering: a
        // re-enabled receiver sees the level held now (section 13.5.16).
        for drive in &physical_drives {
            let before = self
                .controller_levels
                .insert(drive.pin.clone(), drive.value);
            if drive.value == crate::pins::Logic::Z
                && before.is_some_and(|l| l != crate::pins::Logic::Z)
            {
                self.controller_released.insert(drive.pin.clone(), at);
            }
        }
        // Section 13.5.16: a disabled channel turns its AWORD and DWORD
        // input and output buffers off (by tCHDIS after the UpdateWR); CK
        // and WDQS may float. Only the common reset and wrapper pins still
        // reach it. Until then the receivers stay on, though the core
        // already refuses every mission command.
        let disabled = self.core.channel_disabled();
        if disabled && self.buffers_off_at.is_none() {
            self.buffers_off_at = Some(at);
            for pc in 0..2 {
                self.output_queue.entry(at).or_default().actions[pc].push(
                    crate::read_pins::ReadPinAction::Boundary(Some(Default::default())),
                );
            }
        }
        if !disabled && let Some(off) = self.buffers_off_at.take() {
            // Re-enabled (both resets LOW). RESET_n LOW is a functional
            // reset, whose mission invalidation already dropped a buffer-off
            // still pending from tCHDIS. The receivers turn back on at the
            // host's current levels; edges while they were off are gone.
            if at > off {
                let fresh: std::collections::BTreeSet<String> =
                    physical_drives.iter().map(|d| d.pin.clone()).collect();
                physical_drives.extend(
                    self.controller_levels
                        .iter()
                        .filter(|(pin, _)| {
                            !fresh.contains(*pin)
                                && !crate::pin_stack::SHARED_PINS.contains(&pin.as_str())
                        })
                        .map(|(pin, value)| PinDrive {
                            pin: pin.clone(),
                            driver: crate::pins::Driver::Controller,
                            value: *value,
                        }),
                );
            }
            for pc in 0..2 {
                self.output_queue.entry(at).or_default().actions[pc]
                    .push(crate::read_pins::ReadPinAction::Boundary(None));
            }
        }
        if self.buffers_off_at.is_some_and(|off| at >= off) {
            physical_drives.retain(|d| crate::pin_stack::SHARED_PINS.contains(&d.pin.as_str()));
        }
        // Section 13.5.2 (REF:13233-13235): under EXTEST_TX every AWORD and
        // DWORD bump is a device output; a host driver on one contends.
        if self.boundary_tx.is_some() {
            self.check_extest_tx_bumps(physical_drives.iter().map(|d| (&d.pin, d.value)))?;
        }
        if self.core.config().raw().extest.is_some() {
            let channel = self.core.test_port().channel();
            let view = crate::boundary::wbr_pins(channel)
                .into_iter()
                .map(|pin| match pin {
                    // Reserved bits read 0 (Table 110).
                    None => crate::pins::Logic::Zero,
                    Some(pin) => self
                        .controller_levels
                        .get(&pin)
                        .copied()
                        .filter(|l| l.known().is_some())
                        .unwrap_or(crate::pins::Logic::X),
                })
                .collect();
            self.core.set_boundary_view(at, view);
        }
        // Section 6.7: receivers see logical lanes. A repaired bump's input
        // buffer is off; a remapped lane is read from its new bump; RA/RD
        // carry the chain's last lane or nothing. A mapping change re-routes
        // every lane from the bumps' current levels.
        let lanes = self.core.lane_repair();
        let mapping = lanes.mapping();
        let version = lanes.version;
        // Validate the raw batch: routing keys drives by bump and would
        // otherwise collapse a duplicate update.
        let mut seen = std::collections::BTreeSet::new();
        if physical_drives
            .iter()
            .any(|d| !seen.insert((d.pin.as_str(), d.driver)))
        {
            return Err("duplicate driver update in pin batch".into());
        }
        // Under EXTEST_RX the output bumps are tri-stated and sampled like
        // any other (section 13.5.2); they have no receiver path.
        let port = self.core.test_port();
        if self.core.config().raw().extest.is_some()
            && matches!(
                port.instruction,
                crate::ieee1500::Instruction::ExtestRx { .. }
            )
            && port.selected()
            && !port.reset_asserted
        {
            physical_drives.retain(|d| {
                !matches!(
                    d.pin.as_str(),
                    "RDQS0_t"
                        | "RDQS0_c"
                        | "RDQS1_t"
                        | "RDQS1_c"
                        | "DERR0"
                        | "DERR1"
                        | "AERR"
                        | "TEMP0"
                        | "TEMP1"
                        | "CATTRIP"
                )
            });
        }
        let mut data_physical: [Vec<PinDrive>; 2] = [Vec::new(), Vec::new()];
        let mut changed = std::collections::BTreeSet::new();
        let mut routed = Vec::new();
        for drive in &physical_drives {
            if crate::lane_repair::LaneMapping::governs(&drive.pin) {
                if let Some((pc, pin)) = crate::lane_repair::dword_local(&drive.pin) {
                    data_physical[pc].push(PinDrive {
                        pin,
                        ..drive.clone()
                    });
                }
                self.lane_physical.insert(drive.pin.clone(), drive.clone());
                changed.insert(drive.pin.clone());
            } else {
                routed.push(drive.clone());
            }
        }
        if version != self.lane_version {
            // Every logical lane takes its new bump; one whose new bump was
            // never driven has no controller drive (Z), not the old level.
            self.lane_version = version;
            changed.extend(mapping.input.keys().cloned());
            for (pc, bus) in self.output_buses.iter_mut().enumerate() {
                let (out, disabled) = mapping.local_output(pc);
                bus.set_lane_map(out, disabled);
            }
        }
        for bump in changed {
            let Some(logical) = mapping.input.get(&bump) else {
                continue;
            };
            // Clearing an old drive never adds an input the session does not
            // instantiate (no DWORD without write data, no column bus).
            let instantiated = if crate::lane_repair::dword_local(logical).is_some() {
                self.write_config.is_some()
            } else if logical.starts_with('C') || logical == "APAR" || logical == "ARFU" {
                self.column.is_some()
            } else {
                true
            };
            if !instantiated && !self.lane_physical.contains_key(&bump) {
                continue;
            }
            let (driver, value) = self.lane_physical.get(&bump).map_or(
                (crate::pins::Driver::Controller, crate::pins::Logic::Z),
                |d| (d.driver, d.value),
            );
            routed.push(PinDrive {
                pin: logical.clone(),
                driver,
                value,
            });
        }
        let drives = &routed[..];
        let mut control = Vec::new();
        let mut data: [Vec<PinDrive>; 2] = [Vec::new(), Vec::new()];
        for drive in drives {
            let mapped = match drive.pin.as_str() {
                "WDQS0_t" => Some((0, "WDQS_t".into())),
                "WDQS0_c" => Some((0, "WDQS_c".into())),
                "WDQS1_t" => Some((1, "WDQS_t".into())),
                "WDQS1_c" => Some((1, "WDQS_c".into())),
                "DPAR0" => Some((0, "DPAR".into())),
                "DPAR1" => Some((1, "DPAR".into())),
                name if name.starts_with("SEV") => name
                    .strip_prefix("SEV")
                    .and_then(|n| n.parse::<usize>().ok())
                    .filter(|i| *i < 4)
                    .map(|i| (i / 2, format!("SEV{}", i % 2))),
                name if name.starts_with("ECC") => name
                    .strip_prefix("ECC")
                    .and_then(|n| n.parse::<usize>().ok())
                    .filter(|i| *i < 4)
                    .map(|i| (i / 2, format!("ECC{}", i % 2))),
                name => name
                    .strip_prefix("DQ")
                    .and_then(|n| n.parse::<usize>().ok())
                    .filter(|i| *i < 64)
                    .map(|i| (i / 32, format!("DQ{}", i % 32)))
                    .or_else(|| {
                        name.strip_prefix("DBI")
                            .and_then(|n| n.parse::<usize>().ok())
                            .filter(|i| *i < 8)
                            .map(|i| (i / 4, format!("DBI{}", i % 4)))
                    })
                    .or_else(|| {
                        // RD[3:0]: RD0/RD1 in DWORD0, RD2/RD3 in DWORD1
                        // (Table 1, section 6.7.2). Without lane repair the
                        // input buffer is off: driven, never sampled.
                        name.strip_prefix("RD")
                            .and_then(|n| n.parse::<usize>().ok())
                            .filter(|i| *i < 4)
                            .map(|i| (i / 2, format!("RD{}", i % 2)))
                    }),
            };
            if let Some((pc, pin)) = mapped {
                if self.write_config.is_none() {
                    return Err("data pins require write-data session".into());
                }
                // DPAR and WDQS cannot be remapped (6.7.2): same bump.
                if !crate::lane_repair::LaneMapping::governs(&drive.pin) {
                    data_physical[pc].push(PinDrive {
                        pin: pin.clone(),
                        ..drive.clone()
                    });
                }
                data[pc].push(PinDrive {
                    pin,
                    ..drive.clone()
                });
            } else {
                control.push(drive.clone());
            }
        }
        for (pc, updates) in data.iter().enumerate() {
            self.data_buses[pc].resolve(at, updates)?;
        }
        let batch = self.sampler.advance(at, &control)?;
        // Table 92 tCIPW: a known CA level narrower than the minimum that no
        // edge sampled is still an input violation while the receivers are
        // enabled (mission mode; in low power only R0, Tables 40/41). A
        // sampled one faults its sample instead. Before mission mode (reset,
        // initialization) the monitor is not applied (SPEC: not covered).
        let ck = self.core.config().raw().ck_period_fs;
        let low_power = self
            .power
            .as_ref()
            .is_some_and(|p| p.disabled_at(at, ck) && p.exit.is_none());
        if self.initialization.mission()
            && let Some(p) = batch
                .narrow_pulses
                .iter()
                .find(|p| !low_power || p.pin == "R0")
        {
            return Err(format!(
                "tCIPW: {} held a level from {} fs to {} fs, below the {} fs minimum pulse width (Table 92)",
                p.pin,
                p.from.0,
                p.to.0,
                self.sampler.pulse_width().0
            ));
        }
        let pending = self
            .stage
            .as_mut()
            .ok_or("internal: pin stage context missing")?;
        pending.data = data;
        pending.data_physical = data_physical;
        pending.batch = Some(batch);
        Ok(())
    }
    /// Sample region: initialization inputs, CK monitor, training/DCM inputs,
    /// strobe receivers and the physical-edge ledger.
    fn stage_sample(&mut self, at: SimTime) -> Result<()> {
        let mut context = self
            .stage
            .take()
            .ok_or("internal: pin stage context missing")?;
        let power_stable = context.power_stable;
        let data = std::mem::take(&mut context.data);
        let data_physical = std::mem::take(&mut context.data_physical);
        let batch = context.batch.take().ok_or("internal: pin batch missing")?;
        let result: Result<()> = (|| {
            let static_low = self.sampler.inspect("CK_t")?.value == crate::pins::Logic::Zero
                && self.sampler.inspect("CK_c")?.value == crate::pins::Logic::One;
            let ck_floating = self.sampler.inspect("CK_t")?.value == crate::pins::Logic::Z
                && self.sampler.inspect("CK_c")?.value == crate::pins::Logic::Z;
            let initial_pde = [false, true, false, true]
                .into_iter()
                .enumerate()
                .all(|(i, b)| {
                    self.sampler
                        .inspect(&format!("R{i}"))
                        .is_ok_and(|p| p.value.known() == Some(b))
                })
                && (0..3).all(|i| {
                    self.sampler
                        .inspect(&format!("C{i}"))
                        .is_ok_and(|p| p.value == crate::pins::Logic::One)
                });
            // Under EXTEST the AWORD carries scan data, not PDE/PDX drives
            // (section 13.5.2).
            let scan = self.scanning();
            let initial_pde = initial_pde && !scan;
            let init_actions = self.initialization.observe_inputs(
                (!self.sampler.inspect("RESET_n")?.drivers.is_empty())
                    .then_some(self.sampler.inspect("RESET_n")?.value),
                self.sampler.inspect("WRST_n")?.value,
                if static_low {
                    crate::pin_initialization::CkLevel::StaticLow
                } else if ck_floating {
                    crate::pin_initialization::CkLevel::Floating
                } else {
                    crate::pin_initialization::CkLevel::Other
                },
                initial_pde,
                // A scanned CK pattern is capture data, not a CK start.
                batch.edge.filter(|_| !scan),
                power_stable,
            )?;
            for action in init_actions {
                if matches!(action, crate::lifecycle::InitAction::FunctionalReset { .. }) {
                    // Beats sampled before the reset belong to the accepted
                    // WRITE, as on the command path; settle them first.
                    for receiver in self.write_receivers.iter_mut().flatten() {
                        let output = receiver.settle_before_reset(at)?;
                        for beat in output.beats {
                            self.core.enqueue_sampled_writes(beat.at, vec![beat])?;
                        }
                        for parity in output.parities {
                            self.core
                                .enqueue_sampled_parities(parity.at, vec![parity])?;
                        }
                    }
                }
                if matches!(
                    action,
                    crate::lifecycle::InitAction::PowerStable { .. }
                        | crate::lifecycle::InitAction::FunctionalReset { .. }
                ) {
                    self.clock = clock_monitor(self.core.config())?;
                    self.read_receivers = [None, None];
                    self.write_receivers = [None, None];
                    self.power = None;
                    self.output_wake = None;
                }
                self.enqueue_initialization(at, action)?;
            }
            if self.initialization.state == crate::lifecycle::InitState::PrechargedPowerDown
                && !scan
                && [0, 2].into_iter().any(|lane| {
                    self.sampler.inspect(&format!("R{lane}")).is_ok_and(|pin| {
                        pin.value == crate::pins::Logic::One && pin.changed_at == Some(at)
                    })
                })
            {
                self.core.validate_initialization_exit_drive(at)?;
                if self.data_buses.iter().any(|bus| {
                    bus.inspect("WDQS_t")
                        .is_ok_and(|pin| pin.value != crate::pins::Logic::Zero)
                        || bus
                            .inspect("WDQS_c")
                            .is_ok_and(|pin| pin.value != crate::pins::Logic::One)
                }) {
                    return Err("initial PDX drive requires static WDQS; section 4.1 step 5".into());
                }
            }
            self.complete_initialization_due(at)?;
            if self.init_output_at.is_some_and(|t| {
                t.checked_add(self.hold)
                    .is_ok_and(|deadline| deadline <= at)
            }) {
                self.init_output_at = None;
            }
            let clock_required = self.mission_invalidated.is_none()
                && self.initialization.mission()
                || self.initialization.clock_required();
            // In self refresh after tCKSRE, CK is Don't Care (Table 41): an
            // invalid level only ends the current CK run.
            let dont_care = clock_required && batch.invalid_clock && self.clock.dont_care();
            if dont_care {
                self.assembler.invalidate_clock();
                self.clock.invalid_level(at)?;
            } else if clock_required && batch.invalid_clock {
                self.assembler.invalidate_clock();
                return Err("invalid differential CK in ACT pin session".into());
            }
            if clock_required && !dont_care {
                self.clock
                    .advance_with_static_low(at, batch.edge, static_low)?;
            }
            // A valid CK run that stopped carrying edges ends the core's run:
            // cycle-counted intervals pause until a new run is learned.
            if let Some((detected, end)) = self.clock.take_ended() {
                self.core.enqueue_clock_stop(detected, end, true)?;
            }
            if clock_required && !dont_care {
                // A restarted CK on a new grid starts a core clock epoch; the
                // core decides whether it is legal.
                if let Some((learned, origin, half)) = self.clock.take_learned_epoch() {
                    let period = half.0.checked_mul(2).ok_or("CK period overflow")?;
                    self.core.enqueue_clock_epoch(learned, origin, period)?;
                    self.rebind_clock(period)?;
                }
            }
            if self.power.as_ref().is_some_and(|p| {
                p.disabled_at(at, self.core.config().raw().ck_period_fs) && p.exit.is_none()
            }) {
                if !matches!(
                    self.sampler.inspect("R0")?.value,
                    crate::pins::Logic::Zero | crate::pins::Logic::One
                ) {
                    return Err("R0 remains an active receiver in low power; Tables 40/41".into());
                }
                for bus in &self.data_buses {
                    if bus.inspect("WDQS_t")?.value != crate::pins::Logic::Zero
                        || bus.inspect("WDQS_c")?.value != crate::pins::Logic::One
                    {
                        return Err(
                            "WDQS must remain static LOW/HIGH in low power; Tables 40/41".into(),
                        );
                    }
                }
            }
            if self.mission_invalidated.is_none()
                && (self.alignment.is_some() || self.duty.is_some())
            {
                for (pc, updates) in data.iter().enumerate() {
                    if updates.iter().any(|d| d.pin.starts_with("WDQS_")) {
                        let t = self.data_buses[pc].inspect("WDQS_t")?;
                        let c = self.data_buses[pc].inspect("WDQS_c")?;
                        let sample = self.training_receivers[pc].sample(t, c);
                        let low = !sample.invalid && t.value == crate::pins::Logic::Zero;
                        if let Some(alignment) = &mut self.alignment {
                            alignment.wdqs(at, pc, sample, low)?;
                        }
                        if let Some(duty) = &mut self.duty {
                            duty.wdqs(
                                at,
                                pc,
                                sample,
                                if sample.invalid {
                                    None
                                } else {
                                    t.value.known()
                                },
                            )?;
                        }
                    }
                }
                if batch.edge == Some(crate::pins::Edge::Rising)
                    && let Some(alignment) = &mut self.alignment
                {
                    alignment.clock(at)?;
                }
            }

            if self.read_config.is_some()
                || self.core.config().raw().extest.is_some()
                || self.core.config().raw().channel_disable.is_some()
                || self.core.config().raw().data_parity.is_some()
                || self.alignment.is_some()
                || self.duty.is_some()
            {
                let work = self.output_queue.entry(at).or_default();
                for (pc, updates) in data_physical.iter().enumerate() {
                    work.controller[pc].extend(
                        updates
                            .iter()
                            .filter(|d| {
                                d.pin.starts_with("DQ")
                                    || d.pin.starts_with("DBI")
                                    || d.pin.starts_with("ECC")
                                    || d.pin.starts_with("SEV")
                                    || d.pin.starts_with("RD")
                                    || d.pin == "DPAR"
                            })
                            .cloned(),
                    );
                }
            }
            let mut physical_faults = vec![];
            let physical_declarations = vec![];
            let physical_read_declarations = vec![];
            let mut writes = std::collections::BTreeMap::<
                SimTime,
                Vec<crate::write_strobe::ReceivedWriteBeat>,
            >::new();
            let mut parities = std::collections::BTreeMap::<
                SimTime,
                Vec<crate::write_strobe::ReceivedWriteParity>,
            >::new();
            for (pc, updates) in data.iter().enumerate() {
                // Each WDQS edge is adjudicated once: by the READ train while
                // it owes edges, else by a WRITE train sharing the strobe
                // during the READ's output tail, else by the READ (extra edge).
                let read_owes = self.read_receivers[pc]
                    .as_ref()
                    .is_some_and(|(_, r)| r.owes_edges());
                let read_assesses = read_owes || self.write_receivers[pc].is_none();
                if let Some((id, receiver)) = &mut self.read_receivers[pc] {
                    let wdqs: Vec<_> = updates
                        .iter()
                        .filter(|d| d.pin.starts_with("WDQS_"))
                        .cloned()
                        .collect();
                    let mut output = receiver.sample_managed(at, &wdqs)?;
                    if read_assesses
                        && let Some(fault) = self.core.assess_physical_write_edge(
                            pc as u8,
                            at,
                            output.edge,
                            output.invalid,
                        )?
                    {
                        let message = fault.message();
                        physical_faults.push((fault, message, pc));
                        output.completed = false;
                        output.events.clear();
                    } else if read_assesses && let Some(edge) = output.edge {
                        self.core.confirm_physical_write_edge(pc as u8, at, edge)?;
                    }
                    for event in output.events {
                        let output_id = event.transfer.as_ref().unwrap_or(id);
                        use crate::{read_pins::ReadPinAction, read_strobe::ReadOutput};
                        let work = self.output_queue.entry(event.at).or_default();
                        match event.output {
                            ReadOutput::Rdqs(e) => work.actions[pc].push(ReadPinAction::Rdqs(e)),
                            ReadOutput::PreconditionOdd => {
                                work.actions[pc].push(ReadPinAction::PreconditionOdd);
                            }
                            ReadOutput::PreconditionEven => {
                                work.actions[pc].push(ReadPinAction::PreconditionEven);
                            }
                            ReadOutput::Release => work.actions[pc].push(ReadPinAction::Release),
                            ReadOutput::ParityPrecondition => {
                                work.actions[pc].push(ReadPinAction::ParityPrecondition);
                            }
                            ReadOutput::ParityRelease => {
                                work.actions[pc].push(ReadPinAction::ParityRelease);
                            }
                            ReadOutput::Parity(i) => {
                                work.required_parity.push((output_id.clone(), i, pc));
                            }
                            ReadOutput::Data(i) => {
                                work.required_data.push((output_id.clone(), i, pc));
                            }
                            ReadOutput::DataValid(c) => {
                                work.actions[pc].push(ReadPinAction::DataValid(c));
                            }
                            ReadOutput::DataInvalid(c) => {
                                work.actions[pc].push(ReadPinAction::DataInvalid(c));
                            }
                            ReadOutput::ParityValid => {
                                work.actions[pc].push(ReadPinAction::ParityValid);
                            }
                            ReadOutput::ParityInvalid => {
                                work.actions[pc].push(ReadPinAction::ParityInvalid);
                            }
                        }
                        self.pin_observations.push(Observation {
                            command: None,
                            at: event.at,
                            kind: "ReadStrobeOutput".into(),
                            id: output_id.clone(),
                            detail: format!("PC{pc} {:?}", event.output),
                            beat: None,
                            data_evidence: None,
                            index: if let crate::read_strobe::ReadOutput::Data(i) = event.output {
                                Some(i)
                            } else {
                                None
                            },
                        });
                    }
                    if output.completed {
                        self.read_receivers[pc] = None;
                    }
                }
                if let Some(receiver) = &mut self.write_receivers[pc] {
                    // RD input buffers are off without lane repair (6.7.2).
                    let sampled: Vec<_> = updates
                        .iter()
                        .filter(|d| !matches!(d.pin.as_str(), "RD0" | "RD1"))
                        .cloned()
                        .collect();
                    let mut output = receiver.sample_managed(at, &sampled)?;
                    if !read_owes
                        && let Some(fault) = self.core.assess_physical_write_edge(
                            pc as u8,
                            at,
                            output.edge,
                            output.invalid_clock,
                        )?
                    {
                        let message = fault.message();
                        physical_faults.push((fault, message, pc));
                        output.completed = false;
                    } else if !read_owes && let Some(edge) = output.edge {
                        self.core.confirm_physical_write_edge(pc as u8, at, edge)?;
                    }
                    for beat in output.beats {
                        if beat.lane_reports.iter().any(|l| !l.faults.is_empty()) {
                            self.pin_observations.push(Observation {
                                command: None,
                                at,
                                kind: "WriteDataFault".into(),
                                id: beat.input.transfer.clone(),
                                detail: format!(
                                    "PC{pc} data lane sampling violation; affected bits unknown"
                                ),
                                beat: Some(beat.input.beat),
                                data_evidence: None,
                                index: Some(beat.input.index),
                            });
                        }
                        writes.entry(beat.at).or_default().push(beat);
                    }
                    for parity in output.parities {
                        parities.entry(parity.at).or_default().push(parity);
                    }
                    if output.completed {
                        self.write_receivers[pc] = None;
                    }
                }
            }
            for (time, beats) in writes {
                self.core.enqueue_sampled_writes(time, beats)?;
            }
            for (time, inputs) in parities {
                self.core.enqueue_sampled_parities(time, inputs)?;
            }
            context.physical_faults = physical_faults;
            context.physical_declarations = physical_declarations;
            context.physical_read_declarations = physical_read_declarations;
            Ok(())
        })();
        context.batch = Some(batch);
        context.data = data;
        self.stage = Some(context);
        result
    }
    /// Evaluate region: decode sampled frames into core commands.
    fn stage_evaluate(&mut self, at: SimTime) -> Result<()> {
        let mut context = self
            .stage
            .take()
            .ok_or("internal: pin stage context missing")?;
        let batch = context.batch.take().ok_or("internal: pin batch missing")?;
        let mut physical_declarations = std::mem::take(&mut context.physical_declarations);
        let mut physical_read_declarations =
            std::mem::take(&mut context.physical_read_declarations);
        let scan = self.scanning();
        let result: Result<()> = (|| {
            for mut frame in batch.frames {
                // Under EXTEST the AWORD is scan data (section 13.5.2): CK
                // edges sample no command, initialization or loopback frame.
                if scan {
                    continue;
                }
                // Table 92 values are speed-bin data: at a CK period without
                // them no CA sample is certified, in any mode (Indeterminate,
                // not a controller fault; CA parity is not judged either).
                if frame.lanes.iter().any(|l| {
                    l.faults
                        .contains(&crate::sampling::SampleFault::UndeclaredTiming)
                }) {
                    return Err(crate::sampling::frame_error(&frame.lanes, "CA"));
                }
                // Section 6.8.2 b/d: the AWORD MISR modes re-enable the AWORD
                // input buffers and disable command decode; each CK cycle's
                // logical samples (after lane repair) feed the AWORD MISR.
                if self.core.loopback().aword_config.enabled {
                    // Section 6.8.2 h: CA parity stays active over the same
                    // samples (APAR is checked, not part of the MISR).
                    if let Some(ca) = &mut self.ca_parity {
                        ca.set_aword_loopback(true);
                        if let Some(report) = ca.push(frame.clone())? {
                            self.ca_reports.push(report);
                        }
                    }
                    let lane = |name: &str| -> crate::pins::Logic {
                        let index = match name {
                            "ARFU" => Some(18),
                            n if n.starts_with('R') => n[1..].parse::<usize>().ok(),
                            n => n[1..].parse::<usize>().ok().map(|i| 10 + i),
                        };
                        index
                            .and_then(|i| frame.lanes.get(i))
                            .and_then(|l| l.value.filter(|_| l.faults.is_empty()))
                            .map_or(crate::pins::Logic::X, crate::pins::Logic::from)
                    };
                    let values: [crate::pins::Logic; 19] =
                        std::array::from_fn(|p| lane(crate::loopback::AWORD_LANES[p]));
                    if frame.edge == crate::pins::Edge::Rising {
                        self.aword_rise = Some(values);
                    } else if let Some(rise) = self.aword_rise.take() {
                        let id = format!("pin-aword-loopback-{}", self.next_id);
                        self.next_id = self.next_id.checked_add(1).ok_or("loopback ID overflow")?;
                        self.core.enqueue_pin_batch(crate::device::InputBatch {
                            at: frame.at,
                            commands: vec![crate::device::CommandInput {
                                id,
                                command: crate::device::Command::AwordLoopbackCycle {
                                    rise: rise.to_vec(),
                                    fall: values.to_vec(),
                                },
                            }],
                            writes: vec![],
                            parities: vec![],
                            ecc_reads: vec![],
                            ecs_cycles: vec![],
                        })?;
                    }
                    continue;
                }
                self.aword_rise = None;
                if let Some(ca) = &mut self.ca_parity {
                    ca.set_aword_loopback(false);
                }
                if !self.initialization.mission() {
                    let static_wdqs = self.data_buses.iter().all(|bus| {
                        bus.inspect("WDQS_t")
                            .is_ok_and(|p| p.value == crate::pins::Logic::Zero)
                            && bus
                                .inspect("WDQS_c")
                                .is_ok_and(|p| p.value == crate::pins::Logic::One)
                    });
                    if let Some(action) = self.initialization.sample(
                        &frame,
                        static_wdqs,
                        self.core.config().raw().ck_period_fs,
                    )? {
                        self.enqueue_initialization(frame.at, action)?;
                    }
                    if self
                        .initialization
                        .exit_frame(frame.at, self.core.config().raw().ck_period_fs)
                    {
                        continue;
                    }
                    if self.initialization.state != crate::lifecycle::InitState::AwaitMrs {
                        continue;
                    }
                    // The sampled initial exit itself is consumed above.
                    if self.core.initialization_state()
                        == crate::lifecycle::InitState::PrechargedPowerDown
                    {
                        continue;
                    }
                }
                if self.mission_invalidated.is_some() && self.initialization.mission() {
                    continue;
                }
                self.advance_power_outputs(frame.at)?;
                let ck = self.core.config().raw().ck_period_fs;
                // DWORD loopback in PD/SR after tCPDED (section 6.8.2 c,
                // REF:5998-6000): the column bus stays live, the row bus
                // carries only R0 static LOW until PDX/SRX.
                let mut loopback_frame = false;
                if let Some(power) = &self.power {
                    let valid = |i: usize, value: bool| {
                        frame
                            .lanes
                            .get(i)
                            .is_some_and(|l| l.value == Some(value) && l.faults.is_empty())
                    };
                    let cnop = frame.lanes[10..18]
                        .iter()
                        .all(|l| l.value.is_some() && l.faults.is_empty())
                        && (frame.edge == crate::pins::Edge::Falling
                            || (10..13).all(|i| valid(i, true)));
                    if power.exit_cycle(frame.at, ck) {
                        if !cnop
                            || !(0..4).all(|i| valid(i, true))
                            || frame
                                .lanes
                                .iter()
                                .any(|l| l.value.is_none() || !l.faults.is_empty())
                        {
                            return Err(
                                "low-power exit cycle requires RNOP/CNOP; Table 30 note 8".into()
                            );
                        }
                        continue;
                    }
                    let loopback_live =
                        power.loopback && power.exit.is_none() && frame.at >= power.parity_off;
                    if power.exit.is_none() && (power.disabled_at(frame.at, ck) || loopback_live) {
                        if !valid(0, false) && !valid(0, true) {
                            return Err("invalid low-power R0 sample".into());
                        }
                        if valid(0, true) && frame.edge == crate::pins::Edge::Rising {
                            if !cnop
                                || !(0..4).all(|i| valid(i, true))
                                || frame
                                    .lanes
                                    .iter()
                                    .any(|l| l.value.is_none() || !l.faults.is_empty())
                            {
                                return Err(
                                    "PDX/SRX requires valid RNOP/CNOP input levels; Table 30"
                                        .into(),
                                );
                            }
                            self.clock.validate_wake(frame.at)?;
                            let command = power.exit_command();
                            let id = format!("pin-power-exit-{}", self.next_id);
                            self.next_id =
                                self.next_id.checked_add(1).ok_or("power ID overflow")?;
                            self.core.enqueue_pin_batch(crate::device::InputBatch {
                                at: frame.at,
                                commands: vec![crate::device::CommandInput { id, command }],
                                writes: vec![],
                                parities: vec![],
                                ecc_reads: vec![],
                                ecs_cycles: vec![],
                            })?;
                            self.assembler.invalidate_clock();
                            if let Some(column) = &mut self.column {
                                column.invalidate_clock();
                            }
                            continue;
                        }
                        if !loopback_live {
                            continue;
                        }
                        if !valid(0, false) {
                            return Err(
                                "DWORD loopback in PD/SR keeps R0 static LOW; section 6.8.2 c"
                                    .into(),
                            );
                        }
                        loopback_frame = true;
                    }
                    if power.exit.is_none()
                        && frame.at < power.parity_off
                        && frame.at.0 >= power.start.0 + ck
                        && (!cnop
                            || !valid(0, false)
                            || !valid(1, true)
                            || !valid(2, false)
                            || !valid(3, true))
                    {
                        return Err(
                            "PDE/CNOP must be maintained through tCPDED; sections 6.3.4.1/2".into(),
                        );
                    }
                    // After tCPDED, parity is off. The remaining valid-clock
                    // interval still requires valid AWORD input levels.
                    if power.exit.is_none() && frame.at >= power.parity_off && !loopback_frame {
                        if frame
                            .lanes
                            .iter()
                            .any(|l| l.value.is_none() || !l.faults.is_empty())
                            || !valid(0, false)
                        {
                            return Err(
                                "AWORD remains valid until tCKPDE/tCKSRE; Tables 40/41".into()
                            );
                        }
                        continue;
                    }
                }
                // PDE/SRE have CNOP on both edges. Inspect the first edge
                // using the same core decision, so completion between edges
                // cannot retroactively satisfy an entry requirement.
                let power_first = frame.edge == crate::pins::Edge::Rising
                    && frame.lanes[..3]
                        .iter()
                        .zip([false, true, false])
                        .all(|(l, b)| l.value == Some(b) && l.faults.is_empty());
                if !loopback_frame && (power_first || self.assembler.pending_power().is_some()) {
                    if !frame.lanes[10..18]
                        .iter()
                        .all(|l| l.value.is_some() && l.faults.is_empty())
                        || (frame.edge == crate::pins::Edge::Rising
                            && !frame.lanes[10..13]
                                .iter()
                                .all(|l| l.value == Some(true) && l.faults.is_empty()))
                    {
                        return Err("PDE/SRE requires CNOP on both edges; Table 30".into());
                    }
                    if power_first {
                        let command = if frame.lanes[3].value == Some(true) {
                            crate::device::Command::PowerDownEnter
                        } else {
                            crate::device::Command::SelfRefreshEnter
                        };
                        if self.power.is_none() {
                            self.core.validate_sampled_power_start(frame.at, &command)?;
                        }
                    }
                }
                if let Some(ca) = &mut self.ca_parity {
                    if let Some(report) = ca.push(frame.clone())? {
                        if let Some(until) = report.output_until {
                            until.checked_add(self.hold)?;
                        }
                        self.ca_reports.push(report);
                    }
                    frame.lanes.truncate(18);
                }
                // The ARFU lane sampled for the AWORD MISR is not part of a
                // command frame.
                frame.lanes.truncate(18);
                if let Some(column) = &mut self.column {
                    let mut column_frame = frame.clone();
                    column_frame.lanes = frame.lanes.split_off(10);
                    if column_frame.edge == crate::pins::Edge::Rising
                        && column_frame.lanes[..3]
                            .iter()
                            .all(|l| l.value == Some(false) && l.faults.is_empty())
                    {
                        self.pending_mrs = Some(column_frame.at);
                    }
                    // DWORD loopback: RNOP with R0 = LOW (REF:6000 step 5).
                    if self.pending_mrs.is_some()
                        && !frame.lanes.iter().enumerate().all(|(i, l)| {
                            l.value.is_some()
                                && l.faults.is_empty()
                                && (i >= 4
                                    || l.value == Some(true)
                                    || (loopback_frame && i == 0 && l.value == Some(false)))
                        })
                    {
                        return Err("MRS requires RNOP on both sampled row edges".into());
                    }
                    if let Some(command) = column.push(column_frame)? {
                        if matches!(
                            command.command,
                            crate::device::Command::ModeRegisterSet { .. }
                        ) {
                            if (0..2).any(|pc| {
                                self.core.physical_read_pending(pc, at)
                                    || self.core.physical_write_pending(pc)
                            }) {
                                return Err(
                                    "MRS requires completed strobe trains on both PCs".into()
                                );
                            }
                            if matches!(command.command,crate::device::Command::ModeRegisterSet {address:8,value} if value&8==0)
                                && self.core.mode_register(8)?.is_some_and(|v| v & 8 != 0)
                                && let Some(alignment) = &self.alignment
                            {
                                alignment.validate_exit_at(command.start_rise)?;
                            }
                            if matches!(command.command,crate::device::Command::ModeRegisterSet {address:8,value} if value&2!=0)
                                && self.core.mode_register(8)?.is_none_or(|v| v & 2 == 0)
                                && let Some(duty) = &self.duty
                            {
                                duty.validate_entry(command.start_rise)?;
                            }
                            self.pending_mrs = None;
                            if self.read_config.is_some() {
                                for pc in 0..2 {
                                    self.output_queue
                                        .entry(command.decode_complete)
                                        .or_default()
                                        .actions[pc]
                                        .push(crate::read_pins::ReadPinAction::ResetHistory);
                                }
                            }
                        }
                        let id = format!("pin-column-{}", self.next_id);
                        self.next_id = self.next_id.checked_add(1).ok_or("column ID overflow")?;
                        if let (
                            Some(config),
                            crate::device::Command::Read { bank, .. }
                            | crate::device::Command::ReadAuto { bank, .. },
                        ) = (&self.read_config, &command.command)
                        {
                            let mut config = config.clone();
                            config.rl =
                                u64::from(self.core.mode_register(2)?.ok_or("RL uninitialized")?);
                            let pc = usize::from(bank.pc);
                            self.output_queue
                                .entry(command.decode_complete)
                                .or_default()
                                .actions[pc]
                                .push(crate::read_pins::ReadPinAction::ReadDbi(
                                    self.core.mode_register(0)?.is_some_and(|mr0| mr0 & 1 != 0),
                                ));
                            self.output_queue
                                .entry(command.decode_complete)
                                .or_default()
                                .actions[pc]
                                .push(crate::read_pins::ReadPinAction::ReadMetadata(
                                    self.core.mode_register(9)?.is_some_and(|m| m & 1 != 0),
                                ));
                            self.output_queue
                                .entry(command.decode_complete)
                                .or_default()
                                .actions[pc]
                                .push(crate::read_pins::ReadPinAction::ReadSeverity(
                                    self.core
                                        .config()
                                        .raw()
                                        .features
                                        .iter()
                                        .any(|f| f == "on_die_ecc")
                                        && self.core.mode_register(9)?.is_some_and(|m| m & 2 != 0),
                                ));
                            if self.core.physical_write_pending(pc as u8) {
                                return Err(
                                    "overlapping READ strobe train or data direction change".into(),
                                );
                            }
                            if let Some((_, receiver)) = &mut self.read_receivers[pc] {
                                receiver.append(id.clone(), command.start_rise)?;
                            } else {
                                let mut receiver =
                                    crate::read_strobe::ReadStrobeReceiver::named_with_parity(
                                        id.clone(),
                                        command.start_rise,
                                        config,
                                        // A DWORD loopback READ has no parity
                                        // burst (section 6.8.2 g).
                                        if self
                                            .core
                                            .mode_register(0)?
                                            .is_some_and(|m| crate::data_parity::enabled(m, false))
                                            && !self
                                                .core
                                                .mode_register(7)?
                                                .is_some_and(crate::loopback::enabled)
                                        {
                                            Some(
                                                self.core
                                                    .mode_register(1)?
                                                    .ok_or("PL uninitialized")?
                                                    >> 5,
                                            )
                                        } else {
                                            None
                                        },
                                    )?;
                                let mut initial = Vec::new();
                                for pin in ["WDQS_t", "WDQS_c"] {
                                    for (driver, value) in
                                        &self.data_buses[pc].inspect(pin)?.drivers
                                    {
                                        initial.push(PinDrive {
                                            pin: pin.into(),
                                            driver: *driver,
                                            value: *value,
                                        });
                                    }
                                }
                                receiver.sample_managed(at, &initial)?;
                                self.read_receivers[pc] = Some((id.clone(), receiver));
                            }
                            if let Some((_, receiver)) = &mut self.read_receivers[pc] {
                                physical_read_declarations
                                    .extend(receiver.take_declarations(pc as u8));
                            }
                            self.read_pc.insert(id.clone(), pc);
                        }
                        if let (
                            Some(config),
                            crate::device::Command::Write { bank, .. }
                            | crate::device::Command::WriteAuto { bank, .. },
                        ) = (&self.write_config, &command.command)
                        {
                            let mut config = config.clone();
                            config.wl = u64::from(
                                self.core.mode_register(1)?.ok_or("WL uninitialized")? & 0x1f,
                            );
                            let pc = usize::from(bank.pc);
                            if self.read_config.is_some() {
                                self.output_queue
                                    .entry(command.decode_complete)
                                    .or_default()
                                    .actions[pc]
                                    .push(crate::read_pins::ReadPinAction::ResetHistory);
                            }
                            // The WRITE's own WDQS train starts at T + (WL - 1)
                            // x tCK + tDQSS; a READ still owing WDQS edges then
                            // would share the strobe. Its device outputs may
                            // run on (tWDQS2DQ_O later): the drive occupancy in
                            // the core and bus contention judge the data pins.
                            let first_wdqs = command
                                .start_rise
                                .0
                                .checked_add(
                                    (config.wl - 1)
                                        .checked_mul(config.ck.0)
                                        .ok_or("WL overflow")?,
                                )
                                .and_then(|t| t.checked_add_signed(config.dqss_fs))
                                .ok_or("WRITE strobe time overflow")?;
                            if self.core.read_wdqs_owed_from(pc as u8, SimTime(first_wdqs)) {
                                return Err("WRITE overlaps READ strobe train".into());
                            }
                            if let Some(receiver) = &mut self.write_receivers[pc] {
                                receiver.append(id.clone(), command.start_rise)?;
                            } else {
                                let wdbi =
                                    self.core.mode_register(0)?.is_some_and(|mr0| mr0 & 2 != 0);
                                let parity_latency = if self
                                    .core
                                    .mode_register(0)?
                                    .is_some_and(|m| crate::data_parity::enabled(m, true))
                                {
                                    Some(
                                        self.core.mode_register(1)?.ok_or("PL uninitialized")? >> 5,
                                    )
                                } else {
                                    None
                                };
                                // Section 6.8.2 f: DWORD loopback samples raw lanes.
                                let mut receiver = if self
                                    .core
                                    .mode_register(7)?
                                    .is_some_and(crate::loopback::enabled)
                                {
                                    crate::write_strobe::WriteStrobeReceiver::new_loopback(
                                        id.clone(),
                                        command.start_rise,
                                        config,
                                        wdbi,
                                        parity_latency,
                                    )?
                                } else {
                                    crate::write_strobe::WriteStrobeReceiver::new_with_metadata(
                                        id.clone(),
                                        command.start_rise,
                                        config,
                                        wdbi,
                                        parity_latency,
                                        self.core.mode_register(9)?.is_some_and(|m| m & 1 != 0),
                                    )?
                                };
                                let mut initial = Vec::new();
                                for pin in [
                                    "WDQS_t".to_string(),
                                    "WDQS_c".to_string(),
                                    "DPAR".to_string(),
                                ]
                                .into_iter()
                                .chain((0..32).map(|i| format!("DQ{i}")))
                                .chain((0..4).map(|i| format!("DBI{i}")))
                                .chain((0..2).map(|i| format!("ECC{i}")))
                                .chain((0..2).map(|i| format!("SEV{i}")))
                                {
                                    for (driver, value) in
                                        &self.data_buses[pc].inspect(&pin)?.drivers
                                    {
                                        initial.push(PinDrive {
                                            pin: pin.clone(),
                                            driver: *driver,
                                            value: *value,
                                        });
                                    }
                                }
                                receiver.advance(at, &initial)?;
                                self.write_receivers[pc] = Some(receiver);
                            }
                            if let Some(receiver) = &mut self.write_receivers[pc] {
                                physical_declarations.extend(
                                    receiver
                                        .take_declarations()
                                        .into_iter()
                                        .map(|d| (bank.pc, d)),
                                );
                            }
                        }
                        self.core.enqueue_sampled_column(id, command)?;
                    }
                }
                if loopback_frame {
                    continue;
                }
                if let Some(row) = self.assembler.push(frame)? {
                    let id = format!("pin-act-{}", self.next_id);
                    self.next_id = self.next_id.checked_add(1).ok_or("row ID overflow")?;
                    match row {
                        SampledRow::Act(act) => self.core.enqueue_sampled_act(id, &act)?,
                        SampledRow::Power {
                            start,
                            decoded,
                            confirmed,
                            mut command,
                        } => {
                            if self.core.inspect().self_refresh
                                && matches!(command, crate::device::Command::PowerDownEnter)
                            {
                                command = crate::device::Command::SelfRefreshHold;
                            }
                            self.core
                                .enqueue_sampled_power(id, start, decoded, confirmed, command)?;
                        }
                        SampledRow::Half { at, command } => {
                            self.core.enqueue_pin_batch(crate::device::InputBatch {
                                ecc_reads: vec![],
                                ecs_cycles: vec![],
                                parities: vec![],
                                at,
                                commands: vec![crate::device::CommandInput { id, command }],
                                writes: vec![],
                            })?;
                        }
                    }
                }
            }

            Ok(())
        })();
        context.physical_declarations = physical_declarations;
        context.physical_read_declarations = physical_read_declarations;
        self.stage = Some(context);
        result
    }
    /// Commit region: advance the core to the confirmed frontier, consume its
    /// observations, deliver outputs and declare physical obligations.
    fn stage_commit(&mut self, at: SimTime) -> Result<()> {
        let mut context = self
            .stage
            .take()
            .ok_or("internal: pin stage context missing")?;
        let mut physical_faults = std::mem::take(&mut context.physical_faults);
        let physical_declarations = std::mem::take(&mut context.physical_declarations);
        let physical_read_declarations = std::mem::take(&mut context.physical_read_declarations);
        let result: Result<()> = (|| {
            if self.wsp.is_some() && !physical_faults.is_empty() {
                for (fault, _, pc) in physical_faults.drain(..) {
                    match fault.direction {
                        crate::write_strobe::StrobeDirection::Write => {
                            self.write_receivers[pc] = None;
                        }
                        crate::write_strobe::StrobeDirection::Read => {
                            self.read_receivers[pc] = None;
                        }
                    }
                    self.pending_wsp_faults.push(fault);
                }
                // Revisit after preceding input windows close, before deciding
                // whether a wrapper effect has cancelled this physical tail.
            }
            // A WRITE frame whose delayed latch evidence is still open bounds
            // the frontier: its beat must reach the core at its edge time.
            let open_write = self
                .write_receivers
                .iter()
                .flatten()
                .filter_map(super::write_strobe::WriteStrobeReceiver::earliest_open_frame)
                .min();
            if let Some(mut confirmed) =
                at.0.checked_sub(self.hold.0)
                    .map(|c| open_write.map_or(c, |e| c.min(e.0.saturating_sub(1))))
                    .map(|c| c.max(self.confirmed_until.map_or(0, |t| t.0)))
            {
                for (fault, _, _) in &physical_faults {
                    if let Some(expected) = fault.expected_at {
                        confirmed = confirmed.min(expected.0.saturating_sub(1));
                    }
                }
                for boundary in self
                    .pending_wsp_faults
                    .iter()
                    .map(crate::contracts::Ledger::physical_fault_boundary)
                {
                    if confirmed >= boundary.0 {
                        confirmed = confirmed.min(boundary.0.saturating_sub(1));
                    }
                }
                self.core.run_until(SimTime(confirmed))?;
                self.confirmed_until = Some(SimTime(confirmed));
                let observations = self.core.drain_observations();
                self.observe_wrapper(&observations)?;
                // A ready time found in this commit at or before the current
                // pipeline has no later wake; it is due now.
                self.complete_initialization_due(at)?;
                for observation in &observations {
                    if observation.kind == "CommandCommitted"
                        && let Some(record) = &observation.command
                    {
                        match record.command {
                            crate::device::Command::PowerDownEnter
                            | crate::device::Command::SelfRefreshEnter
                                if self.power.is_none() =>
                            {
                                let permitted = self.core.clock_stop_permitted_after()?.ok_or(
                                    "internal: low-power entry without core clock permission",
                                )?;
                                let mut power = crate::pin_power::Episode::new(
                                    &record.command,
                                    record.start,
                                    self.core.config().raw(),
                                    permitted,
                                )?;
                                // Section 6.8.2 c/h: DWORD loopback enabled before
                                // entry keeps the buffers on and parity active.
                                power.loopback = self
                                    .core
                                    .mode_register(7)?
                                    .is_some_and(crate::loopback::enabled);
                                if let Some(ca) = &mut self.ca_parity
                                    && !power.loopback
                                {
                                    ca.begin_low_power(record.start)?;
                                }
                                let (entry, cycles) = self
                                    .core
                                    .clock_stop_rule()?
                                    .ok_or("internal: low-power entry without core stop rule")?;
                                self.clock.low_power(
                                    SimTime(entry),
                                    cycles,
                                    matches!(
                                        record.command,
                                        crate::device::Command::SelfRefreshEnter
                                    ),
                                )?;
                                self.power = Some(power);
                            }
                            crate::device::Command::PowerDownExit
                            | crate::device::Command::SelfRefreshExit => {
                                if let Some(power) = &mut self.power {
                                    power.exit = Some(record.start);
                                }
                                let recovery = match record.command {
                                    crate::device::Command::PowerDownExit => self
                                        .core
                                        .config()
                                        .raw()
                                        .power_down
                                        .as_ref()
                                        .ok_or("missing PDX config")?
                                        .exit(self.core.config().raw().ck_period_fs)?,
                                    _ => self
                                        .core
                                        .config()
                                        .raw()
                                        .self_refresh
                                        .as_ref()
                                        .ok_or("missing SRX config")?
                                        .exit(self.core.config().raw().ck_period_fs)?,
                                };
                                if matches!(record.command, crate::device::Command::SelfRefreshExit)
                                    && self.read_config.is_some()
                                {
                                    // SRX resets the READ DBIac state of both
                                    // PCs (section 6.2.1.1, REF:1951).
                                    for pc in 0..2 {
                                        self.output_queue
                                            .entry(observation.at)
                                            .or_default()
                                            .actions[pc]
                                            .push(crate::read_pins::ReadPinAction::ResetHistory);
                                    }
                                }
                                self.output_wake =
                                    Some(record.start.checked_add(SimDuration(recovery))?);
                                self.clock.wake();
                                // Section 6.1: the WDQS divider restarts in its
                                // predefined state after PDX/SRX.
                                if let Some(alignment) = &mut self.alignment {
                                    alignment.reset_divider(record.start)?;
                                }
                            }
                            _ => {}
                        }
                    }
                }
                self.advance_power_outputs(SimTime(confirmed))?;
                let duty_frontier = if let Some(duty) = &mut self.duty {
                    for observation in &observations {
                        if observation.kind == "CommandCommitted"
                            && let Some(record) = &observation.command
                        {
                            match record.command {
                                crate::device::Command::ModeRegisterSet { address: 8, value } => {
                                    duty.mode(
                                        record.start,
                                        value & 2 != 0,
                                        self.core.mode_register(11)?.unwrap_or(0),
                                        observation.id.clone(),
                                        self.core
                                            .config()
                                            .raw()
                                            .mrs
                                            .as_ref()
                                            .unwrap()
                                            .mode_delay
                                            .value,
                                    )?;
                                }
                                crate::device::Command::ModeRegisterSet { address: 11, value } => {
                                    duty.mode(
                                        record.start,
                                        self.core.mode_register(8)?.is_some_and(|v| v & 2 != 0),
                                        value,
                                        observation.id.clone(),
                                        self.core
                                            .config()
                                            .raw()
                                            .mrs
                                            .as_ref()
                                            .unwrap()
                                            .mode_delay
                                            .value,
                                    )?;
                                }
                                _ => {}
                            }
                        }
                    }
                    let frontier = self.pending_mrs.map_or(confirmed, |pending| {
                        confirmed.min(pending.0.saturating_sub(1))
                    });
                    for output in duty.advance(SimTime(frontier))? {
                        match output {
                            crate::duty_cycle::Output::Mode { at, enabled } => {
                                for pc in 0..2 {
                                    self.output_queue.entry(at).or_default().actions[pc]
                                        .push(crate::read_pins::ReadPinAction::DcmMode(enabled));
                                }
                                self.pin_observations.push(Observation {
                                    command: None,
                                    at,
                                    kind: "DcmOutputMode".into(),
                                    id: String::new(),
                                    detail: format!(
                                        "DERR duty monitor selected={enabled}; section 6.11.2"
                                    ),
                                    beat: None,
                                    data_evidence: None,
                                    index: None,
                                });
                            }
                            crate::duty_cycle::Output::Measurement(measurement) => {
                                self.output_queue.entry(measurement.at).or_default().actions
                                    [usize::from(measurement.pc)]
                                .push(crate::read_pins::ReadPinAction::DcmResult(
                                    measurement.result,
                                ));
                                self.pin_observations.push(Observation {
                                    command: None,
                                    at: measurement.at,
                                    kind: "DcmMeasurement".into(),
                                    id: measurement.operation.clone(),
                                    detail: serde_json::to_string(&measurement)
                                        .map_err(|e| e.to_string())?,
                                    beat: None,
                                    data_evidence: None,
                                    index: None,
                                });
                            }
                        }
                    }
                    duty.frontier()
                } else {
                    Some(SimTime(confirmed))
                };
                let alignment_frontier = if let Some(alignment) = &mut self.alignment {
                    for observation in &observations {
                        if observation.kind == "CommandCommitted"
                            && let Some(record) = &observation.command
                            && let crate::device::Command::ModeRegisterSet { address: 8, value } =
                                record.command
                        {
                            alignment.mode(
                                record.start,
                                value & 8 != 0,
                                self.core
                                    .config()
                                    .raw()
                                    .mrs
                                    .as_ref()
                                    .unwrap()
                                    .mode_delay
                                    .value,
                            )?;
                        }
                    }
                    let frontier = self.pending_mrs.map_or(confirmed, |pending| {
                        confirmed.min(pending.0.saturating_sub(1))
                    });
                    for output in alignment.advance(SimTime(frontier))? {
                        match output {
                            crate::wdqs_alignment::Output::Mode { at, enabled } => {
                                for pc in 0..2 {
                                    self.output_queue.entry(at).or_default().actions[pc].push(
                                        crate::read_pins::ReadPinAction::AlignmentMode(enabled),
                                    );
                                }
                                self.pin_observations.push(Observation {command:None,at,kind:"WdqsAlignmentMode".into(),id:String::new(),
                                    detail:format!("DERR phase detector selected={enabled}; section 6.1.1; tMOD"),beat:None,data_evidence:None,index:None});
                            }
                            crate::wdqs_alignment::Output::Sample(sample) => {
                                self.output_queue
                                    .entry(sample.output_at)
                                    .or_default()
                                    .actions[usize::from(sample.pc)]
                                .push(crate::read_pins::ReadPinAction::AlignmentResult(
                                    sample.value,
                                ));
                                self.pin_observations.push(Observation {
                                    command: None,
                                    at: sample.output_at,
                                    kind: "WdqsAlignmentSample".into(),
                                    id: String::new(),
                                    detail: serde_json::to_string(&sample)
                                        .map_err(|e| e.to_string())?,
                                    beat: None,
                                    data_evidence: None,
                                    index: None,
                                });
                            }
                        }
                    }
                    alignment.frontier()
                } else {
                    Some(SimTime(confirmed))
                };

                if let Some(ca) = &mut self.ca_parity {
                    for observation in &observations {
                        if let Some(record) = &observation.command
                            && let crate::device::Command::ModeRegisterSet { address: 0, value } =
                                record.command
                        {
                            ca.mode_change(
                                record.start,
                                value & 0x40 != 0,
                                self.core
                                    .config()
                                    .raw()
                                    .mrs
                                    .as_ref()
                                    .ok_or("CAPAR MRS timings missing")?
                                    .mode_delay
                                    .value,
                            )?;
                        }
                    }
                    ca.advance_outputs(SimTime(confirmed));
                }
                if self.mission_invalidated.is_none() {
                    for (pc, declaration) in physical_declarations {
                        self.core.declare_physical_write(pc, declaration)?;
                    }
                    for declaration in physical_read_declarations {
                        self.core.declare_physical_read(declaration)?;
                    }
                }
                let output_frontier = self
                    .ca_parity
                    .as_ref()
                    .map_or(Some(SimTime(confirmed)), |ca| {
                        ca.output_frontier(SimTime(confirmed))
                    });
                let output_frontier = output_frontier
                    .zip(alignment_frontier)
                    .map(|(ca, alignment)| ca.min(alignment));
                let output_frontier = output_frontier
                    .zip(duty_frontier)
                    .map(|(output, duty)| output.min(duty));
                if self.read_config.is_some()
                    || self.core.config().raw().extest.is_some()
                    || self.core.config().raw().channel_disable.is_some()
                    || self.core.config().raw().data_parity.is_some()
                    || self.alignment.is_some()
                    || self.duty.is_some()
                    || self.core.config().raw().power_down.is_some()
                    || self.core.config().raw().self_refresh.is_some()
                {
                    // Core READ beats are logical (nominal times); on the pins
                    // they follow the actual WDQS (tDQSS) and the device's
                    // tWDQS2DQ_O, so the strobe output events sit that much later.
                    let shift = self.read_output_shift()?;
                    for observation in observations {
                        if observation.kind == "ReadBeatProduced"
                            && self.read_pc.contains_key(&observation.id)
                        {
                            let index = observation.index.ok_or("read beat index missing")?;
                            let raw = self.core.take_loopback_read(&observation.id, index);
                            let work = self.output_queue.entry(shift(observation.at)?).or_default();
                            work.supplied_data.insert(
                                (observation.id.clone(), index),
                                observation.beat.ok_or("read beat missing")?,
                            );
                            if let Some(raw) = raw {
                                work.supplied_raw
                                    .insert((observation.id.clone(), index), raw);
                            }
                        }
                        if observation.kind == "ReadParityProduced"
                            && self.read_pc.contains_key(&observation.id)
                        {
                            let (index, value, _, _): (
                                u8,
                                crate::pins::Logic,
                                Option<crate::pins::Logic>,
                                Option<[crate::pins::Logic; 4]>,
                            ) = serde_json::from_str(&observation.detail)
                                .map_err(|e| e.to_string())?;
                            self.output_queue
                                .entry(shift(observation.at)?)
                                .or_default()
                                .supplied_parity
                                .insert((observation.id.clone(), index), value);
                        }
                        if observation.kind == "ReadSeverityProduced"
                            && self.read_pc.contains_key(&observation.id)
                        {
                            let output: crate::ecc::SeverityOutput =
                                serde_json::from_str(&observation.detail)
                                    .map_err(|e| e.to_string())?;
                            if output.pc > 1 {
                                return Err("invalid SEV PC".into());
                            }
                            self.output_queue
                                .entry(shift(observation.at)?)
                                .or_default()
                                .actions[usize::from(output.pc)]
                            .push(crate::read_pins::ReadPinAction::Severity(output.value));
                        }
                        if observation.kind == "DerrChanged" {
                            let output: crate::data_parity::DerrOutput =
                                serde_json::from_str(&observation.detail)
                                    .map_err(|e| e.to_string())?;
                            if output.pc > 1 {
                                return Err("invalid DERR PC".into());
                            }
                            self.output_queue.entry(observation.at).or_default().actions
                                [usize::from(output.pc)]
                            .push(crate::read_pins::ReadPinAction::Derr(output.value));
                        }
                        self.pin_observations.push(observation);
                    }
                    while self
                        .output_queue
                        .first_key_value()
                        .is_some_and(|(time, _)| {
                            output_frontier.is_some_and(|frontier| *time <= frontier)
                        })
                    {
                        let (time, mut work) = self.output_queue.pop_first().unwrap();
                        for (id, index, pc) in work.required_data {
                            let raw = work.supplied_raw.remove(&(id.clone(), index));
                            let beat = work
                                .supplied_data
                                .remove(&(id, index))
                                .ok_or("READ pin event missing core data")?;
                            work.actions[pc].push(match raw {
                                Some((raw, dpar)) => {
                                    crate::read_pins::ReadPinAction::LoopbackData(beat, raw, dpar)
                                }
                                None => crate::read_pins::ReadPinAction::Data(beat),
                            });
                        }
                        for (id, index, pc) in work.required_parity {
                            let value = work
                                .supplied_parity
                                .remove(&(id, index))
                                .ok_or("READ pin event missing core parity")?;
                            work.actions[pc].push(crate::read_pins::ReadPinAction::Parity(value));
                        }
                        if !work.supplied_parity.is_empty() {
                            return Err("core READ parity lacks WDQS output event".into());
                        }
                        if !work.supplied_data.is_empty() {
                            return Err("core READ data lacks WDQS output event".into());
                        }
                        for pc in 0..2 {
                            let snapshot = self.output_buses[pc].advance(
                                time,
                                &work.controller[pc],
                                &work.actions[pc],
                            )?;
                            for (pin, state) in &snapshot.pins {
                                if state.contention {
                                    self.pin_observations.push(Observation {
                                        command: None,
                                        at: time,
                                        kind: "DataBusContention".into(),
                                        id: String::new(),
                                        detail: format!("PC{pc} {pin}: {:?}", state.drivers),
                                        beat: None,
                                        data_evidence: None,
                                        index: None,
                                    });
                                }
                            }
                            self.output_snapshots.push((pc as u8, snapshot));
                        }
                    }
                } else {
                    self.pin_observations.extend(observations);
                }
            }
            Ok(())
        })();
        context.physical_faults = physical_faults;
        self.stage = Some(context);
        result
    }
    /// Audit region: adjudicate deferred wrapper faults and apply the
    /// physical failures found at this timestamp.
    fn stage_audit(&mut self, at: SimTime) -> Result<()> {
        let mut context = self
            .stage
            .take()
            .ok_or("internal: pin stage context missing")?;
        let physical_faults = std::mem::take(&mut context.physical_faults);
        self.stage = Some(context);
        self.resolve_wrapper_faults(at)?;
        let mut applied = None;
        for (fault, message, _) in physical_faults {
            if self.core.fail_physical_write(fault)? {
                applied.get_or_insert(message);
            }
        }
        if let Some(message) = applied {
            return Err(message);
        }
        Ok(())
    }
}
/// The CK monitor for the core's current clock epoch, with the profile's
/// other declared periods as legal restart periods.
fn clock_monitor(config: &ValidatedConfig) -> Result<crate::clock_monitor::ClockMonitor> {
    let raw = config.raw();
    crate::clock_monitor::ClockMonitor::with_epoch(
        SimDuration(raw.ck_period_fs / 2),
        SimTime(raw.ck_origin_fs),
        raw.clock_epochs
            .iter()
            .flat_map(|e| &e.periods_fs)
            .map(|p| SimDuration(p / 2))
            .collect(),
    )
}
/// EXTEST_TX outputs (section 13.5.2, REF:13257-13263): the bumps follow
/// the WBR shift stage and each ShiftWR's value is stable tOVEXT after its
/// WRCK rising edge. `stable` is the last folded value (X when TX starts);
/// `pending` holds `(shift, valid, value)` not yet settled, in shift order.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct BoundaryDrive {
    stable: Vec<crate::pins::Logic>,
    pending: Vec<(SimTime, SimTime, Vec<crate::pins::Logic>)>,
}
impl BoundaryDrive {
    fn entering() -> Self {
        Self {
            stable: vec![crate::pins::Logic::X; crate::boundary::WBR_BITS],
            pending: vec![],
        }
    }
    fn latest(&self) -> &[crate::pins::Logic] {
        self.pending.last().map_or(&self.stable, |e| &e.2)
    }
    /// Folds every value stable by `at` into `stable`.
    fn settle(&mut self, at: SimTime) {
        let done = self.pending.iter().take_while(|e| e.1 <= at).count();
        if let Some(last) = self.pending.drain(..done).next_back() {
            self.stable = last.2;
        }
    }
    /// The bumps at `at`: the latest value settled by then, or X on every
    /// bump while a shift at or before `at` has not settled. The standard
    /// gives no stability for unchanged bits inside tOVEXT; none is assumed.
    fn values_at(&self, at: SimTime) -> Vec<crate::pins::Logic> {
        if self.pending.iter().any(|e| e.0 <= at && at < e.1) {
            return vec![crate::pins::Logic::X; crate::boundary::WBR_BITS];
        }
        self.pending
            .iter()
            .rev()
            .find(|e| e.1 <= at)
            .map_or_else(|| self.stable.clone(), |e| e.2.clone())
    }
}
/// A WBR bump on a pseudo channel's read bus, as (PC, bus pin name).
fn boundary_local(pin: &str) -> Option<(usize, String)> {
    if let Some(local) = crate::lane_repair::dword_local(pin) {
        return Some(local);
    }
    for (prefix, local) in [
        ("RDQS", None),
        ("DERR", Some("DERR")),
        ("DPAR", Some("DPAR")),
    ] {
        if let Some(rest) = pin.strip_prefix(prefix) {
            let pc = rest[..1].parse::<usize>().ok().filter(|pc| *pc < 2)?;
            let name = match local {
                Some(name) => name.to_string(),
                None => format!("RDQS{}", &rest[1..]),
            };
            return Some((pc, name));
        }
    }
    None
}
