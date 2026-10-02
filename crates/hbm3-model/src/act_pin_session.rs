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
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct ActPinSession {
    initialization: crate::pin_initialization::PinInitialization,
    init_output_at: Option<SimTime>,
    power: Option<crate::pin_power::Episode>,
    output_wake: Option<SimTime>,
    duty: Option<crate::duty_cycle::Monitor>,
    alignment: Option<crate::wdqs_alignment::Alignment>,
    training_receivers: [crate::pins::DifferentialReceiver; 2],
    ca_parity: Option<crate::ca_parity::CaParity>,
    ca_reports: Vec<crate::ca_parity::CaParityReport>,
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
    clock: crate::clock_monitor::FixedClockMonitor,
    pin_observations: Vec<Observation>,
    sampler: ClockedSampler,
    assembler: RowAssembler,
    core: Simulator,
    wsp: Option<crate::wsp::WspPins>,
    buffered_inputs: std::collections::BTreeMap<SimTime, BufferedPinInput>,
    mission_until: Option<SimTime>,
    mission_invalidated: Option<SimTime>,
    pending_wsp_faults: Vec<crate::write_strobe::PhysicalWriteFault>,
    hold: SimDuration,
    next_id: u64,
    stopped: bool,
    confirmed_until: Option<SimTime>,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct BufferedPinInput {
    drives: Vec<PinDrive>,
    outcomes: Vec<crate::ecc::ReadOutcome>,
    ecs: Vec<crate::ecs::Cycle>,
    power_stable: bool,
}
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
struct OutputWork {
    controller: [Vec<PinDrive>; 2],
    actions: [Vec<crate::read_pins::ReadPinAction>; 2],
    required_data: Vec<(String, u8, usize)>,
    required_parity: Vec<(String, u8, usize)>,
    supplied_parity: std::collections::BTreeMap<(String, u8), crate::pins::Logic>,
    supplied_data: std::collections::BTreeMap<(String, u8), crate::memory::Beat>,
}
impl ActPinSession {
    /// Includes tentative samples, partial commands, active strobe trains and
    /// pending output work, as well as the shared command core.
    pub fn snapshot_bytes(&self, compatibility: &str) -> Result<Vec<u8>> {
        crate::snapshot::encode(b"HBM3-PINSTATE09\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let session: Self = crate::snapshot::decode(b"HBM3-PINSTATE09\0", bytes, compatibility)?;
        session.core.validate_snapshot_frontier()?;
        if session.hold.0 == 0 || session.confirmed_until != session.core.inspect().closed_through {
            return Err("invalid pin snapshot confirmation frontier".into());
        }
        Ok(session)
    }
    pub fn new(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
    ) -> Result<Self> {
        Self::build(config, setup, hold, source, false)
    }
    /// Enable C0..C7 alongside the row bus. READ output is still logical beats;
    /// WRITE requires a future WDQS/DQ adapter and will fail if data is absent.
    pub fn with_columns(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
    ) -> Result<Self> {
        Self::build(config, setup, hold, source, true)
    }
    pub fn with_write_data(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
    ) -> Result<Self> {
        let contract = crate::write_strobe::WriteStrobeConfig {
            ck: SimDuration(config.raw().ck_period_fs),
            wl: config.raw().write_latency.value,
            dqss_fs: 0,
            setup,
            hold,
            source: source.clone(),
        };
        // Validate the complete window contract before creating a session.
        crate::write_strobe::WriteStrobeReceiver::new(
            "validate".into(),
            SimTime(0),
            contract.clone(),
        )?;
        let mut session = Self::build(config, setup, hold, source, true)?;
        session.write_config = Some(contract);
        Ok(session)
    }
    /// Require READ WDQS and emit nominal RDQS/precondition/data/release events.
    /// DQ values remain logical core beats; this is not the full output PHY.
    pub fn with_data_strobes(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
    ) -> Result<Self> {
        let read = crate::read_strobe::ReadStrobeConfig {
            ck: SimDuration(config.raw().ck_period_fs),
            rl: config.raw().read_latency.value,
            dqss_fs: 0,
            output_delay: SimDuration(0),
            data_skew: SimDuration(0),
            release_delay: SimDuration(0),
        };
        crate::read_strobe::ReadStrobeReceiver::new(SimTime(0), read.clone())?;
        let mut session = Self::with_write_data(config, setup, hold, source)?;
        session.read_config = Some(read);
        Ok(session)
    }
    fn build(
        config: ValidatedConfig,
        setup: SimDuration,
        hold: SimDuration,
        source: String,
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
        if setup.0 == 0
            || hold.0 == 0
            || setup
                .0
                .checked_add(hold.0)
                .is_none_or(|sum| sum >= config.raw().ck_period_fs / 2)
        {
            return Err("ACT setup+hold must fit within a half CK".into());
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
            if config.raw().ca_parity.is_some() {
                lanes.extend(["ARFU".into(), "APAR".into()]);
            }
        }
        let sampler = ClockedSampler::new(
            PinBus::new(definitions)?,
            ClockedConfig {
                positive: "CK_t".into(),
                negative: "CK_c".into(),
                lanes,
                setup,
                hold,
                rule: "ACT-input-window".into(),
                source,
            },
        )?;
        let clock = crate::clock_monitor::FixedClockMonitor::new(SimDuration(
            config.raw().ck_period_fs / 2,
        ))?;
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
            .chain((0..2).map(|i| (format!("SEV{i}"), Direction::Bidirectional))),
        )?;
        let ca_parity = config
            .raw()
            .ca_parity
            .as_ref()
            .map(|c| {
                crate::ca_parity::CaParity::new(
                    config.raw().ck_period_fs,
                    c.report_delay.clone(),
                    true,
                )
            })
            .transpose()?;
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
            initialization: crate::pin_initialization::PinInitialization::new(preinitialized),
            init_output_at: None,
            wsp,
            buffered_inputs: Default::default(),
            mission_until: None,
            mission_invalidated: None,
            pending_wsp_faults: vec![],
            power: None,
            output_wake: None,
            duty,
            alignment,
            training_receivers: Default::default(),
            ca_parity,
            ca_reports: vec![],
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
            hold,
            next_id: 0,
            stopped: false,
            confirmed_until: None,
        })
    }
    pub fn wso(&self) -> Option<crate::pins::Logic> {
        self.wsp.as_ref().map(crate::wsp::WspPins::wso)
    }
    pub fn drain_wso(&mut self) -> Vec<crate::wsp::WsoOutput> {
        self.wsp
            .as_mut()
            .map_or_else(Vec::new, crate::wsp::WspPins::drain_outputs)
    }
    pub fn next_completion(&self) -> Option<SimTime> {
        let Some(wsp) = &self.wsp else {
            return self.next_mission_completion();
        };
        let delay = wsp.hold();
        wsp.next_completion()
            .into_iter()
            .chain(
                wsp.next_output_at()
                    .and_then(|at| at.checked_add(self.hold).ok())
                    .and_then(|at| at.checked_add(delay).ok()),
            )
            .chain(
                self.buffered_inputs
                    .first_key_value()
                    .and_then(|(at, _)| at.checked_add(delay).ok()),
            )
            .chain(
                self.next_mission_completion()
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
                .buffered_inputs
                .values()
                .any(|input| input.power_stable);
        let wsp = self.wsp.as_mut().unwrap();
        let delay = wsp.hold();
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
            self.core
                .enqueue_sampled_port(event.at, event.id, event.event)?;
        }
        if !mission.is_empty() || !outcomes.is_empty() || !ecs.is_empty() || power_stable {
            self.buffered_inputs.insert(
                at,
                BufferedPinInput {
                    drives: mission,
                    outcomes: outcomes.to_vec(),
                    ecs: ecs.to_vec(),
                    power_stable,
                },
            );
        }
        if let Some(through) = at.0.checked_sub(delay.0).map(SimTime) {
            loop {
                let input = self.buffered_inputs.first_key_value().map(|(at, _)| *at);
                let next = input
                    .into_iter()
                    .chain(self.next_mission_completion())
                    .min();
                let Some(next) = next.filter(|next| *next <= through) else {
                    break;
                };
                if self.mission_until.is_some_and(|last| next <= last) {
                    return Err("joint pin completion did not advance mission frontier".into());
                }
                let b = self.buffered_inputs.remove(&next);
                if let Some(b) = b {
                    self.core.enqueue_ecc_reads(next, b.outcomes)?;
                    self.core.enqueue_ecs_cycles(next, b.ecs)?;
                    self.apply(next, &b.drives, b.power_stable)?;
                } else {
                    self.apply(next, &[], false)?;
                }
                self.mission_until = Some(next);
            }
            if self.mission_until.is_none_or(|last| last < through) {
                self.apply(through, &[], false)?;
                self.mission_until = Some(through);
            }
        }
        if let Some(confirmed) = self.confirmed_until {
            self.wsp.as_mut().unwrap().flush_outputs(confirmed);
        }
        Ok(())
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
            } else {
                ca.suspend(at)?;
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
                    self.clock = crate::clock_monitor::FixedClockMonitor::new(SimDuration(
                        self.core.config().raw().ck_period_fs / 2,
                    ))?;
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
                self.initialization.ready_at = self
                    .core
                    .next_initialization_ready_at()?
                    .filter(|ready| *ready > self.mission_until.unwrap_or(SimTime(0)));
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
        self.alignment.as_ref().map(|a| a.view())
    }
    pub fn duty_cycle(&self) -> Option<&crate::duty_cycle::MonitorView> {
        self.duty.as_ref().map(|d| d.view())
    }
    pub fn mode_register(&self, address: u8) -> Result<Option<u8>> {
        self.core.mode_register(address)
    }
    pub fn bank(&self, bank: BankKey) -> BankState {
        self.core.bank(bank)
    }
    pub fn drain_read_pins(&mut self) -> Vec<(u8, crate::read_pins::ReadPinSnapshot)> {
        std::mem::take(&mut self.output_snapshots)
    }
    pub fn drain_ca_reports(&mut self) -> Vec<crate::ca_parity::CaParityReport> {
        std::mem::take(&mut self.ca_reports)
    }
    pub fn drain_ca_outputs(&mut self) -> Vec<crate::ca_parity::CaParityOutput> {
        self.ca_parity
            .as_mut()
            .map_or_else(Vec::new, |ca| ca.drain_outputs())
    }
    pub fn aerr(&self) -> Option<crate::pins::Logic> {
        self.ca_parity.as_ref().map(|ca| ca.level())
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
    pub fn inspect_core(&self) -> crate::device::Inspection {
        self.core.inspect()
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    fn next_mission_completion(&self) -> Option<SimTime> {
        self.sampler
            .next_completion()
            .into_iter()
            .chain(self.initialization.ready_at)
            .chain(
                self.init_output_at
                    .and_then(|t| t.checked_add(self.hold).ok()),
            )
            .chain(
                (self.mission_invalidated.is_none() && self.initialization.mission()
                    || self.initialization.clock_required())
                .then(|| self.clock.next_deadline())
                .flatten(),
            )
            .chain(
                self.output_wake
                    .and_then(|at| at.checked_add(self.hold).ok()),
            )
            .chain(
                self.power
                    .as_ref()
                    .and_then(|p| p.next_transition(self.core.config().raw().ck_period_fs))
                    .and_then(|at| at.checked_add(self.hold).ok()),
            )
            .chain(
                self.read_receivers
                    .iter()
                    .flatten()
                    .filter_map(|(_, r)| r.next_completion()),
            )
            .chain(
                self.write_receivers
                    .iter()
                    .flatten()
                    .filter_map(|r| r.next_sample_completion()),
            )
            .chain(
                (self.pending_wsp_faults.is_empty() && self.initialization.mission())
                    .then(|| self.core.next_physical_write_deadline())
                    .flatten(),
            )
            .chain(
                self.pending_wsp_faults
                    .iter()
                    .filter_map(|f| f.detected_at.checked_add(self.hold).ok()),
            )
            .chain(
                self.duty
                    .as_ref()
                    .and_then(|d| d.next_output())
                    .and_then(|at| at.checked_add(self.hold).ok())
                    .filter(|at| {
                        self.confirmed_until
                            .and_then(|c| c.checked_add(self.hold).ok())
                            .is_none_or(|previous| *at > previous)
                    }),
            )
            .chain(
                self.alignment
                    .as_ref()
                    .and_then(|a| a.next_output())
                    .and_then(|at| at.checked_add(self.hold).ok())
                    .filter(|at| {
                        self.confirmed_until
                            .and_then(|c| c.checked_add(self.hold).ok())
                            .is_none_or(|previous| *at > previous)
                    }),
            )
            .chain(
                self.core
                    .config()
                    .raw()
                    .data_parity
                    .as_ref()
                    .map(|_| ())
                    .or_else(|| self.power.as_ref().map(|_| ()))
                    .or_else(|| self.wsp.as_ref().map(|_| ()))
                    .or_else(|| (!self.initialization.mission()).then_some(()))
                    .and_then(|_| self.core.next_event_at())
                    .and_then(|t| t.checked_add(self.hold).ok()),
            )
            .chain(
                self.ca_parity
                    .as_ref()
                    .and_then(|ca| ca.next_output())
                    .and_then(|at| at.checked_add(self.hold).ok()),
            )
            .min()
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
        let mut staged = self.clone();
        let result = if staged.wsp.is_some() {
            staged.apply_joint(at, drives, outcomes, ecs, power_stable)
        } else {
            staged.core.enqueue_ecc_reads(at, outcomes.to_vec())?;
            staged.core.enqueue_ecs_cycles(at, ecs.to_vec())?;
            staged.apply(at, drives, power_stable)
        };
        if result.is_ok() || staged.stopped {
            *self = staged;
        }
        result
    }
    fn apply(&mut self, at: SimTime, drives: &[PinDrive], power_stable: bool) -> Result<()> {
        if self.stopped {
            return Err("ACT pin session stopped after violation".into());
        }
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
                    }),
            };
            if let Some((pc, pin)) = mapped {
                if self.write_config.is_none() {
                    return Err("data pins require write-data session".into());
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
        let result: Result<()> = (|| {
            let static_low = self.sampler.inspect("CK_t")?.value == crate::pins::Logic::Zero
                && self.sampler.inspect("CK_c")?.value == crate::pins::Logic::One;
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
            let init_actions = self.initialization.observe_inputs(
                (!self.sampler.inspect("RESET_n")?.drivers.is_empty())
                    .then_some(self.sampler.inspect("RESET_n")?.value),
                self.sampler.inspect("WRST_n")?.value,
                static_low,
                initial_pde,
                batch.edge,
                power_stable,
            )?;
            for action in init_actions {
                if matches!(
                    action,
                    crate::lifecycle::InitAction::PowerStable { .. }
                        | crate::lifecycle::InitAction::FunctionalReset { .. }
                ) {
                    self.clock = crate::clock_monitor::FixedClockMonitor::new(SimDuration(
                        self.core.config().raw().ck_period_fs / 2,
                    ))?;
                    self.read_receivers = [None, None];
                    self.write_receivers = [None, None];
                    self.power = None;
                    self.output_wake = None;
                }
                self.enqueue_initialization(at, action)?;
            }
            if self.initialization.state == crate::lifecycle::InitState::PrechargedPowerDown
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
            if self.initialization.ready_at.is_some_and(|t| t <= at) {
                let ready = self.initialization.ready_at.take().unwrap();
                self.initialization.completion_pending = true;
                self.enqueue_initialization(ready, crate::lifecycle::InitAction::Complete)?;
            }
            if self.init_output_at.is_some_and(|t| {
                t.checked_add(self.hold)
                    .is_ok_and(|deadline| deadline <= at)
            }) {
                self.init_output_at = None;
            }
            let clock_required = self.mission_invalidated.is_none()
                && self.initialization.mission()
                || self.initialization.clock_required();
            if clock_required && batch.invalid_clock {
                self.assembler.invalidate_clock();
                return Err("invalid differential CK in ACT pin session".into());
            }
            if clock_required {
                self.clock
                    .advance_with_static_low(at, batch.edge, static_low)?;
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
                || self.core.config().raw().data_parity.is_some()
                || self.alignment.is_some()
                || self.duty.is_some()
            {
                let work = self.output_queue.entry(at).or_default();
                for (pc, updates) in data.iter().enumerate() {
                    work.controller[pc].extend(
                        updates
                            .iter()
                            .filter(|d| {
                                d.pin.starts_with("DQ")
                                    || d.pin.starts_with("DBI")
                                    || d.pin.starts_with("ECC")
                                    || d.pin.starts_with("SEV")
                                    || d.pin == "DPAR"
                            })
                            .cloned(),
                    );
                }
            }
            let mut physical_faults = vec![];
            let mut physical_declarations = vec![];
            let mut physical_read_declarations = vec![];
            let mut writes = std::collections::BTreeMap::<
                SimTime,
                Vec<crate::write_strobe::ReceivedWriteBeat>,
            >::new();
            let mut parities = std::collections::BTreeMap::<
                SimTime,
                Vec<crate::write_strobe::ReceivedWriteParity>,
            >::new();
            for (pc, updates) in data.iter().enumerate() {
                if let Some((id, receiver)) = &mut self.read_receivers[pc] {
                    let wdqs: Vec<_> = updates
                        .iter()
                        .filter(|d| d.pin.starts_with("WDQS_"))
                        .cloned()
                        .collect();
                    let mut output = receiver.sample_managed(at, &wdqs)?;
                    if let Some(fault) = self.core.assess_physical_write_edge(
                        pc as u8,
                        at,
                        output.edge,
                        output.invalid,
                    )? {
                        let message = fault.message();
                        physical_faults.push((fault, message, pc));
                        output.completed = false;
                        output.events.clear();
                    } else if let Some(edge) = output.edge {
                        self.core.confirm_physical_write_edge(pc as u8, at, edge)?;
                    }
                    for event in output.events {
                        let output_id = event.transfer.as_ref().unwrap_or(id);
                        use crate::{read_pins::ReadPinAction, read_strobe::ReadOutput};
                        let work = self.output_queue.entry(event.at).or_default();
                        match event.output {
                            ReadOutput::Rdqs(e) => work.actions[pc].push(ReadPinAction::Rdqs(e)),
                            ReadOutput::PreconditionOdd => {
                                work.actions[pc].push(ReadPinAction::PreconditionOdd)
                            }
                            ReadOutput::PreconditionEven => {
                                work.actions[pc].push(ReadPinAction::PreconditionEven)
                            }
                            ReadOutput::Release => work.actions[pc].push(ReadPinAction::Release),
                            ReadOutput::ParityPrecondition => {
                                work.actions[pc].push(ReadPinAction::ParityPrecondition)
                            }
                            ReadOutput::ParityRelease => {
                                work.actions[pc].push(ReadPinAction::ParityRelease)
                            }
                            ReadOutput::Parity(i) => {
                                work.required_parity.push((output_id.clone(), i, pc))
                            }
                            ReadOutput::Data(i) => {
                                work.required_data.push((output_id.clone(), i, pc))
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
                    let mut output = receiver.sample_managed(at, updates)?;
                    if let Some(fault) = self.core.assess_physical_write_edge(
                        pc as u8,
                        at,
                        output.edge,
                        output.invalid_clock,
                    )? {
                        let message = fault.message();
                        physical_faults.push((fault, message, pc));
                        output.completed = false;
                    } else if let Some(edge) = output.edge {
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
            for mut frame in batch.frames {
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
                    if power.exit.is_none() && power.disabled_at(frame.at, ck) {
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
                        }
                        continue;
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
                    if power.exit.is_none() && frame.at >= power.parity_off {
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
                if power_first || self.assembler.pending_power().is_some() {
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
                    if self.pending_mrs.is_some()
                        && !frame.lanes.iter().enumerate().all(|(i, l)| {
                            l.value.is_some()
                                && l.faults.is_empty()
                                && (i >= 4 || l.value == Some(true))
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
                                        config.clone(),
                                        if self
                                            .core
                                            .mode_register(0)?
                                            .is_some_and(|m| crate::data_parity::enabled(m, false))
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
                            if self.core.physical_read_pending(pc as u8, at) {
                                return Err("WRITE overlaps READ strobe train".into());
                            }
                            if let Some(receiver) = &mut self.write_receivers[pc] {
                                receiver.append(id.clone(), command.start_rise)?;
                            } else {
                                let mut receiver =
                                    crate::write_strobe::WriteStrobeReceiver::new_with_metadata(
                                        id.clone(),
                                        command.start_rise,
                                        config.clone(),
                                        self.core.mode_register(0)?.is_some_and(|mr0| mr0 & 2 != 0),
                                        if self
                                            .core
                                            .mode_register(0)?
                                            .is_some_and(|m| crate::data_parity::enabled(m, true))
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
                                        self.core.mode_register(9)?.is_some_and(|m| m & 1 != 0),
                                    )?;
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
                            })?
                        }
                    }
                }
            }

            if self.wsp.is_some() && !physical_faults.is_empty() {
                for (fault, _, pc) in physical_faults.drain(..) {
                    match fault.direction {
                        crate::write_strobe::StrobeDirection::Write => {
                            self.write_receivers[pc] = None
                        }
                        crate::write_strobe::StrobeDirection::Read => {
                            self.read_receivers[pc] = None
                        }
                    }
                    self.pending_wsp_faults.push(fault);
                }
                // Revisit after preceding input windows close, before deciding
                // whether a wrapper effect has cancelled this physical tail.
            }
            if let Some(mut confirmed) = at.0.checked_sub(self.hold.0) {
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
                                let power = crate::pin_power::Episode::new(
                                    &record.command,
                                    record.start,
                                    self.core.config().raw(),
                                    permitted,
                                )?;
                                self.clock.low_power(power.buffers_off);
                                self.power = Some(power);
                            }
                            crate::device::Command::PowerDownExit
                            | crate::device::Command::SelfRefreshExit => {
                                if let Some(power) = &mut self.power {
                                    power.exit = Some(record.start);
                                }
                                let recovery = match record.command {
                                    crate::device::Command::PowerDownExit => {
                                        self.core
                                            .config()
                                            .raw()
                                            .power_down
                                            .as_ref()
                                            .ok_or("missing PDX config")?
                                            .exit_delay
                                            .value
                                    }
                                    _ => {
                                        self.core
                                            .config()
                                            .raw()
                                            .self_refresh
                                            .as_ref()
                                            .ok_or("missing SRX config")?
                                            .exit_delay
                                            .value
                                    }
                                };
                                self.output_wake =
                                    Some(record.start.checked_add(SimDuration(recovery))?);
                                self.clock.wake();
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
                    || self.core.config().raw().data_parity.is_some()
                    || self.alignment.is_some()
                    || self.duty.is_some()
                    || self.core.config().raw().power_down.is_some()
                    || self.core.config().raw().self_refresh.is_some()
                {
                    for observation in observations {
                        if observation.kind == "ReadBeatProduced"
                            && self.read_pc.contains_key(&observation.id)
                        {
                            self.output_queue
                                .entry(observation.at)
                                .or_default()
                                .supplied_data
                                .insert(
                                    (
                                        observation.id.clone(),
                                        observation.index.ok_or("read beat index missing")?,
                                    ),
                                    observation.beat.ok_or("read beat missing")?,
                                );
                        }
                        if observation.kind == "ReadParityProduced"
                            && self.read_pc.contains_key(&observation.id)
                        {
                            let (index, value, _): (
                                u8,
                                crate::pins::Logic,
                                Option<crate::pins::Logic>,
                            ) = serde_json::from_str(&observation.detail)
                                .map_err(|e| e.to_string())?;
                            self.output_queue
                                .entry(observation.at)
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
                            self.output_queue.entry(observation.at).or_default().actions
                                [usize::from(output.pc)]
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
                            let beat = work
                                .supplied_data
                                .remove(&(id, index))
                                .ok_or("READ pin event missing core data")?;
                            work.actions[pc].push(crate::read_pins::ReadPinAction::Data(beat));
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
        })();
        if let Err(error) = &result {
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
                detail: error.clone(),
                beat: None,
                data_evidence: None,
                index: None,
            });
            // A CK fault is a typed channel obligation failure in the common
            // response, not only a pin-local violation string.
            if let Some(fault) = self.clock.take_fault() {
                self.core.fail_clock(fault)?;
            }
        }
        result
    }
}
