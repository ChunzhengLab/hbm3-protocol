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
    hold: SimDuration,
    next_id: u64,
    stopped: bool,
    confirmed_until: Option<SimTime>,
}
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
struct OutputWork {
    controller: [Vec<PinDrive>; 2],
    actions: [Vec<crate::read_pins::ReadPinAction>; 2],
    required_data: Vec<(String, u8, usize)>,
    supplied_data: std::collections::BTreeMap<(String, u8), crate::memory::Beat>,
}
impl ActPinSession {
    /// Includes tentative samples, partial commands, active strobe trains and
    /// pending output work, as well as the shared command core.
    pub fn snapshot_bytes(&self, compatibility: &str) -> Result<Vec<u8>> {
        crate::snapshot::encode(b"HBM3-PINSTATE01\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let session: Self = crate::snapshot::decode(b"HBM3-PINSTATE01\0", bytes, compatibility)?;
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
            || config.raw().startup != Startup::Preinitialized
            || config.raw().features.iter().any(|f| {
                f != "auto_precharge"
                    && f != "refresh"
                    && f != "mrs"
                    && f != "write_dbi"
                    && f != "read_dbi"
                    && f != "ca_parity"
            })
        {
            return Err(
                "ACT pin session currently requires StrictStop preinitialized core; only auto_precharge/refresh/mrs/read_dbi/write_dbi/ca_parity optional features supported"
                    .into(),
            );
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
        let assembler = RowAssembler::new(
            &config.raw().density_code,
            SimDuration(config.raw().ck_period_fs / 2),
        )?;
        let mut definitions = vec![
            ("CK_t".into(), Direction::Input),
            ("CK_c".into(), Direction::Input),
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
            ]
            .into_iter()
            .chain((0..32).map(|i| (format!("DQ{i}"), Direction::Bidirectional)))
            .chain((0..4).map(|i| (format!("DBI{i}"), Direction::Bidirectional))),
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
        Ok(Self {
            ca_parity,
            ca_reports: vec![],
            output_buses: [
                crate::read_pins::ReadPinBus::new()?,
                crate::read_pins::ReadPinBus::new()?,
            ],
            output_queue: std::collections::BTreeMap::new(),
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
    pub fn next_completion(&self) -> Option<SimTime> {
        self.sampler
            .next_completion()
            .into_iter()
            .chain(self.clock.next_deadline())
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
            .chain(self.core.next_physical_write_deadline())
            .chain(
                self.ca_parity
                    .as_ref()
                    .and_then(|ca| ca.next_output())
                    .and_then(|at| at.checked_add(self.hold).ok()),
            )
            .min()
    }
    pub fn drain_observations(&mut self) -> Vec<Observation> {
        let mut observations = self.core.drain_observations();
        observations.append(&mut self.pin_observations);
        observations.sort_by_key(|o| o.at);
        observations
    }
    pub fn advance(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<()> {
        let mut staged = self.clone();
        let result = staged.apply(at, drives);
        if result.is_ok() || staged.stopped {
            *self = staged;
        }
        result
    }
    fn apply(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<()> {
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
            if batch.invalid_clock {
                self.assembler.invalidate_clock();
                return Err("invalid differential CK in ACT pin session".into());
            }
            self.clock.advance(at, batch.edge)?;
            if self.read_config.is_some() {
                let work = self.output_queue.entry(at).or_default();
                for (pc, updates) in data.iter().enumerate() {
                    work.controller[pc].extend(
                        updates
                            .iter()
                            .filter(|d| d.pin.starts_with("DQ") || d.pin.starts_with("DBI"))
                            .cloned(),
                    );
                }
            }
            let mut physical_faults = vec![];
            let mut physical_declarations = vec![];
            let mut writes = std::collections::BTreeMap::<
                SimTime,
                Vec<crate::write_strobe::ReceivedWriteBeat>,
            >::new();
            for (pc, updates) in data.iter().enumerate() {
                if let Some((id, receiver)) = &mut self.read_receivers[pc] {
                    let wdqs: Vec<_> = updates
                        .iter()
                        .filter(|d| d.pin.starts_with("WDQS_"))
                        .cloned()
                        .collect();
                    let output = receiver.advance(at, &wdqs)?;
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
                    let output = match receiver.advance_with_edge(
                        at,
                        updates,
                        self.core.next_physical_write_edge(pc as u8),
                    ) {
                        Ok(output) => output,
                        Err(error) => {
                            let Some(fault) = receiver.last_fault().cloned() else {
                                return Err(error);
                            };
                            physical_faults.push((fault, error));
                            crate::write_strobe::WriteStrobeBatch {
                                beats: receiver.take_confirmed_before_fault(),
                                completed: false,
                            }
                        }
                    };
                    for (time, edge) in receiver.take_confirmed_edges() {
                        self.core
                            .confirm_physical_write_edge(pc as u8, time, edge)?;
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
                    if output.completed {
                        self.write_receivers[pc] = None;
                    }
                }
            }
            for (time, beats) in writes {
                self.core.enqueue_sampled_writes(time, beats)?;
            }
            for mut frame in batch.frames {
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
                            if self.read_receivers.iter().any(Option::is_some)
                                || self.write_receivers.iter().any(Option::is_some)
                            {
                                return Err(
                                    "MRS requires completed strobe trains on both PCs".into()
                                );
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
                            if self.write_receivers[pc].is_some() {
                                return Err(
                                    "overlapping READ strobe train or data direction change".into(),
                                );
                            }
                            if let Some((_, receiver)) = &mut self.read_receivers[pc] {
                                receiver.append(id.clone(), command.start_rise)?;
                            } else {
                                let mut receiver = crate::read_strobe::ReadStrobeReceiver::named(
                                    id.clone(),
                                    command.start_rise,
                                    config.clone(),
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
                                receiver.advance(at, &initial)?;
                                self.read_receivers[pc] = Some((id.clone(), receiver));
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
                            config.wl =
                                u64::from(self.core.mode_register(1)?.ok_or("WL uninitialized")?);
                            let pc = usize::from(bank.pc);
                            if self.read_config.is_some() {
                                self.output_queue
                                    .entry(command.decode_complete)
                                    .or_default()
                                    .actions[pc]
                                    .push(crate::read_pins::ReadPinAction::ResetHistory);
                            }
                            if self.read_receivers[pc].is_some() {
                                return Err("WRITE overlaps READ strobe train".into());
                            }
                            if let Some(receiver) = &mut self.write_receivers[pc] {
                                receiver.append(id.clone(), command.start_rise)?;
                            } else {
                                let mut receiver =
                                    crate::write_strobe::WriteStrobeReceiver::new_with_dbi(
                                        id.clone(),
                                        command.start_rise,
                                        config.clone(),
                                        self.core.mode_register(0)?.is_some_and(|mr0| mr0 & 2 != 0),
                                    )?;
                                let mut initial = Vec::new();
                                for pin in ["WDQS_t".to_string(), "WDQS_c".to_string()]
                                    .into_iter()
                                    .chain((0..32).map(|i| format!("DQ{i}")))
                                    .chain((0..4).map(|i| format!("DBI{i}")))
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
                        SampledRow::Half { at, command } => {
                            self.core.enqueue_batch(crate::device::InputBatch {
                                at,
                                commands: vec![crate::device::CommandInput { id, command }],
                                writes: vec![],
                            })?
                        }
                    }
                }
            }

            if let Some(mut confirmed) = at.0.checked_sub(self.hold.0) {
                for (fault, _) in &physical_faults {
                    if let Some(expected) = fault.expected_at {
                        confirmed = confirmed.min(expected.0.saturating_sub(1));
                    }
                }
                self.core.run_until(SimTime(confirmed))?;
                self.confirmed_until = Some(SimTime(confirmed));
                let observations = self.core.drain_observations();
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
                for (pc, declaration) in physical_declarations {
                    self.core.declare_physical_write(pc, declaration)?;
                }
                let output_frontier = self
                    .ca_parity
                    .as_ref()
                    .map_or(Some(SimTime(confirmed)), |ca| {
                        ca.output_frontier(SimTime(confirmed))
                    });
                if self.read_config.is_some() {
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
            if !physical_faults.is_empty() {
                let message = physical_faults[0].1.clone();
                for (fault, _) in physical_faults {
                    self.core.fail_physical_write(fault)?;
                }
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
        }
        result
    }
}
