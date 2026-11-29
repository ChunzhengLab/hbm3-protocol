//! IEEE1500 physical WSP, Table 106/134 and Figures 100/106. Mission
//! commands use the existing logical interface; one channel's WSO is modeled.
use crate::{
    Result,
    config::{Parameter, ProfileKind, Unit, ValidatedConfig, ViolationPolicy},
    device::{Command, InputBatch, Observation, Simulator},
    ieee1500::{PortEvent, PortReport},
    pins::{Direction, Edge, Logic, PinBus, PinDrive},
    sampling::{SampleReport, SampleRequest, SamplingBus},
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
const SOURCE: &str =
    "JESD238B.01 sections 13.2.2/13.2.3/13.3.4; Tables 106/134 notes 3-5; Figures 100/106";
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WspConfig {
    /// Declared WRCK period; it is independent of the mission CK.
    pub period: Parameter,
    pub reset_low: Parameter,
    pub reset_setup: Parameter,
    pub rising_setup: Parameter,
    pub rising_hold: Parameter,
    pub falling_setup: Parameter,
    pub falling_hold: Parameter,
    /// This digital realization chooses the declared maximum delay.
    pub output_valid_max: Parameter,
}
impl WspConfig {
    pub fn validate(&self, kind: ProfileKind) -> Result<()> {
        for p in [
            &self.period,
            &self.reset_low,
            &self.reset_setup,
            &self.rising_setup,
            &self.rising_hold,
            &self.falling_setup,
            &self.falling_hold,
            &self.output_valid_max,
        ] {
            crate::config::validate_parameter_source(p, kind)?;
            if p.unit != Unit::Fs {
                return Err("WSP durations require fs and explicit sources".into());
            }
        }
        if self.period.value < 20_000_000 || self.reset_low.value < 100_000_000 {
            return Err("WSP tCKTP/tWRSTL below Table 134 minima".into());
        }
        let pulse = self.pulse_min()?;
        for (setup, hold) in [
            (&self.rising_setup, &self.rising_hold),
            (&self.falling_setup, &self.falling_hold),
        ] {
            if setup
                .value
                .checked_add(hold.value)
                .is_none_or(|sum| sum >= pulse)
            {
                return Err(
                    "WSP sampling windows must fit within the declared minimum WRCK half pulse"
                        .into(),
                );
            }
        }
        self.period
            .value
            .checked_mul(3)
            .ok_or("WSP tWINIT1 overflow")?;
        Ok(())
    }
    fn pulse_min(&self) -> Result<u64> {
        u64::try_from((u128::from(self.period.value) * 45).div_ceil(100))
            .map_err(|_| "WSP pulse overflow".into())
    }
    pub(crate) fn lag(&self) -> SimDuration {
        SimDuration(self.rising_hold.value.max(self.falling_hold.value))
    }
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WspFrame {
    pub at: SimTime,
    pub confirmed_at: SimTime,
    pub edge: Edge,
    pub event: PortEvent,
    pub samples: Vec<SampleReport>,
    pub source: String,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WsoOutput {
    pub at: SimTime,
    pub value: Logic,
    pub operation: String,
    pub output_valid_max: Option<Parameter>,
    pub source: String,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
struct PendingEdge {
    at: SimTime,
    edge: Edge,
    names: Vec<String>,
    select_wir: bool,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WspPinSession {
    core: Simulator,
    pins: WspPins,
    observations: Vec<Observation>,
    stopped: bool,
}
impl WspPinSession {
    pub fn new(config: ValidatedConfig) -> Result<Self> {
        if config.raw().violation_policy != ViolationPolicy::StrictStop {
            return Err("physical WSP currently requires StrictStop".into());
        }
        let wsp = config
            .raw()
            .wsp
            .clone()
            .ok_or("WSP pins require sourced wsp timing parameters")?;
        Ok(Self {
            core: Simulator::new(config),
            pins: WspPins::new(wsp)?,
            observations: vec![],
            stopped: false,
        })
    }
    pub fn inspect_core(&self) -> crate::device::Inspection {
        self.core.inspect()
    }
    pub fn external_frontier(&self) -> Option<SimTime> {
        self.pins.external_frontier()
    }
    pub fn wso(&self) -> Logic {
        self.pins.wso
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    pub fn drain_outputs(&mut self) -> Vec<WsoOutput> {
        self.pins.drain_outputs()
    }
    pub fn drain_observations(&mut self) -> Vec<Observation> {
        std::mem::take(&mut self.observations)
    }
    pub fn read_memory(&self, address: crate::memory::BurstAddress) -> [crate::memory::Beat; 8] {
        self.core.read_memory(address)
    }
    pub fn snapshot_bytes(&self, compatibility: &str) -> Result<Vec<u8>> {
        crate::snapshot::encode(b"HBM3-WSPSTATE37\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let session: Self = crate::snapshot::decode(b"HBM3-WSPSTATE37\0", bytes, compatibility)?;
        session.core.validate_snapshot_frontier()?;
        if session.pins.sequence == u64::MAX {
            return Err("invalid WSP snapshot sequence".into());
        }
        Ok(session)
    }
    pub fn enqueue_batch(&mut self, batch: InputBatch) -> Result<()> {
        if self.stopped || self.external_frontier().is_some_and(|at| batch.at <= at) {
            return Err("mission input precedes closed WSP input frontier".into());
        }
        if batch.commands.iter().any(|c| matches!(c.command, Command::TestPort {ref event} if !matches!(event, PortEvent::Sensors {..}))) { return Err("WSP controls require actual pins; only sensor observations are environmental input".into()); }
        self.core.enqueue_batch(batch)
    }
    pub fn next_completion(&self) -> Option<SimTime> {
        let lag = self.pins.hold();
        self.pins
            .next_completion()
            .into_iter()
            .chain(
                self.core
                    .next_event_at()
                    .and_then(|t| t.checked_add(lag).ok()),
            )
            .chain(
                self.pins
                    .next_output_at()
                    .and_then(|t| t.checked_add(lag).ok()),
            )
            .min()
    }
    pub fn advance(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<()> {
        if self.stopped {
            return Err("WSP session stopped".into());
        }
        let mut staged = self.clone();
        let result = staged.apply(at, drives);
        if let Err(error) = &result {
            staged.stopped = true;
            staged.observations.push(Observation {
                at,
                kind: "WspPinViolation".into(),
                id: String::new(),
                detail: format!("{error}; {SOURCE}"),
                command: None,
                beat: None,
                data_evidence: None,
                index: None,
            });
        }
        *self = staged;
        result
    }
    fn apply(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<()> {
        let events = self.pins.advance(at, drives);
        self.observations.extend(self.pins.drain_observations());
        for event in events? {
            self.core
                .enqueue_sampled_port(event.at, event.id, event.event)?;
        }
        if let Some(confirmed) = at.0.checked_sub(self.pins.hold().0) {
            let result = self.core.run_until(SimTime(confirmed));
            for observation in self.core.drain_observations() {
                self.pins.observe_core(&observation)?;
                self.observations.push(observation);
            }
            self.pins.flush_outputs(SimTime(confirmed));
            result?;
        }
        Ok(())
    }
}
pub(crate) struct SampledPortEvent {
    pub at: SimTime,
    pub id: String,
    pub event: PortEvent,
}
pub(crate) fn is_input(pin: &str) -> bool {
    matches!(
        pin,
        "WRCK" | "WRST_n" | "WSI" | "SelectWIR" | "CaptureWR" | "ShiftWR" | "UpdateWR"
    )
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct WspPins {
    config: WspConfig,
    input: SamplingBus,
    pending: BTreeMap<u64, PendingEdge>,
    output_queue: BTreeMap<SimTime, WsoOutput>,
    outputs: Vec<WsoOutput>,
    observations: Vec<Observation>,
    wso: Logic,
    raw_selected: Option<bool>,
    clock: Option<bool>,
    last_edge: Option<SimTime>,
    last_rise: Option<SimTime>,
    reset_low_at: Option<SimTime>,
    reset_epochs: Vec<SimTime>,
    released: Option<SimTime>,
    first_rise: Option<SimTime>,
    warm_periods: u64,
    ready: bool,
    sequence: u64,
    external: Option<SimTime>,
    /// The channel is disabled (section 13.5.16): WSO stays LOW.
    #[serde(default)]
    disabled: bool,
}
impl WspPins {
    pub(crate) fn wso(&self) -> Logic {
        self.wso
    }
    pub(crate) fn new(wsp: WspConfig) -> Result<Self> {
        let input = SamplingBus::new(PinBus::new(
            [
                "WRCK",
                "WRST_n",
                "WSI",
                "SelectWIR",
                "CaptureWR",
                "ShiftWR",
                "UpdateWR",
            ]
            .into_iter()
            .map(|p| (p.into(), Direction::Input)),
        )?);
        Ok(Self {
            config: wsp,
            input,
            pending: BTreeMap::new(),
            output_queue: BTreeMap::new(),
            outputs: vec![],
            observations: vec![],
            wso: Logic::X,
            raw_selected: None,
            clock: None,
            last_edge: None,
            last_rise: None,
            reset_low_at: None,
            reset_epochs: vec![],
            released: None,
            first_rise: None,
            warm_periods: 0,
            ready: false,
            sequence: 0,
            external: None,
            disabled: false,
        })
    }
    pub(crate) fn hold(&self) -> SimDuration {
        self.config.lag()
    }
    /// Sampled WRCK edges still inside their hold window, in time order:
    /// `(sample time, SelectWIR)`.
    pub(crate) fn pending_edges(&self) -> Vec<(SimTime, bool)> {
        let mut edges: Vec<_> = self
            .pending
            .values()
            .map(|p| (p.at, p.select_wir))
            .collect();
        edges.sort();
        edges
    }
    pub(crate) fn external_frontier(&self) -> Option<SimTime> {
        self.external
    }
    pub(crate) fn next_completion(&self) -> Option<SimTime> {
        self.input.next_completion()
    }
    pub(crate) fn next_output_at(&self) -> Option<SimTime> {
        self.output_queue.first_key_value().map(|(at, _)| *at)
    }
    pub(crate) fn drain_outputs(&mut self) -> Vec<WsoOutput> {
        std::mem::take(&mut self.outputs)
    }
    pub(crate) fn drain_observations(&mut self) -> Vec<Observation> {
        std::mem::take(&mut self.observations)
    }
    fn id(&mut self) -> Result<String> {
        let id = format!("wsp-{}", self.sequence);
        self.sequence = self.sequence.checked_add(1).ok_or("WSP ID overflow")?;
        Ok(id)
    }
    /// Before the external stable-power declaration, retain raw input bindings
    /// without producing reset, clock, sampling or instruction evidence (§4.1).
    pub(crate) fn observe_unpowered(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
    ) -> Result<Vec<SampledPortEvent>> {
        if self.external.is_some_and(|last| at <= last) {
            return Err("WSP input timestamp already closed".into());
        }
        self.input.advance(at, drives, &[])?;
        self.external = Some(at);
        Ok(vec![])
    }
    pub(crate) fn advance(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
    ) -> Result<Vec<SampledPortEvent>> {
        let mut events = vec![];
        if self.external.is_some_and(|last| at <= last) {
            return Err("WSP input timestamp already closed".into());
        }
        let old_select = self.input.bus().inspect("SelectWIR")?.value;
        let previous_reset = self.input.bus().inspect("WRST_n")?.value;
        let previous_controls = ["CaptureWR", "ShiftWR", "UpdateWR"]
            .map(|p| self.input.bus().inspect(p).map(|s| s.value))
            .into_iter()
            .collect::<Result<Vec<_>>>()?;
        let mut preview = self.input.bus().clone();
        preview.resolve(at, drives)?;
        let reset = preview
            .inspect("WRST_n")?
            .value
            .known()
            .ok_or("unknown WRST_n; receiver remains active")?;
        let asserted = !reset && (previous_reset != Logic::Zero || self.reset_low_at.is_none());
        let release = reset && previous_reset != Logic::One;
        let mut requests = vec![];
        if reset {
            if release {
                let low = self
                    .reset_low_at
                    .ok_or("WSP requires observed WRST_n reset before operation")?;
                if at.0 - low.0 < self.config.reset_low.value {
                    return Err("tWRSTL not satisfied before WRST_n deassertion".into());
                }
                self.released = Some(at);
                self.reset_low_at = None;
                self.first_rise = None;
                self.warm_periods = 0;
                self.ready = false;
                // A simultaneous WRST_n release and WRCK transition is still
                // a real clock edge and must satisfy tSWRST.
                self.clock = self.input.bus().inspect("WRCK")?.value.known();
            }
            let new_select = preview.inspect("SelectWIR")?.value;
            let new_controls = ["CaptureWR", "ShiftWR", "UpdateWR"]
                .iter()
                .map(|p| preview.inspect(p).map(|pin| pin.value))
                .collect::<Result<Vec<_>>>()?;
            if old_select != new_select
                && previous_controls
                    .iter()
                    .chain(&new_controls)
                    .any(|v| *v == Logic::One)
            {
                return Err(
                    "SelectWIR changes while CaptureWR/ShiftWR/UpdateWR active; Figure 100".into(),
                );
            }
            let clock = preview
                .inspect("WRCK")?
                .value
                .known()
                .ok_or("unknown WRCK outside wrapper reset")?;
            if let Some(old) = self.clock
                && old != clock
            {
                let edge = if clock { Edge::Rising } else { Edge::Falling };
                if let Some(last) = self.last_edge
                    && at.0 - last.0 < self.config.pulse_min()?
                {
                    return Err("tCKTPH/tCKTPL below 0.45 declared WRCK period".into());
                }
                if edge == Edge::Rising {
                    self.raw_selected = preview.inspect("SelectWIR")?.value.known();
                    if let Some(last) = self.last_rise
                        && at.0 - last.0 < self.config.period.value
                    {
                        return Err("tCKTP below declared WRCK period".into());
                    }
                    if at.0 - self.released.ok_or("WRCK before reset release")?.0
                        < self.config.reset_setup.value
                    {
                        return Err("tSWRST not satisfied at rising WRCK".into());
                    }
                    if self.first_rise.is_none() {
                        self.first_rise = Some(at);
                    } else {
                        self.warm_periods = self
                            .warm_periods
                            .checked_add(1)
                            .ok_or("WSP warm-up overflow")?;
                    }
                    self.last_rise = Some(at);
                    // Set above on the first rise.
                    let first = self.first_rise.unwrap_or(at);
                    self.ready =
                        self.warm_periods >= 3 && at.0 - first.0 >= self.config.period.value * 3;
                }
                self.last_edge = Some(at);
                if !self.ready {
                    let active = if edge == Edge::Rising {
                        preview.inspect("CaptureWR")?.value == Logic::One
                            || preview.inspect("ShiftWR")?.value == Logic::One
                    } else {
                        preview.inspect("UpdateWR")?.value == Logic::One
                    };
                    if active {
                        return Err("tWINIT1 requires three WRCK periods after first rising clock before port operation; Figure 106".into());
                    }
                } else {
                    let sequence = self.sequence;
                    self.sequence = self
                        .sequence
                        .checked_add(1)
                        .ok_or("WSP sample ID overflow")?;
                    let mut names: Vec<String> = if edge == Edge::Rising {
                        vec!["SelectWIR", "CaptureWR", "ShiftWR", "WSI"]
                    } else {
                        vec!["UpdateWR"]
                    }
                    .into_iter()
                    .map(str::to_owned)
                    .collect();
                    if edge == Edge::Rising && preview.inspect("ShiftWR")?.value != Logic::One {
                        names.retain(|name| name != "WSI");
                    }
                    let (setup, hold) = if edge == Edge::Rising {
                        (&self.config.rising_setup, &self.config.rising_hold)
                    } else {
                        (&self.config.falling_setup, &self.config.falling_hold)
                    };
                    for name in &names {
                        requests.push(SampleRequest {
                            id: format!("wsp-sample-{sequence}/{name}"),
                            pin: name.clone(),
                            setup: SimDuration(setup.value),
                            hold: SimDuration(hold.value),
                            pulse_width: SimDuration(0),
                            rule: if edge == Edge::Rising {
                                "tSR/tHR".into()
                            } else {
                                "tSF/tHF".into()
                            },
                            source: SOURCE.into(),
                        });
                    }
                    self.pending.insert(
                        sequence,
                        PendingEdge {
                            at,
                            edge,
                            names,
                            select_wir: self.raw_selected.ok_or("missing rising SelectWIR")?,
                        },
                    );
                }
            }
            self.clock = Some(clock);
        }
        let reports = self.input.advance(at, drives, &requests)?;
        self.external = Some(at);
        let mut completed: BTreeMap<u64, Vec<SampleReport>> = BTreeMap::new();
        for report in reports {
            let seq = report
                .id
                .strip_prefix("wsp-sample-")
                .and_then(|id| id.split('/').next())
                .and_then(|id| id.parse::<u64>().ok())
                .ok_or("invalid WSP sampling ID")?;
            completed.entry(seq).or_default().push(report);
        }
        for (sequence, samples) in completed {
            let pending = self.pending.remove(&sequence).ok_or("missing WSP edge")?;
            if samples.len() != pending.names.len() {
                return Err("incomplete WSP hold confirmation".into());
            }
            let level = |pin: &str| {
                samples
                    .iter()
                    .find(|s| s.pin == pin)
                    .and_then(|s| s.value.filter(|_| s.faults.is_empty()))
            };
            if samples
                .iter()
                .filter(|s| s.pin != "WSI")
                .any(|s| s.value.is_none() || !s.faults.is_empty())
            {
                return Err("WSP control has unknown level or setup/hold violation".into());
            }
            let event = if pending.edge == Edge::Rising {
                let selected = level("SelectWIR").ok_or("missing SelectWIR")?;
                PortEvent::Rising {
                    select_wir: selected,
                    capture: level("CaptureWR").ok_or("missing CaptureWR")?,
                    shift: level("ShiftWR").ok_or("missing ShiftWR")?,
                    input: level("WSI")
                        .map_or(Logic::X, |b| if b { Logic::One } else { Logic::Zero }),
                }
            } else {
                PortEvent::Falling {
                    select_wir: pending.select_wir,
                    update: level("UpdateWR").ok_or("missing UpdateWR")?,
                }
            };
            let frame = WspFrame {
                at: pending.at,
                confirmed_at: samples
                    .iter()
                    .map(|s| s.finalized_at)
                    .max()
                    .ok_or("internal: WSP frame without samples")?,
                edge: pending.edge,
                event: event.clone(),
                samples,
                source: SOURCE.into(),
            };
            self.observations.push(Observation {
                at: pending.at,
                kind: "WspPinSample".into(),
                id: format!("wsp-sample-{sequence}"),
                detail: serde_json::to_string(&frame).map_err(|e| e.to_string())?,
                command: None,
                beat: None,
                data_evidence: None,
                index: None,
            });
            events.push(SampledPortEvent {
                at: pending.at,
                id: format!("wsp-sampled-{sequence}"),
                event,
            });
        }
        if asserted {
            self.raw_selected = None;
            self.reset_low_at = Some(at);
            self.reset_epochs.push(at);
            self.released = None;
            self.clock = None;
            self.last_edge = None;
            self.last_rise = None;
            self.first_rise = None;
            self.warm_periods = 0;
            self.ready = false;
            let id = self.id()?;
            events.push(SampledPortEvent {
                at,
                id,
                event: PortEvent::Reset,
            });
            // Physical WSO resets asynchronously. Earlier clock samples keep
            // their hold obligations: a valid MBIST update before WRST_n must
            // not lose its destructive consequence merely due to delivery lag.
            self.flush_outputs(SimTime(at.0.saturating_sub(1)));
            self.output_queue.retain(|time, _| *time < at);
            // A disabled channel keeps WSO LOW (section 13.5.16).
            let value = if self.disabled { Logic::Zero } else { Logic::X };
            self.wso = value;
            self.outputs.push(WsoOutput {
                at,
                value,
                operation: "WRST_n".into(),
                output_valid_max: None,
                source: SOURCE.into(),
            });
        }
        if release {
            self.raw_selected = None;
            let id = self.id()?;
            events.push(SampledPortEvent {
                at,
                id,
                event: PortEvent::ReleaseReset,
            });
        }
        Ok(events)
    }
    pub(crate) fn observe_core(&mut self, observation: &Observation) -> Result<()> {
        if observation.kind == "TestPortEvent" {
            let report: PortReport =
                serde_json::from_str(&observation.detail).map_err(|e| e.to_string())?;
            self.disabled = report.state.disabled;
            if matches!(report.event, PortEvent::Falling { .. }) {
                let at = observation
                    .at
                    .checked_add(SimDuration(self.config.output_valid_max.value))?;
                let reset = self
                    .reset_epochs
                    .partition_point(|reset| *reset <= observation.at);
                if self.reset_epochs.get(reset).is_none_or(|reset| at < *reset) {
                    self.output_queue.insert(
                        at,
                        WsoOutput {
                            at,
                            value: report.state.serial_head(),
                            operation: observation.id.clone(),
                            output_valid_max: Some(self.config.output_valid_max.clone()),
                            source: SOURCE.into(),
                        },
                    );
                }
            }
        }
        Ok(())
    }
    pub(crate) fn flush_outputs(&mut self, through: SimTime) {
        while let Some(entry) = self.output_queue.first_entry()
            && *entry.key() <= through
        {
            let output = entry.remove();
            if self
                .reset_epochs
                .last()
                .is_none_or(|reset| output.at >= *reset)
            {
                self.wso = output.value;
            }
            self.outputs.push(output);
        }
    }
}
