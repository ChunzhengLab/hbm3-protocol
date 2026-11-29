//! §6.11, Tables 23/64/65/93. Fixed-frequency digital DCM realization.
//! The internal clock tree and nonlinear DCA curve must be explicitly supplied.
use crate::{
    Result,
    config::{EvidenceKind, Parameter, ProfileKind, Unit},
    pins::{DifferentialSample, Edge, Logic},
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DcaCurve {
    /// Magnitudes for codes 0001..0111 (negative), and 1001..1111 (positive).
    pub negative: [Parameter; 7],
    pub positive: [Parameter; 7],
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockTree {
    pub rising_delay: Parameter,
    pub falling_delay: Parameter,
    pub dca: Option<DcaCurve>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DutyConfig {
    pub measurement_time: Parameter,
    /// Equivalent CK period bound for fCKDCA, Table 93 (1200 MHz).
    pub max_ck_period: Parameter,
    #[serde(default)]
    pub clock_tree: Option<[ClockTree; 2]>,
}
impl DutyConfig {
    pub(crate) fn validate(&self, kind: ProfileKind) -> Result<()> {
        fn parameter(p: &Parameter, kind: ProfileKind) -> Result<()> {
            if p.unit != Unit::Fs
                || p.evidence.document.trim().is_empty()
                || p.evidence.locator.trim().is_empty()
                || kind == ProfileKind::Device && p.evidence.kind == EvidenceKind::Synthetic
            {
                return Err("DCM/DCA requires sourced Fs parameters".into());
            }
            Ok(())
        }
        parameter(&self.measurement_time, kind)?;
        parameter(&self.max_ck_period, kind)?;
        if self.measurement_time.value == 0
            || self.max_ck_period.value == 0
            || kind == ProfileKind::Device
                && (self.measurement_time.value < 1_000_000_000
                    || self.max_ck_period.value > 833_333)
        {
            return Err("invalid tDCMM / fCKDCA; Table 93".into());
        }
        for tree in self.clock_tree.iter().flatten() {
            parameter(&tree.rising_delay, kind)?;
            parameter(&tree.falling_delay, kind)?;
            if let Some(curve) = &tree.dca {
                for direction in [&curve.negative, &curve.positive] {
                    let mut previous = 0;
                    for p in direction {
                        parameter(p, kind)?;
                        let step = p
                            .value
                            .checked_sub(previous)
                            .ok_or("nonmonotonic DCA curve")?;
                        if !(2_000..=5_000).contains(&step) {
                            return Err("DCA step outside Table 64 range 2..5 ps".into());
                        }
                        previous = p.value;
                    }
                    if !(15_000..=35_000).contains(&previous) {
                        return Err("DCA +/-7 offset outside Table 64 range 15..35 ps".into());
                    }
                }
            }
        }
        Ok(())
    }
    pub(crate) fn offset(&self, pc: usize, code: u8) -> Option<i128> {
        let tree = self.clock_tree.as_ref()?.get(pc)?;
        let mut delta = i128::from(tree.falling_delay.value) - i128::from(tree.rising_delay.value);
        if code != 0 {
            let curve = tree.dca.as_ref()?;
            let index = usize::from((code & 7) - 1);
            delta += if code & 8 == 0 {
                -i128::from(curve.negative[index].value)
            } else {
                i128::from(curve.positive[index].value)
            };
        }
        Some(delta)
    }
}
pub(crate) fn code(value: u8, pc: usize) -> u8 {
    (value >> (pc * 4)) & 15
}
pub(crate) fn valid_codes(value: u8) -> bool {
    code(value, 0) != 8 && code(value, 1) != 8
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonitorView {
    pub enabled: bool,
    pub operation: Option<String>,
    pub start: Option<SimTime>,
    pub ready: Option<SimTime>,
    pub dca: u8,
    pub pulses: [u64; 2],
    pub result: [Logic; 2],
    pub completed: bool,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Measurement {
    pub operation: String,
    pub at: SimTime,
    pub pc: u8,
    pub dca_code: u8,
    pub pulses: u64,
    pub raw_high_fs: u64,
    pub duration_fs: u64,
    pub result: Logic,
    pub internal_offset_fs: Option<i128>,
    pub parameters: DutyConfig,
    pub source: String,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
struct Lane {
    level: Option<bool>,
    last_rise: Option<SimTime>,
    accumulated_at: Option<SimTime>,
    high: u64,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
enum Event {
    Wdqs {
        pc: usize,
        sample: DifferentialSample,
        level: Option<bool>,
    },
    Mode {
        enabled: bool,
        dca: u8,
        id: String,
        mode_delay: u64,
    },
    Complete {
        generation: u64,
    },
    Default {
        generation: u64,
    },
}
pub(crate) enum Output {
    Mode { at: SimTime, enabled: bool },
    Measurement(Box<Measurement>),
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct Monitor {
    config: DutyConfig,
    period: u64,
    view: MonitorView,
    lanes: [Lane; 2],
    queue: crate::sim::Kernel<Event>,
    generation: u64,
    frontier: Option<SimTime>,
}
impl Monitor {
    pub(crate) fn set_ck(&mut self, ck: u64) {
        self.period = ck / 2;
    }
    pub(crate) fn new(config: DutyConfig, ck: u64) -> Self {
        Self {
            config,
            period: ck / 2,
            view: MonitorView {
                enabled: false,
                operation: None,
                start: None,
                ready: None,
                dca: 0,
                pulses: [0; 2],
                result: [Logic::X; 2],
                completed: false,
            },
            lanes: std::array::from_fn(|_| Lane {
                level: None,
                last_rise: None,
                accumulated_at: None,
                high: 0,
            }),
            queue: crate::sim::Kernel::default(),
            generation: 0,
            frontier: None,
        }
    }
    pub(crate) fn view(&self) -> &MonitorView {
        &self.view
    }
    pub(crate) fn frontier(&self) -> Option<SimTime> {
        self.frontier
    }
    fn enqueue(&mut self, at: SimTime, phase: u8, event: Event) -> Result<()> {
        if self.frontier.is_some_and(|f| at <= f) {
            return Err("late DCM event".into());
        }
        let region = match phase {
            0 => crate::sim::Region::Completion,
            1 => crate::sim::Region::Sample,
            2 => crate::sim::Region::Evaluate,
            _ => crate::sim::Region::Commit,
        };
        self.queue.schedule(at, region, event)?;
        Ok(())
    }
    pub(crate) fn wdqs(
        &mut self,
        at: SimTime,
        pc: usize,
        sample: DifferentialSample,
        level: Option<bool>,
    ) -> Result<()> {
        self.enqueue(at, 1, Event::Wdqs { pc, sample, level })
    }
    pub(crate) fn mode(
        &mut self,
        at: SimTime,
        enabled: bool,
        dca: u8,
        id: String,
        mode_delay: u64,
    ) -> Result<()> {
        self.enqueue(
            at,
            2,
            Event::Mode {
                enabled,
                dca,
                id,
                mode_delay,
            },
        )
    }
    pub(crate) fn validate_entry(&self, at: SimTime) -> Result<()> {
        let mut projected = self.clone();
        projected.advance(at)?;
        projected.continuity(at)
    }
    fn continuity(&self, at: SimTime) -> Result<()> {
        for (pc, lane) in self.lanes.iter().enumerate() {
            if lane.level.is_none()
                || lane
                    .last_rise
                    .is_none_or(|last| at.0 - last.0 > self.period)
            {
                return Err(format!(
                    "PC{pc} DCM requires continuous WDQS from enabling MRS; section 6.11.2"
                ));
            }
        }
        Ok(())
    }
    fn integrate(&mut self, pc: usize, at: SimTime) -> Result<()> {
        let lane = &mut self.lanes[pc];
        if let Some(previous) = lane.accumulated_at
            && lane.level == Some(true)
        {
            lane.high = lane
                .high
                .checked_add(at.0 - previous.0)
                .ok_or("DCM duration overflow")?;
        }
        lane.accumulated_at = Some(at);
        Ok(())
    }
    pub(crate) fn next_output(&self) -> Option<SimTime> {
        self.queue.iter().find_map(|(key, e)| {
            let at = &key.at;
            matches!(e, Event::Complete { .. } | Event::Default { .. }).then_some(*at)
        })
    }
    pub(crate) fn advance(&mut self, until: SimTime) -> Result<Vec<Output>> {
        let mut outputs = vec![];
        while self.queue.next_at().is_some_and(|at| at <= until) {
            let (key, event) = self.queue.pop().expect("queue nonempty");
            let at = key.at;
            match event {
                Event::Wdqs { pc, sample, level } => {
                    let measuring = self.view.enabled && !self.view.completed;
                    if measuring {
                        self.integrate(pc, at)?;
                    }
                    let lane = &mut self.lanes[pc];
                    if measuring && sample.invalid {
                        return Err(format!("PC{pc} invalid differential WDQS during DCM"));
                    }
                    if sample.edge == Some(Edge::Rising) {
                        if measuring {
                            if lane
                                .last_rise
                                .is_none_or(|last| at.0 - last.0 != self.period)
                            {
                                return Err(format!(
                                    "PC{pc} discontinuous WDQS during DCM; nominal fixed WDQS period"
                                ));
                            }
                            self.view.pulses[pc] = self.view.pulses[pc]
                                .checked_add(1)
                                .ok_or("DCM pulse count overflow")?;
                        }
                        lane.last_rise = Some(at);
                    }
                    lane.level = level;
                }
                Event::Mode {
                    enabled,
                    dca,
                    id,
                    mode_delay,
                } => {
                    self.view.dca = dca;
                    if enabled == self.view.enabled {
                        continue;
                    }
                    self.generation = self
                        .generation
                        .checked_add(1)
                        .ok_or("DCM generation overflow")?;
                    self.queue.retain(|_, event| {
                        !matches!(event, Event::Complete { .. } | Event::Default { .. })
                    });
                    self.view.enabled = enabled;
                    if enabled {
                        self.continuity(at)?;
                        self.view.operation = Some(id);
                        self.view.start = Some(at);
                        let ready =
                            at.checked_add(SimDuration(self.config.measurement_time.value))?;
                        self.view.ready = Some(ready);
                        self.view.pulses = std::array::from_fn(|pc| {
                            u64::from(self.lanes[pc].last_rise == Some(at))
                        });
                        self.view.completed = false;
                        self.view.result = [Logic::X; 2];
                        for lane in &mut self.lanes {
                            lane.high = 0;
                            lane.accumulated_at = Some(at);
                        }
                        self.enqueue(
                            ready,
                            0,
                            Event::Complete {
                                generation: self.generation,
                            },
                        )?;
                        outputs.push(Output::Mode { at, enabled: true });
                    } else {
                        self.enqueue(
                            at.checked_add(SimDuration(mode_delay))?,
                            0,
                            Event::Default {
                                generation: self.generation,
                            },
                        )?;
                    }
                }
                Event::Complete { generation }
                    if generation == self.generation && self.view.enabled =>
                {
                    self.continuity(at)?;
                    for pc in 0..2 {
                        self.integrate(pc, at)?;
                        let pulses = self.view.pulses[pc];
                        if pulses == 0 || !pulses.is_multiple_of(2) {
                            return Err(format!(
                                "PC{pc} DCM measurement requires an even number of continuous WDQS pulses; section 6.11.2"
                            ));
                        }
                        let start = self
                            .view
                            .start
                            .ok_or("internal: DCM completion without a start")?;
                        let duration =
                            at.0.checked_sub(start.0)
                                .ok_or("internal: DCM completion before its start")?;
                        let offset = self.config.offset(pc, code(self.view.dca, pc));
                        let high = i128::from(self.lanes[pc].high);
                        let result = match offset {
                            Some(delta) => {
                                let internal = delta
                                    .checked_mul(i128::from(pulses))
                                    .and_then(|adjustment| high.checked_add(adjustment))
                                    .ok_or("DCM internal duty duration overflow")?;
                                if internal < 0 || internal > i128::from(duration) {
                                    return Err("DCM clock-tree/DCA realization produces nonphysical duty cycle".into());
                                }
                                if 2 * internal >= i128::from(duration) {
                                    Logic::One
                                } else {
                                    Logic::Zero
                                }
                            }
                            None => Logic::X,
                        };
                        self.view.result[pc] = result;
                        outputs.push(Output::Measurement(Box::new(Measurement {operation:self.view.operation.clone().ok_or("internal: DCM measurement without an operation")?,at,pc:pc as u8,dca_code:code(self.view.dca,pc),pulses,raw_high_fs:self.lanes[pc].high,duration_fs:duration,result,internal_offset_fs:offset,parameters:self.config.clone(),source:"JESD238B.01 section 6.11.2 Tables 23/64/65/93; fixed-period window-average digital realization; internal tree/curve from profile; no analog aperture or refresh spikes".into()})));
                    }
                    self.view.completed = true;
                }
                Event::Default { generation } if generation == self.generation => {
                    outputs.push(Output::Mode { at, enabled: false });
                }
                _ => {}
            }
        }
        self.frontier = Some(until);
        Ok(outputs)
    }
}
