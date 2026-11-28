//! Nominal internal WDQS/2 phase detector, §6.1/6.1.1, Figures 8/11, Table 28.
//! Internal CK/WDQS offsets and analog metastability/current spikes are not modeled.
use crate::{
    Result,
    config::Parameter,
    pins::{DifferentialSample, Edge, Logic},
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AlignmentConfig {
    pub detector_delay: Parameter,
    /// Explicit vendor/digital realization, independently for both PCs.
    pub divider_initial: [Parameter; 2],
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetectorView {
    pub pulses: u64,
    pub divided: Option<bool>,
    pub static_low: bool,
    pub last_rising: Option<SimTime>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AlignmentView {
    pub enabled: bool,
    pub output_selected: bool,
    pub mode_start: Option<SimTime>,
    pub ready: Option<SimTime>,
    pub detectors: [DetectorView; 2],
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PhaseSample {
    pub pc: u8,
    pub sampled_at: SimTime,
    pub output_at: SimTime,
    pub value: Logic,
    pub pulses: u64,
    pub running: bool,
    pub source: String,
    pub parameters: AlignmentConfig,
}
pub(crate) enum Output {
    Mode { at: SimTime, enabled: bool },
    Sample(Box<PhaseSample>),
}
#[derive(Debug, Clone, Serialize, Deserialize)]
enum Event {
    Wdqs {
        pc: usize,
        sample: DifferentialSample,
        low: bool,
    },
    Mode {
        enabled: bool,
        ready: SimTime,
    },
    Select {
        enabled: bool,
        generation: u64,
    },
    Clock,
    Deliver {
        sample: Box<PhaseSample>,
        generation: u64,
    },
    /// PDX/SRX: the divider returns to its predefined state (section 6.1).
    ResetDivider,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct Alignment {
    config: AlignmentConfig,
    ck: u64,
    view: AlignmentView,
    last_toggle: [Option<SimTime>; 2],
    queue: crate::sim::Kernel<Event>,
    generation: u64,
    frontier: Option<SimTime>,
}
impl Alignment {
    pub(crate) fn set_ck(&mut self, ck: u64) {
        self.ck = ck;
    }
    pub(crate) fn new(config: AlignmentConfig, ck: u64) -> Self {
        let detectors = std::array::from_fn(|pc| DetectorView {
            pulses: 0,
            divided: Some(config.divider_initial[pc].value != 0),
            static_low: false,
            last_rising: None,
        });
        Self {
            config,
            ck,
            view: AlignmentView {
                enabled: false,
                output_selected: false,
                mode_start: None,
                ready: None,
                detectors,
            },
            last_toggle: [None; 2],
            queue: crate::sim::Kernel::default(),
            generation: 0,
            frontier: None,
        }
    }
    /// Section 6.1 (REF:1798): after power-down or self-refresh exit the
    /// WDQS divider is in its predefined state. WDQS is static through the
    /// low-power state, so the reset applies at the registered exit or, if
    /// the detector's frontier has passed it, at once.
    pub(crate) fn reset_divider(&mut self, at: SimTime) -> Result<()> {
        if self.frontier.is_some_and(|f| at <= f) {
            self.apply_reset();
            Ok(())
        } else {
            self.enqueue(at, 0, Event::ResetDivider)
        }
    }
    fn apply_reset(&mut self) {
        for (pc, d) in self.view.detectors.iter_mut().enumerate() {
            d.divided = Some(self.config.divider_initial[pc].value != 0);
            d.last_rising = None;
        }
        // No detector result can be pending: training mode admits no
        // PDE/SRE (section 6.1.1 command set).
        self.last_toggle = [None; 2];
    }
    pub(crate) fn view(&self) -> &AlignmentView {
        &self.view
    }
    pub(crate) fn frontier(&self) -> Option<SimTime> {
        self.frontier
    }
    fn enqueue(&mut self, at: SimTime, phase: u8, event: Event) -> Result<()> {
        if self.frontier.is_some_and(|f| at <= f) {
            return Err("late WDQS training event".into());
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
        low: bool,
    ) -> Result<()> {
        self.enqueue(at, 0, Event::Wdqs { pc, sample, low })
    }
    pub(crate) fn clock(&mut self, at: SimTime) -> Result<()> {
        self.enqueue(at, 2, Event::Clock)
    }
    pub(crate) fn mode(&mut self, start: SimTime, enabled: bool, delay: u64) -> Result<()> {
        self.enqueue(
            start,
            1,
            Event::Mode {
                enabled,
                ready: start.checked_add(SimDuration(delay))?,
            },
        )
    }
    pub(crate) fn validate_exit_at(&self, at: SimTime) -> Result<()> {
        let mut projected = self.clone();
        projected.advance(at)?;
        projected.exit_requirements()
    }
    fn exit_requirements(&self) -> Result<()> {
        for (pc, d) in self.view.detectors.iter().enumerate() {
            if !d.static_low || d.pulses < 8 || !d.pulses.is_multiple_of(2) || d.divided.is_none() {
                return Err(format!(
                    "PC{pc} training exit requires stopped WDQS, at least 8 pulses and even count; section 6.1.1 steps 4/6"
                ));
            }
        }
        Ok(())
    }
    pub(crate) fn next_output(&self) -> Option<SimTime> {
        self.queue.iter().find_map(|(key, event)| {
            let at = &key.at;
            matches!(event, Event::Select { .. } | Event::Deliver { .. }).then_some(*at)
        })
    }
    pub(crate) fn advance(&mut self, until: SimTime) -> Result<Vec<Output>> {
        let mut outputs = vec![];
        while self.queue.next_at().is_some_and(|at| at <= until) {
            let (key, event) = self.queue.pop().expect("queue nonempty");
            let at = key.at;
            match event {
                Event::Wdqs { pc, sample, low } => {
                    let detector = &mut self.view.detectors[pc];
                    detector.static_low = low;
                    if sample.invalid {
                        detector.divided = None;
                        if self.view.enabled {
                            return Err(format!(
                                "PC{pc} invalid differential WDQS during training; section 6.1"
                            ));
                        }
                    }
                    if sample.edge == Some(Edge::Rising) {
                        if self.view.enabled && self.view.ready.is_some_and(|ready| at < ready) {
                            return Err(
                                "WDQS training pulses before tMOD; section 6.1.1 step 1".into()
                            );
                        }
                        detector.divided = detector.divided.map(|v| !v);
                        self.last_toggle[pc] = Some(at);
                        detector.last_rising = Some(at);
                        if self.view.enabled {
                            detector.pulses = detector
                                .pulses
                                .checked_add(1)
                                .ok_or("WDQS pulse count overflow")?;
                        }
                    }
                }
                Event::Mode { enabled, ready } => {
                    if enabled == self.view.enabled {
                        continue;
                    }
                    if !enabled {
                        self.exit_requirements()?;
                    } else {
                        for (pc, d) in self.view.detectors.iter_mut().enumerate() {
                            if !d.static_low {
                                return Err(format!(
                                    "PC{pc} WDQS must be static LOW before training; section 6.1"
                                ));
                            }
                            d.pulses = 0;
                            d.last_rising = None;
                        }
                    }
                    self.view.enabled = enabled;
                    self.view.mode_start = Some(at);
                    self.view.ready = Some(ready);
                    self.generation = self
                        .generation
                        .checked_add(1)
                        .ok_or("WDQS training generation overflow")?;
                    self.enqueue(
                        ready,
                        1,
                        Event::Select {
                            enabled,
                            generation: self.generation,
                        },
                    )?;
                }
                Event::Select {
                    enabled,
                    generation,
                } if generation == self.generation => {
                    self.view.output_selected = enabled;
                    outputs.push(Output::Mode { at, enabled });
                }
                Event::Clock
                    if self.view.enabled && self.view.ready.is_some_and(|ready| at >= ready) =>
                {
                    for pc in 0..2 {
                        let d = &self.view.detectors[pc];
                        // A rising pulse cannot remain absent beyond the entire search
                        // band: nominal WDQS period CK/2 plus 2 * 0.4 CK (Table 93).
                        // This is a digital observation bound, not a strict pulse-gap gate.
                        let running = d
                            .last_rising
                            .is_some_and(|last| at.0 - last.0 <= (self.ck * 13).div_ceil(10));
                        if !running && (1..8).contains(&d.pulses) {
                            return Err(format!(
                                "PC{pc} WDQS halted before 8 pulses; section 6.1.1 step 4"
                            ));
                        }
                        let value = if !running || self.last_toggle[pc] == Some(at) {
                            Logic::X
                        } else {
                            match d.divided {
                                Some(true) => Logic::One,
                                Some(false) => Logic::Zero,
                                None => Logic::X,
                            }
                        };
                        let sample=PhaseSample {pc:pc as u8,sampled_at:at,output_at:at.checked_add(SimDuration(self.config.detector_delay.value))?,
                            value,pulses:d.pulses,running,source:"JESD238B.01 sections 6.1/6.1.1; Figures 8/11; Table 28; nominal internal zero offsets; exact coincident divider transition is X; refresh current spikes/analog aperture not modeled".into(),parameters:self.config.clone()};
                        self.enqueue(
                            sample.output_at,
                            3,
                            Event::Deliver {
                                sample: Box::new(sample),
                                generation: self.generation,
                            },
                        )?;
                    }
                }
                Event::Deliver { sample, generation }
                    if generation == self.generation && self.view.output_selected =>
                {
                    outputs.push(Output::Sample(sample));
                }
                Event::ResetDivider => self.apply_reset(),
                _ => {}
            }
        }
        self.frontier = Some(until);
        Ok(outputs)
    }
}
