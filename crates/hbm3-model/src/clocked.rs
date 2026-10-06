//! Differential-clock sampling adapter. Window results are emitted only after hold.
use crate::{
    Result,
    pins::{DifferentialReceiver, Edge, PinBus, PinDrive},
    sampling::{SampleReport, SampleRequest, SamplingBus},
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ClockedConfig {
    pub positive: String,
    pub negative: String,
    pub lanes: Vec<String>,
    pub setup: SimDuration,
    pub hold: SimDuration,
    /// Minimum width of a level on any lane (Table 92 tCIPW for CA); zero
    /// for none.
    #[serde(default)]
    pub pulse_width: SimDuration,
    pub rule: String,
    pub source: String,
}
/// A known level on a lane that lasted less than the pulse width and that no
/// CK edge sampled (a sampled one faults that sample instead).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NarrowPulse {
    pub pin: String,
    pub from: SimTime,
    pub to: SimTime,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SampleFrame {
    pub edge: Edge,
    pub at: SimTime,
    pub confirmed_at: SimTime,
    /// Lane order is exactly the configured order, not lexical pin-name order.
    pub lanes: Vec<SampleReport>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ClockBatch {
    pub edge: Option<Edge>,
    pub invalid_clock: bool,
    pub frames: Vec<SampleFrame>,
    #[serde(default)]
    pub narrow_pulses: Vec<NarrowPulse>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ClockedSampler {
    config: ClockedConfig,
    sampler: SamplingBus,
    receiver: DifferentialReceiver,
    sequence: u64,
    pending: BTreeMap<u64, (Edge, SimTime)>,
    /// Set while the current CK period has no declared input timing.
    #[serde(default)]
    timing_unknown: bool,
    /// Pending frames sampled while the timing was unknown.
    #[serde(default)]
    uncertified: BTreeSet<u64>,
    /// Start and value of each lane's current known level.
    #[serde(default)]
    levels: BTreeMap<String, (SimTime, bool)>,
    /// The latest CK edge (every lane is sampled on it).
    #[serde(default)]
    last_edge: Option<SimTime>,
}
impl ClockedSampler {
    pub fn new(bus: PinBus, config: ClockedConfig) -> Result<Self> {
        if config.positive == config.negative
            || config.lanes.is_empty()
            || config.setup.0 == 0
            || config.hold.0 == 0
            || config.rule.trim().is_empty()
            || config.source.trim().is_empty()
        {
            return Err("invalid clocked sampler configuration".into());
        }
        bus.inspect(&config.positive)?;
        bus.inspect(&config.negative)?;
        let mut names = BTreeSet::new();
        for pin in &config.lanes {
            bus.inspect(pin)?;
            if pin == &config.positive || pin == &config.negative || !names.insert(pin) {
                return Err("duplicate lane or clock used as data lane".into());
            }
        }
        Ok(Self {
            config,
            sampler: SamplingBus::new(bus),
            receiver: DifferentialReceiver::default(),
            sequence: 0,
            pending: BTreeMap::new(),
            timing_unknown: false,
            uncertified: BTreeSet::new(),
            levels: BTreeMap::new(),
            last_edge: None,
        })
    }
    pub fn next_completion(&self) -> Option<SimTime> {
        self.sampler.next_completion()
    }
    /// Rebind the setup/hold windows for a new CK period; None when that
    /// period has no declared timing (later samples are not certified).
    pub(crate) fn set_timing(&mut self, timing: Option<(SimDuration, SimDuration, SimDuration)>) {
        self.timing_unknown = timing.is_none();
        if let Some((setup, hold, pulse_width)) = timing {
            self.config.setup = setup;
            self.config.hold = hold;
            self.config.pulse_width = pulse_width;
        }
    }
    pub(crate) fn pulse_width(&self) -> SimDuration {
        self.config.pulse_width
    }
    pub(crate) fn truncate_holds(&mut self, at: SimTime) {
        self.sampler.truncate_holds(at);
    }
    pub(crate) fn inspect(&self, pin: &str) -> Result<&crate::pins::ResolvedPin> {
        self.sampler.bus().inspect(pin)
    }
    pub fn advance(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<ClockBatch> {
        let mut staged = self.clone();
        let output = staged.apply(at, drives)?;
        *self = staged;
        Ok(output)
    }
    fn apply(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<ClockBatch> {
        // Preview the same atomic resolve snapshot used by SamplingBus; no edge
        // or data state is committed if later request validation fails.
        let mut preview = self.sampler.bus().clone();
        let snapshot = preview.resolve(at, drives)?;
        let clock = self.receiver.sample(
            &snapshot[&self.config.positive],
            &snapshot[&self.config.negative],
        );
        // A known level that ends before the pulse width and that no edge
        // sampled; an edge in it is judged on that sample instead.
        let mut narrow_pulses = Vec::new();
        for pin in &self.config.lanes {
            let state = &snapshot[pin];
            if state.changed_at != Some(at) {
                continue;
            }
            if let Some((since, _)) = self.levels.get(pin)
                && self.config.pulse_width.0 > 0
                && at.0 - since.0 < self.config.pulse_width.0
                && self.last_edge.is_none_or(|edge| edge < *since)
            {
                narrow_pulses.push(NarrowPulse {
                    pin: pin.clone(),
                    from: *since,
                    to: at,
                });
            }
            match state.value.known().filter(|_| !state.contention) {
                Some(level) => {
                    self.levels.insert(pin.clone(), (at, level));
                }
                None => {
                    self.levels.remove(pin);
                }
            }
        }
        let mut requests = Vec::new();
        if let Some(edge) = clock.edge {
            self.last_edge = Some(at);
            let sequence = self.sequence;
            self.sequence = sequence.checked_add(1).ok_or("sample sequence overflow")?;
            self.pending.insert(sequence, (edge, at));
            if self.timing_unknown {
                self.uncertified.insert(sequence);
            }
            for (lane, pin) in self.config.lanes.iter().enumerate() {
                requests.push(SampleRequest {
                    id: format!("{sequence}/{lane}"),
                    pin: pin.clone(),
                    setup: self.config.setup,
                    hold: self.config.hold,
                    pulse_width: self.config.pulse_width,
                    rule: self.config.rule.clone(),
                    source: self.config.source.clone(),
                });
            }
        }
        let reports = self.sampler.advance(at, drives, &requests)?;
        let mut groups: BTreeMap<u64, BTreeMap<usize, SampleReport>> = BTreeMap::new();
        for report in reports {
            let (seq, lane) = report
                .id
                .split_once('/')
                .ok_or("invalid internal sample ID")?;
            let seq = seq.parse().map_err(|_| "invalid sample sequence")?;
            let lane = lane.parse().map_err(|_| "invalid sample lane")?;
            groups.entry(seq).or_default().insert(lane, report);
        }
        let mut frames = Vec::new();
        for (seq, lanes) in groups {
            if lanes.len() != self.config.lanes.len() {
                return Err("incomplete sample frame".into());
            }
            let (edge, sampled_at) = self.pending.remove(&seq).ok_or("missing sample frame")?;
            let mut lanes = lanes;
            if self.uncertified.remove(&seq) {
                for report in lanes.values_mut() {
                    report.value = None;
                    report.faults.push(crate::sampling::SampleFault::UndeclaredTiming);
                }
            }
            // Normally sampled_at + hold; earlier when a reset truncated it.
            let confirmed_at = lanes
                .values()
                .map(|r| r.finalized_at)
                .max()
                .unwrap_or(sampled_at.checked_add(self.config.hold)?);
            frames.push(SampleFrame {
                edge,
                at: sampled_at,
                confirmed_at,
                lanes: lanes.into_values().collect(),
            });
        }
        Ok(ClockBatch {
            edge: clock.edge,
            invalid_clock: clock.invalid,
            frames,
            narrow_pulses,
        })
    }
}
