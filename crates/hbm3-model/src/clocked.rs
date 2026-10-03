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
    pub rule: String,
    pub source: String,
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
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ClockedSampler {
    config: ClockedConfig,
    sampler: SamplingBus,
    receiver: DifferentialReceiver,
    sequence: u64,
    pending: BTreeMap<u64, (Edge, SimTime)>,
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
        })
    }
    pub fn next_completion(&self) -> Option<SimTime> {
        self.sampler.next_completion()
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
        let mut requests = Vec::new();
        if let Some(edge) = clock.edge {
            let sequence = self.sequence;
            self.sequence = sequence.checked_add(1).ok_or("sample sequence overflow")?;
            self.pending.insert(sequence, (edge, at));
            for (lane, pin) in self.config.lanes.iter().enumerate() {
                requests.push(SampleRequest {
                    id: format!("{sequence}/{lane}"),
                    pin: pin.clone(),
                    setup: self.config.setup,
                    hold: self.config.hold,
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
        })
    }
}
