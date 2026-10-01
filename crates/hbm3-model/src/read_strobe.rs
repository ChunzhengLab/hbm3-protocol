//! READ WDQS trains and nominal output events (JESD238B.01 Figures 31/33).
use crate::{
    Result,
    pins::{DifferentialReceiver, Direction, Edge, PinBus, PinDrive},
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ReadStrobeConfig {
    pub ck: SimDuration,
    pub rl: u64,
    pub dqss_fs: i64,
    pub output_delay: SimDuration,
    pub data_skew: SimDuration,
    pub release_delay: SimDuration,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReadOutput {
    Rdqs(Edge),
    PreconditionOdd,
    PreconditionEven,
    Data(u8),
    Release,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReadOutputEvent {
    pub at: SimTime,
    pub output: ReadOutput,
    pub transfer: Option<String>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ReadStrobeBatch {
    pub events: Vec<ReadOutputEvent>,
    pub completed: bool,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Span {
    odd: SimTime,
    release: SimTime,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Planned {
    event: ReadOutputEvent,
    burst: usize,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct ReadStrobeReceiver {
    bus: PinBus,
    receiver: DifferentialReceiver,
    config: ReadStrobeConfig,
    first: SimTime,
    expected: BTreeMap<SimTime, Edge>,
    triggers: BTreeMap<SimTime, Vec<Planned>>,
    outputs: BTreeMap<(SimTime, u8), Planned>,
    data: BTreeSet<SimTime>,
    spans: Vec<Span>,
    ids: BTreeSet<String>,
    frontier: Option<SimTime>,
    completed: bool,
    stopped: bool,
}
impl ReadStrobeReceiver {
    pub fn new(command_at: SimTime, config: ReadStrobeConfig) -> Result<Self> {
        Self::build(None, command_at, config)
    }
    pub fn named(transfer: String, command_at: SimTime, config: ReadStrobeConfig) -> Result<Self> {
        if transfer.trim().is_empty() {
            return Err("READ transfer ID is empty".into());
        }
        Self::build(Some(transfer), command_at, config)
    }
    fn build(
        transfer: Option<String>,
        command_at: SimTime,
        config: ReadStrobeConfig,
    ) -> Result<Self> {
        if config.ck.0 == 0
            || !config.ck.0.is_multiple_of(4)
            || !(4..=90).contains(&config.rl)
            || config.data_skew.0 >= config.ck.0 / 4
            || config.release_delay.0 > config.ck.0 / 4
        {
            return Err("invalid READ strobe contract".into());
        }
        let base = command_at
            .0
            .checked_add(
                (config.rl - 2)
                    .checked_mul(config.ck.0)
                    .ok_or("READ latency overflow")?,
            )
            .ok_or("READ time overflow")?;
        let first = if config.dqss_fs >= 0 {
            base.checked_add(config.dqss_fs as u64)
        } else {
            base.checked_sub(config.dqss_fs.unsigned_abs())
        }
        .ok_or("READ tDQSS overflow")?;
        if first < command_at.0 {
            return Err("READ preamble predates command".into());
        }
        let ui = config.ck.0 / 4;
        first
            .checked_add(ui.checked_mul(20).ok_or("READ duration overflow")?)
            .and_then(|v| v.checked_add(config.output_delay.0))
            .and_then(|v| v.checked_add(config.data_skew.0))
            .and_then(|v| v.checked_add(config.release_delay.0))
            .ok_or("READ output time overflow")?;
        let odd = SimTime(first + 4 * ui + config.output_delay.0);
        let release = SimTime(first + 16 * ui + config.output_delay.0 + config.release_delay.0);
        let mut expected = BTreeMap::new();
        let mut triggers = BTreeMap::<SimTime, Vec<Planned>>::new();
        let mut data = BTreeSet::new();
        for i in 0..20u8 {
            let at = SimTime(first + u64::from(i) * ui);
            let edge = if i.is_multiple_of(2) {
                Edge::Rising
            } else {
                Edge::Falling
            };
            expected.insert(at, edge);
            let output_at = SimTime(at.0 + config.output_delay.0);
            let mut push = |time, output| {
                triggers.entry(at).or_default().push(Planned {
                    event: ReadOutputEvent {
                        at: time,
                        output,
                        transfer: transfer.clone(),
                    },
                    burst: 0,
                });
            };
            if i >= 4 {
                push(output_at, ReadOutput::Rdqs(edge));
            }
            match i {
                4 => push(output_at, ReadOutput::PreconditionOdd),
                6 => push(output_at, ReadOutput::PreconditionEven),
                8..=15 => {
                    let time = SimTime(output_at.0 + config.data_skew.0);
                    data.insert(time);
                    push(time, ReadOutput::Data(i - 8));
                }
                16 => push(release, ReadOutput::Release),
                _ => {}
            }
        }
        Ok(Self {
            bus: PinBus::new([
                ("WDQS_t".into(), Direction::Input),
                ("WDQS_c".into(), Direction::Input),
            ])?,
            receiver: DifferentialReceiver::default(),
            config,
            first: SimTime(first),
            expected,
            triggers,
            outputs: BTreeMap::new(),
            data,
            spans: vec![Span { odd, release }],
            ids: transfer.into_iter().collect(),
            frontier: None,
            completed: false,
            stopped: false,
        })
    }
    pub fn append(&mut self, transfer: String, command_at: SimTime) -> Result<()> {
        if self.stopped || self.completed || self.ids.contains(&transfer) {
            return Err("closed READ train or duplicate transfer".into());
        }
        let candidate = Self::named(transfer.clone(), command_at, self.config.clone())?;
        if self.frontier.is_some_and(|t| candidate.first <= t)
            || !candidate
                .first
                .0
                .abs_diff(self.first.0)
                .is_multiple_of(self.config.ck.0)
        {
            return Err("READ train begins in closed time or incompatible phase".into());
        }
        if candidate.data.iter().any(|t| self.data.contains(t)) {
            return Err("overlapping READ data windows".into());
        }
        if candidate
            .expected
            .iter()
            .any(|(t, e)| self.expected.get(t).is_some_and(|old| old != e))
        {
            return Err("READ strobe polarity conflict".into());
        }
        let index = self.spans.len();
        self.expected.extend(candidate.expected);
        self.data.extend(candidate.data);
        self.spans.extend(candidate.spans);
        self.ids.insert(transfer);
        for (at, plans) in candidate.triggers {
            self.triggers
                .entry(at)
                .or_default()
                .extend(plans.into_iter().map(|mut p| {
                    p.burst = index;
                    p
                }));
        }
        Ok(())
    }
    pub fn next_completion(&self) -> Option<SimTime> {
        self.expected
            .first_key_value()
            .map(|(at, _)| *at)
            .into_iter()
            .chain(self.outputs.first_key_value().map(|((at, _), _)| *at))
            .min()
    }
    pub fn advance(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<ReadStrobeBatch> {
        if self.stopped {
            return Err("READ strobe receiver stopped".into());
        }
        let snapshot = self.bus.resolve(at, drives)?;
        self.frontier = Some(at);
        let clock = self
            .receiver
            .sample(&snapshot["WDQS_t"], &snapshot["WDQS_c"]);
        let result = (|| {
            if clock.invalid {
                return Err("invalid READ WDQS differential state".into());
            }
            if let Some((&expected, &polarity)) = self.expected.first_key_value() {
                if at > expected || (at == expected && clock.edge.is_none()) {
                    return Err(format!("missing READ WDQS edge at {} fs", expected.0));
                }
                if let Some(edge) = clock.edge {
                    if at != expected || edge != polarity {
                        return Err("unexpected READ WDQS phase/polarity".into());
                    }
                    self.expected.remove(&expected);
                    for plan in self.triggers.remove(&at).unwrap_or_default() {
                        let priority = match plan.event.output {
                            ReadOutput::Rdqs(_) => 0,
                            ReadOutput::PreconditionOdd => 1,
                            ReadOutput::PreconditionEven => 2,
                            ReadOutput::Data(_) => 3,
                            ReadOutput::Release => 4,
                        };
                        self.outputs
                            .entry((plan.event.at, priority))
                            .or_insert(plan);
                    }
                }
            } else if clock.edge.is_some() {
                return Err("extra READ WDQS edge after train".into());
            }
            let mut events = Vec::new();
            while self
                .outputs
                .first_key_value()
                .is_some_and(|((t, _), _)| *t <= at)
            {
                let (_, plan) = self.outputs.pop_first().unwrap();
                let t = plan.event.at;
                let span = &self.spans[plan.burst];
                let suppressed = match plan.event.output {
                    ReadOutput::PreconditionOdd | ReadOutput::PreconditionEven => {
                        self.spans.iter().enumerate().any(|(i, s)| {
                            i != plan.burst && s.odd < span.odd && s.odd <= t && t < s.release
                        })
                    }
                    ReadOutput::Release => self
                        .spans
                        .iter()
                        .enumerate()
                        .any(|(i, s)| i != plan.burst && s.odd <= t && t < s.release),
                    _ => false,
                };
                if !suppressed {
                    events.push(plan.event);
                }
            }
            let finished = self.expected.is_empty() && self.outputs.is_empty();
            let completed = finished && !self.completed;
            self.completed |= finished;
            Ok(ReadStrobeBatch { events, completed })
        })();
        if result.is_err() {
            self.stopped = true;
        }
        result
    }
}
