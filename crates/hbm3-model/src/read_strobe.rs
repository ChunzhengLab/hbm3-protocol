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
    ParityPrecondition,
    Parity(u8),
    ParityRelease,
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
/// A READ train's controller WDQS obligations and the device output window
/// that depends on them, declared to the common ledger at decode.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReadEdgeDeclaration {
    pub pc: u8,
    pub operation: String,
    pub edges: Vec<(SimTime, Edge)>,
    pub outputs_until: SimTime,
    pub ck: SimDuration,
    pub rl: u64,
    pub dqss_fs: i64,
    pub source: String,
}
/// Managed sampling result: outputs triggered by observed edges plus the raw
/// edge evidence the common ledger adjudicates.
#[derive(Debug, Clone)]
pub struct ManagedReadBatch {
    pub events: Vec<ReadOutputEvent>,
    pub completed: bool,
    pub edge: Option<Edge>,
    pub invalid: bool,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Span {
    odd: SimTime,
    release: SimTime,
    parity: Option<(SimTime, SimTime)>,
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
    parity_latency: Option<u8>,
    parity_data: BTreeSet<SimTime>,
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
    declarations: Vec<ReadEdgeDeclaration>,
}
impl ReadStrobeReceiver {
    pub fn new(command_at: SimTime, config: ReadStrobeConfig) -> Result<Self> {
        Self::build(None, command_at, config, None)
    }
    pub fn named(transfer: String, command_at: SimTime, config: ReadStrobeConfig) -> Result<Self> {
        Self::named_with_parity(transfer, command_at, config, None)
    }
    /// §6.4.2/Figures 64–65: DPAR has its own shifted burst; shared
    /// WDQS/RDQS edges are emitted once across the continuous train.
    pub fn named_with_parity(
        transfer: String,
        command_at: SimTime,
        config: ReadStrobeConfig,
        parity_latency: Option<u8>,
    ) -> Result<Self> {
        if transfer.trim().is_empty() {
            return Err("READ transfer ID is empty".into());
        }
        Self::build(Some(transfer), command_at, config, parity_latency)
    }
    fn build(
        transfer: Option<String>,
        command_at: SimTime,
        config: ReadStrobeConfig,
        parity_latency: Option<u8>,
    ) -> Result<Self> {
        if parity_latency.is_some_and(|pl| pl > 4) {
            return Err("reserved READ parity latency".into());
        }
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
            .checked_add(
                ui.checked_mul(20 + u64::from(parity_latency.unwrap_or(0)) * 4)
                    .ok_or("READ duration overflow")?,
            )
            .and_then(|v| v.checked_add(config.output_delay.0))
            .and_then(|v| v.checked_add(config.data_skew.0))
            .and_then(|v| v.checked_add(config.release_delay.0))
            .ok_or("READ output time overflow")?;
        let odd = SimTime(first + 4 * ui + config.output_delay.0);
        let release = SimTime(first + 16 * ui + config.output_delay.0 + config.release_delay.0);
        let parity_shift = u64::from(parity_latency.unwrap_or(0)) * 4;
        let parity = parity_latency.map(|_| {
            (
                SimTime(first + (6 + parity_shift) * ui + config.output_delay.0),
                SimTime(release.0 + parity_shift * ui),
            )
        });
        let mut parity_data = BTreeSet::new();
        let mut expected = BTreeMap::new();
        let mut triggers = BTreeMap::<SimTime, Vec<Planned>>::new();
        let mut data = BTreeSet::new();
        for i in 0..20 + parity_shift {
            let at = SimTime(first + i * ui);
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
                    push(time, ReadOutput::Data((i - 8) as u8));
                }
                16 => push(release, ReadOutput::Release),
                _ => {}
            }
            if let Some((precondition, parity_release)) = parity {
                if i == 6 + parity_shift {
                    push(precondition, ReadOutput::ParityPrecondition);
                }
                if (8 + parity_shift..16 + parity_shift).contains(&i) {
                    let time = SimTime(output_at.0 + config.data_skew.0);
                    parity_data.insert(time);
                    push(time, ReadOutput::Parity((i - 8 - parity_shift) as u8));
                }
                if i == 16 + parity_shift {
                    push(parity_release, ReadOutput::ParityRelease);
                }
            }
        }
        let declarations = transfer
            .clone()
            .map(|operation| ReadEdgeDeclaration {
                pc: 0,
                operation,
                edges: expected.iter().map(|(at, edge)| (*at, *edge)).collect(),
                outputs_until: triggers
                    .values()
                    .flatten()
                    .map(|p| p.event.at)
                    .max()
                    .unwrap_or(SimTime(first)),
                ck: config.ck,
                rl: config.rl,
                dqss_fs: config.dqss_fs,
                source: "READ WDQS train and nominal RDQS/data output window".into(),
            })
            .into_iter()
            .collect();
        Ok(Self {
            bus: PinBus::new([
                ("WDQS_t".into(), Direction::Input),
                ("WDQS_c".into(), Direction::Input),
            ])?,
            receiver: DifferentialReceiver::default(),
            config,
            parity_latency,
            parity_data,
            first: SimTime(first),
            expected,
            triggers,
            outputs: BTreeMap::new(),
            data,
            spans: vec![Span {
                odd,
                release,
                parity,
            }],
            ids: transfer.into_iter().collect(),
            frontier: None,
            completed: false,
            stopped: false,
            declarations,
        })
    }
    /// Declarations not yet handed to the common ledger, scoped to `pc`.
    pub fn take_declarations(&mut self, pc: u8) -> Vec<ReadEdgeDeclaration> {
        let mut out = std::mem::take(&mut self.declarations);
        for declaration in &mut out {
            declaration.pc = pc;
        }
        out
    }
    pub fn append(&mut self, transfer: String, command_at: SimTime) -> Result<()> {
        if self.stopped || self.completed || self.ids.contains(&transfer) {
            return Err("closed READ train or duplicate transfer".into());
        }
        let candidate = Self::named_with_parity(
            transfer.clone(),
            command_at,
            self.config.clone(),
            self.parity_latency,
        )?;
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
        if candidate
            .parity_data
            .iter()
            .any(|t| self.parity_data.contains(t))
        {
            return Err("overlapping READ parity windows".into());
        }
        let index = self.spans.len();
        self.declarations.extend(candidate.declarations);
        self.expected.extend(candidate.expected);
        self.data.extend(candidate.data);
        self.parity_data.extend(candidate.parity_data);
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
    fn trigger(&mut self, at: SimTime) {
        for plan in self.triggers.remove(&at).unwrap_or_default() {
            let priority = match plan.event.output {
                ReadOutput::Rdqs(_) => 0,
                ReadOutput::PreconditionOdd => 1,
                ReadOutput::PreconditionEven => 2,
                ReadOutput::Data(_) => 3,
                ReadOutput::Release => 4,
                ReadOutput::ParityPrecondition => 5,
                ReadOutput::Parity(_) => 6,
                ReadOutput::ParityRelease => 7,
            };
            self.outputs
                .entry((plan.event.at, priority))
                .or_insert(plan);
        }
    }
    fn drain_outputs(&mut self, at: SimTime) -> Vec<ReadOutputEvent> {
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
                ReadOutput::ParityPrecondition => self.spans.iter().enumerate().any(|(i, s)| {
                    i != plan.burst
                        && s.parity.is_some_and(|(begin, end)| {
                            begin < span.parity.unwrap().0 && begin <= t && t < end
                        })
                }),
                ReadOutput::ParityRelease => self.spans.iter().enumerate().any(|(i, s)| {
                    i != plan.burst && s.parity.is_some_and(|(begin, end)| begin <= t && t < end)
                }),
                _ => false,
            };
            if !suppressed {
                events.push(plan.event);
            }
        }
        events
    }
    /// Sample WDQS without judging the train: the common ledger owns missing,
    /// phase, extra and invalid-edge decisions. Only an observed edge at an
    /// owed time with the owed polarity triggers dependent device outputs.
    pub(crate) fn sample_managed(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
    ) -> Result<ManagedReadBatch> {
        if self.stopped {
            return Err("READ strobe receiver stopped".into());
        }
        let snapshot = self.bus.resolve(at, drives)?;
        self.frontier = Some(at);
        let clock = self
            .receiver
            .sample(&snapshot["WDQS_t"], &snapshot["WDQS_c"]);
        if let Some(edge) = clock.edge.filter(|_| !clock.invalid)
            && self.expected.get(&at) == Some(&edge)
        {
            self.expected.remove(&at);
            self.trigger(at);
        }
        let events = self.drain_outputs(at);
        let finished = self.expected.is_empty() && self.outputs.is_empty();
        let completed = finished && !self.completed;
        self.completed |= finished;
        Ok(ManagedReadBatch {
            events,
            completed,
            edge: clock.edge,
            invalid: clock.invalid,
        })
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
                    self.trigger(at);
                }
            } else if clock.edge.is_some() {
                return Err("extra READ WDQS edge after train".into());
            }
            let events = self.drain_outputs(at);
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
