//! The event kernel (docs/architecture.md, "事件顺序"). One typed key orders every
//! scheduled effect: physical time, delta (zero-time propagation round),
//! region, then a sequence that only makes the order deterministic. The core,
//! its clocked sub-monitors and the label scheduler of `hbm3 schedule` all use
//! this kernel; payload meaning stays with each owner.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::{Result, types::SimTime};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Regions of one delta, in execution order. `AsyncReset` holds asynchronous
/// reset and supply assertions, which precede every device effect of their
/// timestamp; `Audit` holds deadline audits after outputs; `Wrapper` holds
/// IEEE1500-sourced operations, after all same-time mission work; `Release`
/// holds RESET_n release, after every same-time effect, so the merged reset
/// (RESET_n LOW or HBM_RESET) never shows a zero-width release (docs/standards-and-limits.md,
/// same-time arbitration).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Region {
    AsyncReset,
    Completion,
    Drive,
    Resolve,
    Sample,
    Evaluate,
    Commit,
    Audit,
    Wrapper,
    Release,
}
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct EventKey {
    pub at: SimTime,
    pub delta: u32,
    pub region: Region,
    pub sequence: u64,
}
/// Zero-time loops beyond this many deltas are diagnosed, not run forever.
pub const DELTA_LIMIT: u32 = 1024;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Kernel<E> {
    queue: BTreeMap<EventKey, E>,
    next_sequence: u64,
    /// The event being (or last) executed; internal events at its time in the
    /// same or an earlier region go to the next delta.
    current: Option<EventKey>,
    /// Timestamps through which the owner has sealed the kernel.
    closed: Option<SimTime>,
}
impl<E> Default for Kernel<E> {
    fn default() -> Self {
        Self {
            queue: BTreeMap::new(),
            next_sequence: 0,
            current: None,
            closed: None,
        }
    }
}
impl<E> Kernel<E> {
    /// Schedule `event` at `at` in `region`. At the executing event's own
    /// time, a region not after the current one runs in the next delta.
    pub fn schedule(&mut self, at: SimTime, region: Region, event: E) -> Result<EventKey> {
        if self.closed.is_some_and(|t| at <= t) {
            return Err("cannot schedule at a sealed time".into());
        }
        let delta = match &self.current {
            Some(current) if at < current.at => {
                return Err("cannot schedule before the executing event".into());
            }
            Some(current) if at == current.at => current
                .delta
                .checked_add(u32::from(region <= current.region))
                .ok_or("zero-time delta overflow")?,
            _ => 0,
        };
        if delta > DELTA_LIMIT {
            return Err("delta cycle limit exceeded".into());
        }
        let key = EventKey {
            at,
            delta,
            region,
            sequence: self.next_sequence,
        };
        self.next_sequence = self
            .next_sequence
            .checked_add(1)
            .ok_or("sequence overflow")?;
        self.queue.insert(key.clone(), event);
        Ok(key)
    }
    /// Remove and start the earliest event.
    pub fn pop(&mut self) -> Option<(EventKey, E)> {
        let (key, event) = self.queue.pop_first()?;
        self.current = Some(key.clone());
        Some((key, event))
    }
    /// Remove the next event if it shares `key`'s time, delta and region.
    pub fn pop_peer(&mut self, key: &EventKey) -> Option<E> {
        let next = self.queue.first_key_value()?.0;
        if next.at == key.at && next.delta == key.delta && next.region == key.region {
            return self.queue.pop_first().map(|(_, e)| e);
        }
        None
    }
    pub fn peek(&self) -> Option<(&EventKey, &E)> {
        self.queue.first_key_value()
    }
    pub fn next_at(&self) -> Option<SimTime> {
        self.queue.first_key_value().map(|(k, _)| k.at)
    }
    /// Seal every time up to and including `at`; later scheduling must be
    /// strictly after it.
    pub fn seal(&mut self, at: SimTime) {
        self.closed = Some(self.closed.map_or(at, |c| c.max(at)));
    }
    pub fn sealed_through(&self) -> Option<SimTime> {
        self.closed
    }
    pub fn retain(&mut self, keep: impl FnMut(&EventKey, &mut E) -> bool) {
        self.queue.retain(keep);
    }
    pub fn iter(&self) -> impl Iterator<Item = (&EventKey, &E)> {
        self.queue.iter()
    }
    pub fn len(&self) -> usize {
        self.queue.len()
    }
    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }
    pub fn next_sequence(&self) -> u64 {
        self.next_sequence
    }
    /// Snapshot consistency: no queued event before `now`, no sequence that
    /// the counter has not issued.
    pub fn frontier_valid(&self, now: SimTime) -> bool {
        self.queue
            .keys()
            .all(|k| k.at >= now && k.sequence < self.next_sequence && k.delta <= DELTA_LIMIT)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Input {
    pub id: String,
    pub region: Region,
    pub label: String,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Observation {
    pub key: EventKey,
    pub input: Input,
}
/// Label scheduler for `hbm3 schedule`: external batches over the kernel.
#[derive(Debug, Clone, Default)]
pub struct Scheduler {
    kernel: Kernel<Input>,
    ids: BTreeSet<String>,
    submitted_times: BTreeSet<SimTime>,
}
impl Scheduler {
    /// One complete external batch per timestamp. IDs provide canonical ordering within a region.
    pub fn enqueue_batch(&mut self, at: SimTime, mut inputs: Vec<Input>) -> Result<()> {
        if self.kernel.sealed_through().is_some_and(|t| at <= t)
            || self.kernel.current.as_ref().is_some_and(|k| at <= k.at)
            || self.submitted_times.contains(&at)
        {
            return Err(
                "timestamp already submitted or processed; submit simultaneous inputs together"
                    .into(),
            );
        }
        let mut ids = BTreeSet::new();
        for i in &inputs {
            if i.id.is_empty() || self.ids.contains(&i.id) || !ids.insert(i.id.clone()) {
                return Err("empty or duplicate input ID".into());
            }
        }
        self.kernel
            .next_sequence
            .checked_add(inputs.len() as u64)
            .ok_or("sequence overflow")?;
        inputs.sort_by(|a, b| (a.region, &a.id).cmp(&(b.region, &b.id)));
        self.submitted_times.insert(at);
        self.ids.extend(ids);
        for input in inputs {
            self.kernel.schedule(at, input.region, input)?;
        }
        Ok(())
    }
    /// Events generated by the currently executing handler. Earlier/equal regions enter next delta.
    pub fn schedule_internal(&mut self, at: SimTime, input: Input) -> Result<()> {
        if self.kernel.current.is_none() {
            return Err("no current event".into());
        }
        if input.id.is_empty() || self.ids.contains(&input.id) {
            return Err("empty or duplicate input ID".into());
        }
        let id = input.id.clone();
        self.kernel.schedule(at, input.region, input)?;
        self.ids.insert(id);
        Ok(())
    }
    pub fn step(&mut self) -> Option<Observation> {
        let (key, input) = self.kernel.pop()?;
        Some(Observation { key, input })
    }
    pub fn run_until(&mut self, at: SimTime) -> Result<Vec<Observation>> {
        if self.kernel.sealed_through().is_some_and(|t| at < t)
            || self.kernel.current.as_ref().is_some_and(|k| at < k.at)
        {
            return Err("cannot run backwards".into());
        }
        let mut out = Vec::new();
        while self.kernel.next_at().is_some_and(|t| t <= at) {
            out.push(self.step().expect("queue nonempty"));
        }
        self.kernel.seal(at);
        Ok(out)
    }
    pub fn pending(&self) -> usize {
        self.kernel.len()
    }
    /// In-process snapshot; versioned persistent snapshot format is not implemented yet.
    pub fn snapshot(&self) -> Self {
        self.clone()
    }
}
