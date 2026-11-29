//! Setup/hold checked digital sampling. Samples remain provisional until hold closes.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::{
    Result,
    pins::{PinBus, PinDrive},
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SampleRequest {
    pub id: String,
    pub pin: String,
    /// An explicitly zero setup window samples the resolved current batch.
    pub setup: SimDuration,
    /// An explicitly zero hold window confirms in the sampling batch.
    pub hold: SimDuration,
    /// Minimum width of the sampled level (Table 92 tCIPW); zero for none.
    /// The sample then stays provisional until the level has lasted it,
    /// at most `pulse_width - setup` after the edge.
    #[serde(default)]
    pub pulse_width: SimDuration,
    pub rule: String,
    pub source: String,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum SampleFault {
    UnknownOrContended,
    Setup {
        actual_fs: u64,
        required_fs: u64,
    },
    Hold {
        changed_at: SimTime,
        required_until: SimTime,
    },
    /// The sampled level, valid at the edge with setup and hold met, ended
    /// before it had lasted the required pulse width.
    PulseWidth {
        level_since: SimTime,
        changed_at: SimTime,
        required_until: SimTime,
    },
    /// The receiver has no declared input timing at the current CK period
    /// (Table 92 values are speed-bin data): the level cannot be certified.
    UndeclaredTiming,
}
/// The rejection of a sample frame with an unknown level or a fault; an
/// undeclared input timing is reported as such (Indeterminate), not as a
/// controller violation.
pub(crate) fn frame_error(lanes: &[SampleReport], what: &str) -> String {
    if lanes
        .iter()
        .any(|l| l.faults.contains(&SampleFault::UndeclaredTiming))
    {
        format!(
            "{what} sample Indeterminate: CA input timing (Table 92 tIS/tIH/tCIPW) not declared for the current CK period"
        )
    } else {
        format!("{what} sample contains unknown level or sampling violation")
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SampleReport {
    pub id: String,
    pub pin: String,
    pub sampled_at: SimTime,
    pub finalized_at: SimTime,
    pub value: Option<bool>,
    pub rule: String,
    pub source: String,
    pub faults: Vec<SampleFault>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct SamplingBus {
    bus: PinBus,
    pending: BTreeMap<String, SampleReport>,
    /// Per pending sample: the end of its hold window and, with a pulse
    /// width, the start of the sampled level and the end of its minimum.
    #[serde(default)]
    limits: BTreeMap<String, (SimTime, Option<(SimTime, SimTime)>)>,
}
impl SamplingBus {
    pub fn new(bus: PinBus) -> Self {
        Self {
            bus,
            pending: BTreeMap::new(),
            limits: BTreeMap::new(),
        }
    }
    pub fn bus(&self) -> &PinBus {
        &self.bus
    }
    pub fn pending_samples(&self) -> usize {
        self.pending.len()
    }
    /// Earliest hold deadline. The caller must schedule a wakeup here even if
    /// there are no more pin drives. Advancing past it still reports its exact time.
    pub fn next_completion(&self) -> Option<SimTime> {
        self.pending.values().map(|s| s.finalized_at).min()
    }
    /// An asynchronous reset at `at` ends the hold requirement of samples
    /// taken before it: the device neither samples nor needs mission inputs
    /// once in reset (docs/architecture.md, a cancellation covers later faults).
    pub(crate) fn truncate_holds(&mut self, at: SimTime) {
        for sample in self.pending.values_mut() {
            if sample.sampled_at < at && sample.finalized_at > at {
                sample.finalized_at = at;
            }
        }
    }
    /// Drives and samples share one physical-time batch. Hold violations poison
    /// provisional results; no valid result escapes before its hold deadline.
    pub fn advance(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
        requests: &[SampleRequest],
    ) -> Result<Vec<SampleReport>> {
        let mut staged = self.clone();
        let result = staged.apply(at, drives, requests)?;
        *self = staged;
        Ok(result)
    }
    fn apply(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
        requests: &[SampleRequest],
    ) -> Result<Vec<SampleReport>> {
        // An ID is unique among the samples still open: the callers number
        // samples from a monotonic sequence, so a finished sample's ID is not
        // kept (that set would grow with every edge).
        let mut batch = BTreeSet::new();
        for request in requests {
            if request.id.trim().is_empty()
                || request.rule.trim().is_empty()
                || request.source.trim().is_empty()
                || self.pending.contains_key(&request.id)
                || !batch.insert(request.id.as_str())
            {
                return Err("sample requires unique ID, rule and source".into());
            }
            self.bus.inspect(&request.pin)?;
            at.checked_add(request.hold)?;
        }
        let snapshot = self.bus.resolve(at, drives)?;
        for sample in self.pending.values_mut() {
            let pin = &snapshot[&sample.pin];
            if at < sample.finalized_at && pin.changed_at == Some(at) {
                let (hold_until, pulse) = self
                    .limits
                    .get(&sample.id)
                    .copied()
                    .unwrap_or((sample.finalized_at, None));
                if at < hold_until {
                    sample.faults.push(SampleFault::Hold {
                        changed_at: at,
                        required_until: hold_until,
                    });
                    sample.value = None;
                } else if let Some((since, until)) = pulse.filter(|(_, until)| at < *until) {
                    sample.faults.push(SampleFault::PulseWidth {
                        level_since: since,
                        changed_at: at,
                        required_until: until,
                    });
                    sample.value = None;
                }
            }
        }
        for request in requests {
            let pin = &snapshot[&request.pin];
            let mut faults = Vec::new();
            let mut value = pin.value.known().filter(|_| !pin.contention);
            if value.is_none() {
                faults.push(SampleFault::UnknownOrContended);
            }
            // Initial undriven state is unknown; known values have a change timestamp.
            let elapsed = pin.changed_at.map_or(0, |t| at.0.saturating_sub(t.0));
            if elapsed < request.setup.0 {
                faults.push(SampleFault::Setup {
                    actual_fs: elapsed,
                    required_fs: request.setup.0,
                });
                value = None;
            }
            let hold_until = at.checked_add(request.hold)?;
            // A level that met setup began at least `setup` before the edge,
            // so its minimum width ends by `pulse_width - setup` after it.
            let confirm = request
                .hold
                .0
                .max(request.pulse_width.0.saturating_sub(request.setup.0));
            let pulse = (request.pulse_width.0 > 0 && value.is_some())
                .then(|| {
                    let since = pin.changed_at.unwrap_or(at);
                    since
                        .checked_add(request.pulse_width)
                        .map(|until| (since, until))
                })
                .transpose()?;
            self.limits.insert(request.id.clone(), (hold_until, pulse));
            self.pending.insert(
                request.id.clone(),
                SampleReport {
                    id: request.id.clone(),
                    pin: request.pin.clone(),
                    sampled_at: at,
                    finalized_at: at.checked_add(SimDuration(confirm))?,
                    value,
                    rule: request.rule.clone(),
                    source: request.source.clone(),
                    faults,
                },
            );
        }
        let completed: Vec<_> = self
            .pending
            .iter()
            .filter(|(_, s)| s.finalized_at <= at)
            .map(|(id, _)| id.clone())
            .collect();
        let mut reports: Vec<_> = completed
            .into_iter()
            .map(|id| {
                self.limits.remove(&id);
                self.pending.remove(&id).expect("pending sample")
            })
            .collect();
        reports.sort_by(|a, b| (a.finalized_at, &a.id).cmp(&(b.finalized_at, &b.id)));
        Ok(reports)
    }
}
