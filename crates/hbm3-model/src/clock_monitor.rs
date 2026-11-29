//! CK monitor with clock epochs (docs/architecture.md, "时间经过与有效边沿"). An
//! epoch is one run of valid CK with fixed period and phase; phase is checked
//! against the epoch's first rising edge, not against time zero. While CK is
//! required every half-cycle must carry its edge. After a low-power entry has
//! seen its tCKPDE/tCKSRE valid rising edges, CK may stop, restart at any
//! phase or (in self refresh, decided by the core) at a declared other
//! period; stability before exit counts complete valid cycles of the new run.
//! Not an analog jitter model: tCH = tCL = tCK/2 exactly.
use crate::{
    Result,
    pins::Edge,
    types::{SimDuration, SimTime},
};
use std::collections::VecDeque;
/// Typed CK evidence for the common response. The monitor observes edges and
/// the declared stop window; the core records the fault and stops execution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ClockFaultKind {
    /// An owed CK edge did not occur while CK was required.
    MissingEdge,
    /// An edge occurred at the wrong time or with the wrong polarity.
    UnexpectedEdge,
    /// An edge violated the epoch's phase contract.
    PhaseContract,
    /// PDX/SRX before tCKPDX/tCKSRX stable CK cycles (Table 93).
    UnstableExit,
    /// A CK period change outside self refresh, before tCKSRE, or to a
    /// period the profile does not declare (sections 6.3.4.2, 6.5).
    FrequencyChange,
}
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ClockFault {
    pub kind: ClockFaultKind,
    pub expected_at: Option<SimTime>,
    pub expected_edge: Option<Edge>,
    pub actual_edge: Option<Edge>,
    pub detected_at: SimTime,
    pub half_period_fs: u64,
    pub source: String,
}
impl ClockFault {
    pub fn message(&self) -> String {
        match self.kind {
            ClockFaultKind::MissingEdge => format!(
                "missing CK edge at {} fs",
                self.expected_at.unwrap_or(self.detected_at).0
            ),
            ClockFaultKind::UnexpectedEdge => format!(
                "unexpected CK edge; expected {:?} at {} fs",
                self.expected_edge.unwrap_or(Edge::Rising),
                self.expected_at.unwrap_or(self.detected_at).0
            ),
            ClockFaultKind::PhaseContract => "CK edge violates the epoch phase contract".into(),
            ClockFaultKind::UnstableExit => {
                "tCKPDX/tCKSRX requires 5 stable CK cycles before exit; Table 93".into()
            }
            ClockFaultKind::FrequencyChange => format!(
                "CK period change to {} fs not permitted; sections 6.3.4.2/6.5",
                self.half_period_fs.saturating_mul(2)
            ),
        }
    }
}
/// Valid CK cycles required before PDX/SRX (Table 93 tCKPDX/tCKSRX).
pub const EXIT_STABLE_CYCLES: u64 = 5;
/// Rising edges kept to count tCKPDE/tCKSRE edges registered before the
/// session learns of the entry (it learns after the input hold).
const RISING_HISTORY: usize = 256;
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct StopRule {
    entry: SimTime,
    cycles: u64,
    /// Valid rising edges after the entry's first edge.
    seen: u64,
    /// Self refresh: CK is Don't Care once stopped (Table 41); power-down
    /// stops at CK_t LOW (Table 40).
    any_level: bool,
}
/// A run of edges after CK became free; its period is learned from the first
/// falling edge after its first rising edge.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Run {
    origin: SimTime,
    half: Option<SimDuration>,
    cycles: u64,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ClockMonitor {
    half_period: SimDuration,
    /// Other half periods a restart may use (declared CK periods).
    alternatives: Vec<SimDuration>,
    origin: Option<SimTime>,
    /// The epoch last made known to the core.
    reported: (SimTime, SimDuration),
    next: Option<(SimTime, Edge)>,
    frontier: Option<SimTime>,
    last_edge: Option<(SimTime, Edge)>,
    risings: VecDeque<SimTime>,
    stable_cycles: u64,
    stop: Option<StopRule>,
    /// CK is free (stop permission reached): deviations restart `run`
    /// instead of failing.
    run: Option<Run>,
    free: bool,
    stopped: bool,
    learned: Option<(SimTime, SimTime, SimDuration)>,
    fault: Option<ClockFault>,
    /// The core's current valid CK run is still open (not yet reported
    /// ended): cycle-counted intervals count its edges.
    #[serde(default = "open")]
    segment_open: bool,
    /// `(detected_at, end)`: the valid run carries no edge from `end` on.
    #[serde(default)]
    ended: Option<(SimTime, SimTime)>,
}
fn open() -> bool {
    true
}
impl ClockMonitor {
    /// The typed evidence behind the last monitor error, if it was a CK fault.
    pub(crate) fn take_fault(&mut self) -> Option<ClockFault> {
        self.fault.take()
    }
    fn fail(
        &mut self,
        kind: ClockFaultKind,
        expected: Option<(SimTime, Edge)>,
        actual: Option<Edge>,
        at: SimTime,
    ) -> String {
        let fault = ClockFault {
            kind,
            expected_at: expected.map(|e| e.0),
            expected_edge: expected.map(|e| e.1),
            actual_edge: actual,
            detected_at: at,
            half_period_fs: self.half_period.0,
            source: match kind {
                ClockFaultKind::UnstableExit => {
                    "JESD238B.01 sections 6.3.4.1/6.3.4.2; Table 93 tCKPDX/tCKSRX".into()
                }
                ClockFaultKind::FrequencyChange => {
                    "JESD238B.01 sections 6.3.4.2, 6.5; profile clock_epochs".into()
                }
                _ => "JESD238B.01 section 6.1; Table 93 tCK; project clock epoch contract".into(),
            },
        };
        let message = fault.message();
        self.fault = Some(fault);
        message
    }
    pub fn new(half_period: SimDuration) -> Result<Self> {
        Self::with_epoch(half_period, SimTime(0), vec![])
    }
    /// A monitor whose first epoch has rising edges at `origin + k * tCK`;
    /// `alternatives` are the declared half periods a restart may use.
    pub fn with_epoch(
        half_period: SimDuration,
        origin: SimTime,
        alternatives: Vec<SimDuration>,
    ) -> Result<Self> {
        for half in std::iter::once(&half_period).chain(&alternatives) {
            if half.0 == 0 || half.0.checked_mul(2).is_none() {
                return Err("invalid clock period".into());
            }
        }
        Ok(Self {
            half_period,
            alternatives,
            origin: Some(origin),
            reported: (origin, half_period),
            next: None,
            frontier: None,
            last_edge: None,
            risings: VecDeque::new(),
            stable_cycles: 0,
            stop: None,
            run: None,
            free: false,
            stopped: false,
            learned: None,
            fault: None,
            segment_open: true,
            ended: None,
        })
    }
    pub fn next_deadline(&self) -> Option<SimTime> {
        self.next
            .map(|(at, _)| at)
            .or_else(|| self.free.then(|| self.learning_deadline()).flatten())
    }
    pub fn half_period(&self) -> SimDuration {
        self.half_period
    }
    /// A low-power entry registered at `entry`: CK may stop only after
    /// `cycles` valid rising edges following it (tCKPDE/tCKSRE), counted from
    /// observed edges, not from elapsed time.
    pub(crate) fn low_power(
        &mut self,
        entry: SimTime,
        cycles: u64,
        self_refresh: bool,
    ) -> Result<()> {
        if self.risings.front().is_some_and(|first| *first > entry)
            && self.risings.len() == RISING_HISTORY
        {
            return Err("internal: CK edge history shorter than the entry window".into());
        }
        let seen = self.risings.iter().filter(|t| **t > entry).count() as u64;
        self.stop = Some(StopRule {
            entry,
            cycles,
            seen,
            any_level: self_refresh,
        });
        self.update_free();
        Ok(())
    }
    pub(crate) fn wake(&mut self) {
        self.stop = None;
        self.free = false;
        self.run = None;
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    /// A new run's epoch `(learned_at, origin, half)` whose grid differs from
    /// the one last reported; taken once by the session, which hands it to
    /// the core.
    pub(crate) fn take_learned_epoch(&mut self) -> Option<(SimTime, SimTime, SimDuration)> {
        self.learned.take()
    }
    /// `(detected_at, end)` once the valid run stopped carrying edges; taken
    /// once by the session, which reports it to the core.
    pub(crate) fn take_ended(&mut self) -> Option<(SimTime, SimTime)> {
        self.ended.take()
    }
    /// The valid run deviates at `at`: its edges end at the next expected
    /// one (or at `at` if a new run began earlier). Reported once per run.
    fn end_run(&mut self, at: SimTime) {
        if self.segment_open && self.run.as_ref().is_some_and(|r| r.half.is_some()) {
            let end = self.next.map_or(at, |(due, _)| due.min(at));
            self.ended = Some((at, end));
            self.segment_open = false;
        }
    }
    /// CK may stop once the entry's tCKPDE/tCKSRE-th valid rising edge
    /// completed that many cycles (Table 93); power-down must still come to
    /// rest at CK_t LOW (Table 40).
    fn update_free(&mut self) {
        if let Some(stop) = &self.stop
            && stop.seen >= stop.cycles
            && !self.free
        {
            self.free = true;
            // A clock that keeps running continues its stable count.
            self.run = self.origin.map(|origin| Run {
                origin,
                half: Some(self.half_period),
                cycles: self.stable_cycles,
            });
        }
    }
    /// Self refresh after tCKSRE: CK is Don't Care (Table 41).
    pub(crate) fn dont_care(&self) -> bool {
        self.free && self.stop.as_ref().is_some_and(|s| s.any_level)
    }
    /// An invalid CK level while CK is Don't Care ends the current run.
    pub(crate) fn invalid_level(&mut self, at: SimTime) -> Result<()> {
        if self.frontier.is_some_and(|last| at <= last) {
            return Err("clock monitor timestamp already closed".into());
        }
        self.end_run(at);
        self.run = None;
        self.next = None;
        self.stopped = true;
        self.last_edge = None;
        self.frontier = Some(at);
        Ok(())
    }
    /// Last time a run's first falling edge may come: its rising edge plus
    /// the widest declared half period.
    fn learning_deadline(&self) -> Option<SimTime> {
        let run = self.run.as_ref().filter(|r| r.half.is_none())?;
        self.learning_deadline_from(run.origin)
    }
    /// PDX/SRX registered on the rising edge `at` (already observed): the
    /// current run must have completed tCKPDX/tCKSRX valid cycles. CK becomes
    /// required again in the run's epoch.
    pub(crate) fn validate_wake(&mut self, at: SimTime) -> Result<()> {
        let run = self
            .run
            .clone()
            .filter(|r| r.half.is_some() && r.cycles >= EXIT_STABLE_CYCLES);
        let Some(run) = run.filter(|_| !self.stopped) else {
            return Err(self.fail(ClockFaultKind::UnstableExit, None, None, at));
        };
        self.half_period = run.half.expect("filtered");
        self.origin = Some(run.origin);
        self.stable_cycles = run.cycles;
        self.free = false;
        self.run = None;
        Ok(())
    }
    pub(crate) fn advance_with_static_low(
        &mut self,
        at: SimTime,
        edge: Option<Edge>,
        low: bool,
    ) -> Result<()> {
        if self.frontier.is_some_and(|last| at <= last) {
            return Err("clock monitor timestamp already closed".into());
        }
        if self.free {
            return self.advance_free(at, edge, low);
        }
        self.advance(at, edge)
    }
    fn allowed(&self, half: SimDuration) -> bool {
        half == self.half_period || self.alternatives.contains(&half)
    }
    fn advance_free(&mut self, at: SimTime, edge: Option<Edge>, low: bool) -> Result<()> {
        let any_level = self.stop.as_ref().is_some_and(|s| s.any_level);
        let last_rising = self
            .last_edge
            .filter(|(_, e)| *e == Edge::Rising)
            .map(|(t, _)| t);
        match edge {
            None => {
                let missed = self.next.filter(|(due, _)| at >= *due);
                let learning = self.learning_deadline().filter(|d| at >= *d);
                if let Some((_, Edge::Falling)) = missed
                    && let Some(rise) = last_rising
                    && self.learning_deadline_from(rise).is_some_and(|d| at < d)
                {
                    // The falling edge may still come at another declared
                    // period: re-learn the run from its rising edge.
                    self.end_run(at);
                    self.run = Some(Run {
                        origin: rise,
                        half: None,
                        cycles: 0,
                    });
                    self.next = None;
                } else if missed.is_some() || learning.is_some() {
                    // The run ended; power-down must rest at CK_t LOW.
                    if !any_level && !low {
                        return Err(self.fail(
                            ClockFaultKind::MissingEdge,
                            missed.or(learning.map(|d| (d, Edge::Falling))),
                            None,
                            at,
                        ));
                    }
                    self.end_run(at);
                    self.next = None;
                    self.run = None;
                    self.stopped = true;
                }
            }
            Some(edge) => {
                let on_time = self
                    .next
                    .is_some_and(|(due, polarity)| due == at && polarity == edge);
                if !(on_time && self.run.as_ref().is_some_and(|r| r.half.is_some())) {
                    self.end_run(at);
                }
                let mut run = self.run.take();
                match edge {
                    Edge::Rising if on_time && run.as_ref().is_some_and(|r| r.half.is_some()) => {
                        let r = run.as_mut().expect("checked");
                        r.cycles += 1;
                        self.next = Some((at.checked_add(r.half.expect("known"))?, Edge::Falling));
                    }
                    Edge::Falling if on_time && run.as_ref().is_some_and(|r| r.half.is_some()) => {
                        let half = run.as_ref().and_then(|r| r.half).expect("checked");
                        self.next = Some((at.checked_add(half)?, Edge::Rising));
                    }
                    Edge::Falling if last_rising.is_some() => {
                        // A falling edge off the predicted time: the run
                        // (re)learns its period from the preceding rising edge.
                        let origin = last_rising.expect("checked");
                        let half = SimDuration(at.0 - origin.0);
                        if self.allowed(half) {
                            run = Some(Run {
                                origin,
                                half: Some(half),
                                cycles: 0,
                            });
                            self.next = Some((at.checked_add(half)?, Edge::Rising));
                            let (reported_origin, reported) = self.reported;
                            let same_grid = half == reported
                                && origin >= reported_origin
                                && (origin.0 - reported_origin.0).is_multiple_of(2 * half.0);
                            // After a reported end, even the same grid is a
                            // restart: the edges in between did not occur.
                            if !same_grid || !self.segment_open {
                                self.reported = (origin, half);
                                self.learned = Some((at, origin, half));
                                self.segment_open = true;
                            }
                        } else {
                            // A pulse of no declared width does not count.
                            run = None;
                            self.next = None;
                        }
                    }
                    Edge::Rising => {
                        run = Some(Run {
                            origin: at,
                            half: None,
                            cycles: 0,
                        });
                        self.next = None;
                    }
                    Edge::Falling => {
                        run = None;
                        self.next = None;
                    }
                }
                self.run = run;
                self.stopped = false;
                self.last_edge = Some((at, edge));
            }
        }
        self.frontier = Some(at);
        Ok(())
    }
    fn learning_deadline_from(&self, rise: SimTime) -> Option<SimTime> {
        let widest = self
            .alternatives
            .iter()
            .chain(std::iter::once(&self.half_period))
            .map(|h| h.0)
            .max()?;
        rise.checked_add(SimDuration(widest)).ok()
    }
    /// Strict monitoring while CK is required. The initial valid level is not
    /// an edge; the first real crossing starts the epoch at any phase, and
    /// afterwards every half-cycle must contain its expected edge.
    pub fn advance(&mut self, at: SimTime, edge: Option<Edge>) -> Result<()> {
        if self.frontier.is_some_and(|last| at <= last) {
            return Err("clock monitor timestamp already closed".into());
        }
        if let Some((expected, polarity)) = self.next {
            if at > expected || (at == expected && edge.is_none()) {
                return Err(self.fail(
                    ClockFaultKind::MissingEdge,
                    Some((expected, polarity)),
                    edge,
                    at,
                ));
            }
            if edge.is_some_and(|e| at != expected || e != polarity) {
                return Err(self.fail(
                    ClockFaultKind::UnexpectedEdge,
                    Some((expected, polarity)),
                    edge,
                    at,
                ));
            }
        }
        if let Some(edge) = edge {
            let next = (
                at.checked_add(self.half_period)?,
                if edge == Edge::Rising {
                    Edge::Falling
                } else {
                    Edge::Rising
                },
            );
            if self.next.is_none()
                && let Some(origin) = self.origin
            {
                // The first crossing must sit on the epoch's phase grid.
                let phase = if edge == Edge::Rising {
                    0
                } else {
                    self.half_period.0
                };
                if at < origin || (at.0 - origin.0) % (2 * self.half_period.0) != phase {
                    return Err(self.fail(ClockFaultKind::PhaseContract, None, Some(edge), at));
                }
            }
            if edge == Edge::Rising {
                self.stable_cycles += u64::from(self.last_edge.is_some());
                if self.risings.len() == RISING_HISTORY {
                    self.risings.pop_front();
                }
                self.risings.push_back(at);
                if let Some(stop) = &mut self.stop
                    && at > stop.entry
                {
                    stop.seen += 1;
                }
            }
            self.stopped = false;
            self.last_edge = Some((at, edge));
            self.next = Some(next);
            self.update_free();
        }
        self.frontier = Some(at);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn monitor_errors_carry_typed_clock_evidence() {
        let mut clock = ClockMonitor::new(SimDuration(5)).unwrap();
        clock.advance(SimTime(10), Some(Edge::Rising)).unwrap();
        assert!(clock.take_fault().is_none());
        let error = clock.advance(SimTime(15), None).unwrap_err();
        let fault = clock.take_fault().unwrap();
        assert_eq!(error, fault.message());
        assert_eq!(fault.kind, ClockFaultKind::MissingEdge);
        assert_eq!(fault.expected_at, Some(SimTime(15)));
        assert_eq!(fault.expected_edge, Some(Edge::Falling));
        // Evidence is consumed once; a wrong-polarity edge is its own kind.
        assert!(clock.take_fault().is_none());
        let mut clock = ClockMonitor::new(SimDuration(5)).unwrap();
        clock.advance(SimTime(10), Some(Edge::Rising)).unwrap();
        clock.advance(SimTime(15), Some(Edge::Rising)).unwrap_err();
        assert_eq!(
            clock.take_fault().unwrap().kind,
            ClockFaultKind::UnexpectedEdge
        );
        // An exit without five stable cycles is a typed tCKPDX/tCKSRX fault.
        let mut clock = ClockMonitor::new(SimDuration(5)).unwrap();
        clock.advance(SimTime(10), Some(Edge::Rising)).unwrap();
        clock.validate_wake(SimTime(20)).unwrap_err();
        assert_eq!(
            clock.take_fault().unwrap().kind,
            ClockFaultKind::UnstableExit
        );
    }
}
