//! Explicit fixed-clock contract; not an analog jitter or frequency-change model.
use crate::{
    Result,
    pins::Edge,
    types::{SimDuration, SimTime},
};
/// Typed CK evidence for the common response. The monitor observes edges and
/// the declared stop window; the core records the fault and stops execution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ClockFaultKind {
    /// An owed CK edge did not occur while CK was required.
    MissingEdge,
    /// An edge occurred at the wrong time or with the wrong polarity.
    UnexpectedEdge,
    /// An edge violated the fixed nominal phase contract.
    PhaseContract,
    /// PDX/SRX before tCKPDX/tCKSRX stable CK cycles (Table 93).
    UnstableExit,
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
            ClockFaultKind::PhaseContract => "CK edge violates fixed phase contract".into(),
            ClockFaultKind::UnstableExit => {
                "tCKPDX/tCKSRX requires 5 stable CK cycles before exit; Table 93".into()
            }
        }
    }
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct FixedClockMonitor {
    half_period: SimDuration,
    next: Option<(SimTime, Edge)>,
    frontier: Option<SimTime>,
    stop_after: Option<SimTime>,
    last_edge: Option<(SimTime, Edge)>,
    stable_since: Option<SimTime>,
    stopped: bool,
    fault: Option<ClockFault>,
}
impl FixedClockMonitor {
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
                _ => "JESD238B.01 section 6.1; Table 93 tCK; SPEC fixed nominal CK contract".into(),
            },
        };
        let message = fault.message();
        self.fault = Some(fault);
        message
    }
    pub fn new(half_period: SimDuration) -> Result<Self> {
        if half_period.0 == 0 || half_period.0.checked_mul(2).is_none() {
            return Err("invalid fixed clock period".into());
        }
        Ok(Self {
            half_period,
            next: None,
            frontier: None,
            stop_after: None,
            last_edge: None,
            stable_since: None,
            stopped: false,
            fault: None,
        })
    }
    pub fn next_deadline(&self) -> Option<SimTime> {
        self.next.map(|(at, _)| at)
    }
    pub(crate) fn low_power(&mut self, after: SimTime) {
        self.stop_after = Some(after);
    }
    pub(crate) fn wake(&mut self) {
        self.stop_after = None;
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    pub(crate) fn validate_wake(&mut self, at: SimTime) -> Result<()> {
        if self.stopped
            || self.stable_since.is_none_or(|start| {
                u128::from(at.0.saturating_sub(start.0)) < 10 * u128::from(self.half_period.0)
            })
        {
            return Err(self.fail(ClockFaultKind::UnstableExit, None, None, at));
        }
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
        if edge.is_none()
            && self.next.is_some_and(|(expected, _)| at >= expected)
            && low
            && let Some(after) = self.stop_after
            && self
                .last_edge
                .is_some_and(|(last, edge)| last >= after && edge == Edge::Falling)
        {
            self.next = None;
            self.stable_since = None;
            self.stopped = true;
        }
        self.advance(at, edge)
    }
    /// The initial valid level is not an edge. Monitoring starts at the first
    /// real crossing; afterwards every half-cycle must contain its expected edge.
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
        let next = if let Some(edge) = edge {
            let period = self.half_period.0 * 2;
            let phase = if edge == Edge::Rising {
                0
            } else {
                self.half_period.0
            };
            if at.0 % period != phase {
                return Err(self.fail(ClockFaultKind::PhaseContract, None, Some(edge), at));
            }
            Some((
                at.checked_add(self.half_period)?,
                if edge == Edge::Rising {
                    Edge::Falling
                } else {
                    Edge::Rising
                },
            ))
        } else {
            self.next
        };
        if let Some(edge) = edge {
            if self.stable_since.is_none() {
                self.stable_since = Some(at);
            }
            self.stopped = false;
            self.last_edge = Some((at, edge));
        }
        self.next = next;
        self.frontier = Some(at);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn monitor_errors_carry_typed_clock_evidence() {
        let mut clock = FixedClockMonitor::new(SimDuration(5)).unwrap();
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
        let mut clock = FixedClockMonitor::new(SimDuration(5)).unwrap();
        clock.advance(SimTime(10), Some(Edge::Rising)).unwrap();
        clock.advance(SimTime(15), Some(Edge::Rising)).unwrap_err();
        assert_eq!(
            clock.take_fault().unwrap().kind,
            ClockFaultKind::UnexpectedEdge
        );
        // An exit without five stable cycles is a typed tCKPDX/tCKSRX fault.
        let mut clock = FixedClockMonitor::new(SimDuration(5)).unwrap();
        clock.advance(SimTime(10), Some(Edge::Rising)).unwrap();
        clock.validate_wake(SimTime(20)).unwrap_err();
        assert_eq!(
            clock.take_fault().unwrap().kind,
            ClockFaultKind::UnstableExit
        );
    }
}
