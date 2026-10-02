//! Explicit fixed-clock contract; not an analog jitter or frequency-change model.
use crate::{
    Result,
    pins::Edge,
    types::{SimDuration, SimTime},
};
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct FixedClockMonitor {
    half_period: SimDuration,
    next: Option<(SimTime, Edge)>,
    frontier: Option<SimTime>,
    stop_after: Option<SimTime>,
    last_edge: Option<(SimTime, Edge)>,
    stable_since: Option<SimTime>,
    stopped: bool,
}
impl FixedClockMonitor {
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
    pub(crate) fn validate_wake(&self, at: SimTime) -> Result<()> {
        if self.stopped
            || self.stable_since.is_none_or(|start| {
                u128::from(at.0.saturating_sub(start.0)) < 10 * u128::from(self.half_period.0)
            })
        {
            return Err("tCKPDX/tCKSRX requires 5 stable CK cycles before exit; Table 93".into());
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
                return Err(format!("missing CK edge at {} fs", expected.0));
            }
            if edge.is_some_and(|e| at != expected || e != polarity) {
                return Err(format!(
                    "unexpected CK edge; expected {polarity:?} at {} fs",
                    expected.0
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
                return Err("CK edge violates fixed phase contract".into());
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
