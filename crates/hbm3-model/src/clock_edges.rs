//! Valid CK edges across clock epochs (SPEC section 6, "时间经过与有效边沿";
//! design decision #3). A segment is one run of valid CK with a fixed period
//! and rising-edge origin; no edge of it occurs at or after its `end`.
//! Intervals that require valid CK cycles count the actual ticks of their
//! reference's phase across segments, so time spent with CK stopped does not
//! count, while intervals given in time keep physical elapsed time.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::Result;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Segment {
    /// First rising edge of the run.
    pub origin: u64,
    pub period: u64,
    /// First missing edge: CK stopped or a new run began. Open while running.
    pub end: Option<u64>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClockEdges {
    segments: Vec<Segment>,
}

impl ClockEdges {
    pub fn new(origin: u64, period: u64) -> Result<Self> {
        if period == 0 {
            return Err("CK period must be positive".into());
        }
        Ok(Self {
            segments: vec![Segment {
                origin,
                period,
                end: None,
            }],
        })
    }
    pub fn segments(&self) -> &[Segment] {
        &self.segments
    }
    fn last(&self) -> &Segment {
        self.segments.last().expect("at least one segment")
    }
    /// CK carries no edge at or after `end` until a new run starts.
    pub fn stopped(&self) -> Option<u64> {
        self.last().end
    }
    /// Whether a valid CK run covers `t` (a run started at or before it and
    /// has not ended by it).
    pub fn running_at(&self, t: u64) -> bool {
        self.segments
            .iter()
            .rev()
            .find(|s| s.origin <= t)
            .is_some_and(|s| s.end.is_none_or(|end| t < end))
    }
    /// No edge of the current run occurs at or after `end`.
    pub fn stop(&mut self, end: u64) -> Result<()> {
        let last = self.segments.last_mut().expect("at least one segment");
        if last.end.is_some() {
            return Err("CK already stopped".into());
        }
        if end <= last.origin {
            return Err("CK stop before the run's first edge".into());
        }
        last.end = Some(end);
        Ok(())
    }
    /// A new run from the rising edge `origin`; the previous run carries no
    /// edge from then on (a change without stop ends it there).
    pub fn restart(&mut self, origin: u64, period: u64) -> Result<()> {
        if period == 0 {
            return Err("CK period must be positive".into());
        }
        let last = self.segments.last_mut().expect("at least one segment");
        if origin < last.origin {
            return Err("CK run before the previous run".into());
        }
        let end = last.end.map_or(origin, |end| end.min(origin));
        if end <= last.origin {
            self.segments.pop();
        } else {
            self.segments.last_mut().expect("kept").end = Some(end);
        }
        self.segments.push(Segment {
            origin,
            period,
            end: None,
        });
        Ok(())
    }
    /// The `n`-th tick strictly after `from` at the phase `from` has in its
    /// run (a rising-edge reference counts rising edges, a falling-edge one
    /// falling edges), counting only edges that valid CK carries. The phase
    /// keeps its fraction of the cycle in a run with another period. None
    /// when CK has stopped before supplying `n` ticks.
    pub fn after_ticks(&self, from: u64, n: u64) -> Result<Option<u64>> {
        if n == 0 {
            return Ok(Some(from));
        }
        let start = self
            .segments
            .iter()
            .rposition(|s| s.origin <= from)
            .unwrap_or(0);
        let base = &self.segments[start];
        let offset = from
            .saturating_sub(base.origin)
            .checked_rem(base.period)
            .ok_or("CK run with a zero period")?;
        let mut remaining = n;
        for segment in &self.segments[start..] {
            let phase = u128::from(offset)
                .checked_mul(u128::from(segment.period))
                .and_then(|v| v.checked_div(u128::from(base.period)))
                .and_then(|v| u64::try_from(v).ok())
                .ok_or("CK phase overflow")?;
            let first_tick = segment
                .origin
                .checked_add(phase)
                .ok_or("CK tick overflow")?;
            // First index k with origin + phase + k * period > from.
            let k0 = if from < first_tick {
                0
            } else {
                from.saturating_sub(first_tick)
                    .checked_div(segment.period)
                    .and_then(|k| k.checked_add(1))
                    .ok_or("CK tick overflow")?
            };
            let available = match segment.end {
                None => None,
                Some(end) if end <= first_tick => Some(0),
                Some(end) => Some(
                    end.saturating_sub(first_tick)
                        .div_ceil(segment.period)
                        .saturating_sub(k0),
                ),
            };
            match available {
                // This run ends first: count its ticks and go on.
                Some(a) if remaining > a => remaining = remaining.saturating_sub(a),
                _ => {
                    // `remaining` is at least 1 here.
                    let k = k0
                        .checked_add(remaining.saturating_sub(1))
                        .and_then(|k| k.checked_mul(segment.period))
                        .and_then(|span| first_tick.checked_add(span))
                        .ok_or("CK tick overflow")?;
                    return Ok(Some(k));
                }
            }
        }
        Ok(None)
    }
    /// The `n`-th valid rising edge at or before `to`, counting backwards;
    /// None when fewer edges exist.
    pub fn before_rising(&self, to: u64, n: u64) -> Option<u64> {
        if n == 0 {
            return Some(to);
        }
        let mut remaining = n;
        for segment in self.segments.iter().rev() {
            if segment.origin > to {
                continue;
            }
            let limit = segment.end.map_or(to, |end| to.min(end.saturating_sub(1)));
            if limit < segment.origin {
                continue;
            }
            // `limit` is at or after the origin; `count` is at least 1.
            let count = limit
                .saturating_sub(segment.origin)
                .checked_div(segment.period)?
                .checked_add(1)?;
            let last = count
                .saturating_sub(1)
                .checked_mul(segment.period)?
                .checked_add(segment.origin)?;
            if remaining <= count {
                return last.checked_sub(remaining.saturating_sub(1).checked_mul(segment.period)?);
            }
            remaining = remaining.saturating_sub(count);
        }
        None
    }
    /// Drop runs that ended at or before `cut`; the current run stays.
    pub fn compact(&mut self, cut: u64) {
        let keep_from = self
            .segments
            .iter()
            .position(|s| s.end.is_none_or(|end| end > cut))
            .unwrap_or(self.segments.len().saturating_sub(1));
        self.segments.drain(..keep_from);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn continuous_ticks_keep_phase_and_stops_do_not_count() {
        let mut c = ClockEdges::new(0, 10).unwrap();
        assert_eq!(c.after_ticks(20, 3).unwrap(), Some(50));
        assert_eq!(c.after_ticks(25, 3).unwrap(), Some(55));
        c.stop(60).unwrap();
        // Rising ticks after 20: 30, 40, 50; then the stop.
        assert_eq!(c.after_ticks(20, 4).unwrap(), None);
        c.restart(103, 20).unwrap();
        assert_eq!(c.after_ticks(20, 4).unwrap(), Some(103));
        assert_eq!(c.after_ticks(20, 5).unwrap(), Some(123));
        // Falling phase keeps half a cycle of the new period; falling 55 is
        // before the stop at 60.
        assert_eq!(c.after_ticks(25, 4).unwrap(), Some(113));
        assert_eq!(c.before_rising(123, 3), Some(50));
        assert!(!c.running_at(80));
        assert!(c.running_at(103));
    }
    #[test]
    fn change_without_stop_ends_the_old_run_at_the_new_origin() {
        let mut c = ClockEdges::new(0, 10).unwrap();
        c.restart(40, 30).unwrap();
        assert_eq!(c.segments()[0].end, Some(40));
        // Ticks after 0: 10, 20, 30 (old), then 40, 70.
        assert_eq!(c.after_ticks(0, 5).unwrap(), Some(70));
        c.compact(40);
        assert_eq!(c.segments().len(), 1);
    }
}
