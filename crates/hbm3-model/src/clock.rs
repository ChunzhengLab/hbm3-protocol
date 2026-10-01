//! Floor-quantized rational clock edges. Carries fractional remainder without long-term drift.
use crate::{Result, types::SimTime};
#[derive(Debug, Clone)]
pub struct RationalClock {
    at: u64,
    numerator: u64,
    denominator: u64,
    remainder: u64,
}
impl RationalClock {
    pub fn new(origin: SimTime, period_numerator_fs: u64, period_denominator: u64) -> Result<Self> {
        if period_denominator == 0 || period_numerator_fs < period_denominator {
            return Err("edge period must be >= 1 fs with nonzero denominator".into());
        }
        Ok(Self {
            at: origin.0,
            numerator: period_numerator_fs,
            denominator: period_denominator,
            remainder: 0,
        })
    }
    /// Returns the next edge, not the origin. Error leaves the clock unchanged.
    pub fn next_edge(&mut self) -> Result<SimTime> {
        let total = u128::from(self.numerator) + u128::from(self.remainder);
        let delta = u64::try_from(total / u128::from(self.denominator))
            .map_err(|_| "clock delta overflow")?;
        let next = self
            .at
            .checked_add(delta)
            .ok_or("clock timestamp overflow")?;
        self.at = next;
        self.remainder = (total % u128::from(self.denominator)) as u64;
        Ok(SimTime(next))
    }
    pub fn remainder(&self) -> u64 {
        self.remainder
    }
}
