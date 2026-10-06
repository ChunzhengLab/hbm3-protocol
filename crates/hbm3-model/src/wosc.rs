//! JESD238B.01 section 6.10.1 and 13.5.18: the WDQS oscillator. It is a
//! device-level counter independent of bank state, power-down, self refresh
//! and any clock. Its period is vendor specific: without a declared period
//! COUNT and VALID remain unknown; nothing is invented.
use crate::{pins::Logic, types::SimTime};
use serde::{Deserialize, Serialize};

const COUNT_BITS: u32 = 24;
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WoscState {
    /// Started at, while running.
    pub running: Option<SimTime>,
    /// The latched result of the last run: (VALID, COUNT); None = unknown.
    /// While running it holds what a stop would start from: (0, 0) from
    /// the start, or unknown once the run was disturbed (`hbm_reset`).
    pub result: (Option<bool>, Option<u32>),
}
/// Power-up: stopped, VALID = 0, COUNT unknown (section 6.10.1).
impl Default for WoscState {
    fn default() -> Self {
        Self {
            running: None,
            result: (Some(false), None),
        }
    }
}
impl WoscState {
    /// WOSC_RUN UpdateWR with 1: start (clears the count, VALID = 0). A
    /// further 1 while running is no start: the WDR level stays 1 (project
    /// reading of sections 6.10.1/13.5.18; the repeated write is not
    /// described), so the run keeps its start and any disturbance.
    pub fn start(&mut self, at: SimTime) {
        if self.running.is_none() {
            self.running = Some(at);
            self.result = (Some(false), Some(0));
        }
    }
    /// WOSC_RUN UpdateWR with 0: stop and latch. A 2^24 overflow makes the
    /// result invalid (section 6.10.1).
    pub fn stop(&mut self, at: SimTime, period: Option<u64>) {
        let Some(start) = self.running.take() else {
            return;
        };
        if self.result == (None, None) {
            return;
        }
        self.result = match period {
            Some(p) => {
                let count = (at.0 - start.0) / p;
                if count >= 1 << COUNT_BITS {
                    (Some(false), None)
                } else {
                    (Some(true), Some(count as u32))
                }
            }
            None => (None, None),
        };
    }
    /// RESET_n LOW while running invalidates the result.
    pub fn reset(&mut self) {
        if self.running.take().is_some() {
            self.result = (Some(false), None);
        }
    }
    /// HBM_RESET while running. Section 13.5.3 (REF:13933) makes HBM_RESET
    /// equivalent to RESET_n, but section 6.10.1 names only RESET_n and
    /// WRST_n for the oscillator: the run's result is unknown (project
    /// contract), not invalid and not continued.
    pub fn hbm_reset(&mut self) {
        if self.running.is_some() {
            self.result = (None, None);
        }
    }
    /// WOSC_COUNT capture: bit 0 VALID, bits 24:1 COUNT (Table 128). While
    /// running, VALID is 0 and the running count is not modeled.
    pub fn bits(&self) -> Vec<Logic> {
        let (valid, count) = if self.running.is_some() {
            (Some(false), None)
        } else {
            self.result
        };
        let bit = |b: Option<bool>| b.map_or(Logic::X, Logic::from);
        std::iter::once(bit(valid))
            .chain((0..COUNT_BITS).map(|i| bit(count.map(|c| c >> i & 1 != 0))))
            .collect()
    }
}
