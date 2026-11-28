//! ACT-only row-command assembly. Does not claim to decode other R commands.
use crate::{
    Result,
    act::Catalog,
    clocked::SampleFrame,
    pins::{Edge, Logic},
    types::{Address, SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SampledAct {
    pub address: Address,
    pub start_rise: SimTime,
    pub decode_complete: SimTime,
    pub actual_activation: SimTime,
    pub confirmed_at: SimTime,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ActAssembler {
    catalog: Catalog,
    density: String,
    half_period: SimDuration,
    pending: Vec<SampleFrame>,
    frontier: Option<SimTime>,
}
impl ActAssembler {
    /// Rebind to a new clock epoch's half period (no ACT may be pending).
    pub(crate) fn set_half_period(&mut self, half_period: SimDuration) -> Result<()> {
        if half_period.0 == 0 || !self.pending.is_empty() {
            return Err("ACT half period change with a pending ACT".into());
        }
        self.half_period = half_period;
        Ok(())
    }
    pub fn new(density: &str, half_period: SimDuration) -> Result<Self> {
        let catalog = Catalog::embedded()?;
        catalog.profile(density)?;
        if half_period.0 == 0 {
            return Err("ACT half period must be positive".into());
        }
        Ok(Self {
            catalog,
            density: density.into(),
            half_period,
            pending: Vec::new(),
            frontier: None,
        })
    }
    /// Invalid CK must be forwarded here by the adapter: a missing/invalid edge
    /// cannot be bridged by retaining half an ACT until a later clean clock.
    pub fn is_pending(&self) -> bool {
        !self.pending.is_empty()
    }
    pub fn invalidate_clock(&mut self) {
        self.pending.clear();
    }
    pub fn push(&mut self, frame: SampleFrame) -> Result<Option<SampledAct>> {
        if self.frontier.is_some_and(|at| frame.at <= at) {
            return Err("ACT frame out of order".into());
        }
        self.frontier = Some(frame.at);
        let result = self.assemble(frame);
        if result.is_err() {
            self.pending.clear();
        }
        result
    }
    fn assemble(&mut self, frame: SampleFrame) -> Result<Option<SampledAct>> {
        if frame.lanes.len() != 10
            || frame.confirmed_at < frame.at
            || frame.lanes.iter().enumerate().any(|(i, l)| {
                l.pin != format!("R{i}")
                    || l.sampled_at != frame.at
                    || l.finalized_at != frame.confirmed_at
                    || l.value.is_none()
                    || !l.faults.is_empty()
            })
        {
            return Err("ACT frame has invalid lanes or sampling violation".into());
        }
        if self.pending.is_empty() {
            if frame.edge != Edge::Rising {
                return Ok(None);
            }
            // Recognize the sourced first-slot fixed bits before collecting addresses.
            for (i, lane) in frame.lanes.iter().enumerate() {
                match self
                    .catalog
                    .lookup(&self.density, "rise1", &format!("R{i}"))?
                {
                    "H" if lane.value != Some(true) => {
                        return Err("unsupported non-ACT row command".into());
                    }
                    "L" if lane.value != Some(false) => {
                        return Err("unsupported non-ACT row command".into());
                    }
                    _ => {}
                }
            }
        } else {
            let previous = self.pending.last().expect("pending ACT");
            let expected_edge = if self.pending.len() == 1 {
                Edge::Falling
            } else {
                Edge::Rising
            };
            if frame.edge != expected_edge
                || frame.at != previous.at.checked_add(self.half_period)?
            {
                return Err("ACT missing, out-of-phase or mistimed CK edge".into());
            }
        }
        self.pending.push(frame);
        if self.pending.len() != 3 {
            return Ok(None);
        }
        let pins = std::array::from_fn(|phase| {
            std::array::from_fn(|pin| {
                if self.pending[phase].lanes[pin].value == Some(true) {
                    Logic::One
                } else {
                    Logic::Zero
                }
            })
        });
        let address = self.catalog.decode_logic(&self.density, pins)?;
        let result = SampledAct {
            address,
            start_rise: self.pending[0].at,
            decode_complete: self.pending[2].at,
            actual_activation: self.pending[2].at,
            confirmed_at: self.pending[2].confirmed_at,
        };
        self.pending.clear();
        Ok(Some(result))
    }
}
