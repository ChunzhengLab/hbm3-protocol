//! JESD238B.01 section 6.6: temperature-compensated refresh reporting
//! (TEMP[1:0], Table 44) and the catastrophic sensor output (CATTRIP).
//! Temperatures are never computed: a refresh band or a catastrophic trip
//! enters only as explicit external evidence with its source.
use crate::{pins::Logic, types::SimTime};
use serde::{Deserialize, Serialize};

/// Table 44 refresh rates. The trip points are vendor specific; the
/// reserved code 10 is not a band.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum RefreshBand {
    /// TEMP 00: 1 x tREFI.
    Base,
    /// TEMP 01: 0.5 x tREFI.
    Double,
    /// TEMP 11: 0.25 x tREFI.
    Quadruple,
}
impl RefreshBand {
    /// Refreshes owed per base tREFI.
    pub fn multiplier(self) -> u64 {
        match self {
            Self::Base => 1,
            Self::Double => 2,
            Self::Quadruple => 4,
        }
    }
    /// Gray-coded TEMP[1:0] (Table 44), as [TEMP1, TEMP0].
    pub fn temp_code(self) -> [Logic; 2] {
        match self {
            Self::Base => [Logic::Zero, Logic::Zero],
            Self::Double => [Logic::Zero, Logic::One],
            Self::Quadruple => [Logic::One, Logic::One],
        }
    }
}
/// Device-level external evidence (the hottest die of the stack decides the
/// band, section 6.6.1; any die can trip CATTRIP, section 6.6.2).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ThermalEvidence {
    RefreshBand { band: RefreshBand, source: String },
    CattripSensorTrip,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ThermalPin {
    Temp0,
    Temp1,
    Cattrip,
}
/// One output change at the time it takes effect.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ThermalOutput {
    pub at: SimTime,
    pub pin: ThermalPin,
    pub value: Logic,
}
