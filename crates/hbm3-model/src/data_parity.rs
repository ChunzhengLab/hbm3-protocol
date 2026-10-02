//! DWORD even parity, JESD238B.01 §6.4.2/Table 43. SEV is excluded.
//! Logical input associates historical DBI wire bits with the delayed DPAR UI;
//! The optional metadata in Beat is included only by callers with MD enabled.
use crate::{memory::Beat, pins::Logic};
use serde::{Deserialize, Serialize};
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WriteParityInput {
    pub transfer: String,
    pub index: u8,
    pub value: Logic,
    /// DBI wire bits from the associated data UI, not the later DPAR timestamp.
    #[serde(default)]
    pub dbi: Option<[Logic; 4]>,
}
pub(crate) fn enabled(mr0: u8, write: bool) -> bool {
    mr0 & if write { 0x20 } else { 0x10 } != 0
}
pub fn generate(data: Beat, dbi: Option<[Logic; 4]>) -> Logic {
    if data.known_mask != u32::MAX {
        return Logic::X;
    }
    let mut odd = !data.value.count_ones().is_multiple_of(2);
    if let Some(md) = data.metadata {
        if md.known_mask != 3 || md.value > 3 {
            return Logic::X;
        }
        odd ^= !md.value.count_ones().is_multiple_of(2);
    }
    if let Some(dbi) = dbi {
        for bit in dbi {
            let Some(high) = bit.known() else {
                return Logic::X;
            };
            odd ^= high;
        }
    }
    if odd { Logic::One } else { Logic::Zero }
}
pub(crate) fn mismatch(expected: Logic, received: Logic) -> Logic {
    match (expected.known(), received.known()) {
        (Some(a), Some(b)) => {
            if a != b {
                Logic::One
            } else {
                Logic::Zero
            }
        }
        _ => Logic::X,
    }
}

/// A device output transition at the containing observation timestamp.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DerrOutput {
    pub pc: u8,
    pub value: Logic,
    pub reason: Option<String>,
}
