//! Value certainty and protocol confidence are separate. Causes travel with
//! stored data and READ output; an overwrite replaces only the selected beat.
use crate::{response::ObligationRef, types::SimTime};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WriteFaultKind {
    Missing,
    Duplicate,
    Mistimed,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WriteFault {
    pub obligation: ObligationRef,
    pub kind: WriteFaultKind,
    pub expected_at: SimTime,
    pub detected_at: SimTime,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum UnknownCause {
    Uninitialized,
    /// Unknown value supplied at the logical evidence boundary. This does not
    /// assert whether physical X, Z, contention or a sampling fault caused it.
    InputUnknown { obligation: Option<ObligationRef> },
    TransferFailure(WriteFault),
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UnknownBits {
    pub mask: u32,
    pub cause: UnknownCause,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DataEvidence {
    pub unknown: Vec<UnknownBits>,
    /// This can be nonempty even when every value bit is known. It must never
    /// be encoded by clearing known_mask or disappear merely as time passes.
    pub protocol_failures: Vec<WriteFault>,
}
impl DataEvidence {
    pub fn uninitialized() -> Self {
        Self {
            unknown: vec![UnknownBits { mask: u32::MAX, cause: UnknownCause::Uninitialized }],
            protocol_failures: vec![],
        }
    }
    pub fn input(unknown_mask: u32, obligation: Option<ObligationRef>, protocol_failures: Vec<WriteFault>) -> Self {
        Self {
            unknown: if unknown_mask == 0 { vec![] } else {
                vec![UnknownBits { mask: unknown_mask, cause: UnknownCause::InputUnknown { obligation } }]
            },
            protocol_failures,
        }
    }
    pub fn failed(fault: WriteFault) -> Self {
        Self {
            unknown: vec![UnknownBits { mask: u32::MAX, cause: UnknownCause::TransferFailure(fault.clone()) }],
            protocol_failures: vec![fault],
        }
    }
}
