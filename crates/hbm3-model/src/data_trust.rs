//! Value certainty and protocol confidence are separate. Causes travel with
//! stored data and READ output; an overwrite replaces only the selected beat.
use crate::{response::ObligationRef, types::SimTime};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WriteFaultKind {
    Missing,
    Duplicate,
    Mistimed,
    Strobe,
    Sampling,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WriteFault {
    pub obligation: ObligationRef,
    pub kind: WriteFaultKind,
    pub expected_at: SimTime,
    pub detected_at: SimTime,
    pub physical: Option<crate::write_strobe::PhysicalWriteFault>,
    pub sampling: Vec<crate::sampling::SampleReport>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum UnknownCause {
    Uninitialized,
    /// Unknown value supplied at the logical evidence boundary. This does not
    /// assert whether physical X, Z, contention or a sampling fault caused it.
    InputUnknown {
        obligation: Option<ObligationRef>,
    },
    TransferFailure(WriteFault),
    Sampling(crate::sampling::SampleReport),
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
    pub physical_failures: Vec<crate::write_strobe::PhysicalWriteFault>,
}
impl DataEvidence {
    pub fn uninitialized() -> Self {
        Self {
            unknown: vec![UnknownBits {
                mask: u32::MAX,
                cause: UnknownCause::Uninitialized,
            }],
            protocol_failures: vec![],
            physical_failures: vec![],
        }
    }
    pub fn input(
        unknown_mask: u32,
        obligation: Option<ObligationRef>,
        protocol_failures: Vec<WriteFault>,
    ) -> Self {
        Self {
            unknown: if unknown_mask == 0 {
                vec![]
            } else {
                vec![UnknownBits {
                    mask: unknown_mask,
                    cause: UnknownCause::InputUnknown { obligation },
                }]
            },
            protocol_failures,
            physical_failures: vec![],
        }
    }
    pub fn sampled(
        unknown_mask: u32,
        reports: &[crate::sampling::SampleReport],
    ) -> crate::Result<Self> {
        if reports.len() != 32 {
            return Err("sampling evidence must contain all 32 DQ lane reports".into());
        }
        let mut unknown = vec![];
        for (lane, report) in reports.iter().enumerate() {
            let mask = 1u32 << lane;
            let uncertain = report.value.is_none() || !report.faults.is_empty();
            if uncertain != (unknown_mask & mask != 0) {
                return Err("sampling evidence disagrees with input known mask".into());
            }
            if uncertain {
                unknown.push(UnknownBits {
                    mask,
                    cause: UnknownCause::Sampling(report.clone()),
                });
            }
        }
        Ok(Self {
            unknown,
            protocol_failures: vec![],
            physical_failures: vec![],
        })
    }
    pub fn failed(fault: WriteFault) -> Self {
        Self {
            unknown: vec![UnknownBits {
                mask: u32::MAX,
                cause: UnknownCause::TransferFailure(fault.clone()),
            }],
            physical_failures: fault.physical.clone().into_iter().collect(),
            protocol_failures: vec![fault],
        }
    }
}
