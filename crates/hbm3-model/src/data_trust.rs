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
    MetadataDisabled,
    EccEngineTest {
        operation: String,
        at: SimTime,
    },
    OnDieEcc {
        operation: String,
        outcome: crate::ecc::EccEvidence,
    },
    /// Unknown value supplied at the logical evidence boundary. This does not
    /// assert whether physical X, Z, contention or a sampling fault caused it.
    InputUnknown {
        obligation: Option<ObligationRef>,
    },
    Ieee1500 {
        instruction: String,
        operation: String,
        at: SimTime,
    },
    TransferFailure(WriteFault),
    Sampling(crate::sampling::SampleReport),
    Mbist {
        operation: String,
        at: SimTime,
    },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UnknownBits {
    pub mask: u32,
    pub cause: UnknownCause,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DataEvidence {
    #[serde(default)]
    pub ecc: Option<crate::ecc::EccEvidence>,
    pub unknown: Vec<UnknownBits>,
    #[serde(default)]
    pub metadata_unknown: Vec<UnknownBits>,
    #[serde(default)]
    pub metadata_samples: Vec<crate::sampling::SampleReport>,
    /// This can be nonempty even when every value bit is known. It must never
    /// be encoded by clearing known_mask or disappear merely as time passes.
    pub protocol_failures: Vec<WriteFault>,
    pub physical_failures: Vec<crate::write_strobe::PhysicalWriteFault>,
}
impl DataEvidence {
    pub(crate) fn set_metadata_unknown(&mut self, mask: u32, cause: UnknownCause) {
        self.metadata_unknown = if mask == 0 {
            vec![]
        } else {
            vec![UnknownBits { mask, cause }]
        };
    }
    pub(crate) fn mbist(operation: &str, at: SimTime) -> Self {
        Self {
            unknown: vec![UnknownBits {
                mask: u32::MAX,
                cause: UnknownCause::Mbist {
                    operation: operation.into(),
                    at,
                },
            }],
            ..Self::default()
        }
    }
    pub(crate) fn ieee1500(instruction: &str, operation: &str, at: SimTime) -> Self {
        Self {
            unknown: vec![UnknownBits {
                mask: u32::MAX,
                cause: UnknownCause::Ieee1500 {
                    instruction: instruction.into(),
                    operation: operation.into(),
                    at,
                },
            }],
            ..Self::default()
        }
    }
    pub fn uninitialized() -> Self {
        Self {
            unknown: vec![UnknownBits {
                mask: u32::MAX,
                cause: UnknownCause::Uninitialized,
            }],
            metadata_unknown: vec![],
            metadata_samples: vec![],
            ecc: None,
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
            metadata_unknown: vec![],
            metadata_samples: vec![],
            ecc: None,
            protocol_failures,
            physical_failures: vec![],
        }
    }
    pub fn sampled(
        unknown_mask: u32,
        reports: &[crate::sampling::SampleReport],
    ) -> crate::Result<Self> {
        if reports.len() != 32 && reports.len() != 36 {
            return Err(
                "sampling evidence requires 32 DQ reports and, when enabled, four DBI reports"
                    .into(),
            );
        }
        let uncertain = |report: &crate::sampling::SampleReport| {
            report.value.is_none() || !report.faults.is_empty()
        };
        let mut unknown = vec![];
        for (lane, report) in reports.iter().take(32).enumerate() {
            let mask = 1u32 << lane;
            let dbi_unknown = reports.get(32 + lane / 8).is_some_and(uncertain);
            if (uncertain(report) || dbi_unknown) != (unknown_mask & mask != 0) {
                return Err("sampling evidence disagrees with input known mask".into());
            }
            if uncertain(report) {
                unknown.push(UnknownBits {
                    mask,
                    cause: UnknownCause::Sampling(report.clone()),
                });
            }
        }
        for (byte, report) in reports.iter().skip(32).enumerate() {
            if uncertain(report) {
                unknown.push(UnknownBits {
                    mask: 0xffu32 << (byte * 8),
                    cause: UnknownCause::Sampling(report.clone()),
                });
            }
        }
        Ok(Self {
            unknown,
            metadata_unknown: vec![],
            metadata_samples: vec![],
            ecc: None,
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
            ..Self::default()
        }
    }
}
