//! JESD238B.01 §6.9.2/6.9.5: visible behavior given an external vendor-engine outcome.
//! No H-matrix, symbol boundary, threshold or fault classification is invented.
use crate::{Result, memory::Beat, pins::Logic};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Severity {
    Ne,
    Ces,
    Cem,
    Ue,
    Unknown,
}

/// Environment evidence, not a controller command or an array write. One
/// result covers the complete BL8 READ and must arrive by its first data UI.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReadOutcome {
    pub transfer: String,
    pub severity: Severity,
    #[serde(default)]
    pub output: Option<[Beat; 8]>,
    /// Whether previous/current ERRCNT > vendor ERRTH (Table 60). None means
    /// the filter result is unknown; it never silently enables CEs reporting.
    #[serde(default)]
    pub ces_above_threshold: Option<bool>,
    pub source: String,
}
impl ReadOutcome {
    pub(crate) fn unavailable(transfer: &str) -> Self {
        Self {
            transfer: transfer.into(),
            severity: Severity::Unknown,
            output: None,
            ces_above_threshold: None,
            source: "vendor ECC outcome not supplied".into(),
        }
    }
    pub fn validate(&self) -> Result<()> {
        if self.transfer.is_empty() || self.source.trim().is_empty() {
            return Err(
                "ECC outcome requires a READ transfer and vendor/environment source".into(),
            );
        }
        if self.severity != Severity::Ces && self.ces_above_threshold.is_some() {
            return Err("ECC threshold result applies only to CEs".into());
        }
        if matches!(self.severity, Severity::Ne | Severity::Unknown) && self.output.is_some() {
            return Err("NE/unknown ECC outcome cannot replace array data".into());
        }
        if let Some(output) = self.output {
            for beat in output {
                if let Some(md) = beat.metadata {
                    md.validate()?;
                }
            }
        }
        Ok(())
    }
    pub(crate) fn beat(&self, index: u8, array: Beat) -> Beat {
        if self.severity == Severity::Ne {
            array
        } else {
            self.output
                .map_or_else(Beat::default, |data| data[index as usize])
        }
    }
    pub(crate) fn evidence(&self) -> EccEvidence {
        EccEvidence {
            severity: self.severity,
            source: self.source.clone(),
            ces_above_threshold: self.ces_above_threshold,
            returned_data: if self.severity == Severity::Ne {
                DataOrigin::Array
            } else if self.output.is_some() {
                DataOrigin::VendorOutcome
            } else {
                DataOrigin::Unknown
            },
        }
    }
    pub(crate) fn reported(&self) -> Severity {
        match (self.severity, self.ces_above_threshold) {
            (Severity::Ces, Some(false)) => Severity::Ne,
            (Severity::Ces, None) => Severity::Unknown,
            _ => self.severity,
        }
    }
    pub(crate) fn pins(&self, index: u8, enabled: bool) -> [Logic; 2] {
        if !enabled {
            return [Logic::Z; 2];
        }
        if index < 4 {
            return [Logic::Zero; 2];
        }
        use Logic::{One, X, Zero};
        match self.reported() {
            Severity::Ne => [Zero, Zero],
            Severity::Ces => [One, Zero],
            Severity::Cem => [One, One],
            Severity::Ue => [Zero, One],
            Severity::Unknown if self.severity == Severity::Ces => [X, Zero],
            Severity::Unknown => [X, X],
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DataOrigin {
    Array,
    VendorOutcome,
    TestBaseline,
    Unknown,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct EccEvidence {
    pub severity: Severity,
    pub source: String,
    pub ces_above_threshold: Option<bool>,
    pub returned_data: DataOrigin,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SeverityOutput {
    pub pc: u8,
    pub index: u8,
    pub enabled: bool,
    pub value: [Logic; 2],
    pub outcome: EccEvidence,
    pub source: String,
}
