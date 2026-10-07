//! DEVICE_ID fields, JESD238B.01 §13.5.11, Table 120.
use crate::{
    Result,
    config::{Evidence, EvidenceKind, ProfileKind},
    pins::Logic,
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RfmParameters {
    pub initial_threshold: u8,
    pub maximum_multiplier: u8,
    pub decrement_half: bool,
}
impl RfmParameters {
    fn encoded(&self) -> Result<u64> {
        if !(32..=80).contains(&self.initial_threshold)
            || !(self.initial_threshold - 32).is_multiple_of(8)
            || !(3..=6).contains(&self.maximum_multiplier)
        {
            return Err("reserved DEVICE_ID RAA threshold encoding; Table 120".into());
        }
        Ok(u64::from((self.initial_threshold - 32) / 8)
            | (u64::from(self.maximum_multiplier - 3) << 3)
            | (u64::from(self.decrement_half) << 5))
    }
}
/// Declared device characteristics, not implementation feature switches.
/// Unspecified vendor fields are unknown. A synthetic declaration is not a
/// validated vendor operating profile or evidence of an implemented RFM engine.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DeviceIdentity {
    pub evidence: Evidence,
    pub model_part_number: Option<u8>,
    pub manufacturer_id: Option<u8>,
    pub serial_number: Option<u64>,
    pub manufacturing_year: Option<u16>,
    pub manufacturing_week: Option<u8>,
    pub rfm: Option<bool>,
    pub arfm: Option<bool>,
    /// Default, A, B and C, respectively.
    #[serde(default)]
    pub rfm_levels: [Option<RfmParameters>; 4],
    pub ppr_ignored_row_bits: Option<u16>,
    pub shared_repair_resources: Option<bool>,
}
impl DeviceIdentity {
    pub(crate) fn validate(&self, kind: ProfileKind) -> Result<()> {
        if self.evidence.document.trim().is_empty()
            || self.evidence.locator.trim().is_empty()
            || (kind == ProfileKind::Device && self.evidence.kind != EvidenceKind::Vendor)
        {
            return Err("DEVICE_ID declarations require concrete evidence; device profiles require vendor evidence".into());
        }
        if self
            .manufacturer_id
            .is_some_and(|v| ![1, 6, 12, 15].contains(&v))
        {
            return Err("reserved DEVICE_ID manufacturer; Table 120".into());
        }
        if self
            .manufacturing_year
            .is_some_and(|v| !(2020..=2275).contains(&v))
            || self.ppr_ignored_row_bits.is_some_and(|v| v > 0x7fff)
        {
            return Err("DEVICE_ID field does not fit Table 120 encoding".into());
        }
        for level in self.rfm_levels.iter().flatten() {
            level.encoded()?;
        }
        Ok(())
    }
}
fn field(bits: &mut [Logic], start: usize, width: usize, value: Option<u64>) {
    if let Some(value) = value {
        for bit in 0..width {
            bits[start + bit] = if value & (1 << bit) == 0 {
                Logic::Zero
            } else {
                Logic::One
            };
        }
    }
}
/// Writes the CHANNEL_AVAILABLE field (bits 8..24) of a DEVICE_ID image.
pub(crate) fn set_channel_available(bits: &mut [Logic], mask: u16) {
    if bits.len() >= 24 {
        field(bits, 8, 16, Some(u64::from(mask)));
    }
}
pub(crate) fn bits(density: u8, identity: Option<&DeviceIdentity>) -> Vec<Logic> {
    let mut out = vec![Logic::X; 160];
    // Availability is model topology, not a fabricated manufacturer's
    // value: channel a until the wrapper learns its channel and stack.
    field(&mut out, 8, 16, Some(1));
    field(&mut out, 24, 4, Some(u64::from(density)));
    field(&mut out, 153, 1, Some(0));
    field(&mut out, 155, 5, Some(0));
    if let Some(id) = identity {
        field(&mut out, 0, 8, id.model_part_number.map(u64::from));
        field(&mut out, 28, 4, id.manufacturer_id.map(u64::from));
        field(&mut out, 32, 64, id.serial_number);
        field(&mut out, 96, 8, id.manufacturing_week.map(u64::from));
        field(
            &mut out,
            104,
            8,
            id.manufacturing_year.map(|v| u64::from(v - 2020)),
        );
        field(&mut out, 112, 1, id.rfm.map(u64::from));
        field(&mut out, 113, 1, id.arfm.map(u64::from));
        for (level, parameters) in id.rfm_levels.iter().enumerate() {
            field(
                &mut out,
                114 + 6 * level,
                6,
                parameters
                    .as_ref()
                    .map(|p| p.encoded().expect("validated DEVICE_ID thresholds")),
            );
        }
        field(&mut out, 138, 15, id.ppr_ignored_row_bits.map(u64::from));
        field(&mut out, 154, 1, id.shared_repair_resources.map(u64::from));
    }
    out
}
