//! Sparse logical BL8 storage: unwritten bits are unknown, independently of their value bits.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::{Result, act::Catalog, data_trust::DataEvidence, types::Address};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct BurstAddress {
    pub channel: u16,
    pub pc: u8,
    pub sid: u8,
    pub bank: u8,
    pub row: u32,
    pub column: u8,
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Metadata {
    pub value: u8,
    pub known_mask: u8,
}
impl Metadata {
    pub fn validate(self) -> Result<()> {
        if self.value > 3 || self.known_mask > 3 {
            return Err("metadata requires exactly two bits per UI".into());
        }
        Ok(())
    }
    pub fn logic(self) -> [crate::pins::Logic; 2] {
        std::array::from_fn(|i| {
            if self.known_mask & (1 << i) == 0 {
                crate::pins::Logic::X
            } else if self.value & (1 << i) != 0 {
                crate::pins::Logic::One
            } else {
                crate::pins::Logic::Zero
            }
        })
    }
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Beat {
    /// User metadata on ECC pins, not on-die check bits (§6.9.2).
    /// None represents an observation with the MD interface disabled.
    #[serde(default)]
    pub metadata: Option<Metadata>,
    pub value: u32,
    pub known_mask: u32,
}
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct SparseMemory {
    bursts: BTreeMap<BurstAddress, [StoredBeat; 8]>,
    default_evidence: Option<DataEvidence>,
    /// Row groups whose content a row repair left without evidence; later
    /// in time wins. A whole-memory invalidation clears them.
    #[serde(default)]
    row_unknown: Vec<(RowMask, DataEvidence)>,
}
/// Rows of one bank whose non-ignored bits equal `row` (PPR_RA, Table 120).
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RowMask {
    pub pc: u8,
    pub sid: u8,
    pub bank: u8,
    pub row: u32,
    pub ignored: u16,
}
impl RowMask {
    fn contains(&self, a: &BurstAddress) -> bool {
        a.pc == self.pc
            && a.sid == self.sid
            && a.bank == self.bank
            && (a.row ^ self.row) & !u32::from(self.ignored) == 0
    }
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct StoredBeat {
    beat: Beat,
    evidence: DataEvidence,
}
impl Default for StoredBeat {
    fn default() -> Self {
        Self {
            beat: Beat::default(),
            evidence: DataEvidence::uninitialized(),
        }
    }
}
impl BurstAddress {
    pub fn validate(self, catalog: &Catalog, code: &str) -> Result<()> {
        catalog.validate_address(
            code,
            Address {
                channel: self.channel,
                pc: self.pc,
                sid: self.sid,
                bank: self.bank,
                row: self.row,
            },
        )?;
        if self.column >= 32 {
            return Err("CA must be in 0..32; beat index is separate".into());
        }
        Ok(())
    }
}
impl SparseMemory {
    pub fn read(&self, addr: BurstAddress) -> [Beat; 8] {
        self.bursts
            .get(&addr)
            .map(|burst| std::array::from_fn(|i| burst[i].beat))
            .unwrap_or_default()
    }
    pub fn write_beat(&mut self, addr: BurstAddress, index: u8, beat: Beat) -> Result<()> {
        let mut evidence = DataEvidence::input(!beat.known_mask, None, vec![]);
        if let Some(md) = beat.metadata {
            evidence.set_metadata_unknown(
                u32::from(!md.known_mask & 3),
                crate::data_trust::UnknownCause::InputUnknown { obligation: None },
            );
        }
        self.write_with_evidence(addr, index, beat, evidence)
    }
    pub fn read_evidence(&self, addr: BurstAddress) -> [DataEvidence; 8] {
        std::array::from_fn(|i| {
            self.bursts
                .get(&addr)
                .map(|burst| burst[i].evidence.clone())
                .unwrap_or_else(|| self.fallback(&addr))
        })
    }
    fn fallback(&self, addr: &BurstAddress) -> DataEvidence {
        self.row_unknown
            .iter()
            .rev()
            .find(|(mask, _)| mask.contains(addr))
            .map(|(_, e)| e.clone())
            .or_else(|| self.default_evidence.clone())
            .unwrap_or_else(DataEvidence::uninitialized)
    }
    /// A row repair (section 13.5.5) leaves these rows' content unknown.
    pub(crate) fn invalidate_rows(
        &mut self,
        mask: RowMask,
        instruction: &str,
        operation: &str,
        at: crate::types::SimTime,
    ) {
        self.bursts.retain(|a, _| !mask.contains(a));
        self.row_unknown
            .push((mask, DataEvidence::ieee1500(instruction, operation, at)));
    }
    /// A full logical beat overwrite is the data recovery boundary. It replaces
    /// prior causes only for this beat; it cannot repair protocol ledger facts.
    pub fn write_with_evidence(
        &mut self,
        addr: BurstAddress,
        index: u8,
        beat: Beat,
        evidence: DataEvidence,
    ) -> Result<()> {
        if index >= 8 {
            return Err("BL8 beat index outside 0..8".into());
        }
        if let Some(md) = beat.metadata {
            md.validate()?;
        }
        let metadata_unknown = evidence
            .metadata_unknown
            .iter()
            .fold(0, |mask, cause| mask | cause.mask);
        if !evidence.metadata_unknown.is_empty()
            && metadata_unknown != u32::from(beat.metadata.map_or(3, |m| !m.known_mask & 3))
        {
            return Err("metadata evidence disagrees with known mask".into());
        }
        let unknown_mask = evidence
            .unknown
            .iter()
            .fold(0, |mask, cause| mask | cause.mask);
        if unknown_mask != !beat.known_mask {
            return Err("data evidence does not cover exactly the unknown value bits".into());
        }
        let fallback = self.fallback(&addr);
        self.bursts.entry(addr).or_insert_with(|| {
            std::array::from_fn(|_| StoredBeat {
                beat: Beat::default(),
                evidence: fallback.clone(),
            })
        })[index as usize] = StoredBeat {
            beat: Beat {
                value: beat.value & beat.known_mask,
                known_mask: beat.known_mask,
                metadata: beat.metadata.map(|m| Metadata {
                    value: m.value & m.known_mask,
                    known_mask: m.known_mask,
                }),
            },
            evidence,
        };
        Ok(())
    }
    pub(crate) fn contains(&self, addr: BurstAddress) -> bool {
        self.bursts.contains_key(&addr)
    }
    pub fn allocated_bursts(&self) -> usize {
        self.bursts.len()
    }
    pub(crate) fn invalidate_for_ieee1500(
        &mut self,
        instruction: &str,
        operation: &str,
        at: crate::types::SimTime,
    ) {
        self.bursts.clear();
        self.row_unknown.clear();
        self.default_evidence = Some(DataEvidence::ieee1500(instruction, operation, at));
    }
    pub(crate) fn invalidate_for_ecc_test(&mut self, operation: &str, at: crate::types::SimTime) {
        self.bursts.clear();
        self.row_unknown.clear();
        self.default_evidence = Some(DataEvidence {
            unknown: vec![crate::data_trust::UnknownBits {
                mask: u32::MAX,
                cause: crate::data_trust::UnknownCause::EccEngineTest {
                    operation: operation.into(),
                    at,
                },
            }],
            ..Default::default()
        });
    }
    pub(crate) fn invalidate_for_mbist(&mut self, operation: &str, at: crate::types::SimTime) {
        self.bursts.clear();
        self.row_unknown.clear();
        self.default_evidence = Some(DataEvidence::mbist(operation, at));
    }
}
