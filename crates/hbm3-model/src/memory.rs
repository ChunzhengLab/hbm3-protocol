//! Sparse logical BL8 storage: unwritten bits are unknown, independently of their value bits.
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
pub struct Beat {
    pub value: u32,
    pub known_mask: u32,
}
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct SparseMemory {
    bursts: BTreeMap<BurstAddress, [StoredBeat; 8]>,
    default_evidence: Option<DataEvidence>,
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
        self.write_with_evidence(
            addr,
            index,
            beat,
            DataEvidence::input(!beat.known_mask, None, vec![]),
        )
    }
    pub fn read_evidence(&self, addr: BurstAddress) -> [DataEvidence; 8] {
        std::array::from_fn(|i| {
            self.bursts
                .get(&addr)
                .map(|burst| burst[i].evidence.clone())
                .unwrap_or_else(|| {
                    self.default_evidence
                        .clone()
                        .unwrap_or_else(DataEvidence::uninitialized)
                })
        })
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
        let unknown_mask = evidence
            .unknown
            .iter()
            .fold(0, |mask, cause| mask | cause.mask);
        if unknown_mask != !beat.known_mask {
            return Err("data evidence does not cover exactly the unknown value bits".into());
        }
        let default_evidence = &self.default_evidence;
        self.bursts.entry(addr).or_insert_with(|| {
            std::array::from_fn(|_| StoredBeat {
                beat: Beat::default(),
                evidence: default_evidence
                    .clone()
                    .unwrap_or_else(DataEvidence::uninitialized),
            })
        })[index as usize] = StoredBeat {
            beat: Beat {
                value: beat.value & beat.known_mask,
                known_mask: beat.known_mask,
            },
            evidence,
        };
        Ok(())
    }
    pub fn allocated_bursts(&self) -> usize {
        self.bursts.len()
    }
    pub(crate) fn invalidate_for_mbist(&mut self, operation: &str, at: crate::types::SimTime) {
        self.bursts.clear();
        self.default_evidence = Some(DataEvidence::mbist(operation, at));
    }
}
