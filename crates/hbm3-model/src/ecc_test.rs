//! ECC engine test wrapper (§6.9.6, Tables 61/62, Figure 77).
//! Vectors are separate from the array. Multi-bit classification needs vendor
//! symbol evidence, supplied through the existing READ outcome interface.
use crate::{
    Result,
    ecc::{ReadOutcome, Severity},
    memory::{Beat, BurstAddress, Metadata, SparseMemory},
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
pub(crate) fn enabled(mr9: Option<u8>) -> bool {
    mr9.is_some_and(|m| m & 4 != 0)
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TestPair {
    pub write: String,
    pub read: Option<String>,
    pub address: BurstAddress,
    pub cw1: bool,
    pub metadata: bool,
}
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub(crate) struct TestState {
    pub pairs: [Option<TestPair>; 2],
    reads: BTreeMap<String, TestPair>,
    vectors: BTreeMap<String, SparseMemory>,
}
impl TestState {
    pub fn enter(&mut self) {
        self.pairs = Default::default();
    }
    pub fn assess(&self, address: BurstAddress, write: bool) -> Result<()> {
        let pair = self.pairs[usize::from(address.pc)].as_ref();
        if write {
            if pair.is_some_and(|p| p.read.is_none()) {
                return Err("ECC test requires one RD after each WR before the next WR".into());
            }
        } else {
            let pair = pair.ok_or("ECC test READ requires a preceding WRITE")?;
            if pair.read.is_some() {
                return Err("ECC test permits only one READ per WRITE".into());
            }
            if pair.address != address {
                return Err(
                    "ECC test WRITE and READ addresses must match; Figure 77 note 1".into(),
                );
            }
        }
        Ok(())
    }
    pub fn accept(&mut self, id: &str, address: BurstAddress, write: bool, mr9: u8) -> Result<()> {
        self.assess(address, write)?;
        if write {
            self.pairs[usize::from(address.pc)] = Some(TestPair {
                write: id.into(),
                read: None,
                address,
                cw1: mr9 & 8 != 0,
                metadata: mr9 & 1 != 0,
            });
            self.vectors.insert(id.into(), SparseMemory::default());
        } else {
            // `assess` admitted the READ, so a test WRITE is pending here.
            let pair = self
                .pairs
                .get_mut(usize::from(address.pc))
                .and_then(Option::as_mut)
                .ok_or("internal: ECC test READ without its WRITE")?;
            pair.read = Some(id.into());
            self.reads.insert(id.into(), pair.clone());
        }
        Ok(())
    }
    fn source<'a>(&'a self, id: &'a str) -> &'a str {
        self.reads.get(id).map_or(id, |p| p.write.as_str())
    }
    pub fn memory(&self, id: &str) -> Result<&SparseMemory> {
        self.vectors
            .get(self.source(id))
            .ok_or("internal: ECC test vector missing".into())
    }
    pub fn memory_mut(&mut self, id: &str) -> Result<&mut SparseMemory> {
        let source = self.source(id).to_owned();
        self.vectors
            .get_mut(&source)
            .ok_or("internal: ECC test vector missing".into())
    }
    pub fn baseline(&self, read: &str) -> Result<Beat> {
        let p = self
            .reads
            .get(read)
            .ok_or("internal: ECC test READ pairing missing")?;
        Ok(Beat {
            value: if p.cw1 { u32::MAX } else { 0 },
            known_mask: u32::MAX,
            metadata: p.metadata.then_some(Metadata {
                value: if p.cw1 { 3 } else { 0 },
                known_mask: 3,
            }),
        })
    }
    pub fn resolve(&self, read: &str, vendor: Option<&ReadOutcome>) -> Result<ReadOutcome> {
        let p = self
            .reads
            .get(read)
            .ok_or("internal: ECC test READ pairing missing")?;
        let input = self.memory(read)?.read(p.address);
        let mut errors = 0;
        let mut known = true;
        for beat in input {
            known &= beat.known_mask == u32::MAX;
            errors +=
                ((if p.cw1 { !beat.value } else { beat.value }) & beat.known_mask).count_ones();
            if p.metadata {
                let md = beat.metadata.unwrap_or_default();
                known &= md.known_mask == 3;
                errors += u32::from((if p.cw1 { !md.value } else { md.value }) & md.known_mask & 3)
                    .count_ones();
            }
        }
        let inferred = if known && errors == 0 {
            Some(Severity::Ne)
        } else if known && errors == 1 {
            Some(Severity::Ces)
        } else {
            None
        };
        if let Some(v) = vendor
            && v.severity != Severity::Unknown
            && (inferred.is_some_and(|s| s != v.severity)
                || v.severity == Severity::Ne && errors != 0
                || v.severity == Severity::Ces && errors > 1)
        {
            return Err(
                "ECC test vendor severity contradicts the received vector; Table 62".into(),
            );
        }
        let severity = inferred
            .or_else(|| vendor.map(|v| v.severity))
            .unwrap_or(Severity::Unknown);
        let baseline = self.baseline(read)?;
        let output = if matches!(severity, Severity::Ces | Severity::Cem) {
            Some([baseline; 8])
        } else if severity == Severity::Ue {
            vendor.and_then(|v| v.output)
        } else {
            None
        };
        if matches!(severity, Severity::Ne | Severity::Ces | Severity::Cem)
            && vendor
                .and_then(|v| v.output)
                .is_some_and(|data| data != [baseline; 8])
        {
            return Err(
                "ECC test correctable output must be CW0 all-zero or CW1 all-one; Table 62".into(),
            );
        }
        Ok(ReadOutcome {
            transfer: read.into(),
            severity,
            output,
            ces_above_threshold: (severity == Severity::Ces).then_some(true),
            source: format!(
                "JESD238B.01 section 6.9.6 Tables 61/62; vector={}; {}",
                p.write,
                vendor.map_or(
                    "NE/CEs inferred from complete vector; multi-bit symbol unknown",
                    |v| v.source.as_str()
                )
            ),
        })
    }
}
