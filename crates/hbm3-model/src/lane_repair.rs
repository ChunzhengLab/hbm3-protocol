//! JESD238B.01 section 6.7 and section 13.5.15: interconnect lane remapping.
//! A repair shifts a whole chain by one bump (Tables 45/46/51): the lanes
//! before the broken one stay, every later logical lane moves to the next
//! physical bump, and the chain's last logical lane lands on the redundant
//! bump (RA for the AWORD, RD for a double byte). The broken bump's input
//! buffer is off and its output tri-stated.
use crate::{Result, contracts::FactRef, pins::Logic, types::SimTime};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Table 124 field order by nibble (bits 4n+3:4n): DWORD0 bytes 0-3,
/// AWORD_CA, AWORD_RA (row), DWORD1 bytes 0-3. Fh means no remapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LaneVector(pub [u8; 10]);
const AWORD_CA: usize = 4;
const AWORD_ROW: usize = 5;
impl Default for LaneVector {
    fn default() -> Self {
        Self([0xf; 10])
    }
}
fn dword_field(field: usize) -> Option<(usize, usize)> {
    match field {
        0..=3 => Some((0, field)),
        6..=9 => Some((1, field - 6)),
        _ => None,
    }
}
impl LaneVector {
    /// LSB first, as shifted (Table 124); None if any bit is unknown.
    pub fn from_bits(bits: &[Logic]) -> Result<Option<Self>> {
        if bits.len() != 40 {
            return Err("LANE_REPAIR WDR is 40 bits; Table 124".into());
        }
        let mut fields = [0u8; 10];
        for (i, bit) in bits.iter().enumerate() {
            match bit.known() {
                Some(true) => fields[i / 4] |= 1 << (i % 4),
                Some(false) => {}
                None => return Ok(None),
            }
        }
        Ok(Some(Self(fields)))
    }
    pub fn bits(&self) -> Vec<Logic> {
        (0..40)
            .map(|i| {
                if self.0[i / 4] & (1 << (i % 4)) != 0 {
                    Logic::One
                } else {
                    Logic::Zero
                }
            })
            .collect()
    }
    pub fn repaired_fields(&self) -> usize {
        self.0.iter().filter(|f| **f != 0xf).count()
    }
    /// Table 124 encodings and the single redundant bump per AWORD and per
    /// double byte (sections 6.7.1/6.7.2: the intact byte must be Fh).
    pub fn validate(&self) -> std::result::Result<(), String> {
        for (field, value) in self.0.iter().enumerate() {
            if *value != 0xf && *value > 9 {
                return Err(format!(
                    "LANE_REPAIR field {field} encoding {value:X}h is reserved; Table 124"
                ));
            }
        }
        for (a, b, what) in [
            (AWORD_CA, AWORD_ROW, "AWORD row and column"),
            (0, 1, "DWORD0 bytes 0/1"),
            (2, 3, "DWORD0 bytes 2/3"),
            (6, 7, "DWORD1 bytes 0/1"),
            (8, 9, "DWORD1 bytes 2/3"),
        ] {
            if self.0[a] != 0xf && self.0[b] != 0xf {
                return Err(format!(
                    "{what} share one redundant lane; only one may be remapped (sections 6.7.1/6.7.2)"
                ));
            }
        }
        Ok(())
    }
    /// A hard repair adds its fields; Fh keeps what was fused before.
    pub fn merged(&self, newer: &Self) -> Self {
        Self(std::array::from_fn(|i| {
            if newer.0[i] == 0xf {
                self.0[i]
            } else {
                newer.0[i]
            }
        }))
    }
    /// The chains this vector shifts: (logical lanes, physical bumps ending
    /// with the redundant one, repaired logical index), global pin names.
    fn chains(&self) -> Vec<(Vec<String>, Vec<String>, Option<usize>)> {
        let mut chains = vec![];
        // Table 45: physical order R1, R2, R3, R0, R4..R9, then RA.
        let row: Vec<String> = [1, 2, 3, 0, 4, 5, 6, 7, 8, 9]
            .iter()
            .map(|i| format!("R{i}"))
            .collect();
        // Table 46: C0..C7, APAR, ARFU, then RA.
        let column: Vec<String> = (0..8)
            .map(|i| format!("C{i}"))
            .chain(["APAR".into(), "ARFU".into()])
            .collect();
        let row_index = (self.0[AWORD_ROW] != 0xf)
            .then(|| {
                row.iter()
                    .position(|n| *n == format!("R{}", self.0[AWORD_ROW]))
            })
            .flatten();
        let column_index = (self.0[AWORD_CA] != 0xf).then_some(self.0[AWORD_CA] as usize);
        let with_tail = |lanes: &Vec<String>, tail: &str| {
            let mut bumps = lanes.clone();
            bumps.push(tail.into());
            bumps
        };
        chains.push((row.clone(), with_tail(&row, "RA"), row_index));
        chains.push((column.clone(), with_tail(&column, "RA"), column_index));
        // Table 51: per byte ECC/SEV, DQ x8, DBI, then the double byte's RD.
        for field in (0..4).chain(6..10) {
            let (dword, byte) = dword_field(field).unwrap();
            let global = dword * 4 + byte;
            let head = if byte < 2 {
                format!("ECC{}", dword * 2 + byte)
            } else {
                format!("SEV{}", dword * 2 + byte - 2)
            };
            let lanes: Vec<String> = std::iter::once(head)
                .chain((0..8).map(|i| format!("DQ{}", global * 8 + i)))
                .chain(std::iter::once(format!("DBI{global}")))
                .collect();
            let tail = format!("RD{}", dword * 2 + byte / 2);
            let index = (self.0[field] != 0xf).then_some(self.0[field] as usize);
            chains.push((lanes.clone(), with_tail(&lanes, &tail), index));
        }
        chains
    }
    pub fn mapping(&self) -> LaneMapping {
        let mut input = BTreeMap::new();
        let mut disabled = BTreeSet::new();
        for (lanes, bumps, repaired) in self.chains() {
            for (i, bump) in bumps.iter().enumerate() {
                let logical = match repaired {
                    None => lanes.get(i),
                    Some(k) if i < k => lanes.get(i),
                    Some(k) if i == k => {
                        disabled.insert(bump.clone());
                        None
                    }
                    Some(_) => lanes.get(i - 1),
                };
                if let Some(logical) = logical {
                    input.insert(bump.clone(), logical.clone());
                }
            }
        }
        let output = input.iter().map(|(p, l)| (l.clone(), p.clone())).collect();
        LaneMapping {
            input,
            output,
            disabled,
        }
    }
}
/// Physical bump -> logical lane (inputs) and back (outputs), global names.
/// Bumps that carry no logical lane (an unused RA/RD, a repaired bump) are
/// absent from `input`; repaired bumps are listed in `disabled`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LaneMapping {
    pub input: BTreeMap<String, String>,
    pub output: BTreeMap<String, String>,
    pub disabled: BTreeSet<String>,
}
/// A global DWORD pin as (pseudo channel, name on that PC's bus): DQ0-31,
/// DBI0-3, ECC0-1, SEV0-1 and RD0-1 per PC (section 3; RD per 6.7.2).
pub fn dword_local(global: &str) -> Option<(usize, String)> {
    let split = |prefix: &str, per_pc: usize| {
        global
            .strip_prefix(prefix)
            .and_then(|n| n.parse::<usize>().ok())
            .filter(|i| *i < 2 * per_pc)
            .map(|i| (i / per_pc, format!("{prefix}{}", i % per_pc)))
    };
    split("DQ", 32)
        .or_else(|| split("DBI", 4))
        .or_else(|| split("ECC", 2))
        .or_else(|| split("SEV", 2))
        .or_else(|| split("RD", 2))
}
impl LaneMapping {
    /// One PC's output view: logical -> physical bus names, and the
    /// repaired (tri-stated) bumps.
    pub fn local_output(&self, pc: usize) -> (BTreeMap<String, String>, BTreeSet<String>) {
        let output = self
            .output
            .iter()
            .filter_map(|(logical, physical)| {
                let (lpc, l) = dword_local(logical)?;
                let (ppc, p) = dword_local(physical)?;
                (lpc == pc && ppc == pc).then_some((l, p))
            })
            .collect();
        let disabled = self
            .disabled
            .iter()
            .filter_map(|p| dword_local(p).filter(|(ppc, _)| *ppc == pc).map(|(_, p)| p))
            .collect();
        (output, disabled)
    }
    /// Whether `pin` is an AWORD or DWORD bump this mapping governs.
    pub fn governs(pin: &str) -> bool {
        let numbered = |prefix: &str, count: usize| {
            pin.strip_prefix(prefix)
                .and_then(|n| n.parse::<usize>().ok())
                .is_some_and(|i| i < count)
        };
        matches!(pin, "APAR" | "ARFU" | "RA")
            || numbered("R", 10)
            || numbered("C", 8)
            || numbered("DQ", 64)
            || numbered("DBI", 8)
            || numbered("ECC", 4)
            || numbered("SEV", 4)
            || numbered("RD", 4)
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RepairKind {
    Soft,
    Hard,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PendingRepair {
    pub kind: RepairKind,
    pub vector: LaneVector,
    /// The falling WRCK edge that loaded the vector (Table 134 notes 17/18).
    pub at: SimTime,
    /// The instruction may not be invalidated before this time.
    pub until: SimTime,
    /// The accepted UpdateWR that loaded the vector.
    pub origin: FactRef,
}
/// Per-channel repair state. `hard` is the stored fuse image and survives
/// power-off (section 6.7); a hard vector joins it only once tHLREP has
/// elapsed (section 13.5.15: the wait lets the device permanently store it).
/// `shadow` drives the I/O mapping and is reloaded from `hard` by a chip
/// reset (section 13.5.15); WRST_n leaves both untouched.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LaneRepairState {
    pub hard: LaneVector,
    pub shadow: LaneVector,
    pub pending: Option<PendingRepair>,
    /// A hard repair was programmed: external RESET_n is required before
    /// normal operation (Table 133 note 4, section 13.5.15).
    pub reset_required: bool,
    /// Bumped whenever `shadow` changes, so pin routing can re-resolve.
    pub version: u64,
    /// The WRST_n reset that interrupted a lane repair: the shadow no longer
    /// certifies the routing. A chip reset reloads it from `hard`, which
    /// keeps it unknown only if `hard_unknown` is set.
    pub routing_unknown: Option<FactRef>,
    /// The WRST_n reset that interrupted tHLREP: the fuse image is unknown
    /// and stays so across resets and power cycles (section 6.7).
    pub hard_unknown: Option<FactRef>,
    /// The vector whose tHLREP store that reset cut, kept with
    /// `hard_unknown` until vendor evidence names the resulting fuses.
    #[serde(default)]
    pub hard_interrupted: Option<LaneVector>,
}
impl LaneRepairState {
    pub fn mapping(&self) -> LaneMapping {
        self.shadow.mapping()
    }
    /// The hard repair whose permanent store is still in progress at `at`.
    pub fn hard_in_progress(&self, at: SimTime) -> Option<&PendingRepair> {
        self.pending
            .as_ref()
            .filter(|p| p.kind == RepairKind::Hard && at < p.until)
    }
    /// Retire a repair whose minimum time has elapsed by `at`; a completed
    /// hard vector is then part of the stored fuse image.
    pub(crate) fn settle(&mut self, at: SimTime) {
        if let Some(pending) = self.pending.take_if(|p| p.until <= at)
            && pending.kind == RepairKind::Hard
        {
            self.hard = self.hard.merged(&pending.vector);
        }
    }
    /// WRST_n LOW at `at` before tSLREP/tHLREP elapsed (Table 134 notes
    /// 17/18; Table 106): the reset executes, the repair never completes and
    /// its routing (and, for hard, its fuses) is unknown. Model policy; the
    /// standard does not define the device after the violation.
    pub(crate) fn interrupt(&mut self, at: SimTime, reset: &FactRef) -> Option<PendingRepair> {
        let pending = self.pending.take_if(|p| at < p.until)?;
        self.routing_unknown = Some(reset.clone());
        if pending.kind == RepairKind::Hard {
            self.hard_unknown = Some(reset.clone());
            self.hard_interrupted = Some(pending.vector);
        }
        Some(pending)
    }
    /// Vendor evidence for the fuses a cut hard store left (outside the
    /// standard): each field is either the stored one or the one being
    /// blown. The shadow is untouched: only a chip reset reloads it.
    pub(crate) fn declare_fuses(
        &mut self,
        interrupted_by: &FactRef,
        image: LaneVector,
    ) -> crate::Result<()> {
        if self.hard_unknown.as_ref() != Some(interrupted_by) {
            return Err("no hard lane store was cut by that reset".into());
        }
        let blowing = self
            .hard_interrupted
            .ok_or("the cut hard lane vector is not recorded")?;
        if (0..10).any(|i| image.0[i] != self.hard.0[i] && image.0[i] != blowing.0[i]) {
            return Err("the declared fuse image is neither the stored nor the interrupted vector field by field".into());
        }
        self.hard = image;
        self.hard_unknown = None;
        self.hard_interrupted = None;
        Ok(())
    }
    /// A chip reset copies the fuse image into the shadow (section 13.5.15).
    pub(crate) fn reload_shadow(&mut self) {
        let hard = self.hard;
        self.set_shadow(hard);
        self.routing_unknown = self.hard_unknown.clone();
    }
    pub(crate) fn set_shadow(&mut self, shadow: LaneVector) {
        if self.shadow != shadow {
            self.shadow = shadow;
            self.version += 1;
        }
    }
}
