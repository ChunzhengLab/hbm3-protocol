use crate::{Result, types::Address};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
pub const SOURCE_HASH: &str = "0466bf0da37abff8c82e25cbdfff4ff9e1b5e61a4a1fd16fac010a3ff3aae4c7";
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Profile {
    pub density_code: String,
    pub row_bits: u8,
    pub sid_bits: u8,
    pub bank_bits: u8,
    pub invalid_row_top2: Vec<String>,
    pub invalid_sid_values: Vec<u8>,
}
#[derive(Debug, Clone, Deserialize, Serialize)]
struct Mapping {
    phase: String,
    pin: String,
    kind: String,
    value: String,
    required_dimension: Option<String>,
    minimum_bits: Option<u8>,
    fallback: Option<String>,
}
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Catalog {
    standard: String,
    source_sha256: String,
    pub profiles: Vec<Profile>,
    pin_mapping: Vec<Mapping>,
}
impl Catalog {
    pub fn embedded() -> Result<Self> {
        let c: Self = serde_json::from_str(include_str!("../../../spec-data/jesd238b01/act.json"))
            .map_err(|e| e.to_string())?;
        if c.standard != "JESD238B.01"
            || c.source_sha256 != SOURCE_HASH
            || c.profiles.len() != 16
            || c.pin_mapping.len() != 30
        {
            return Err("invalid ACT source identity or coverage".into());
        }
        let codes: BTreeSet<_> = c.profiles.iter().map(|p| &p.density_code).collect();
        if codes.len() != 16 {
            return Err("duplicate density codes".into());
        }
        for p in &c.profiles {
            if !(13..=15).contains(&p.row_bits) || p.sid_bits > 2 || p.bank_bits != 4 {
                return Err("unsupported geometry".into());
            }
            for phase in ["rise1", "fall1", "rise2"] {
                for pin in 0..10 {
                    c.lookup(&p.density_code, phase, &format!("R{pin}"))?;
                }
            }
        }
        Ok(c)
    }
    pub fn profile(&self, code: &str) -> Result<&Profile> {
        self.profiles
            .iter()
            .find(|p| p.density_code == code)
            .ok_or_else(|| format!("unknown density code {code}"))
    }
    pub fn lookup(&self, code: &str, phase: &str, pin: &str) -> Result<&str> {
        let p = self.profile(code)?;
        let entries: Vec<_> = self
            .pin_mapping
            .iter()
            .filter(|m| m.phase == phase && m.pin == pin)
            .collect();
        if entries.len() != 1 {
            return Err(format!("missing or duplicate slot {phase}/{pin}"));
        }
        let m = entries[0];
        match m.kind.as_str() {
            "fixed_level" | "field" | "valid_level" => Ok(&m.value),
            "conditional_field" => {
                let bits = match m.required_dimension.as_deref() {
                    Some("row_bits") => p.row_bits,
                    Some("sid_bits") => p.sid_bits,
                    _ => return Err("invalid conditional dimension".into()),
                };
                if bits >= m.minimum_bits.ok_or("missing minimum_bits")? {
                    Ok(&m.value)
                } else {
                    m.fallback.as_deref().ok_or("missing fallback".into())
                }
            }
            _ => Err(format!("unknown mapping kind {}", m.kind)),
        }
    }
    pub fn validate_address(&self, code: &str, a: Address) -> Result<()> {
        let p = self.profile(code)?;
        if a.channel != 0
            || a.pc > 1
            || a.bank >= 16
            || u32::from(a.sid) >= (1u32 << p.sid_bits)
            || a.row >= (1u32 << p.row_bits)
        {
            return Err("address outside M0 geometry (one channel)".into());
        }
        if p.invalid_row_top2
            .iter()
            .any(|v| u32::from_str_radix(v, 2).ok() == Some(a.row >> (p.row_bits - 2)))
            || p.invalid_sid_values.contains(&a.sid)
        {
            return Err("Table 4 forbidden address combination".into());
        }
        Ok(())
    }
    /// Boolean pins guarantee legal H/L for V. V defaults to L when encoding.
    pub fn encode(&self, code: &str, a: Address) -> Result<[[bool; 10]; 3]> {
        self.validate_address(code, a)?;
        let mut out = [[false; 10]; 3];
        for (i, phase) in ["rise1", "fall1", "rise2"].iter().enumerate() {
            for (pin, output) in out[i].iter_mut().enumerate() {
                let field = self.lookup(code, phase, &format!("R{pin}"))?;
                *output = match field {
                    "H" => true,
                    "L" | "V" => false,
                    "PC" => a.pc != 0,
                    _ => {
                        let (value, bit) = field_bit(field, a)?;
                        value & (1 << bit) != 0
                    }
                };
            }
        }
        Ok(out)
    }
    /// V means either known binary level, never X or Z.
    pub fn decode_logic(&self, code: &str, pins: [[crate::pins::Logic; 10]; 3]) -> Result<Address> {
        let mut binary = [[false; 10]; 3];
        for (phase, row) in pins.iter().enumerate() {
            for (pin, value) in row.iter().enumerate() {
                binary[phase][pin] = value.known().ok_or_else(|| {
                    format!("ACT unknown electrical level at phase {phase}/R{pin}: {value:?}")
                })?;
            }
        }
        self.decode(code, binary)
    }
    pub fn decode(&self, code: &str, pins: [[bool; 10]; 3]) -> Result<Address> {
        let mut a = Address {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            row: 0,
        };
        for (i, phase) in ["rise1", "fall1", "rise2"].iter().enumerate() {
            for (pin, &bit) in pins[i].iter().enumerate() {
                let f = self.lookup(code, phase, &format!("R{pin}"))?;
                match f {
                    "H" | "L" if bit != (f == "H") => {
                        return Err(format!("ACT fixed-level mismatch {phase}/R{pin}"));
                    }
                    "H" | "L" | "V" => {}
                    "PC" => a.pc = u8::from(bit),
                    _ => {
                        let (_, n) = field_bit(f, a)?;
                        if bit {
                            if f.starts_with("RA") {
                                a.row |= 1 << n;
                            } else if f.starts_with("BA") {
                                a.bank |= 1 << n;
                            } else {
                                a.sid |= 1 << n;
                            }
                        }
                    }
                }
            }
        }
        self.validate_address(code, a)?;
        Ok(a)
    }
}
fn field_bit(field: &str, a: Address) -> Result<(u32, u32)> {
    for (prefix, value, max) in [
        ("RA", a.row, 14),
        ("BA", u32::from(a.bank), 3),
        ("SID", u32::from(a.sid), 1),
    ] {
        if let Some(s) = field.strip_prefix(prefix) {
            let bit = s.parse::<u32>().map_err(|_| "invalid field index")?;
            if bit > max {
                return Err("field index out of range".into());
            }
            return Ok((value, bit));
        }
    }
    Err(format!("unknown ACT field {field}"))
}
