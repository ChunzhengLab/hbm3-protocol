//! Supported digital mode registers, Tables 10–17. Optional vendor ranges remain profile work.
use crate::{
    Result,
    config::{Timing, ValidatedConfig},
};
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ModeRegisters {
    values: [Option<u8>; 16],
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RegisterFailure {
    UnsupportedMode,
    UnimplementedRegister,
    ReservedEncoding,
    BelowMinimum,
}
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RegisterViolation {
    pub address: u8,
    pub value: u8,
    pub kind: RegisterFailure,
    pub minimum_fs: Option<u64>,
    pub detail: String,
}
impl ModeRegisters {
    pub fn reset() -> Self {
        let mut values = [None; 16];
        values[0] = Some(4);
        values[6] = Some(0x12);
        Self { values }
    }
    pub fn preinitialized(config: &ValidatedConfig) -> Self {
        let mut values = [None; 16];
        values[0] = Some(
            4 | if config.raw().features.iter().any(|f| f == "write_dbi") {
                2
            } else {
                0
            } | if config.raw().features.iter().any(|f| f == "read_dbi") {
                1
            } else {
                0
            } | if config.raw().ca_parity.is_some() {
                0x40
            } else {
                0
            },
        );
        values[1] = Some(config.raw().write_latency.value as u8);
        values[2] = Some(config.raw().read_latency.value as u8);
        if let Some(ap) = &config.raw().auto_precharge {
            values[3] = Some(ap.wr_cycles as u8);
            values[4] = Some(ap.ras_cycles as u8);
            values[5] = Some(ap.rtp_cycles as u8);
        }
        values[6] = Some(0x12);
        Self { values }
    }
    pub fn read(&self, address: u8) -> Result<Option<u8>> {
        self.values
            .get(address as usize)
            .copied()
            .ok_or("mode register address out of range".into())
    }
    pub fn write(&mut self, address: u8, value: u8, config: &ValidatedConfig) -> Result<()> {
        let (next, violation) = self.prepare_write(address, value, config)?;
        if let Some(v) = violation {
            return Err(v.detail);
        }
        *self = next;
        Ok(())
    }
    pub fn prepare_write(
        &self,
        address: u8,
        value: u8,
        config: &ValidatedConfig,
    ) -> Result<(Self, Option<RegisterViolation>)> {
        let violation = Self::assess_write(address, value, config)?;
        let mut next = self.clone();
        if violation.is_none() {
            next.values[address as usize] = Some(value);
        }
        Ok((next, violation))
    }
    fn assess_write(
        address: u8,
        value: u8,
        config: &ValidatedConfig,
    ) -> Result<Option<RegisterViolation>> {
        use RegisterFailure::*;
        let issue = |kind, detail: &str, minimum_fs| {
            Ok(Some(RegisterViolation {
                address,
                value,
                kind,
                minimum_fs,
                detail: detail.into(),
            }))
        };
        match address {
            0 => {
                let supported =
                    4 | if config.raw().features.iter().any(|f| f == "write_dbi") {
                        2
                    } else {
                        0
                    } | if config.raw().features.iter().any(|f| f == "read_dbi") {
                        1
                    } else {
                        0
                    } | if config.raw().ca_parity.is_some() {
                        0x40
                    } else {
                        0
                    };
                if value & !supported != 0 {
                    return issue(
                        UnsupportedMode,
                        "MR0 requested unsupported parity/DBI/test mode or RFU",
                        None,
                    );
                }
            }
            1 => {
                if !(4..=19).contains(&value) {
                    return issue(
                        ReservedEncoding,
                        "MR1 WL reserved or parity latency unsupported",
                        None,
                    );
                }
            }
            2 => {
                if !(4..=90).contains(&value) {
                    return issue(ReservedEncoding, "MR2 RL reserved", None);
                }
            }
            3 | 4 => {
                if !(4..=63).contains(&value) {
                    return issue(ReservedEncoding, "MR3/MR4 reserved encoding", None);
                }
                let bound = config
                    .timing(if address == 3 {
                        Timing::Wr
                    } else {
                        Timing::Ras
                    })?
                    .0;
                if u64::from(value)
                    .checked_mul(config.raw().ck_period_fs)
                    .ok_or("MR duration overflow")?
                    < bound
                {
                    return issue(BelowMinimum, "MR WR/RAS below AC minimum", Some(bound));
                }
            }
            5 => {
                if !(2..=15).contains(&value) {
                    return issue(ReservedEncoding, "MR5 RTP reserved/RFU encoding", None);
                }
                if u64::from(value)
                    .checked_mul(config.raw().ck_period_fs)
                    .ok_or("MR duration overflow")?
                    < config.timing(Timing::Rtp)?.0
                {
                    return issue(
                        BelowMinimum,
                        "MR5 RTP below AC minimum",
                        Some(config.timing(Timing::Rtp)?.0),
                    );
                }
            }
            6 => {
                if value & 0xc0 != 0 || (value >> 3) & 7 > 3 || value & 7 > 3 {
                    return issue(
                        ReservedEncoding,
                        "MR6 driver strength reserved/RFU encoding",
                        None,
                    );
                }
            }
            _ => return issue(UnimplementedRegister, "mode register not implemented", None),
        }
        Ok(None)
    }
    pub fn cycles(&self, address: u8) -> Result<u64> {
        self.read(address)?
            .map(u64::from)
            .ok_or("mode register uninitialized".into())
    }
}
