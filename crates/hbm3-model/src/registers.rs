//! Supported digital mode registers, Tables 10–17. Optional vendor ranges remain profile work.
use crate::{
    Result,
    config::{Timing, ValidatedConfig},
};
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ModeRegisters {
    values: [Option<u8>; 16],
    programming: [Option<ProgrammingEvent>; 16],
    /// Bits holding a placeholder after reset: the table gives them no
    /// default (section 5), so a dump reads X until the register is written.
    #[serde(default)]
    reset_unknown: [u8; 16],
}
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ProgrammingEvent {
    pub operation: String,
    pub start: crate::types::SimTime,
    pub applied_at: crate::types::SimTime,
}
/// One simultaneous IEEE1500 register update, observed by physical consumers.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct WrapperModeUpdate {
    pub before: [Option<u8>; 16],
    pub after: [Option<u8>; 16],
    pub update_delay_fs: u64,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RegisterFailure {
    UnsupportedMode,
    UnimplementedRegister,
    ReservedEncoding,
    BelowMinimum,
    /// Outside the speed-bin range declared for the current tCK.
    OutsideSpeedBin,
    /// No speed-bin range declared for the current (non-profile) tCK.
    UndeclaredSpeedBin,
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
    pub(crate) fn values(&self) -> [Option<u8>; 16] {
        self.values
    }
    pub(crate) fn bind_programming(
        &mut self,
        address: u8,
        operation: &str,
        start: u64,
        applied_at: u64,
    ) {
        self.programming[address as usize] = Some(ProgrammingEvent {
            operation: operation.into(),
            start: crate::types::SimTime(start),
            applied_at: crate::types::SimTime(applied_at),
        });
    }
    pub(crate) fn column_parameters(
        &self,
        config: &ValidatedConfig,
    ) -> Vec<crate::contracts::ParameterBinding> {
        use crate::{
            config::Unit,
            contracts::{ParameterBinding, ParameterOrigin},
        };
        let raw = config.raw();
        [
            (
                "PL",
                1,
                "data_parity.latency",
                raw.data_parity.as_ref().map(|p| &p.latency.evidence),
            ),
            ("MR0", 0, "features", None),
            ("MD", 9, "features.metadata", None),
            ("SEVR", 9, "features.on_die_ecc", None),
            ("ECCTM", 9, "features.ecc_engine_test", None),
            ("ECCVEC", 9, "features.ecc_engine_test", None),
            (
                "ECSREF",
                9,
                "ecs.initial_modes",
                raw.ecs.as_ref().map(|ecs| &ecs.initial_modes.evidence),
            ),
            (
                "ECSSRF",
                9,
                "ecs.initial_modes",
                raw.ecs.as_ref().map(|ecs| &ecs.initial_modes.evidence),
            ),
            (
                "ECSCEM",
                9,
                "ecs.initial_modes",
                raw.ecs.as_ref().map(|ecs| &ecs.initial_modes.evidence),
            ),
            ("ECSRES", 9, "ecs", None),
            ("ECSLOG", 8, "ecs", None),
            ("WL", 1, "write_latency", Some(&raw.write_latency.evidence)),
            ("RL", 2, "read_latency", Some(&raw.read_latency.evidence)),
            ("WR", 3, "auto_precharge.wr_cycles", None),
            ("RAS", 4, "auto_precharge.ras_cycles", None),
            ("RTP", 5, "auto_precharge.rtp_cycles", None),
        ]
        .into_iter()
        .filter_map(|(name, address, field, evidence)| {
            if name.starts_with("ECS") && raw.ecs.is_none() {
                return None;
            }
            let encoded = self.values[address as usize]?;
            let programming = self.programming[address as usize].clone();
            Some(ParameterBinding {
                name: name.into(),
                value: if name == "PL" {
                    self.parity_latency().ok()?
                } else if name == "ECCTM" {
                    u64::from((encoded >> 2) & 1)
                } else if name == "ECCVEC" {
                    u64::from((encoded >> 3) & 1)
                } else if matches!(name, "ECSREF" | "ECSSRF" | "ECSCEM" | "ECSRES" | "ECSLOG") {
                    let bit = match name {
                        "ECSREF" => 4,
                        "ECSSRF" => 5,
                        "ECSCEM" => 6,
                        "ECSRES" => 7,
                        _ => 2,
                    };
                    u64::from((encoded >> bit) & 1)
                } else if name == "SEVR" {
                    u64::from((encoded >> 1) & 1)
                } else if name == "MD" {
                    u64::from(encoded & 1)
                } else {
                    self.cycles(address).ok()?
                },
                unit: if matches!(
                    name,
                    "MR0"
                        | "MD"
                        | "SEVR"
                        | "ECCTM"
                        | "ECCVEC"
                        | "ECSREF"
                        | "ECSSRF"
                        | "ECSCEM"
                        | "ECSRES"
                        | "ECSLOG"
                ) {
                    Unit::Encoding
                } else {
                    Unit::CkCycles
                },
                origin: ParameterOrigin::ModeRegister {
                    address,
                    encoded,
                    initial_profile_field: programming.is_none().then(|| field.into()),
                    initial_evidence: if programming.is_none() {
                        evidence.cloned()
                    } else {
                        None
                    },
                    programming,
                },
            })
        })
        .collect()
    }
    /// Defined fields in Tables 10–27. Vendor MR10/12 remain unknown;
    /// MR13 is wholly RFU. Optional ARFM bits follow declared DEVICE_ID.
    pub(crate) fn defined_mask(address: usize, config: &ValidatedConfig) -> u8 {
        match address {
            0 => 0xf7,
            1..=4 | 9 | 11 => 0xff,
            5 => 0x0f,
            6 => 0x3f,
            7 => 0xbb,
            8 => {
                if config
                    .raw()
                    .device_identity
                    .as_ref()
                    .is_some_and(|id| id.arfm == Some(false))
                {
                    0x0f
                } else {
                    0x3f
                }
            }
            14 | 15 => 0x7e,
            _ => 0,
        }
    }
    pub(crate) fn wrapper_bits(&self, config: &ValidatedConfig) -> Vec<crate::pins::Logic> {
        use crate::pins::Logic;
        (0..128)
            .map(|bit| {
                let address = bit / 8;
                if Self::defined_mask(address, config) & (1 << (bit % 8)) == 0 {
                    Logic::X
                } else {
                    match self.values[address] {
                        // Known reset defaults of unprogrammed fields. MR8:
                        // Table 20 OP[3:0] default 0. MR9: Table 21 marks
                        // OP2/OP4/OP5/OP7 default 0; Table 55 ("Default All
                        // Disabled") also gives OP6 ECSCEM = 0 (JEDEC-REVIEW
                        // R.1#26). Initialization must still program MR9
                        // explicitly (section 6.9.4).
                        None if (match address {
                            7 => 0x81,
                            8 => 0x0f,
                            9 => 0xf4,
                            _ => 0,
                        }) & (1 << (bit % 8))
                            != 0 =>
                        {
                            Logic::Zero
                        }
                        None => Logic::X,
                        Some(_) if self.reset_unknown[address] & (1 << (bit % 8)) != 0 => Logic::X,
                        Some(value) if value & (1 << (bit % 8)) == 0 => Logic::Zero,
                        Some(_) => Logic::One,
                    }
                }
            })
            .collect()
    }
    pub fn reset() -> Self {
        let mut values = [None; 16];
        values[0] = Some(4);
        values[6] = Some(0x12);
        values[11] = Some(0);
        values[14] = Some(0x40);
        values[15] = Some(0x40);
        // Table 11 and section 6.2 give WDBI/RDBI no default (WPAR/RPAR are
        // disabled by default, section 6.4.2); initialization programs MR0
        // before Ready (SUPPORTED_MRS_MASK).
        let mut reset_unknown = [0; 16];
        reset_unknown[0] = 0x03;
        Self {
            values,
            programming: std::array::from_fn(|_| None),
            reset_unknown,
        }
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
        values[1] = Some(
            config.raw().write_latency.value as u8
                | (config
                    .raw()
                    .data_parity
                    .as_ref()
                    .map_or(0, |p| p.latency.value as u8)
                    << 5),
        );
        if config.raw().data_parity.is_some()
            || config
                .raw()
                .features
                .iter()
                .any(|f| f == "metadata" || f == "on_die_ecc")
        {
            values[9] = Some(
                config
                    .raw()
                    .ecs
                    .as_ref()
                    .map_or(0, |ecs| ecs.initial_modes.value as u8),
            );
        }
        values[2] = Some(config.raw().read_latency.value as u8);
        if let Some(ap) = &config.raw().auto_precharge {
            values[3] = Some(ap.wr_cycles as u8);
            values[4] = Some(ap.ras_cycles as u8);
            values[5] = Some(ap.rtp_cycles as u8);
        }
        values[6] = Some(0x12);
        values[7] = Some(0);
        values[8] = Some(0);
        values[11] = Some(0);
        values[14] = Some(0x40);
        values[15] = Some(0x40);
        if config.raw().rfm.is_some()
            || config.raw().ecs.is_some()
            || config.raw().wdqs_alignment.is_some()
        {
            values[8] = Some(0);
        }
        Self {
            values,
            programming: std::array::from_fn(|_| None),
            reset_unknown: [0; 16],
        }
    }
    pub fn read(&self, address: u8) -> Result<Option<u8>> {
        self.values
            .get(address as usize)
            .copied()
            .ok_or("mode register address out of range".into())
    }
    /// Table 20 note 3: once set, MR8 OP0 (DA lockout) clears only on
    /// power-off; a later MRS cannot clear the programmed bit.
    pub(crate) fn keep_da_lockout(&mut self) {
        if let Some(Some(v)) = self.values.get_mut(8) {
            *v |= 1;
        }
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
            next.values[address as usize] = Some(if address == 9 { value & 0x7f } else { value });
            next.programming[address as usize] = None;
            next.reset_unknown[address as usize] = 0;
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
        // Tables 14-16: the vendor's supported WR/RAS/RTP codes.
        let vendor_code = |address: u8, value: u8| {
            config
                .raw()
                .mr_support
                .as_ref()
                .and_then(|m| m.range(address))
                .filter(|[min, max]| !(*min..=*max).contains(&u64::from(value)))
                .map(|[min, max]| {
                    format!("MR{address} {value} outside the supported {min}..={max}")
                })
        };
        // Section 6.5 / Tables 12-13: RL, WL and (where declared) PL must be
        // codes the device supports at the tCK in force.
        let speed_bin = |field: &str,
                         code: u64,
                         pick: fn(&crate::config::LatencyRange) -> Option<[u64; 2]>|
         -> Option<(RegisterFailure, String)> {
            let ck = config.raw().ck_period_fs;
            let range = config
                .raw()
                .clock_epochs
                .as_ref()
                .and_then(|e| e.range_at(ck));
            match range {
                Some(range) => match pick(range) {
                    Some([min, max]) if !(min..=max).contains(&code) => Some((
                        RegisterFailure::OutsideSpeedBin,
                        format!("{field} {code} outside {min}..={max} declared for tCK {ck} fs"),
                    )),
                    _ => None,
                },
                None if config.raw().profile_ck_fs.is_some_and(|p| p != ck) => Some((
                    RegisterFailure::UndeclaredSpeedBin,
                    format!("{field} {code}: no speed-bin range declared for tCK {ck} fs"),
                )),
                None => None,
            }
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
                    } | if config.raw().data_parity.is_some() {
                        0x30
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
                let pl = u64::from(value >> 5);
                if !(4..=19).contains(&(value & 31)) || pl > 4 {
                    return issue(ReservedEncoding, "MR1 WL/PL reserved encoding", None);
                }
                if let Some(p) = &config.raw().data_parity {
                    if !(p.latency_min.value..=p.latency_max.value).contains(&pl) {
                        return issue(
                            UnsupportedMode,
                            "MR1 PL outside declared vendor support range",
                            None,
                        );
                    }
                } else if pl != 0 {
                    return issue(UnsupportedMode, "data parity latency not configured", None);
                }
                if let Some((kind, detail)) =
                    speed_bin("WL", u64::from(value & 31), |r| Some(r.write_latency))
                {
                    return issue(kind, &detail, None);
                }
                // PL: a per-period range where declared; the data_parity
                // range is certified only at the profile's own tCK.
                let ck = config.raw().ck_period_fs;
                let own = config.raw().profile_ck_fs.unwrap_or(ck) == ck;
                let declared = config
                    .raw()
                    .clock_epochs
                    .as_ref()
                    .and_then(|e| e.range_at(ck))
                    .and_then(|r| r.parity_latency);
                match declared {
                    Some([min, max]) if !(min..=max).contains(&pl) => {
                        return issue(
                            OutsideSpeedBin,
                            &format!("PL {pl} outside {min}..={max} declared for tCK {ck} fs"),
                            None,
                        );
                    }
                    None if !own && pl != 0 => {
                        return issue(
                            UndeclaredSpeedBin,
                            &format!("PL {pl}: no PL range declared for tCK {ck} fs"),
                            None,
                        );
                    }
                    _ => {}
                }
            }
            2 => {
                if !(4..=90).contains(&value) {
                    return issue(ReservedEncoding, "MR2 RL reserved", None);
                }
                if let Some((kind, detail)) =
                    speed_bin("RL", u64::from(value), |r| Some(r.read_latency))
                {
                    return issue(kind, &detail, None);
                }
            }
            3 | 4 => {
                if !(4..=63).contains(&value) {
                    return issue(ReservedEncoding, "MR3/MR4 reserved encoding", None);
                }
                if let Some(detail) = vendor_code(address, value) {
                    return issue(UnsupportedMode, &detail, None);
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
                if let Some(detail) = vendor_code(address, value) {
                    return issue(UnsupportedMode, &detail, None);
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
            11 if config.raw().duty_cycle.is_some() => {
                if !crate::duty_cycle::valid_codes(value) {
                    return issue(
                        ReservedEncoding,
                        "MR11 DCA code 1000 is reserved; Table 23",
                        None,
                    );
                }
                if value != 0
                    && config.raw().ck_period_fs
                        > config
                            .raw()
                            .duty_cycle
                            .as_ref()
                            .unwrap()
                            .max_ck_period
                            .value
                {
                    return issue(
                        BelowMinimum,
                        "nonzero DCA below fCKDCA; section 6.11.1 Table 93",
                        None,
                    );
                }
            }
            7 | 11 if value == 0 => {} // Defined disabled / no-DCA states, also for CA MRS.
            // Table 18: OP7 forces CATTRIP HIGH; the stack ORs it over channels.
            7 if value & 0x7f == 0 => {}
            // Table 18: OP6/OP2 RFU; OP[5:3] 101-111 reserved; DWORD
            // loopback (OP0, OP1, OP[5:3]) needs the declared test timings.
            7 if value & 0x44 != 0 || (value >> 3) & 7 > 4 => {
                return issue(
                    ReservedEncoding,
                    "MR7 RFU or reserved DWORD MISR control",
                    None,
                );
            }
            7 if config.raw().loopback.is_some() => {}
            7 | 11 => {
                return issue(
                    UnsupportedMode,
                    "DWORD loopback programming and WDQS DCA are not implemented",
                    None,
                );
            }
            // Table 25: MR13 is wholly RFU. Programming it with zeros has no
            // effect; any one is a reserved encoding.
            13 if value == 0 => {}
            13 => {
                return issue(
                    ReservedEncoding,
                    "MR13 is wholly RFU (Table 25); its bits must be zero",
                    None,
                );
            }
            14 | 15 if value & 0x81 == 0 => {} // Numeric VREF; analog receivers are outside the digital model.
            14 | 15 => {
                return issue(
                    ReservedEncoding,
                    "VREF register RFU bits must be zero",
                    None,
                );
            }
            8 if value == 0 => {}
            9 if value == 0 => {}
            9 if config.raw().data_parity.is_some()
                || config
                    .raw()
                    .features
                    .iter()
                    .any(|f| f == "metadata" || f == "on_die_ecc") =>
            {
                let supported = u8::from(config.raw().features.iter().any(|f| f == "metadata"))
                    | (u8::from(config.raw().features.iter().any(|f| f == "on_die_ecc")) << 1)
                    | if config.raw().features.iter().any(|f| f == "ecc_engine_test") {
                        12
                    } else {
                        0
                    }
                    | if config.raw().ecs.is_some() { 0xf0 } else { 0 };
                if value & !supported != 0 {
                    return issue(
                        UnsupportedMode,
                        "MR9 requested unsupported metadata/ECC mode",
                        None,
                    );
                }
            }
            8 if config.raw().rfm.is_some()
                || config.raw().direct_access.is_some()
                || config.raw().ecs.is_some()
                || config.raw().wdqs_alignment.is_some()
                || config.raw().duty_cycle.is_some() =>
            {
                if value & 0x30 != 0
                    && config
                        .raw()
                        .device_identity
                        .as_ref()
                        .is_some_and(|id| id.arfm == Some(false))
                {
                    return issue(
                        ReservedEncoding,
                        "ARFM level bits are RFU when DEVICE_ID.ARFM=0; Table 37",
                        None,
                    );
                }
                let supported = if config.raw().rfm.is_some() { 0x30 } else { 0 }
                    | if config.raw().direct_access.is_some() {
                        1
                    } else {
                        0
                    }
                    | if config.raw().ecs.is_some() { 4 } else { 0 }
                    | if config.raw().duty_cycle.is_some() {
                        2
                    } else {
                        0
                    }
                    | if config.raw().wdqs_alignment.is_some() {
                        8
                    } else {
                        0
                    };
                if value & !supported != 0 {
                    return issue(
                        UnsupportedMode,
                        "MR8 training/lockout modes are unsupported",
                        None,
                    );
                }
                if value & 2 != 0
                    && config.raw().ck_period_fs
                        > config
                            .raw()
                            .duty_cycle
                            .as_ref()
                            .unwrap()
                            .max_ck_period
                            .value
                {
                    return issue(
                        BelowMinimum,
                        "DCM below fCKDCA; section 6.11.2 Table 93",
                        None,
                    );
                }
                if value & 0x30 != 0
                    && config
                        .raw()
                        .device_identity
                        .as_ref()
                        .is_none_or(|id| id.arfm != Some(true))
                {
                    return issue(UnsupportedMode, "DEVICE_ID.ARFM support is unknown", None);
                }
            }
            _ => return issue(UnimplementedRegister, "mode register not implemented", None),
        }
        Ok(None)
    }
    pub fn parity_latency(&self) -> Result<u64> {
        self.read(1)?
            .map(|v| u64::from(v >> 5))
            .ok_or("MR1 uninitialized".into())
    }
    pub fn cycles(&self, address: u8) -> Result<u64> {
        self.read(address)?
            .map(|v| u64::from(if address == 1 { v & 31 } else { v }))
            .ok_or("mode register uninitialized".into())
    }
}
