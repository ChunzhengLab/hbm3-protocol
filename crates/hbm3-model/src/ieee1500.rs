//! Normalized IEEE1500 control events, JESD238B.01 sections 13.2–13.6.
//! This models the instruction/register shell, not port AC timing or a vendor
//! MBIST engine or a thermal simulation. Temperature readings are host inputs.
use crate::{Result, pins::Logic, types::SimTime};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PortEvent {
    /// Environmental input, not a WRCK edge. Per-SID values are the maximum
    /// channel temperature across the dies sharing that SID (Table 126 note 3).
    Sensors {
        readings: SensorReadings,
    },
    /// Asynchronous WRST_n assertion: no WRCK edge is needed.
    Reset,
    ReleaseReset,
    Rising {
        select_wir: bool,
        capture: bool,
        shift: bool,
        input: Logic,
    },
    Falling {
        select_wir: bool,
        update: bool,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Instruction {
    Bypass,
    HbmReset,
    Mbist { channel_select: u8 },
    Temperature,
    ChannelTemperature { channel_select: u8 },
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct TemperatureReading {
    pub celsius: i16,
    pub valid: bool,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SensorReadings {
    /// None means no observation: both TEMP and VALID remain unknown.
    pub global: Option<TemperatureReading>,
    pub by_sid: [Option<TemperatureReading>; 4],
}
impl TemperatureReading {
    fn bits(self) -> Result<u64> {
        let code = u8::try_from(i32::from(self.celsius) + 40)
            .map_err(|_| "temperature cannot be encoded in Tables 121/126 (-40..215 C)")?;
        Ok((u64::from(code) << 1) | u64::from(self.valid))
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum MbistState {
    NotAccessed,
    /// WDR length/fields, engine clock, running status, duration and results
    /// are all vendor specific. No completion or pass result is invented.
    VendorSpecific,
    Terminated {
        at: SimTime,
    },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DestructiveAccess {
    pub operation: String,
    pub at: SimTime,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PortState {
    pub reset_asserted: bool,
    /// Table 111's update stage; stays asserted across instruction changes.
    pub hbm_reset: bool,
    pub instruction: Instruction,
    pub wir_value: u16,
    pub wir_known_mask: u16,
    pub serial_out: Logic,
    pub mbist: MbistState,
    /// WRST_n returns the wrapper to BYPASS but does not establish the
    /// functional reset required by Table 133 after a destructive instruction.
    pub reset_required: Option<DestructiveAccess>,
    pub sensors: SensorReadings,
    /// Table 4 geometry; reserved SID values are excluded.
    pub supported_sids: u8,
    temperature_shift: u64,
    temperature_known: u64,
    channel_temperature_shift: u64,
    channel_temperature_known: u64,
    select_wir: bool,
    bypass: Logic,
    reset_shift: Logic,
}
impl Default for PortState {
    fn default() -> Self {
        Self {
            reset_asserted: false,
            hbm_reset: false,
            instruction: Instruction::Bypass,
            wir_value: 0,
            wir_known_mask: 0x1fff,
            serial_out: Logic::X,
            mbist: MbistState::NotAccessed,
            reset_required: None,
            sensors: SensorReadings::default(),
            supported_sids: 1,
            temperature_shift: 0,
            temperature_known: 0,
            channel_temperature_shift: 0,
            channel_temperature_known: 0,
            select_wir: false,
            bypass: Logic::X,
            reset_shift: Logic::Zero,
        }
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PortReport {
    pub event: PortEvent,
    pub state: PortState,
    pub destructive: bool,
    pub functional_reset: Option<bool>,
    pub source: String,
    pub ac_timing_checked: bool,
}
impl PortState {
    pub(crate) fn with_supported_sids(supported_sids: u8) -> Self {
        Self {
            supported_sids,
            ..Self::default()
        }
    }
    pub fn wrapper_reset(&mut self, at: SimTime) {
        let sensors = self.sensors.clone();
        let supported_sids = self.supported_sids;
        let required = self.reset_required.clone();
        let mbist = if self.mbist == MbistState::VendorSpecific {
            MbistState::Terminated { at }
        } else {
            self.mbist.clone()
        };
        *self = Self::default();
        self.reset_asserted = true;
        self.reset_required = required;
        self.mbist = mbist;
        self.sensors = sensors;
        self.supported_sids = supported_sids;
    }
    pub(crate) fn functional_reset(&mut self, at: SimTime) {
        self.wrapper_reset(at);
        self.reset_required = None;
    }
    fn select(&mut self, select: bool, active: bool) -> Result<()> {
        if self.select_wir != select && active {
            return Err("SelectWIR must change with CaptureWR/ShiftWR/UpdateWR inactive; JESD238B.01 Figure 100".into());
        }
        self.select_wir = select;
        Ok(())
    }
    /// Atomic control event. Indeterminate or unimplemented defined instructions
    /// are rejected before altering the active instruction. RFU selects BYPASS.
    pub fn apply(&mut self, at: SimTime, id: &str, event: &PortEvent) -> Result<PortReport> {
        let mut next = self.clone();
        let mut destructive = false;
        match *event {
            PortEvent::Sensors { ref readings } => {
                for reading in readings
                    .global
                    .iter()
                    .chain(readings.by_sid.iter().flatten())
                {
                    reading.bits()?;
                }
                for (sid, reading) in readings.by_sid.iter().enumerate() {
                    if reading.is_some() && next.supported_sids & (1 << sid) == 0 {
                        return Err(
                            "sensor reading for unsupported SID; JESD238B.01 Table 4".into()
                        );
                    }
                }
                next.sensors = readings.clone();
            }
            PortEvent::Reset => next.wrapper_reset(at),
            PortEvent::ReleaseReset => next.reset_asserted = false,
            PortEvent::Rising { .. } | PortEvent::Falling { .. } if next.reset_asserted => {}
            PortEvent::Rising {
                select_wir,
                capture,
                shift,
                input,
            } => {
                next.select(select_wir, capture || shift)?;
                if capture && shift {
                    return Err("simultaneous CaptureWR and ShiftWR are not supported".into());
                }
                if select_wir {
                    // Section 13.4: CaptureWR has no effect on the WIR.
                    if shift {
                        next.serial_out = if next.wir_known_mask & 1 == 0 {
                            Logic::X
                        } else if next.wir_value & 1 == 0 {
                            Logic::Zero
                        } else {
                            Logic::One
                        };
                        next.wir_value >>= 1;
                        next.wir_known_mask >>= 1;
                        if let Some(bit) = input.known() {
                            next.wir_value |= u16::from(bit) << 12;
                            next.wir_known_mask |= 1 << 12;
                        }
                    }
                } else {
                    match next.instruction {
                        Instruction::Bypass if shift => {
                            next.serial_out = next.bypass;
                            next.bypass = if input.known().is_some() {
                                input
                            } else {
                                Logic::X
                            };
                        }
                        Instruction::HbmReset if shift => {
                            next.serial_out = next.reset_shift;
                            next.reset_shift = if input.known().is_some() {
                                input
                            } else {
                                Logic::X
                            };
                        }
                        Instruction::Mbist { channel_select }
                            if channel_select == 0 || channel_select == 0x1f =>
                        {
                            if capture || shift {
                                next.serial_out = Logic::X;
                            }
                        }
                        Instruction::Temperature
                        | Instruction::ChannelTemperature {
                            channel_select: 0 | 0x1f,
                        } => {
                            let width = if next.instruction == Instruction::Temperature {
                                9
                            } else {
                                36
                            };
                            let (value, known) = if width == 9 {
                                (&mut next.temperature_shift, &mut next.temperature_known)
                            } else {
                                (
                                    &mut next.channel_temperature_shift,
                                    &mut next.channel_temperature_known,
                                )
                            };
                            if capture {
                                *value = 0;
                                *known = 0;
                                for sid in 0..(width / 9) {
                                    let reading = if width == 9 {
                                        next.sensors.global
                                    } else {
                                        next.sensors.by_sid[sid]
                                    };
                                    let unsupported =
                                        width == 36 && next.supported_sids & (1 << sid) == 0;
                                    if unsupported || reading.is_some() {
                                        *value |= reading
                                            .map(TemperatureReading::bits)
                                            .transpose()?
                                            .unwrap_or(0)
                                            << (9 * sid);
                                        *known |= 0x1ff << (9 * sid);
                                    }
                                }
                            } else if shift {
                                next.serial_out = if *known & 1 == 0 {
                                    Logic::X
                                } else if *value & 1 == 0 {
                                    Logic::Zero
                                } else {
                                    Logic::One
                                };
                                *value >>= 1;
                                *known >>= 1;
                                if let Some(bit) = input.known() {
                                    *value |= u64::from(bit) << (width - 1);
                                    *known |= 1 << (width - 1);
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            PortEvent::Falling { select_wir, update } => {
                next.select(select_wir, update)?;
                if update && select_wir {
                    if next.wir_known_mask & 0xff != 0xff {
                        return Err(
                            "IEEE1500 instruction is indeterminate: WIR contains unknown bits"
                                .into(),
                        );
                    }
                    let opcode = next.wir_value as u8;
                    let channel = (next.wir_value >> 8) as u8;
                    if matches!(opcode, 6 | 0x15) && next.wir_known_mask & 0x1f00 != 0x1f00 {
                        return Err(
                            "IEEE1500 channel selection is indeterminate; JESD238B.01 Table 108"
                                .into(),
                        );
                    }
                    next.instruction = match opcode {
                        0 => Instruction::Bypass,
                        5 => Instruction::HbmReset,
                        0x0f => Instruction::Temperature,
                        0x15 if channel <= 0x0f || channel == 0x1f => Instruction::ChannelTemperature { channel_select: channel },
                        0x15 => return Err("reserved CHANNEL_TEMPERATURE channel selection; JESD238B.01 Tables 107/108".into()),
                        // Table 108 note 1: unsupported standard encodings
                        // select BYPASS. Vendor-defined codes remain unknown.
                        3 | 4 | 0x0c | 0x1c..=0x3f => Instruction::Bypass,
                        6 if channel <= 0x0f || channel == 0x1f => Instruction::Mbist {
                            channel_select: channel,
                        },
                        6 => {
                            return Err(
                                "reserved MBIST channel selection; JESD238B.01 Tables 107/108"
                                    .into(),
                            );
                        }
                        _ => {
                            return Err(format!(
                                "IEEE1500 opcode {opcode:02x} is not implemented; JESD238B.01 Table 108"
                            ));
                        }
                    };
                    // The core currently instantiates channel a only. Selection
                    // of an unavailable channel has no effects (section 13.2.3).
                    if matches!(
                        next.instruction,
                        Instruction::Mbist {
                            channel_select: 0 | 0x1f
                        }
                    ) {
                        destructive = true;
                        next.mbist = MbistState::VendorSpecific;
                        next.reset_required = Some(DestructiveAccess {
                            operation: id.into(),
                            at,
                        });
                    }
                } else if update && next.instruction == Instruction::HbmReset {
                    next.hbm_reset = next.reset_shift.known().ok_or(
                        "HBM_RESET update is indeterminate: WDR bit unknown; JESD238B.01 Table 111",
                    )?;
                } else if update
                    && matches!(
                        next.instruction,
                        Instruction::Mbist {
                            channel_select: 0 | 0x1f
                        }
                    )
                {
                    // An unknown vendor WDR is connected, so UpdateWR is
                    // represented without inventing its writable fields.
                    next.serial_out = Logic::X;
                }
            }
        }
        let functional_reset = (self.hbm_reset != next.hbm_reset).then_some(next.hbm_reset);
        *self = next;
        Ok(PortReport {
            event: event.clone(),
            state: self.clone(),
            destructive,
            functional_reset,
            source:
                "JESD238B.01 sections 13.2.3,13.3.4,13.4,13.5.3,13.5.4,13.5.12,13.5.17; Tables 108,111,112,113,121,126,133; Figure 100; Sensors events are explicit host observations"
                    .into(),
            ac_timing_checked: false,
        })
    }
}
