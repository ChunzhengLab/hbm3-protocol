//! Normalized IEEE1500 control events, JESD238B.01 sections 13.2–13.6.
//! This models the instruction/register shell, not port AC timing or a vendor
//! MBIST engine. BYPASS, HBM_RESET and MBIST are currently implemented.
use crate::{Result, pins::Logic, types::SimTime};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PortEvent {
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
    pub fn wrapper_reset(&mut self, at: SimTime) {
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
                    if opcode == 6 && next.wir_known_mask & 0x1f00 != 0x1f00 {
                        return Err(
                            "MBIST channel selection is indeterminate; JESD238B.01 Table 108"
                                .into(),
                        );
                    }
                    next.instruction = match opcode {
                        0 => Instruction::Bypass,
                        5 => Instruction::HbmReset,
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
                "JESD238B.01 sections 13.2.3,13.3.4,13.4,13.5.3,13.5.4; Tables 108,111,112,113,133; Figure 100"
                    .into(),
            ac_timing_checked: false,
        })
    }
}
