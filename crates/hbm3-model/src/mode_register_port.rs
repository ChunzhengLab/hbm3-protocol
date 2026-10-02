//! IEEE1500 10h: shared register effects, separate wrapper timing. Tables 122/134.
use super::*;
use crate::{
    ieee1500::{Instruction, PortEvent, PortState},
    pins::Logic,
};

impl Simulator {
    pub(super) fn prepare_wrapper_modes(
        &self,
        port: &mut PortState,
        input: &CommandInput,
        event: &PortEvent,
    ) -> ExecutionResult<Option<PreparedCommand>> {
        if self.config.raw().mode_register_port.is_some() {
            port.set_mode_registers(self.registers.wrapper_bits(&self.config));
        }
        if port.reset_asserted
            || !matches!(
                port.instruction,
                Instruction::ModeRegisterDumpSet {
                    channel_select: 0 | 0x1f
                }
            )
        {
            return Ok(None);
        }
        if matches!(
            event,
            PortEvent::Rising {
                select_wir: false,
                capture: true,
                shift: false,
                ..
            }
        ) && let Some(start) = self.mrs_windows.last()
        {
            let parameter = &self.config.raw().mrs.as_ref().unwrap().mode_delay;
            let ready = Self::add(*start, parameter.value)?;
            if self.now < ready {
                use crate::{
                    contracts::{ParameterBinding, ParameterOrigin, RuleRef, Scope},
                    decision::{Blocker, CommandDecision, DecisionStatus, Evidence},
                };
                let mut decision = CommandDecision::new(self.now);
                decision.blockers.push(Blocker {
                    status: DecisionStatus::BlockedUntil,
                    scope: Scope::Channel,
                    at: SimTime(self.now),
                    conditional_earliest_start: Some(SimTime(ready)),
                    rule: RuleRef::new(
                        "tMRSS=tMOD",
                        "JESD238B.01 section 13.5.13; Table 134 note 15",
                    )
                    .with_parameters(vec![ParameterBinding {
                        name: "tMRSS=tMOD".into(),
                        value: parameter.value,
                        unit: parameter.unit,
                        origin: ParameterOrigin::Profile {
                            field: "mrs.mode_delay".into(),
                            evidence: Some(parameter.evidence.clone()),
                        },
                    }]),
                    evidence: Evidence::References(vec![Cause::Command {
                        operation: self
                            .slots
                            .get(&(true, *start))
                            .map_or_else(|| "MRS".into(), |slot| slot.owner.clone()),
                        start: SimTime(*start),
                    }]),
                    detail: "tMRSS=tMOD before mode-register CaptureWR".into(),
                });
                decision.finish();
                return Err(Failure::decision(decision));
            }
        }
        if !matches!(
            event,
            PortEvent::Falling {
                select_wir: false,
                update: true
            }
        ) {
            return Ok(None);
        }
        let mut prepared = PreparedCommand {
            retain_ecc_outcomes: true,
            ..Default::default()
        };
        let mut decision = crate::decision::CommandDecision::new(self.now);
        let bits = port.shifted_mode_registers();
        for address in 0..16 {
            // Whole RFU MR13 is Don't Care; MR10/12 require vendor semantics.
            if matches!(address, 10 | 12 | 13) {
                if address != 13 && bits[address * 8..address * 8 + 8].contains(&Logic::One) {
                    return Err(
                        "vendor-specific MR10/MR12 set is not implemented; Tables 22/24".into(),
                    );
                }
                continue;
            }
            let mut value = 0u8;
            for bit in 0..8 {
                // Table 20 note 3: dump/set can neither set nor clear lockout.
                if address == 8 && bit == 0 {
                    value |= self.registers.read(8)?.unwrap_or(0) & 1;
                    continue;
                }
                let logic = bits[address * 8 + bit].known().ok_or_else(|| {
                    format!("MR{address} OP{bit} WDR update is indeterminate; Table 122")
                })?;
                value |= u8::from(logic) << bit;
            }
            let issued = self.issued_at(
                self.now,
                &CommandInput {
                    id: input.id.clone(),
                    command: Command::ModeRegisterSet {
                        address: address as u8,
                        value,
                    },
                },
            );
            self.assess_mode_write(address as u8, value, &issued, &mut decision, &mut prepared)?;
        }
        if let Some(registers) = &prepared.registers {
            self.assess_mode_composition(registers, &mut decision)?;
        }
        decision.finish();
        if decision.status != crate::decision::DecisionStatus::Allowed {
            return Err(Failure::decision(decision));
        }
        Ok(Some(prepared))
    }
}
