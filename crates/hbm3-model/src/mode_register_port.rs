//! IEEE1500 10h: shared register effects, separate wrapper timing. Tables 122/134.
use super::*;
use crate::{
    ieee1500::{Instruction, PortEvent, PortState},
    pins::Logic,
};

impl Simulator {
    pub(super) fn prepare_wrapper_modes(
        &self,
        at: u64,
        port: &mut PortState,
        input: &CommandInput,
        event: &PortEvent,
    ) -> ExecutionResult<Option<PreparedCommand>> {
        if self.config.raw().mode_register_port.is_some() {
            port.set_mode_registers(self.wrapper_mode_bits());
        }
        if port.reset_asserted
            || !matches!(port.instruction, Instruction::ModeRegisterDumpSet { .. })
            || !port.selected()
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
            let parameter = &self
                .config
                .raw()
                .mrs
                .as_ref()
                .ok_or_else(|| Failure::internal("MRS window without MRS timings"))?
                .mode_delay;
            let ready = Self::add(*start, parameter.value)?;
            if at < ready {
                use crate::{
                    contracts::{ParameterBinding, ParameterOrigin, RuleRef, Scope},
                    decision::{Blocker, CommandDecision, DecisionStatus, Evidence},
                };
                let mut decision = CommandDecision::new(at);
                decision.blockers.push(Blocker {
                    facts: vec![],
                    status: DecisionStatus::BlockedUntil,
                    scope: Scope::Channel,
                    at: SimTime(at),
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
        let mut decision = crate::decision::CommandDecision::new(at);
        // §13.5.13 / Table 134 note 14 only order commands after the update
        // (tUPDMRS). A CA command whose first edge is at or before the update
        // but not yet decoded would decode across the mode change; JEDEC does
        // not define which modes it binds, so the update is indeterminate.
        for (_, event) in self.queue.iter() {
            if let Event::Decode(issued) = event
                && issued.start <= at
                && !matches!(issued.command, Command::RowNop | Command::ColumnNop)
            {
                decision.blockers.push(crate::decision::Blocker {
                    facts: vec![],
                    status: crate::decision::DecisionStatus::Indeterminate,
                    scope: crate::contracts::Scope::Channel,
                    rule: crate::contracts::RuleRef::new(
                        "WDR mode update across a CA command decode",
                        "JESD238B.01 section 13.5.13; Table 134 note 14; project MODE_REGISTER_DUMP_SET",
                    ),
                    at: SimTime(at),
                    conditional_earliest_start: None,
                    evidence: crate::decision::Evidence::References(vec![Cause::Command {
                        operation: issued.id.clone(),
                        start: SimTime(issued.start),
                    }]),
                    detail: format!(
                        "MODE_REGISTER_DUMP_SET UpdateWR between the first edge and decode of {}; mode binding undefined",
                        issued.id
                    ),
                });
            }
        }
        let bits = port.shifted_mode_registers();
        for address in 0..16 {
            // Whole RFU MR13 is Don't Care; MR10/12 require vendor semantics.
            if matches!(address, 10 | 12 | 13) {
                if address != 13 && bits[address * 8..address * 8 + 8].contains(&Logic::One) {
                    decision.blockers.push(crate::decision::Blocker {
                        facts: vec![],
                        status: crate::decision::DecisionStatus::Unsupported,
                        scope: crate::contracts::Scope::Channel,
                        rule: crate::contracts::RuleRef::new(
                            "vendor mode-register support",
                            "JESD238B.01 Tables 22/24",
                        ),
                        at: SimTime(at),
                        conditional_earliest_start: None,
                        evidence: crate::decision::Evidence::References(vec![Cause::Fact(
                            port.evidence_ref(),
                        )]),
                        detail: "vendor-specific MR10/MR12 set is not implemented; Tables 22/24"
                            .into(),
                    });
                }
                continue;
            }
            let mut value = 0u8;
            let mut known = true;
            for bit in 0..8 {
                // Table 20 note 3: dump/set can neither set nor clear lockout.
                if address == 8 && bit == 0 {
                    value |= self.registers.read(8)?.unwrap_or(0) & 1;
                    continue;
                }
                if let Some(logic) = bits[address * 8 + bit].known() {
                    value |= u8::from(logic) << bit;
                } else {
                    known = false;
                    decision.blockers.push(crate::decision::Blocker {
                        facts: vec![],
                        status: crate::decision::DecisionStatus::Indeterminate,
                        scope: crate::contracts::Scope::Channel,
                        rule: crate::contracts::RuleRef::new(
                            "mode-register WDR evidence",
                            "JESD238B.01 Table 122",
                        ),
                        at: SimTime(at),
                        conditional_earliest_start: None,
                        evidence: crate::decision::Evidence::References(vec![Cause::Fact(
                            port.evidence_ref(),
                        )]),
                        detail: format!(
                            "MR{address} OP{bit} WDR update is indeterminate; Table 122"
                        ),
                    });
                }
            }
            if !known {
                continue;
            }
            let issued = self.issued_at(
                at,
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
            // An active DCM measurement is bound to its MR11 code (section
            // 6.11.2: DCA is set before measuring). The CA path admits only
            // the MRS that exits DCM; a wrapper update that keeps DCM on
            // while changing MR11 is not modeled rather than re-coding the
            // window retroactively.
            // Section 6.11.1 also places the DCA adjustment before WDQS-to-CK
            // training, so the same holds while alignment training stays on.
            let active = |r: &crate::registers::ModeRegisters| -> Result<u8> {
                Ok(r.read(8)?.map_or(0, |v| v & 0x0a))
            };
            let kept = active(&self.registers)? & active(registers)?;
            if kept != 0 && registers.read(11)? != self.registers.read(11)? {
                decision.coverage.unsupported_command = true;
                decision.blockers.push(crate::decision::Blocker {
                    facts: vec![self.source(crate::contracts::StateSubject::Mode(11))],
                    status: crate::decision::DecisionStatus::Unsupported,
                    scope: crate::contracts::Scope::Channel,
                    rule: crate::contracts::RuleRef::new(
                        "MR11 during DCM measurement or WDQS-to-CK training",
                        "JESD238B.01 sections 6.1.1/6.11.1/6.11.2; Tables 20/23",
                    ),
                    at: SimTime(at),
                    conditional_earliest_start: None,
                    evidence: crate::decision::Evidence::References(vec![Cause::Fact(
                        port.evidence_ref(),
                    )]),
                    detail: "wrapper MR11 change while DCM or alignment training stays enabled is not supported; exit the mode first"
                        .into(),
                });
            }
            // The CAPAR hold after an access belongs to MR0 OP6 itself, so a
            // wrapper update obeys it from its own loading WRCK edge.
            if let Some(mr0) = registers.read(0)? {
                decision.timing = self.ca_disable_assessment(&input.id, at, mr0, &self.history)?;
            }
        }
        decision.finish();
        if decision.status != crate::decision::DecisionStatus::Allowed {
            return Err(Failure::decision(decision));
        }
        Ok(Some(prepared))
    }
}
