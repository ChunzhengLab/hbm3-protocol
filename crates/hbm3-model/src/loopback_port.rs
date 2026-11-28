//! IEEE1500 09h/0Ah/0Dh/11h (sections 13.5.7, 13.5.8, 13.5.10, 13.5.14):
//! wrapper access to the loopback MISRs, the AWORD configuration and the
//! LFSR compare sticky bits. Accessing the registers does not disturb
//! mission operation (Table 133 first group); AWORD_MISR_CONFIG is the
//! second group. Shifting a MISR or the sticky bits out leaves the register
//! contents undefined (the captured snapshot still shifts out).
use super::*;
use crate::{
    contracts::{RuleRef, Scope},
    decision::{Blocker, CommandDecision, DecisionStatus as S, Evidence},
    ieee1500::{Instruction, PortEvent, PortState},
    loopback::{LoopbackState, Word},
};
pub(super) struct PreparedLoopback {
    pub state: LoopbackState,
    /// Enabling the AWORD MISR modes outside self refresh may lose memory
    /// content (Table 133 note 1); the model drops the channel's data.
    pub memory_loss: bool,
}
impl Simulator {
    pub(super) fn prepare_wrapper_loopback(
        &self,
        at: u64,
        before: &PortState,
        after: &PortState,
        event: &PortEvent,
        out: &mut CommandDecision,
    ) -> Result<Option<PreparedLoopback>> {
        let Some(config) = &self.config.raw().loopback else {
            return Ok(None);
        };
        let mut next = self.loopback.clone();
        let mut memory_loss = false;
        let mut block =
            |status: S, rule: &str, source: &str, earliest: Option<SimTime>, detail: String| {
                out.blockers.push(Blocker {
                    facts: vec![],
                    status,
                    scope: Scope::Channel,
                    rule: RuleRef::new(rule, source),
                    at: SimTime(at),
                    conditional_earliest_start: earliest,
                    evidence: Evidence::References(vec![Cause::Fact(before.evidence_ref())]),
                    detail,
                });
            };
        if matches!(event, PortEvent::Reset) {
            next.wrapper_reset();
            return Ok(Some(PreparedLoopback {
                state: next,
                memory_loss,
            }));
        }
        if after.reset_asserted || !after.selected() {
            return Ok(Some(PreparedLoopback {
                state: next,
                memory_loss,
            }));
        }
        let (capture, shift, update) = match *event {
            PortEvent::Rising {
                select_wir: false,
                capture,
                shift,
                ..
            } => (capture, shift, false),
            PortEvent::Falling {
                select_wir: false,
                update,
            } => (false, false, update),
            _ => (false, false, false),
        };
        match after.instruction {
            Instruction::DwordMisr { .. } | Instruction::AwordMisr { .. } if capture => {
                // Table 134 note 11: tSMISR from the last data capture into
                // the MISR to this CaptureWR.
                let updated = if matches!(after.instruction, Instruction::DwordMisr { .. }) {
                    self.loopback.dword_updated
                } else {
                    self.loopback.aword_updated
                };
                if let Some(updated) = updated {
                    let ready = updated
                        .checked_add(crate::types::SimDuration(config.capture_delay.value))?;
                    if SimTime(at) < ready {
                        block(
                            S::NeedsAction,
                            "tSMISR",
                            "JESD238B.01 sections 13.5.7/13.5.8; Table 134 note 11",
                            Some(ready),
                            format!(
                                "MISR captured at {at} fs before tSMISR ends at {} fs",
                                ready.0
                            ),
                        );
                    }
                }
            }
            Instruction::DwordMisr { .. } if shift => {
                next.dword = [Word::unknown(); 8];
                next.dword_first_half = [None; 8];
            }
            Instruction::AwordMisr { .. } if shift => next.aword = Word::unknown(),
            Instruction::ReadLfsrCompareSticky { .. } if shift => {
                // Section 13.5.14: after shifting out, MISR and sticky
                // contents are undefined.
                next.dword = [Word::unknown(); 8];
                next.dword_first_half = [None; 8];
                next.aword = Word::unknown();
                next.dword_sticky = [Word::unknown(); 8];
                next.aword_sticky = Word::unknown();
            }
            Instruction::DwordMisr { .. } if update => {
                // Section 6.8.2 j: an alternate seed.
                next.load_dword_bits(after.shifted_dword_misr());
            }
            Instruction::AwordMisrConfig { .. } if update => {
                let bits = after.shifted_aword_config();
                let Some(value) = bits.iter().enumerate().try_fold(0u8, |acc, (i, b)| {
                    b.known().map(|b| acc | (u8::from(b) << i))
                }) else {
                    block(
                        S::Indeterminate,
                        "AWORD_MISR_CONFIG evidence",
                        "JESD238B.01 Table 119",
                        None,
                        "AWORD MISR configuration contains unknown bits".into(),
                    );
                    return Ok(Some(PreparedLoopback {
                        state: next,
                        memory_loss,
                    }));
                };
                if value & 0xf8 != 0 {
                    block(
                        S::Unsupported,
                        "AWORD_MISR_CONFIG vendor bits",
                        "JESD238B.01 Table 119",
                        None,
                        "AWORD_MISR_CONFIG bits [7:3] are vendor specific".into(),
                    );
                }
                let enabled = value & 4 != 0;
                let low_power =
                    self.power_down_entered.is_some() || self.self_refresh_entered.is_some();
                if enabled && !self.loopback.aword_config.enabled {
                    // Section 6.8.2 a/b: not with the DWORD modes; in
                    // precharge power-down or self refresh, or during
                    // initialization after tINIT3 (design decision #21).
                    if self.registers.read(7)?.is_some_and(|mr7| mr7 & 1 != 0) {
                        block(
                            S::NeedsAction,
                            "AWORD and DWORD MISR modes exclusive",
                            "JESD238B.01 section 6.8.2 a",
                            None,
                            "DWORD loopback (MR7 OP0) is enabled".into(),
                        );
                    }
                    if self.lifecycle.state() != crate::lifecycle::InitState::Ready {
                        block(
                            S::Unsupported,
                            "AWORD MISR during initialization",
                            "JESD238B.01 section 6.8.2 b",
                            None,
                            "initialization-time AWORD loopback is not modeled".into(),
                        );
                    }
                    if self.lifecycle.state() == crate::lifecycle::InitState::Ready && !low_power {
                        block(
                            S::NeedsAction,
                            "AWORD MISR entry state",
                            "JESD238B.01 section 6.8.2 b",
                            None,
                            "enter precharge power-down or self refresh before enabling the AWORD MISR modes".into(),
                        );
                    }
                    memory_loss = self.self_refresh_entered.is_none();
                }
                next.aword_config.enabled = enabled;
                next.aword_config.mode = value & 3;
                if value & 3 == 0 {
                    next.aword_preset();
                }
                next.config_valid_at = Some(
                    SimTime(at)
                        .checked_add(crate::types::SimDuration(config.config_delay.value))?,
                );
            }
            _ => {}
        }
        Ok(Some(PreparedLoopback {
            state: next,
            memory_loss,
        }))
    }
    /// One AWORD CK cycle of logical row/column samples (Table 117 order).
    /// Before tCMISR has elapsed the configuration is not yet valid, so the
    /// result is unknown.
    pub(crate) fn loopback_aword_cycle(
        &mut self,
        at: SimTime,
        rise: [crate::pins::Logic; 19],
        fall: [crate::pins::Logic; 19],
    ) {
        if !self.loopback.aword_config.enabled {
            return;
        }
        if self.loopback.config_valid_at.is_some_and(|t| at < t) {
            self.loopback.aword = Word::unknown();
            self.loopback.aword_sticky = Word::unknown();
            self.loopback.aword_config.filter_pending = false;
        } else {
            self.loopback.aword_cycle(rise, fall);
        }
        self.loopback.aword_updated = Some(at);
    }
    /// The raw lanes and DPAR copy of a produced loopback READ beat.
    pub(crate) fn take_loopback_read(
        &mut self,
        operation: &str,
        index: u8,
    ) -> Option<(crate::loopback::RawLanes, crate::pins::Logic)> {
        self.loopback
            .read_raw
            .remove(&format!("{operation}#{index}"))
    }
    pub fn loopback(&self) -> &LoopbackState {
        &self.loopback
    }
}
impl Simulator {
    /// A failed WRITE beat obligation: the groups of that PC never complete.
    /// Modes that ignore write data (Preset, LFSR, OP1=1) are unaffected; a
    /// sticky bit already set stays set.
    pub(super) fn loopback_lose_write(&mut self, operation: &str, pc: u8, index: u8, mr7: u8) {
        use crate::loopback::DwordMode;
        let first = index < 4;
        let mode = DwordMode::from_mr7(mr7);
        if mr7 & 2 == 0
            && matches!(
                mode,
                Some(DwordMode::Register | DwordMode::Misr | DwordMode::Compare)
            )
        {
            for byte in 0..4 {
                let b = usize::from(pc) * 4 + byte;
                self.loopback.dword[b] = Word::unknown();
                if mode == Some(DwordMode::Compare) {
                    let sticky = &mut self.loopback.dword_sticky[b];
                    sticky.known &= sticky.value;
                }
                if first {
                    self.loopback.dword_first_half[b] = None;
                }
            }
        }
        self.loopback.write_groups.remove(operation);
        self.loopback
            .raw_inputs
            .remove(&format!("{operation}#{index}"));
    }
    /// One beat of a DWORD loopback READ or WRITE (Table 19). WRITE beats
    /// assemble 4-UI groups (Q0..Q3 = UI0..3 or UI4..7, section 6.8) that
    /// update the MISR; READ beats come from groups fixed at the first beat.
    /// DBI and ECC/SEV lanes are raw data (section 6.8.2 f).
    pub(super) fn commit_loopback_beat(
        &mut self,
        operation: &str,
        index: u8,
        write: bool,
        supplied: Option<crate::memory::Beat>,
        pc: u8,
        mode: &crate::contracts::ModeSnapshot,
    ) -> Result<()> {
        use crate::loopback::{DwordMode, dword_bit};
        let dmode = DwordMode::from_mr7(mode.mr7).ok_or("internal: reserved MR7 loopback mode")?;
        let sticky = mode.mr7 & 2 != 0;
        let q = u32::from(index % 4);
        let first = index < 4;
        let now = SimTime(self.now);
        // Table 133 note 1: outside self refresh the memory may be lost.
        if index == 0 && self.self_refresh_entered.is_none() {
            self.memory
                .invalidate_for_ieee1500("DWORD loopback (MR7)", operation, now);
        }
        let bit = |known: bool, value: bool| -> crate::pins::Logic {
            if !known {
                crate::pins::Logic::X
            } else {
                crate::pins::Logic::from(value)
            }
        };
        if write {
            let beat = supplied.ok_or("internal: confirmed loopback write without data")?;
            let raw = self
                .loopback
                .raw_inputs
                .remove(&format!("{operation}#{index}"));
            // WDBI disabled: DBI data are internally 0 (section 6.8.2 f).
            let wdbi = mode.mr0 & 2 != 0;
            let mut groups = self
                .loopback
                .write_groups
                .remove(operation)
                .unwrap_or([Word::unknown(); 4]);
            for (byte, group) in groups.iter_mut().enumerate() {
                let head = if byte < 2 {
                    beat.metadata.map_or(crate::pins::Logic::X, |m| {
                        bit(m.known_mask >> byte & 1 != 0, m.value >> byte & 1 != 0)
                    })
                } else {
                    raw.map_or(crate::pins::Logic::X, |r| {
                        bit(
                            r.sev_known >> (byte - 2) & 1 != 0,
                            r.sev >> (byte - 2) & 1 != 0,
                        )
                    })
                };
                group.set(dword_bit(0, q), head);
                for dq in 0..8 {
                    let lane = 8 * byte + dq;
                    group.set(
                        dword_bit(1 + dq as u32, q),
                        bit(
                            beat.known_mask >> lane & 1 != 0,
                            beat.value >> lane & 1 != 0,
                        ),
                    );
                }
                let dbi = if !wdbi {
                    crate::pins::Logic::Zero
                } else {
                    raw.map_or(crate::pins::Logic::X, |r| {
                        bit(r.dbi_known >> byte & 1 != 0, r.dbi >> byte & 1 != 0)
                    })
                };
                group.set(dword_bit(9, q), dbi);
            }
            if q == 3 {
                // Table 19: OP1=1 ignores write data (Table 18 reads OP1 for
                // READ only; design decision #22).
                if !sticky {
                    for (byte, group) in groups.iter().enumerate() {
                        self.loopback.dword_write_group(
                            dmode,
                            usize::from(pc) * 4 + byte,
                            *group,
                            first,
                        );
                    }
                    if !matches!(dmode, DwordMode::Preset | DwordMode::Lfsr) {
                        self.loopback.dword_updated = Some(now);
                    }
                }
            } else {
                self.loopback.write_groups.insert(operation.into(), groups);
            }
            self.observe(
                "LoopbackWriteBeat",
                operation,
                format!("obligation={operation}:beat{index}"),
                Some(beat),
                Some(index),
            );
            return Ok(());
        }
        if index == 0 {
            let storage = self
                .config
                .raw()
                .loopback
                .as_ref()
                .and_then(|l| l.register_storage.as_ref())
                .map(|s| s.storage);
            let groups: [[Word; 2]; 4] = std::array::from_fn(|byte| {
                self.loopback
                    .dword_read(dmode, sticky, usize::from(pc) * 4 + byte, storage)
            });
            self.loopback.read_groups.insert(operation.into(), groups);
        }
        let groups = *self
            .loopback
            .read_groups
            .get(operation)
            .ok_or("internal: loopback read groups missing")?;
        // LFSR READ: the generator advances once per 4-UI group sent.
        if q == 3 && !sticky && dmode == DwordMode::Lfsr {
            for byte in 0..4 {
                let b = usize::from(pc) * 4 + byte;
                self.loopback.dword[b] = crate::loopback::step(
                    self.loopback.dword[b],
                    crate::loopback::DWORD_WIDTH,
                    crate::loopback::DWORD_TAPS,
                );
            }
            self.loopback.dword_updated = Some(now);
        }
        if index == 7 {
            self.loopback.read_groups.remove(operation);
        }
        let mut beat = crate::memory::Beat::default();
        let mut metadata = crate::memory::Metadata::default();
        let mut raw = crate::loopback::RawLanes::default();
        for (byte, halves) in groups.iter().enumerate() {
            let group = halves[usize::from(!first)];
            let set = |known: &mut u32, value: &mut u32, at: u32, logic: crate::pins::Logic| {
                if let Some(b) = logic.known() {
                    *known |= 1 << at;
                    *value |= u32::from(b) << at;
                }
            };
            for dq in 0..8u32 {
                let lane = 8 * byte as u32 + dq;
                set(
                    &mut beat.known_mask,
                    &mut beat.value,
                    lane,
                    group.bit(dword_bit(1 + dq, q)),
                );
            }
            let head = group.bit(dword_bit(0, q));
            let dbi = group.bit(dword_bit(9, q));
            let (mut k, mut v) = (u32::from(raw.dbi_known), u32::from(raw.dbi));
            set(&mut k, &mut v, byte as u32, dbi);
            (raw.dbi_known, raw.dbi) = (k as u8, v as u8);
            if byte < 2 {
                let (mut k, mut v) = (u32::from(metadata.known_mask), u32::from(metadata.value));
                set(&mut k, &mut v, byte as u32, head);
                (metadata.known_mask, metadata.value) = (k as _, v as _);
            } else {
                let (mut k, mut v) = (u32::from(raw.sev_known), u32::from(raw.sev));
                set(&mut k, &mut v, byte as u32 - 2, head);
                (raw.sev_known, raw.sev) = (k as u8, v as u8);
            }
        }
        beat.metadata = Some(metadata);
        // Section 6.8.2 g (REF:6050): in LFSR and Register read modes DPAR
        // carries a copy of the DWORD's logical DQ2 (DQ34 on PC1) with PL 0,
        // whatever MR0 RPAR says; reading the sticky bits leaves it
        // unspecified, as do the other modes (X).
        let dpar = if !sticky && matches!(dmode, DwordMode::Lfsr | DwordMode::Register) {
            if beat.known_mask & 4 != 0 {
                crate::pins::Logic::from(beat.value & 4 != 0)
            } else {
                crate::pins::Logic::X
            }
        } else {
            crate::pins::Logic::X
        };
        self.loopback
            .read_raw
            .insert(format!("{operation}#{index}"), (raw, dpar));
        self.observe(
            "ReadBeatProduced",
            operation,
            format!("obligation={operation}:beat{index}; DWORD loopback"),
            Some(beat),
            Some(index),
        );
        self.observe(
            "LoopbackReadBeat",
            operation,
            serde_json::to_string(&raw).map_err(|e| e.to_string())?,
            Some(beat),
            Some(index),
        );
        Ok(())
    }
}
