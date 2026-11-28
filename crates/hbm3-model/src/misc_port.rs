//! IEEE1500 14h CHANNEL_DISABLE and 16h/17h WOSC_RUN/WOSC_COUNT (sections
//! 13.5.16, 13.5.18, 6.10.1).
use super::*;
use crate::{
    contracts::{RuleRef, Scope},
    decision::{Blocker, CommandDecision, DecisionStatus as S, Evidence},
    ieee1500::{Instruction, PortEvent, PortState},
};
pub(super) struct PreparedMisc {
    pub wosc: crate::wosc::WoscState,
    pub disable: bool,
    pub non_bypass_loaded: bool,
}
impl Simulator {
    pub(super) fn prepare_wrapper_misc(
        &self,
        at: u64,
        before: &PortState,
        after: &PortState,
        event: &PortEvent,
        out: &mut CommandDecision,
    ) -> Result<PreparedMisc> {
        let mut prepared = PreparedMisc {
            wosc: self.wosc.clone(),
            disable: false,
            non_bypass_loaded: self.non_bypass_loaded,
        };
        if after.reset_asserted {
            return Ok(prepared);
        }
        let mut block = |status: S, rule: &str, source: &str, detail: String| {
            out.blockers.push(Blocker {
                facts: vec![],
                status,
                scope: Scope::Channel,
                rule: RuleRef::new(rule, source),
                at: SimTime(at),
                conditional_earliest_start: None,
                evidence: Evidence::References(vec![Cause::Fact(before.evidence_ref())]),
                detail,
            });
        };
        let load = matches!(
            event,
            PortEvent::Falling {
                select_wir: true,
                update: true
            }
        );
        let update = matches!(
            event,
            PortEvent::Falling {
                select_wir: false,
                update: true
            }
        );
        // Section 13.5.16: the all-channel form needs that only BYPASS or
        // DEVICE_ID were loaded since the reset, before this instruction.
        if load
            && let Instruction::ChannelDisable {
                channel_select: 0x1f,
            } = after.instruction
            && self.non_bypass_loaded
        {
            block(
                S::NeedsAction,
                "all-channel CHANNEL_DISABLE history",
                "JESD238B.01 section 13.5.16",
                "only BYPASS or DEVICE_ID may precede the all-channel CHANNEL_DISABLE".into(),
            );
        }
        // Any other loaded instruction, including a single-channel
        // CHANNEL_DISABLE, ends the eligibility. The all-channel form itself
        // does not (reloading it adds no other instruction; project reading).
        if load
            && !matches!(
                after.instruction,
                Instruction::Bypass
                    | Instruction::DeviceId { .. }
                    | Instruction::ChannelDisable {
                        channel_select: 0x1f
                    }
            )
        {
            prepared.non_bypass_loaded = true;
        }
        if !update {
            return Ok(prepared);
        }
        match after.instruction {
            Instruction::ChannelDisable { .. } if after.selected() => {
                match after
                    .shifted_channel_disable()
                    .and_then(super::super::pins::Logic::known)
                {
                    None => block(
                        S::Indeterminate,
                        "CHANNEL_DISABLE WDR evidence",
                        "JESD238B.01 Table 125",
                        "CHANNEL_DISABLE bit is unknown".into(),
                    ),
                    // Writing 0 does not re-enable (section 13.5.16).
                    Some(false) => {}
                    Some(true) => {
                        // After tINIT3 and before CK starts (Figure 7).
                        if self.lifecycle.state() == crate::lifecycle::InitState::Ready
                            || self.lifecycle.clock_started()
                        {
                            block(
                                S::NeedsAction,
                                "CHANNEL_DISABLE window",
                                "JESD238B.01 section 13.5.16; Figure 7",
                                "CHANNEL_DISABLE must be set before CK starts after the reset"
                                    .into(),
                            );
                        }
                        prepared.disable = true;
                    }
                }
            }
            Instruction::WoscRun => match after
                .shifted_wosc_run()
                .and_then(super::super::pins::Logic::known)
            {
                None => block(
                    S::Indeterminate,
                    "WOSC_RUN WDR evidence",
                    "JESD238B.01 Table 127",
                    "WOSC_RUN bit is unknown".into(),
                ),
                Some(true) => prepared.wosc.start(SimTime(at)),
                Some(false) => {
                    let period = self
                        .config
                        .raw()
                        .wosc
                        .as_ref()
                        .and_then(|w| w.period.as_ref())
                        .map(|p| p.value);
                    prepared.wosc.stop(SimTime(at), period);
                }
            },
            _ => {}
        }
        Ok(prepared)
    }
}
