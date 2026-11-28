//! IEEE1500 12h/13h (section 13.5.15): the lane repair shadow drives the I/O
//! mapping; the hard register is fused and only reaches the shadow through a
//! chip reset. Both instructions are channel-local; HARD's device-wide
//! restriction (Table 133 note 4) is checked by the device containers.
use super::*;
use crate::{
    contracts::{FactRef, RuleRef, Scope},
    decision::{Blocker, CommandDecision, DecisionStatus as S, Evidence},
    ieee1500::{Instruction, PortEvent, PortState},
    lane_repair::{LaneRepairState, LaneVector, PendingRepair, RepairKind},
    response::{InterruptedRepair, RepairInterruption},
};
impl Simulator {
    /// The lane repair a WRST_n LOW at `at` interrupts (Table 134 notes
    /// 17/18; Table 106), as reported after the reset commits.
    pub(super) fn wrst_cut_lanes(&self, at: u64) -> Option<RepairInterruption> {
        let p = self
            .lane_repair
            .pending
            .as_ref()
            .filter(|p| SimTime(at) < p.until)?;
        let hard = p.kind == RepairKind::Hard;
        Some(RepairInterruption {
            repair: if hard {
                InterruptedRepair::HardLane
            } else {
                InterruptedRepair::SoftLane
            },
            origin: p.origin.clone(),
            cancelled_until: p.until,
            persistent: hard,
            detail: if hard {
                "lane fuses unknown; routing unknown after every chip reset".into()
            } else {
                "lane routing unknown until a chip reset reloads the fuses".into()
            },
        })
    }
    /// The channel's lane repair state after one port event, or None when
    /// lane repair is not configured. Violations are added to `out`.
    pub(super) fn prepare_wrapper_lanes(
        &self,
        at: u64,
        before: &PortState,
        after: &PortState,
        event: &PortEvent,
        reference: &FactRef,
        out: &mut CommandDecision,
    ) -> Result<Option<LaneRepairState>> {
        let Some(config) = &self.config.raw().lane_repair else {
            return Ok(None);
        };
        let mut next = self.lane_repair.clone();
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
        // Table 134 notes 17/18: tSLREP/tHLREP run from the loading UpdateWR
        // until the instruction is invalidated (a new WIR or WRST_n). An
        // early WRST_n (asynchronous, Table 106) executes; a WIR load is
        // refused.
        if matches!(event, PortEvent::Reset) {
            // A repair whose minimum time ends exactly now has completed.
            next.settle(SimTime(at));
            next.interrupt(SimTime(at), reference);
            return Ok(Some(next));
        }
        if let Some(pending) = &self.lane_repair.pending
            && SimTime(at) < pending.until
            && matches!(
                event,
                PortEvent::Falling {
                    select_wir: true,
                    update: true
                }
            )
        {
            block(
                S::NeedsAction,
                "lane repair minimum time (tSLREP/tHLREP)",
                "JESD238B.01 section 13.5.15; Table 134 notes 17/18",
                Some(pending.until),
                format!(
                    "{:?} lane repair instruction invalidated at {at} fs before it completes at {} fs",
                    pending.kind, pending.until.0
                ),
            );
        }
        next.settle(SimTime(at));
        let kind = match after.instruction {
            Instruction::SoftLaneRepair { .. } => RepairKind::Soft,
            Instruction::HardLaneRepair { .. } => RepairKind::Hard,
            _ => return Ok(Some(next)),
        };
        if after.reset_asserted || !after.selected() {
            return Ok(Some(next));
        }
        let loads = matches!(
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
        let data = update
            || matches!(
                event,
                PortEvent::Rising {
                    select_wir: false,
                    capture: true,
                    ..
                } | PortEvent::Rising {
                    select_wir: false,
                    shift: true,
                    ..
                }
            );
        // Section 13.5.15: only during initialization, before normal
        // operation (the text's example: before CK toggles). Model policy:
        // before initialization completes; loading the instruction and every
        // data register operation are checked, not only UpdateWR.
        if (loads || data) && self.lifecycle.state() == crate::lifecycle::InitState::Ready {
            block(
                S::NeedsAction,
                "lane repair before normal operation",
                "JESD238B.01 sections 6.7/13.5.15",
                None,
                "lane repair is only allowed during initialization, before normal operation".into(),
            );
        }
        // Table 133: HARD_LANE_REPAIR is in the destructive group from the
        // moment it is loaded (the wrapper marks the access then), so the
        // device-wide restriction and the RESET_n requirement (note 4)
        // start at the same point.
        if loads && kind == RepairKind::Hard {
            next.reset_required = true;
        }
        if !update {
            return Ok(Some(next));
        }
        let Some(vector) = LaneVector::from_bits(after.shifted_lanes())? else {
            block(
                S::Indeterminate,
                "LANE_REPAIR WDR evidence",
                "JESD238B.01 Table 124",
                None,
                "lane repair vector contains unknown bits".into(),
            );
            return Ok(Some(next));
        };
        if let Err(detail) = vector.validate() {
            block(
                S::NeedsAction,
                "LANE_REPAIR encoding",
                "JESD238B.01 Tables 45/46/51/124",
                None,
                detail,
            );
        }
        if let Some(pending) = &next.pending {
            block(
                S::NeedsAction,
                "lane repair minimum time (tSLREP/tHLREP)",
                "JESD238B.01 section 13.5.15; Table 134 notes 17/18",
                Some(pending.until),
                "a previous lane repair is still in progress".into(),
            );
        }
        let delay = match kind {
            RepairKind::Soft => &config.soft_delay,
            RepairKind::Hard => &config.hard_delay,
        };
        let until = SimTime(at).checked_add(crate::types::SimDuration(delay.value))?;
        match kind {
            RepairKind::Soft => {
                // Non-persistent; the vector replaces the shadow as a whole.
                next.set_shadow(vector);
            }
            RepairKind::Hard => {
                if vector.repaired_fields() != 1 {
                    block(
                        S::NeedsAction,
                        "one broken lane per hard repair",
                        "JESD238B.01 section 13.5.15",
                        None,
                        "HARD_LANE_REPAIR programs exactly one broken lane per UpdateWR; other fields Fh".into(),
                    );
                }
                let paired = |f: usize| -> [usize; 2] {
                    match f {
                        0 | 1 => [0, 1],
                        2 | 3 => [2, 3],
                        4 | 5 => [4, 5],
                        6 | 7 => [6, 7],
                        _ => [8, 9],
                    }
                };
                if next.hard_unknown.is_some() {
                    block(
                        S::Indeterminate,
                        "lane fuses after WRST_n interruption",
                        "JESD238B.01 section 13.5.15; Table 134 note 18; Table 106",
                        None,
                        "an interrupted hard lane repair left the fuse image unknown".into(),
                    );
                }
                if (0..10)
                    .any(|f| vector.0[f] != 0xf && paired(f).iter().any(|g| next.hard.0[*g] != 0xf))
                {
                    block(
                        S::Unsupported,
                        "repeated hard lane repair of one group",
                        "JESD238B.01 section 13.5.15",
                        None,
                        "re-fusing an already repaired redundant group is vendor specific".into(),
                    );
                }
                // The fuses take it once tHLREP has elapsed (`settle`); the
                // active mapping does not change until an external chip
                // reset (section 13.5.15).
                next.reset_required = true;
            }
        }
        next.pending = Some(PendingRepair {
            kind,
            vector,
            at: SimTime(at),
            until,
            origin: reference.clone(),
        });
        Ok(Some(next))
    }
}
