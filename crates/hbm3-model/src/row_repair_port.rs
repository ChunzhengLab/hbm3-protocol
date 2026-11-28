//! IEEE1500 07h/08h/19h/1Ah/1Bh: memory array repair (sections 13.5.5,
//! 13.5.6, 13.5.20, 13.5.21, 6.12). The port supplies the WDR; this file
//! decides the repair's effect, its preconditions and its minimum times.
//! Vendor-defined outcomes (resource allocation beyond the declared count,
//! self-test results, phase timing) are refused or kept unknown.
use super::*;
use crate::{
    contracts::{FactRef, RuleRef, Scope},
    decision::{Blocker, CommandDecision, DecisionStatus as S, Evidence},
    ieee1500::{DestructiveAccess, Instruction, PortEvent, PortState},
    response::{InterruptedRepair, RepairInterruption},
    row_repair::{
        PendingRowRepair, RepairVector, RowGroup, RowRepairKind, RowRepairState, SelfRepairRun,
        SoftRepair,
    },
};
/// A row repair successor and the row groups whose data it leaves unknown.
pub(super) struct PreparedRows {
    pub state: RowRepairState,
    pub invalidate: Vec<(RowGroup, &'static str)>,
    /// Repairs WRST_n LOW interrupted; reported after the reset commits.
    pub interrupted: Vec<RepairInterruption>,
}
impl Simulator {
    /// A bank that is not in the idle state at protocol time `at`: open
    /// without a close certain to complete by `at`, still precharging or
    /// refreshing, or with a scheduled close completing after `at`. Valid for
    /// an `at` at or after the bank's last accepted command.
    pub(crate) fn first_busy_bank(&self, at: u64) -> Result<Option<BankKey>> {
        for pc in 0..2 {
            for bank in self.pc_banks(pc)? {
                let close = self.scheduled_close(bank)?;
                let busy = match self.bank(bank) {
                    BankState::Active { .. } => close.is_none_or(|t| t > at),
                    BankState::Precharging { until } | BankState::Refreshing { until } => {
                        until > at
                    }
                    BankState::Idle => close.is_some_and(|t| t > at),
                };
                if busy {
                    return Ok(Some(bank));
                }
            }
        }
        Ok(None)
    }
    /// A bank that was not idle at some time from `at` to now: busy at the
    /// later of the two, or idle again only after `at` (section 13.5.6: idle
    /// for as long as the instruction is loaded).
    pub(crate) fn busy_since(&self, at: u64) -> Result<Option<BankKey>> {
        if let Some(bank) = self.first_busy_bank(at.max(self.now))? {
            return Ok(Some(bank));
        }
        Ok(self
            .idle_since
            .iter()
            .find(|(_, t)| **t > at)
            .map(|(bank, _)| *bank))
    }
    /// The latest unconfirmed scheduled close (auto precharge) of `bank`;
    /// one that cannot be projected (failed or waiting for evidence) never
    /// closes the bank.
    fn scheduled_close(&self, bank: BankKey) -> Result<Option<u64>> {
        let mut latest: Option<u64> = None;
        for plan in self.contracts.plans().filter(|p| p.cancellation.is_none()) {
            let Some(close) = &plan.scheduled_close else {
                continue;
            };
            let done = plan.fact(close.completion);
            if close.bank != bank || done.status == crate::contracts::Status::Confirmed {
                continue;
            }
            let reference = FactRef {
                operation: plan.id.clone(),
                fact: close.completion,
            };
            let at = if self
                .contracts
                .projection_status(&reference, SimTime(self.now))?
                == crate::contracts::EvaluationStatus::Allowed
            {
                done.at.0
            } else {
                u64::MAX
            };
            latest = Some(latest.map_or(at, |l| l.max(at)));
        }
        Ok(latest)
    }
    pub(super) fn prepare_wrapper_rows(
        &self,
        at: u64,
        before: &PortState,
        after: &PortState,
        event: &PortEvent,
        reference: &FactRef,
        out: &mut CommandDecision,
    ) -> Result<Option<PreparedRows>> {
        let Some(config) = &self.config.raw().row_repair else {
            return Ok(None);
        };
        let mut next = self.row_repair.clone();
        let mut invalidate = vec![];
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
        let loads = matches!(
            event,
            PortEvent::Falling {
                select_wir: true,
                update: true
            }
        );
        // Table 134 notes 9/10: tSREP/tHREP run until the instruction is
        // invalidated (a new WIR or WRST_n). WRST_n is asynchronous (Table
        // 106): it cannot be refused, so an early one executes and leaves
        // the repair's outcome unknown; a new WIR load is refused.
        if matches!(event, PortEvent::Reset) {
            // A repair whose minimum time ends exactly now has completed.
            next.settle(SimTime(at));
            let cut = next.interrupt(SimTime(at));
            invalidate.extend(
                cut.groups
                    .iter()
                    .map(|g| (*g, "repair interrupted by WRST_n")),
            );
            let mut interrupted: Vec<_> = cut
                .repairs
                .into_iter()
                .map(|p| {
                    let hard = p.kind == RowRepairKind::Hard;
                    RepairInterruption {
                        repair: if hard {
                            InterruptedRepair::HardRow
                        } else {
                            InterruptedRepair::SoftRow
                        },
                        origin: p.origin,
                        cancelled_until: p.until,
                        persistent: hard,
                        detail: match (p.hard, p.soft) {
                            (Some(g), _) => {
                                format!("fuses of {g:?} unknown; bank resources unknown")
                            }
                            (None, Some(g)) => {
                                format!("soft mapping of {g:?} unknown until RESET_n")
                            }
                            (None, None) => "no repair mapping was changed".into(),
                        },
                    }
                })
                .collect();
            if let Some((origin, until)) = cut.self_repair {
                interrupted.push(RepairInterruption {
                    repair: InterruptedRepair::SelfRepair,
                    origin,
                    cancelled_until: until,
                    persistent: true,
                    detail: "SR_PROGRESS and the SID's result unknown; repaired rows and shared resources unknown".into(),
                });
            }
            return Ok(Some(PreparedRows {
                state: next,
                invalidate,
                interrupted,
            }));
        }
        if let Some(pending) = &self.row_repair.pending
            && loads
            && SimTime(at) < pending.until
        {
            block(
                S::NeedsAction,
                "row repair minimum time (tSREP/tHREP)",
                "JESD238B.01 Table 134 notes 9/10",
                Some(pending.until),
                format!(
                    "{:?} repair instruction invalidated at {at} fs before it completes at {} fs",
                    pending.kind, pending.until.0
                ),
            );
        }
        // Section 6.12: SELF_REP must be kept in the WIR while it runs.
        if let Some(until) = self.row_repair.self_repair_running(SimTime(at))
            && loads
        {
            block(
                S::NeedsAction,
                "SELF_REP kept in WIR",
                "JESD238B.01 section 6.12; Table 67",
                Some(until),
                format!(
                    "self repair may run until {} fs; SELF_REP must stay in the WIR",
                    until.0
                ),
            );
        }
        next.settle(SimTime(at));
        if matches!(after.instruction, Instruction::HsRepCap { .. })
            && after.selected()
            && !after.reset_asserted
            && matches!(
                event,
                PortEvent::Rising {
                    select_wir: false,
                    capture: true,
                    ..
                }
            )
        {
            next.capacity_queried = true;
        }
        if after.reset_asserted {
            return Ok(Some(PreparedRows {
                state: next,
                invalidate,
                interrupted: vec![],
            }));
        }
        let selected = after.selected();
        // Bank idle while loaded: SOFT_REPAIR on the selected channel (note
        // 5), HARD_REPAIR on every channel (section 13.5.6), SELF_REP on the
        // selected group (section 6.12). Loading checks the state; ACT is
        // refused while the instruction stays loaded.
        let idle_rule = match after.instruction {
            Instruction::SoftRepair { .. } if selected => Some((
                "JESD238B.01 section 13.5.5; Table 133 note 5",
                "SOFT_REPAIR",
            )),
            Instruction::HardRepair { .. } => Some(("JESD238B.01 section 13.5.6", "HARD_REPAIR")),
            Instruction::SelfRep { .. } if selected => {
                Some(("JESD238B.01 section 6.12", "SELF_REP"))
            }
            _ => None,
        };
        if loads {
            next.loaded_at = idle_rule.is_some().then_some(SimTime(at));
        }
        if loads
            && let Some((source, name)) = idle_rule
            && let Some(bank) = self.first_busy_bank(at)?
        {
            block(
                S::NeedsAction,
                "bank idle while repair instruction is loaded",
                source,
                None,
                format!("{name} requires every bank idle; {bank:?} is not"),
            );
        }
        // Table 133 note 4: a hard or self repair, from the moment it is
        // loaded on a selected channel, bars normal operation on every
        // channel until an external RESET_n (same start as the destructive
        // effect; design decision #19 for HARD_LANE_REPAIR).
        if loads
            && selected
            && let Some(name) = match after.instruction {
                Instruction::HardRepair { .. } => Some("HARD_REPAIR"),
                Instruction::SelfRep { .. } => Some("SELF_REP"),
                _ => None,
            }
            && next.reset_required.is_none()
        {
            next.reset_required = Some(DestructiveAccess {
                operation: reference.operation.clone(),
                at: SimTime(at),
                instruction: name.into(),
            });
        }
        let update = matches!(
            event,
            PortEvent::Falling {
                select_wir: false,
                update: true
            }
        );
        if !update || !selected {
            return Ok(Some(PreparedRows {
                state: next,
                invalidate,
                interrupted: vec![],
            }));
        }
        match after.instruction {
            Instruction::SoftRepair { .. } | Instruction::HardRepair { .. } => {
                let hard = matches!(after.instruction, Instruction::HardRepair { .. });
                let Some(vector) = RepairVector::from_bits(after.shifted_rows())? else {
                    block(
                        S::Indeterminate,
                        "repair WDR evidence",
                        "JESD238B.01 Tables 114/115",
                        None,
                        "repair vector contains unknown bits".into(),
                    );
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                };
                if !vector.start {
                    // START=0: the sequence is not initiated.
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                }
                if let Some(pending) = &next.pending {
                    block(
                        S::NeedsAction,
                        "row repair minimum time (tSREP/tHREP)",
                        "JESD238B.01 Table 134 notes 9/10",
                        Some(pending.until),
                        "a previous repair is still in progress".into(),
                    );
                }
                if !next.capacity_queried && !vector.undo && !vector.lock {
                    block(
                        S::NeedsAction,
                        "HS_REP_CAP before repair",
                        "JESD238B.01 section 13.5.20",
                        None,
                        "the host shall use HS_REP_CAP before performing a hard or soft repair"
                            .into(),
                    );
                }
                let catalog = crate::act::Catalog::embedded()?;
                if catalog
                    .validate_address(
                        &self.config.raw().density_code,
                        crate::types::Address {
                            channel: 0,
                            pc: vector.target.pc,
                            sid: vector.target.sid,
                            bank: vector.target.bank,
                            row: vector.row,
                        },
                    )
                    .is_err()
                {
                    block(
                        S::NeedsAction,
                        "repair address",
                        "JESD238B.01 Tables 4/114/115",
                        None,
                        format!(
                            "repair address {:?} row {:#x} is outside this device's geometry",
                            vector.target, vector.row
                        ),
                    );
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                }
                // Table 120 PPR_RA: the vendor's repair granularity.
                let Some(ignored) = self
                    .config
                    .raw()
                    .device_identity
                    .as_ref()
                    .and_then(|d| d.ppr_ignored_row_bits)
                else {
                    block(
                        S::Unsupported,
                        "repair granularity",
                        "JESD238B.01 section 13.5.5; Table 120",
                        None,
                        "the rows one repair replaces are vendor specific; declare DEVICE_ID PPR_RA".into(),
                    );
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                };
                let group = RowGroup {
                    bank: vector.target,
                    row: vector.row & !u32::from(ignored),
                    ignored,
                };
                // An interrupted repair left this bank's mapping or fuses
                // unknown; no later repair there is certified until the
                // soft part reverts (RESET_n) — the fuse part never does.
                if next.repair_unknown(vector.target) {
                    block(
                        S::Indeterminate,
                        "repair state after WRST_n interruption",
                        "JESD238B.01 Table 134 notes 9/10; Table 106",
                        None,
                        format!(
                            "{:?}: an interrupted repair left the bank's repair state unknown",
                            vector.target
                        ),
                    );
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                }
                let delay = if hard {
                    &config.hard_delay
                } else {
                    &config.soft_delay
                };
                let until = SimTime(at).checked_add(crate::types::SimDuration(delay.value))?;
                let matching: Vec<usize> = next
                    .soft
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| s.group.contains(vector.target, vector.row))
                    .map(|(i, _)| i)
                    .collect();
                let hard_repaired = next
                    .hard
                    .iter()
                    .any(|g| g.contains(vector.target, vector.row));
                if hard {
                    if vector.lock || vector.undo {
                        block(
                            S::NeedsAction,
                            "HARD_REPAIR reserved bits",
                            "JESD238B.01 Table 115",
                            None,
                            "HARD_REPAIR bits [25:24] are reserved".into(),
                        );
                    }
                    let reported = (!next.capacity_unknown.contains(&vector.target))
                        .then(|| {
                            next.capacity
                                .get(&crate::row_repair::bank_index(vector.target))
                                .copied()
                        })
                        .flatten();
                    match reported {
                        None => block(
                            S::Unsupported,
                            "repair resources",
                            "JESD238B.01 sections 13.5.5/13.5.20",
                            None,
                            "the bank's repair resources are vendor specific and not declared".into(),
                        ),
                        Some(0) => block(
                            S::Unsupported,
                            "hard repair without resources",
                            "JESD238B.01 sections 13.5.6/13.5.20",
                            None,
                            "the outcome of HARD_REPAIR on a bank without resources is not specified".into(),
                        ),
                        Some(_) => {}
                    }
                    if hard_repaired {
                        block(
                            S::Unsupported,
                            "repeated hard repair",
                            "JESD238B.01 section 13.5.6",
                            None,
                            "hard repair of an already fused row group is vendor specific".into(),
                        );
                    }
                    if next.soft.iter().any(|s| s.group.bank == vector.target) {
                        block(
                            S::Unsupported,
                            "hard repair beside soft repairs",
                            "JESD238B.01 sections 13.5.5/13.5.6",
                            None,
                            "which resource a hard repair takes while soft repairs hold resources in the bank is vendor specific".into(),
                        );
                    }
                    // The chip reset of note 4 must follow the programming:
                    // a reset since loading leaves none, so it starts here.
                    if next.reset_required.is_none() {
                        next.reset_required = Some(DestructiveAccess {
                            operation: reference.operation.clone(),
                            at: SimTime(at),
                            instruction: "HARD_REPAIR".into(),
                        });
                    }
                    next.pending = Some(PendingRowRepair {
                        kind: RowRepairKind::Hard,
                        hard: Some(group),
                        soft: None,
                        at: SimTime(at),
                        until,
                        origin: reference.clone(),
                    });
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                }
                if vector.undo && vector.lock {
                    block(
                        S::NeedsAction,
                        "SOFT_REPAIR UNDO and LOCK",
                        "JESD238B.01 section 13.5.5",
                        None,
                        "SOFT_REPAIR_UNDO and SOFT_REPAIR_LOCK must not both be 1".into(),
                    );
                } else if vector.undo || vector.lock {
                    // PC/SID/bank (and the row when several resources are in
                    // use) identify the resource (section 13.5.5).
                    let [index] = matching[..] else {
                        block(
                            S::Unsupported,
                            "soft repair resource identity",
                            "JESD238B.01 section 13.5.5",
                            None,
                            "UNDO/LOCK without exactly one matching soft repair is vendor specific"
                                .into(),
                        );
                        return Ok(Some(PreparedRows {
                            state: next,
                            invalidate,
                            interrupted: vec![],
                        }));
                    };
                    if vector.lock {
                        next.soft[index].locked = true;
                    } else if !next.soft[index].locked {
                        // The original row returns; it was not refreshed
                        // while mapped out (section 13.5.5).
                        let undone = next.soft.remove(index);
                        invalidate.push((undone.group, "SOFT_REPAIR undo"));
                    }
                    // A locked resource cannot be undone: no effect.
                } else if !matching.is_empty() || hard_repaired {
                    block(
                        S::Unsupported,
                        "repeated soft repair",
                        "JESD238B.01 section 13.5.5",
                        None,
                        "a further repair of an already repaired row is vendor specific".into(),
                    );
                } else {
                    match next.soft_available(vector.target) {
                        None => block(
                            S::Unsupported,
                            "repair resources",
                            "JESD238B.01 sections 13.5.5/13.5.20",
                            None,
                            "the bank's repair resources are vendor specific and not declared"
                                .into(),
                        ),
                        // Section 13.5.5: without a resource the DRAM ignores
                        // the programming sequence.
                        Some(0) => {}
                        Some(_) => {
                            next.soft.push(SoftRepair {
                                group,
                                locked: false,
                            });
                            // The spare row holds no data evidence.
                            invalidate.push((group, "SOFT_REPAIR"));
                        }
                    }
                }
                next.pending = Some(PendingRowRepair {
                    kind: RowRepairKind::Soft,
                    hard: None,
                    soft: Some(group),
                    at: SimTime(at),
                    until,
                    origin: reference.clone(),
                });
            }
            Instruction::SelfRep { .. } => {
                let Some(selfr) = &config.self_repair else {
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                };
                let bits = after.shifted_self_repair();
                let field = |lo: usize, width: usize| -> Option<u8> {
                    (0..width).try_fold(0u8, |acc, i| {
                        bits.get(lo + i)?.known().map(|b| acc | (u8::from(b) << i))
                    })
                };
                let shared = self
                    .config
                    .raw()
                    .device_identity
                    .as_ref()
                    .and_then(|d| d.shared_repair_resources);
                // SHARED_OVERRIDE is a don't-care without shared resources
                // (Table 131 note 2).
                let override_bit = if shared == Some(false) {
                    Some(0)
                } else {
                    field(8, 1)
                };
                let (Some(rep_type), Some(sid), Some(rate), Some(override_bit)) =
                    (field(2, 2), field(4, 2), field(6, 2), override_bit)
                else {
                    block(
                        S::Indeterminate,
                        "SELF_REP WDR evidence",
                        "JESD238B.01 Table 131",
                        None,
                        "SELF_REP control fields contain unknown bits".into(),
                    );
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                };
                if let SelfRepairRun::Running {
                    rep_type: running, ..
                } = next.self_repair.run
                {
                    if rep_type != 0 {
                        block(
                            S::NeedsAction,
                            "self repair in progress",
                            "JESD238B.01 section 6.12; Table 131",
                            next.self_repair_running(SimTime(at)),
                            "a self repair is still running".into(),
                        );
                    } else if running == 0b01 {
                        // Table 131 note 1: self-test can be cancelled.
                        next.self_repair.run = SelfRepairRun::Cancelled {
                            until: SimTime(at)
                                .checked_add(crate::types::SimDuration(selfr.cancel_max.value))?,
                        };
                    } else if running == 0b11 {
                        block(
                            S::Indeterminate,
                            "self repair cancel phase",
                            "JESD238B.01 Table 131 note 1",
                            None,
                            "cancel stops only the self-test phase; which phase runs is the vendor's".into(),
                        );
                    } else {
                        block(
                            S::Unsupported,
                            "cancel during auto-repair",
                            "JESD238B.01 Table 131 note 1",
                            None,
                            "the effect of cancel on an auto-repair-only run is not specified"
                                .into(),
                        );
                    }
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                }
                if rep_type == 0 {
                    return Ok(Some(PreparedRows {
                        state: next,
                        invalidate,
                        interrupted: vec![],
                    }));
                }
                if let SelfRepairRun::Cancelled { until } = next.self_repair.run
                    && SimTime(at) < until
                {
                    block(
                        S::NeedsAction,
                        "tSELF_CANCEL",
                        "JESD238B.01 section 6.12; Table 67",
                        Some(until),
                        "another self repair must wait tSELF_CANCEL after a cancel".into(),
                    );
                }
                if rate == 0b11 {
                    block(
                        S::NeedsAction,
                        "SELFR_REP_RATE",
                        "JESD238B.01 Table 131",
                        None,
                        "SELFR_REP_RATE 11b is reserved".into(),
                    );
                }
                if after.supported_sids & (1 << sid) == 0 {
                    block(
                        S::NeedsAction,
                        "self repair SID",
                        "JESD238B.01 Tables 4/131",
                        None,
                        format!("SID{sid} is not present in this stack"),
                    );
                }
                if shared != Some(false)
                    && next
                        .soft
                        .iter()
                        .map(|r| &r.group)
                        .chain(&next.soft_unknown)
                        .any(|g| g.bank.sid == sid)
                {
                    block(
                        S::Unsupported,
                        "self repair beside soft repairs",
                        "JESD238B.01 section 6.12",
                        None,
                        "with shared resources, self repair over remaining soft repairs is not guaranteed; undo them or reset first".into(),
                    );
                }
                let max = match rep_type {
                    0b11 => &selfr.heal_max,
                    0b10 => &selfr.repair_max,
                    _ => &selfr.test_max,
                };
                let until = SimTime(at).checked_add(crate::types::SimDuration(max.value))?;
                let sid_index = usize::from(sid);
                // Section 6.12: auto-repair without a previous self-test has
                // no failing addresses and reports 00b; any other outcome is
                // the vendor's.
                let repairs = rep_type & 0b10 != 0
                    && (rep_type & 1 != 0 || next.self_repair.tested[sid_index]);
                next.self_repair.results[sid_index] = (!repairs && rep_type == 0b10).then_some(0);
                if rep_type & 1 != 0 {
                    next.self_repair.tested[sid_index] = true;
                }
                // Shared resources: repairs change HS_REP_CAP by a vendor
                // amount (section 6.12, Table 68), except that a bank with
                // none stays at none and, without SHARED_OVERRIDE, the last
                // resource is left for the host.
                if repairs && shared != Some(false) {
                    for pc in 0..2 {
                        for bank in 0..16 {
                            let key = BankKey { pc, sid, bank };
                            let known = (!next.capacity_unknown.contains(&key))
                                .then(|| {
                                    next.capacity
                                        .get(&crate::row_repair::bank_index(key))
                                        .copied()
                                })
                                .flatten();
                            let fixed = match known {
                                Some(0) => true,
                                Some(1) => override_bit == 0,
                                _ => false,
                            };
                            if !fixed {
                                next.self_repair.capacity_unknown_on_completion.push(key);
                            }
                        }
                    }
                }
                if next.reset_required.is_none() {
                    next.reset_required = Some(DestructiveAccess {
                        operation: reference.operation.clone(),
                        at: SimTime(at),
                        instruction: "SELF_REP".into(),
                    });
                }
                next.self_repair.run_override = override_bit == 1;
                next.self_repair.run_shared = shared;
                next.self_repair.declared = None;
                next.self_repair.run = SelfRepairRun::Running {
                    rep_type,
                    sid,
                    at: SimTime(at),
                    until,
                    origin: reference.clone(),
                };
            }
            _ => {}
        }
        Ok(Some(PreparedRows {
            state: next,
            invalidate,
            interrupted: vec![],
        }))
    }
}
