//! JESD238B.01 bindings for the fixed CK, PL=0 logical data contract.
//! A column operation is compiled once; consumers never reconstruct WL/WR.
use crate::{
    Result,
    config::{Timing, ValidatedConfig},
    contracts::*,
    device::BankKey,
    memory::BurstAddress,
    types::SimTime,
};
use std::collections::BTreeMap;

pub(crate) struct ColumnInput {
    pub id: String,
    pub start: u64,
    pub decode_complete: u64,
    pub address: BurstAddress,
    pub write: bool,
    pub automatic: bool,
    pub activation: Option<u64>,
    pub mode: ModeSnapshot,
}
fn add(a: u64, b: u64) -> Result<u64> {
    a.checked_add(b).ok_or("plan time overflow".into())
}
fn cycles(n: u64, ck: u64) -> Result<u64> {
    n.checked_mul(ck).ok_or("plan cycle overflow".into())
}
fn rule(id: &str, source: &str) -> RuleRef {
    RuleRef::new(id, source)
}

pub(crate) fn close_requirement(
    bank: BankKey,
    at: u64,
    ck: u64,
    id: &str,
    source: &str,
) -> Requirement {
    Requirement {
        capability: Capability::CloseRow,
        target: Some(bank),
        at: SimTime(at),
        edge: if at.is_multiple_of(ck) {
            Edge::Rising
        } else {
            Edge::Falling
        },
        forecast: false,
        evidence: rule(id, source),
    }
}
pub(crate) fn power_down_requirement(at: u64) -> Requirement {
    Requirement {
        capability: Capability::PowerDown,
        target: None,
        at: SimTime(at),
        edge: Edge::Rising,
        forecast: false,
        evidence: rule(
            "PDE entry timing",
            "JESD238B.01 Table 93 tRDPDE/tWRPDE/tWRAPDE; notes 20,21",
        ),
    }
}
pub(crate) fn self_refresh_requirement(at: u64) -> Requirement {
    Requirement {
        capability: Capability::SelfRefresh,
        target: None,
        at: SimTime(at),
        edge: Edge::Rising,
        forecast: false,
        evidence: rule(
            "tRDSRE",
            "JESD238B.01 section 6.3.4.2; Figure 56 note 3; Table 93",
        ),
    }
}

pub(crate) fn compile(input: ColumnInput, config: &ValidatedConfig) -> Result<OperationPlan> {
    let ck = input.mode.ck_fs;
    let bank = BankKey {
        pc: input.address.pc,
        sid: input.address.sid,
        bank: input.address.bank,
    };
    let latency = if input.write {
        input.mode.wl_cycles
    } else {
        input.mode.rl_cycles
    };
    let first = add(input.start, cycles(latency, ck)?)?;
    let end = add(first, cycles(2, ck)?)?;
    let burst_rule = rule(
        "BL8",
        if input.write {
            "JESD238B.01 section 6.3.3.3.3; Figures 40-42,44"
        } else {
            "JESD238B.01 section 6.3.3.2; Figure 31"
        },
    );
    let mut plan = OperationPlan {
        id: input.id,
        start: SimTime(input.start),
        decode_complete: SimTime(input.decode_complete),
        address: input.address,
        mode: input.mode,
        facts: BTreeMap::new(),
        resources: vec![],
        obligations: vec![],
        restrictions: vec![],
        requirements: vec![],
        scheduled_close: None,
        cancellation: None,
        physical_failures: vec![],
    };
    plan.add_fact(FactKey::DataStart, first, vec![], burst_rule.clone());
    // E is the exclusive end of the data interval, not the eighth sample.
    plan.add_fact(
        FactKey::DataEnd,
        end,
        (0..8).map(Dependency::Obligation).collect(),
        burst_rule.clone(),
    );
    plan.resources.push(ResourceClaim {
        pc: bank.pc,
        start: FactKey::DataStart,
        end: FactKey::DataEnd,
        evidence: burst_rule.clone(),
    });
    for index in 0..8 {
        plan.obligations.push(Obligation {
            index,
            at: SimTime(add(first, cycles(u64::from(index), ck / 4)?)?),
            owner: if input.write {
                Responsibility::Controller
            } else {
                Responsibility::Device
            },
            status: Status::Planned,
            supplied: None,
            failure: None,
            input_evidence: None,
            evidence: burst_rule.clone(),
        });
    }
    let timing = |t| config.timing(t).map(|d| d.0);
    let close_rule = rule(
        if input.write { "Wr" } else { "Rtp" },
        "JESD238B.01 Table 33; section 6.3.2.4; Table 93 note 32; Figure 44",
    );
    let reference = if input.write { end } else { input.start };
    let delay = timing(if input.write { Timing::Wr } else { Timing::Rtp })?;
    // Read data may still be being output when a row closes; write data must
    // have actually arrived. These dependencies deliberately differ.
    let close_deps = if input.write {
        vec![Dependency::Fact(FactKey::DataEnd)]
    } else {
        vec![]
    };
    plan.add_fact(
        FactKey::RowCloseReady,
        add(reference, delay)?,
        close_deps.clone(),
        close_rule.clone(),
    );
    plan.add_fact(
        FactKey::RowCloseFallingReady,
        add(reference, add(cycles(delay.div_ceil(ck), ck)?, ck / 2)?)?,
        close_deps,
        close_rule,
    );
    plan.restrictions.push(Restriction {
        capability: Capability::CloseRow,
        scope: Scope::Bank(bank),
        bound: FactKey::RowCloseReady,
        falling_bound: Some(FactKey::RowCloseFallingReady),
    });
    if input.write {
        for (key, param, scope) in [
            (
                FactKey::ReadSameGroupReady,
                Timing::WtrLong,
                Scope::SameGroup(bank),
            ),
            (
                FactKey::ReadOtherGroupReady,
                Timing::WtrShort,
                Scope::OtherGroupInPc(bank),
            ),
        ] {
            plan.add_fact(
                key,
                add(end, timing(param)?)?,
                vec![Dependency::Fact(FactKey::DataEnd)],
                rule(&format!("{param:?}"), "JESD238B.01 Table 33; Figure 43"),
            );
            plan.restrictions.push(Restriction {
                capability: Capability::ReadColumn,
                scope,
                bound: key,
                falling_bound: None,
            });
        }
    } else {
        plan.requirements.push(Requirement {
            capability: Capability::ReadColumn,
            target: Some(bank),
            at: plan.start,
            edge: Edge::Rising,
            forecast: false,
            evidence: rule("Wtr", "JESD238B.01 Table 33; Figure 43"),
        });
    }
    if let Some(pd) = &config.raw().power_down {
        let (at, evidence) = if input.write {
            let wr = if input.automatic {
                plan.mode.wr_cycles
            } else {
                delay.div_ceil(ck)
            };
            (
                add(end, cycles(add(1, wr)?, ck)?)?,
                rule(
                    if input.automatic { "tWRAPDE" } else { "tWRPDE" },
                    "JESD238B.01 Table 93 notes 20,21",
                ),
            )
        } else {
            (
                add(end, cycles(pd.read_tail_cycles.value, ck)?)?,
                rule(
                    "tRDPDE",
                    "JESD238B.01 Table 93 tRDPDE; PL=0, configured output tail",
                ),
            )
        };
        plan.add_fact(
            FactKey::PowerDownReady,
            at,
            vec![Dependency::Fact(if input.write && !input.automatic {
                FactKey::RowCloseReady
            } else {
                FactKey::DataEnd
            })],
            evidence,
        );
        plan.restrictions.push(Restriction {
            capability: Capability::PowerDown,
            scope: Scope::Channel,
            bound: FactKey::PowerDownReady,
            falling_bound: None,
        });
    }
    if !input.write
        && let Some(sr) = &config.raw().self_refresh
    {
        plan.add_fact(
            FactKey::SelfRefreshReady,
            add(input.start, sr.read_to_entry.value.max(cycles(add(plan.mode.rl_cycles, 3)?, ck)?))?,
            vec![Dependency::Fact(FactKey::DataEnd)],
            rule("tRDSRE", &format!("JESD238B.01 section 6.3.4.2; Table 93; PL=0; RL={} CK; parameter={} {:?}; {:?}: {} / {}", plan.mode.rl_cycles, sr.read_to_entry.value, sr.read_to_entry.unit, sr.read_to_entry.evidence.kind, sr.read_to_entry.evidence.document, sr.read_to_entry.evidence.locator)),
        );
        plan.restrictions.push(Restriction {
            capability: Capability::SelfRefresh,
            scope: Scope::Channel,
            bound: FactKey::SelfRefreshReady,
            falling_bound: None,
        });
    }
    if input.automatic {
        let activation = input.activation.ok_or("missing activation for AP plan")?;
        let ras_end = add(activation, cycles(plan.mode.ras_cycles, ck)?)?;
        let start = if input.write {
            add(end, cycles(plan.mode.wr_cycles, ck)?)?
        } else {
            add(input.start, cycles(plan.mode.rtp_cycles, ck)?)?
        }
        .max(ras_end);
        let source = "JESD238B.01 section 6.3.2.3.1; MR3/MR4/MR5 (Tables 14-16)";
        let ap_deps = if input.write {
            vec![Dependency::Fact(FactKey::DataEnd)]
        } else {
            vec![]
        };
        plan.add_fact(
            FactKey::AutoPrechargeStart,
            start,
            ap_deps,
            rule("AP.start", source),
        );
        plan.add_fact(
            FactKey::AutoPrechargeDone,
            add(start, timing(Timing::Rp)?)?,
            vec![Dependency::Fact(FactKey::AutoPrechargeStart)],
            rule("AP.tRP", "JESD238B.01 Table 33 note 8"),
        );
        let mut future_close = close_requirement(
            bank,
            start,
            ck,
            "AP.future_close",
            "JESD238B.01 section 6.3.2.3.1; Figure 44; prior row recovery",
        );
        future_close.forecast = true;
        plan.requirements.push(future_close);
        if !input.write {
            // Preserve the explicit command-table bound independently of MR5
            // and tRAS. A delayed actual AP cannot waive Table 33's interval.
            plan.requirements.push(close_requirement(
                bank,
                add(input.start, timing(Timing::Rtp)?)?,
                ck,
                "Table33.WRITE_RDA",
                "JESD238B.01 Table 33 WRITE to READ with AP (same bank)",
            ));
        }
        plan.scheduled_close = Some(ScheduledClose {
            bank,
            start: FactKey::AutoPrechargeStart,
            completion: FactKey::AutoPrechargeDone,
            dependencies: vec![],
        });
    }
    Ok(plan)
}
