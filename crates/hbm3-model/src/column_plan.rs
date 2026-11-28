//! JESD238B.01 bindings for the fixed CK logical data and delayed parity contract.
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
    pub activation_origin: Option<(String, SimTime)>,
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
    grid: crate::config::CkGrid,
    id: &str,
    source: &str,
) -> Requirement {
    Requirement {
        capability: Capability::CloseRow,
        target: Some(bank),
        at: SimTime(at),
        edge: if grid.rising(at) {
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
    // ECC test and DWORD loopback transfers have no row to close.
    let test_mode =
        crate::ecc_test::enabled(input.mode.mr9) || crate::loopback::enabled(input.mode.mr7);
    let profile_binding =
        |name: &str,
         field: &str,
         value: u64,
         unit: crate::config::Unit,
         evidence: Option<crate::config::Evidence>| ParameterBinding {
            name: name.into(),
            value,
            unit,
            origin: ParameterOrigin::Profile {
                field: field.into(),
                evidence,
            },
        };
    let ck_binding = profile_binding("CK", "ck_period_fs", ck, crate::config::Unit::Fs, None);
    let timing_binding = |timing: Timing| {
        let p = &config.raw().timings[&timing];
        profile_binding(
            &format!("{timing:?}"),
            &format!("timings.{timing:?}"),
            p.value,
            p.unit,
            Some(p.evidence.clone()),
        )
    };
    let mode_binding = |name: &str| {
        let parameter = input
            .mode
            .parameters
            .iter()
            .find(|p| p.name == name)
            .cloned()
            .ok_or_else(|| format!("internal: missing bound {name} register parameter"))?;
        let expected = match name {
            "WL" => input.mode.wl_cycles,
            "PL" => input.mode.pl_cycles,
            "MR0" => u64::from(input.mode.mr0),
            "MD" => u64::from(input.mode.mr9.unwrap_or(0) & 1),
            "SEVR" => u64::from((input.mode.mr9.unwrap_or(0) >> 1) & 1),
            "ECCTM" => u64::from((input.mode.mr9.unwrap_or(0) >> 2) & 1),
            "ECCVEC" => u64::from((input.mode.mr9.unwrap_or(0) >> 3) & 1),
            "RL" => input.mode.rl_cycles,
            "WR" => input.mode.wr_cycles,
            "RAS" => input.mode.ras_cycles,
            "RTP" => input.mode.rtp_cycles,
            _ => return Err("internal: unsupported mode parameter".into()),
        };
        if parameter.value != expected
            || parameter.unit
                != if matches!(name, "MR0" | "MD" | "SEVR" | "ECCTM" | "ECCVEC") {
                    crate::config::Unit::Encoding
                } else {
                    crate::config::Unit::CkCycles
                }
        {
            return Err(format!(
                "internal: {name} binding differs from latched mode"
            ));
        }
        Ok(parameter)
    };
    let latency_binding = mode_binding(if input.write { "WL" } else { "RL" })?;
    let mut fact_parameters = BTreeMap::new();
    let burst_parameters = vec![ck_binding.clone(), latency_binding.clone()];
    for key in [FactKey::DataStart, FactKey::DataEnd] {
        fact_parameters.insert(key, burst_parameters.clone());
    }
    let mut close_parameters = vec![
        ck_binding.clone(),
        timing_binding(if input.write { Timing::Wr } else { Timing::Rtp }),
    ];
    if input.write {
        close_parameters.push(latency_binding.clone());
    }
    for key in [FactKey::RowCloseReady, FactKey::RowCloseFallingReady] {
        fact_parameters.insert(key, close_parameters.clone());
    }
    if input.write {
        for (key, timing) in [
            (FactKey::ReadSameGroupReady, Timing::WtrLong),
            (FactKey::ReadOtherGroupReady, Timing::WtrShort),
        ] {
            fact_parameters.insert(
                key,
                vec![
                    ck_binding.clone(),
                    latency_binding.clone(),
                    timing_binding(timing),
                ],
            );
        }
    }
    if let Some(pd) = &config.raw().power_down {
        let tail = if input.write {
            if input.automatic {
                mode_binding("WR")?
            } else {
                timing_binding(Timing::Wr)
            }
        } else {
            let p = &pd.read_tail_cycles;
            profile_binding(
                "read_tail_cycles",
                "power_down.read_tail_cycles",
                p.value,
                p.unit,
                Some(p.evidence.clone()),
            )
        };
        fact_parameters.insert(
            FactKey::PowerDownReady,
            vec![
                ck_binding.clone(),
                latency_binding.clone(),
                mode_binding("PL")?,
                tail,
            ],
        );
    }
    if !input.write
        && let Some(sr) = &config.raw().self_refresh
    {
        let p = &sr.read_to_entry;
        fact_parameters.insert(
            FactKey::SelfRefreshReady,
            vec![
                ck_binding.clone(),
                latency_binding.clone(),
                mode_binding("PL")?,
                profile_binding(
                    "read_to_entry",
                    "self_refresh.read_to_entry",
                    p.value,
                    p.unit,
                    Some(p.evidence.clone()),
                ),
            ],
        );
    }
    if input.automatic {
        let (operation, start) = input
            .activation_origin
            .clone()
            .ok_or("internal: missing AP activation origin")?;
        let mut params = vec![
            ck_binding.clone(),
            mode_binding("RAS")?,
            mode_binding(if input.write { "WR" } else { "RTP" })?,
            ParameterBinding {
                name: "activation".into(),
                value: input.activation.ok_or("missing AP activation")?,
                unit: crate::config::Unit::Fs,
                origin: ParameterOrigin::Command { operation, start },
            },
        ];
        if input.write {
            params.push(latency_binding.clone());
        }
        fact_parameters.insert(FactKey::AutoPrechargeStart, params);
        fact_parameters.insert(
            FactKey::AutoPrechargeDone,
            vec![ck_binding.clone(), timing_binding(Timing::Rp)],
        );
    }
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
    // WRITE samples are referenced to T + WL x tCK + tDQSS (Figure 40;
    // SPEC strobe contract): the controller's declared tDQSS moves them,
    // not the data interval or the WL + BL/4 recovery start.
    let dqss = if input.write {
        config.raw().pin_timing.as_ref().map_or(0, |p| p.dqss_fs)
    } else {
        0
    };
    let sample = |t: u64| -> Result<SimTime> {
        t.checked_add_signed(dqss)
            .map(SimTime)
            .ok_or_else(|| "tDQSS sample time overflow".into())
    };
    let mut burst_rule = rule(
        "BL8",
        if input.write {
            "JESD238B.01 section 6.3.3.3.3; Figures 40-42,44"
        } else {
            "JESD238B.01 section 6.3.3.2; Figure 31"
        },
    )
    .with_parameters(burst_parameters);
    if input.mode.mr9.is_some() {
        burst_rule.parameters.push(mode_binding("MD")?);
        burst_rule.parameters.push(mode_binding("SEVR")?);
        burst_rule.parameters.push(mode_binding("ECCTM")?);
        burst_rule.parameters.push(mode_binding("ECCVEC")?);
    }
    let mut plan = OperationPlan {
        id: input.id,
        start: SimTime(input.start),
        decode_complete: SimTime(input.decode_complete),
        address: input.address,
        mode: input.mode.clone(),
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
        kind: crate::contracts::ResourceKind::Dq,
        pc: bank.pc,
        start: FactKey::DataStart,
        end: FactKey::DataEnd,
        evidence: burst_rule.clone(),
        span: None,
    });
    // Table 93 note 18: tRTW only avoids bus contention, so the turnaround
    // follows from who drives the pins when, with the RL/WL/PL in force:
    // a READ's device drive from tLZ(min) (odd bytes, 4 UI into the WDQS
    // train) to tHZ(max) (16 UI), Table 92 tWDQS2DQ_O(min/max), tQH(min) and
    // tDQSQtra; a WRITE's controller drive over its receive windows, from
    // the first lane latch - setup to the last latch + hold.
    let drive = drive_windows(config, input.write, &input.mode, input.start, ck)?;
    let drive_rule = rule(
        "DriveOccupancy",
        if input.write {
            "JESD238B.01 Table 93 note 18; Table 92 tWDQS2DQ_I, tDIVW; Figure 86"
        } else {
            "JESD238B.01 Table 93 note 18; Table 92 tLZ, tHZ; Figure 31"
        },
    )
    .with_parameters(vec![ck_binding.clone(), latency_binding.clone()]);
    plan.resources.push(ResourceClaim {
        kind: if input.write {
            crate::contracts::ResourceKind::DqHost
        } else {
            crate::contracts::ResourceKind::DqDevice
        },
        pc: bank.pc,
        start: FactKey::DataStart,
        end: FactKey::DataEnd,
        evidence: drive_rule.clone(),
        span: Some(drive.0),
    });
    for index in 0..8 {
        plan.obligations.push(Obligation {
            parity: None,
            index,
            at: sample(add(first, cycles(u64::from(index), ck / 4)?)?)?,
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
    let pl_delay = cycles(plan.mode.pl_cycles, ck)?;
    // Section 6.8.2 g: a DWORD loopback READ has no parity logic (DPAR
    // copies DQ2 with PL 0 instead).
    let parity_enabled = crate::data_parity::enabled(plan.mode.mr0, input.write)
        && (input.write || !crate::loopback::enabled(plan.mode.mr7));
    if parity_enabled {
        let p = config
            .raw()
            .data_parity
            .as_ref()
            .ok_or("data parity mode has no declared parameters")?;
        let mut parity_rule = rule(
            "DPAR.BL8",
            "JESD238B.01 section 6.4.2; Table 43; MR0/MR1 Tables 11/12",
        )
        .with_parameters(vec![
            ck_binding.clone(),
            mode_binding("PL")?,
            mode_binding("MR0")?,
            mode_binding("MD")?,
            latency_binding.clone(),
        ]);
        if input.write {
            parity_rule.parameters.push(profile_binding(
                "tPARDQ",
                "data_parity.report_delay",
                p.report_delay.value,
                p.report_delay.unit,
                Some(p.report_delay.evidence.clone()),
            ));
        }
        plan.add_fact(
            FactKey::ParityStart,
            add(first, pl_delay)?,
            vec![],
            parity_rule.clone(),
        );
        plan.add_fact(
            FactKey::ParityEnd,
            add(end, pl_delay)?,
            (8..16).map(Dependency::Obligation).collect(),
            parity_rule.clone(),
        );
        plan.resources.push(ResourceClaim {
            kind: ResourceKind::Dpar,
            pc: bank.pc,
            start: FactKey::ParityStart,
            end: FactKey::ParityEnd,
            evidence: parity_rule.clone(),
            span: None,
        });
        plan.resources.push(ResourceClaim {
            kind: if input.write {
                ResourceKind::DparHost
            } else {
                ResourceKind::DparDevice
            },
            pc: bank.pc,
            start: FactKey::ParityStart,
            end: FactKey::ParityEnd,
            evidence: drive_rule.clone(),
            span: Some(drive.1),
        });
        for index in 0..8 {
            plan.obligations.push(Obligation {
                index: index + 8,
                at: sample(add(
                    add(first, pl_delay)?,
                    cycles(u64::from(index), ck / 4)?,
                )?)?,
                owner: if input.write {
                    Responsibility::Controller
                } else {
                    Responsibility::Device
                },
                parity: Some(ParityUi {
                    data: None,
                    received: None,
                    dbi: None,
                    expected: None,
                    sampling: None,
                }),
                status: Status::Planned,
                supplied: None,
                failure: None,
                input_evidence: None,
                evidence: parity_rule.clone(),
            });
        }
        if input.write {
            let parameters = parity_rule.parameters.clone();
            plan.add_fact(
                FactKey::WriteParityDisableReady,
                add(
                    add(end, pl_delay)?,
                    crate::config::parity_delay_at(
                        p.report_delay_cycles,
                        p.report_delay.value,
                        ck,
                    )?,
                )?,
                vec![Dependency::Fact(FactKey::ParityEnd)],
                rule("WPAR.disable", "JESD238B.01 section 6.4.2").with_parameters(parameters),
            );
            plan.restrictions.push(Restriction {
                capability: Capability::DisableWriteParity,
                scope: Scope::Channel,
                bound: FactKey::WriteParityDisableReady,
                falling_bound: None,
            });
        }
    }
    let timing = |t| config.timing(t).map(|d| d.0);
    let close_rule = rule(
        if input.write { "Wr" } else { "Rtp" },
        "JESD238B.01 Table 33; section 6.3.2.4; Figure 44",
    );
    let reference = if input.write { end } else { input.start };
    let delay = timing(if input.write { Timing::Wr } else { Timing::Rtp })?;
    if !test_mode {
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
        // Section 6.3.2.4: NXX = 0.5 x RU(2 x tXX/tCK), the earliest rising or
        // falling edge that meets the analog bound; the edge grid picks it.
        // Table 93 note 32's fragment (RU(tXX/tCK) + 0.5) is not used (design
        // decision #7).
        plan.add_fact(
            FactKey::RowCloseFallingReady,
            add(reference, delay)?,
            close_deps,
            close_rule,
        );
        plan.restrictions.push(Restriction {
            capability: Capability::CloseRow,
            scope: Scope::Bank(bank),
            bound: FactKey::RowCloseReady,
            falling_bound: Some(FactKey::RowCloseFallingReady),
        });
    } else {
        fact_parameters.remove(&FactKey::RowCloseReady);
        fact_parameters.remove(&FactKey::RowCloseFallingReady);
    }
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
                rule(
                    &format!("{param:?}"),
                    if test_mode {
                        "JESD238B.01 Figure 77 note 8; Table 33 tWTRL"
                    } else {
                        "JESD238B.01 Table 33; Figure 43"
                    },
                ),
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
                add(add(end, pl_delay)?, cycles(add(1, wr)?, ck)?)?,
                rule(
                    if input.automatic { "tWRAPDE" } else { "tWRPDE" },
                    "JESD238B.01 Table 93 notes 20,21",
                ),
            )
        } else {
            (
                add(add(end, pl_delay)?, cycles(pd.read_tail_cycles.value, ck)?)?,
                rule(
                    "tRDPDE",
                    "JESD238B.01 Table 93 tRDPDE; MR1 PL, configured output tail",
                ),
            )
        };
        plan.add_fact(
            FactKey::PowerDownReady,
            at,
            vec![Dependency::Fact(
                if input.write && !input.automatic && !test_mode {
                    FactKey::RowCloseReady
                } else {
                    FactKey::DataEnd
                },
            )],
            evidence,
        );
        if parity_enabled {
            plan.facts
                .get_mut(&FactKey::PowerDownReady)
                .unwrap()
                .dependencies
                .push(Dependency::Fact(FactKey::ParityEnd));
        }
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
            add(input.start, sr.read_to_entry.value.max(cycles(add(add(plan.mode.rl_cycles, plan.mode.pl_cycles)?, 3)?, ck)?))?,
            vec![Dependency::Fact(FactKey::DataEnd)],
            rule("tRDSRE", &format!("JESD238B.01 section 6.3.4.2; Table 93; MR1 PL; RL={} CK; parameter={} {:?}; {:?}: {} / {}", plan.mode.rl_cycles, sr.read_to_entry.value, sr.read_to_entry.unit, sr.read_to_entry.evidence.kind, sr.read_to_entry.evidence.document, sr.read_to_entry.evidence.locator)),
        );
        plan.restrictions.push(Restriction {
            capability: Capability::SelfRefresh,
            scope: Scope::Channel,
            bound: FactKey::SelfRefreshReady,
            falling_bound: None,
        });
    }
    if let Some(p) = &config.raw().data_parity {
        let (at, mut parameters) = if input.write {
            let recovery = add(timing(Timing::Wr)?, timing(Timing::Rp)?)?.div_ceil(ck);
            // RU(tPARDQ / tCK) with tPARDQ = n nCK + analog (note 26).
            let parity_recovery = add(
                plan.mode.pl_cycles,
                add(p.report_delay_cycles, p.report_delay.value.div_ceil(ck))?,
            )?;
            (
                add(end, cycles(recovery.max(parity_recovery).max(6), ck)?)?,
                vec![
                    timing_binding(Timing::Wr),
                    timing_binding(Timing::Rp),
                    profile_binding(
                        "tPARDQ",
                        "data_parity.report_delay",
                        p.report_delay.value,
                        p.report_delay.unit,
                        Some(p.report_delay.evidence.clone()),
                    ),
                ],
            )
        } else {
            (
                add(
                    end,
                    cycles(add(plan.mode.pl_cycles, p.read_tail_cycles.value)?, ck)?,
                )?,
                vec![profile_binding(
                    "read_tail_cycles",
                    "data_parity.read_tail_cycles",
                    p.read_tail_cycles.value,
                    p.read_tail_cycles.unit,
                    Some(p.read_tail_cycles.evidence.clone()),
                )],
            )
        };
        parameters.extend([
            ck_binding.clone(),
            latency_binding.clone(),
            mode_binding("PL")?,
        ]);
        let mut dependencies = vec![Dependency::Fact(FactKey::DataEnd)];
        if parity_enabled {
            dependencies.push(Dependency::Fact(FactKey::ParityEnd));
        }
        plan.add_fact(
            FactKey::ModeRegisterReady,
            at,
            dependencies,
            rule(
                if input.write { "tWRMRS" } else { "tRDMRS" },
                "JESD238B.01 section 6.3.3.4; Table 93 tWRMRS/tRDMRS",
            )
            .with_parameters(parameters),
        );
        plan.restrictions.push(Restriction {
            capability: Capability::ProgramModeRegister,
            scope: Scope::Channel,
            bound: FactKey::ModeRegisterReady,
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
        let grid = crate::config::CkGrid {
            origin: input.mode.ck_origin_fs,
            ck,
        };
        let mut future_close = close_requirement(
            bank,
            start,
            grid,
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
                grid,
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
    for (key, parameters) in fact_parameters {
        plan.facts
            .get_mut(&key)
            .ok_or("internal: missing parameter-bound fact")?
            .evidence
            .parameters = parameters;
    }
    for request in &mut plan.requirements {
        if request.evidence.rule == "AP.future_close" {
            request.evidence.parameters = plan.facts[&FactKey::AutoPrechargeStart]
                .evidence
                .parameters
                .clone();
        } else if request.evidence.rule == "Table33.WRITE_RDA" {
            request.evidence.parameters = vec![ck_binding.clone(), timing_binding(Timing::Rtp)];
        }
    }
    Ok(plan)
}

/// Drive occupancy (start, end) of the data pins and of DPAR for a burst
/// accepted at `start` (see the claim in `build`). DPAR is PL x tCK later.
#[allow(clippy::type_complexity)]
fn drive_windows(
    config: &ValidatedConfig,
    write: bool,
    mode: &crate::contracts::ModeSnapshot,
    start: u64,
    ck: u64,
) -> Result<((SimTime, SimTime), (SimTime, SimTime))> {
    let raw = config.raw();
    let ui = (ck / 4) as i64;
    let ck = ck as i64;
    let dqss = raw.pin_timing.as_ref().map_or(0, |p| p.dqss_fs);
    let pl = mode.pl_cycles as i64 * ck;
    let at = |offset: i64| -> Result<SimTime> {
        start
            .checked_add_signed(offset)
            .map(SimTime)
            .ok_or_else(|| "drive occupancy time overflow".into())
    };
    let window = |parity: bool| -> Result<(SimTime, SimTime)> {
        let shift = if parity { pl } else { 0 };
        if write {
            let (setup, hold, _) = crate::config::write_data_window(ck as u64);
            let (first, last) = raw
                .write_input
                .as_ref()
                .map_or((0, 0), |w| w.latch_range(parity));
            let edge0 = mode.wl_cycles as i64 * ck + dqss + shift;
            Ok((
                at(edge0 + first - setup as i64)?,
                at(edge0 + 7 * ui + last + hold as i64)?,
            ))
        } else {
            let (low, high) = raw.pin_timing.as_ref().map_or((0, 0), |p| {
                (
                    p.read_output_min.value as i64,
                    p.read_output_max.value as i64,
                )
            });
            let (qh, _) = crate::config::read_data_window(ck as u64);
            // tDQSQtra(max), Table 92.
            const DQSQ_TRA: i64 = 20_000;
            let train = (mode.rl_cycles as i64 - 2) * ck + dqss + shift;
            let enable = if parity { 6 } else { 4 };
            Ok((
                at(train + enable * ui + low - qh as i64)?,
                at(train + 16 * ui + high + DQSQ_TRA)?,
            ))
        }
    };
    Ok((window(false)?, window(true)?))
}
