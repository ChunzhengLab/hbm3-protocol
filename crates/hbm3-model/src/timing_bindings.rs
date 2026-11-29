//! Fixed-CK protocol declarations for the shared timing operators. Data-end,
//! WRITE recovery and AP stay in the operation ledger, not this history view.
use crate::{
    Result,
    config::{Parameter, Timing, ValidatedConfig},
    device::{BankKey, Command},
    timing::{EventKind as K, Operator, Relation as R, Rule, Scope, TimingEvent},
    types::{SimDuration, SimTime},
};

#[derive(Clone, Copy)]
pub(crate) enum Family {
    Core,
    Mrs,
    Refresh,
}

pub(crate) fn events(
    id: &str,
    start: u64,
    command: &Command,
    activation: u64,
    targets: &[BankKey],
    dword_loopback: bool,
) -> Result<Vec<TimingEvent>> {
    let kind = match command {
        Command::Activate { .. } => K::Activate,
        Command::Read { .. } | Command::ReadAuto { .. } => K::ReadStart,
        Command::Write { .. } | Command::WriteAuto { .. } => K::WriteStart,
        Command::Precharge { .. } | Command::PrechargeAll { .. } => K::Precharge,
        // §6.3.2.7 gives RFM the corresponding REF separation/period rules.
        // This alias applies only to timing, never to refresh debt or rounds.
        Command::RefreshBank { .. } | Command::RefreshManagementBank { .. } => K::RefreshBank,
        Command::RefreshAll { .. } | Command::RefreshManagementAll { .. } => K::RefreshAll,
        Command::ModeRegisterSet { .. } => K::ModeRegisterSet,
        Command::PowerDownEnter => K::PowerDownEnter,
        Command::PowerDownExit => K::PowerDownExit,
        Command::SelfRefreshEnter => K::SelfRefreshEnter,
        Command::SelfRefreshExit => K::SelfRefreshExit,
        Command::SelfRefreshHold => K::SelfRefreshHold,
        Command::RowNop | Command::ColumnNop => return Ok(vec![]),
        Command::Initialize { .. }
        | Command::TestPort { .. }
        | Command::AwordLoopbackCycle { .. } => {
            return Err(
                "initialization/test-port control is outside command interval evaluation".into(),
            );
        }
    };
    // An ACT activates at the rising edge after its first one.
    let at = SimTime(if kind == K::Activate {
        activation
    } else {
        start
    });
    let fallback = [BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }];
    let banks = if matches!(
        kind,
        K::ModeRegisterSet
            | K::PowerDownEnter
            | K::PowerDownExit
            | K::SelfRefreshEnter
            | K::SelfRefreshExit
            | K::SelfRefreshHold
    ) || targets.is_empty()
    {
        &fallback[..]
    } else {
        targets
    };
    Ok(banks
        .iter()
        .map(|b| TimingEvent {
            id: id.into(),
            at,
            kind,
            scope: Scope {
                channel: 0,
                pc: b.pc,
                sid: b.sid,
                bank: b.bank,
                dword_loopback: dword_loopback && matches!(kind, K::ReadStart | K::WriteStart),
            },
        })
        .collect())
}

struct Binding<'a> {
    field: &'a str,
    parameter: &'a Parameter,
    ck: u64,
}
fn parameters(binding: Binding<'_>) -> Vec<crate::contracts::ParameterBinding> {
    use crate::contracts::{ParameterBinding, ParameterOrigin};
    vec![
        ParameterBinding {
            name: binding.field.into(),
            value: binding.parameter.value,
            unit: binding.parameter.unit,
            origin: ParameterOrigin::Profile {
                field: binding.field.into(),
                evidence: Some(binding.parameter.evidence.clone()),
            },
        },
        ParameterBinding {
            name: "CK".into(),
            value: binding.ck,
            unit: crate::config::Unit::Fs,
            origin: ParameterOrigin::Profile {
                field: "ck_period_fs".into(),
                evidence: None,
            },
        },
    ]
}
fn interval(
    id: &str,
    source: &str,
    from: K,
    to: K,
    relation: R,
    minimum: u64,
    binding: Binding<'_>,
) -> Rule {
    let parameter = binding.parameter;
    Rule {
        parameters: parameters(binding),
        id: id.into(),
        source: format!(
            "{source}; parameter={} {:?}; {:?}: {} / {}",
            parameter.value,
            parameter.unit,
            parameter.evidence.kind,
            parameter.evidence.document,
            parameter.evidence.locator
        ),
        operator: Operator::MinimumInterval {
            from,
            to,
            relation,
            minimum: SimDuration(minimum),
        },
    }
}

pub(crate) fn ca_disable_rule(c: &ValidatedConfig) -> Option<Rule> {
    let ca = c.raw().ca_parity.as_ref()?;
    let parameter = &ca.report_delay;
    Some(interval(
        "CAPAR disable after access (tPARAC)",
        "JESD238B.01 section 6.4.1; Table 93 note 25",
        K::CaAccess,
        K::CaParityDisable,
        R::SameChannel,
        crate::config::parity_delay_at(
            ca.report_delay_cycles,
            parameter.value,
            c.raw().ck_period_fs,
        )
        .expect("validation checks tPARAC at every declared period"),
        Binding {
            field: "ca_parity.report_delay",
            parameter,
            ck: c.raw().ck_period_fs,
        },
    ))
}
fn configured(c: &ValidatedConfig, timing: Timing, from: K, to: K, relation: R) -> Result<Rule> {
    let parameter = c
        .raw()
        .timings
        .get(&timing)
        .ok_or_else(|| format!("missing {timing:?}"))?;
    Ok(interval(
        &format!("{timing:?}"),
        "JESD238B.01 Table 93 / Figure 18; Table 5 scope",
        from,
        to,
        relation,
        c.timing(timing)?.0,
        Binding {
            field: &format!("timings.{timing:?}"),
            parameter,
            ck: c.raw().ck_period_fs,
        },
    ))
}
fn faw(c: &ValidatedConfig, counted: Vec<K>) -> Result<Rule> {
    let parameter = &c.raw().timings[&Timing::Faw];
    let mut bound = parameters(Binding {
        field: "timings.Faw",
        parameter,
        ck: c.raw().ck_period_fs,
    });
    bound.push(crate::contracts::ParameterBinding {
        name: "rolling count limit".into(),
        value: 4,
        unit: crate::config::Unit::Encoding,
        origin: crate::contracts::ParameterOrigin::Standard {
            source: "JESD238B.01 Table 93 note 10; tFAW".into(),
        },
    });
    Ok(Rule {
        parameters: bound,
        id: "tFAW".into(),
        source: format!(
            "JESD238B.01 Table 93 note 10; {:?}: {} / {}",
            parameter.evidence.kind, parameter.evidence.document, parameter.evidence.locator
        ),
        operator: Operator::RollingCount {
            counted,
            relation: R::SamePc,
            window: c.timing(Timing::Faw)?,
            limit: 4,
        },
    })
}
pub(crate) fn rules(c: &ValidatedConfig, family: Family) -> Result<Vec<Rule>> {
    let mut rules = vec![];
    match family {
        Family::Core => {
            for (t, from, to, relation) in [
                (Timing::Rc, K::Activate, K::Activate, R::SameBank),
                (
                    Timing::RrdLong,
                    K::Activate,
                    K::Activate,
                    R::SameGroupDifferentBank,
                ),
                (
                    Timing::RrdShort,
                    K::Activate,
                    K::Activate,
                    R::DifferentGroup,
                ),
                (Timing::RcdRead, K::Activate, K::ReadStart, R::SameBank),
                (Timing::RcdWrite, K::Activate, K::WriteStart, R::SameBank),
                (Timing::Ras, K::Activate, K::Precharge, R::SameBank),
                (Timing::Rp, K::Precharge, K::Activate, R::SameBank),
                (Timing::Ppd, K::Precharge, K::Precharge, R::SamePc),
                (Timing::CcdLong, K::ReadStart, K::ReadStart, R::SameGroup),
                (
                    Timing::CcdShort,
                    K::ReadStart,
                    K::ReadStart,
                    R::DifferentGroupSameSid,
                ),
                (Timing::CcdLong, K::WriteStart, K::WriteStart, R::SameGroup),
                (
                    Timing::CcdShort,
                    K::WriteStart,
                    K::WriteStart,
                    R::DifferentGroup,
                ),
                (Timing::Rtw, K::ReadStart, K::WriteStart, R::SamePc),
            ] {
                rules.push(configured(c, t, from, to, relation)?);
            }
            // SID-free validated profiles need not provide the vendor tCCDR.
            if let Some(declared) = c.raw().timings.get(&Timing::CcdReadSid) {
                // Table 93 note 17: tCCDR depends on the frequency. The profile
                // value holds at its own tCK, a per-period value where declared;
                // elsewhere the supported maximum tCCDS + 2 (conservative).
                let ck = c.raw().ck_period_fs;
                let parameter = if c.raw().profile_ck_fs.is_none_or(|p| p == ck) {
                    declared.clone()
                } else if let Some((value, evidence)) = c
                    .raw()
                    .clock_epochs
                    .as_ref()
                    .and_then(|e| e.range_at(ck))
                    .and_then(|r| r.ccdr.map(|v| (v, r.evidence.clone())))
                {
                    crate::config::Parameter {
                        value,
                        unit: crate::config::Unit::CkCycles,
                        evidence,
                    }
                } else {
                    crate::config::Parameter {
                        value: c.raw().timings[&Timing::CcdShort].value + 2,
                        unit: crate::config::Unit::CkCycles,
                        evidence: crate::config::Evidence {
                            kind: crate::config::EvidenceKind::Jedec,
                            document: "JESD238B.01".into(),
                            locator: "Table 93 note 17 (REF:11879): supported maximum tCCDS + 2 nCK; no tCCDR declared for this period".into(),
                        },
                    }
                };
                rules.push(interval(
                    "CcdReadSid",
                    "JESD238B.01 Table 93 / Figure 18; Table 5 scope",
                    K::ReadStart,
                    K::ReadStart,
                    R::DifferentSidOutsideDwordLoopback,
                    parameter.value.checked_mul(ck).ok_or("tCCDR overflow")?,
                    Binding {
                        field: "timings.CcdReadSid",
                        parameter: &parameter,
                        ck,
                    },
                ));
            }
            rules.push(faw(c, vec![K::Activate])?);
        }
        Family::Mrs => {
            let Some(mrs) = &c.raw().mrs else {
                return Ok(rules);
            };
            for to in [
                K::Activate,
                K::ReadStart,
                K::WriteStart,
                K::Precharge,
                K::RefreshBank,
                K::RefreshAll,
                K::ModeRegisterSet,
                K::PowerDownEnter,
                K::PowerDownExit,
                K::SelfRefreshEnter,
                K::SelfRefreshExit,
                K::SelfRefreshHold,
            ] {
                let (name, field, parameter) = if to == K::ModeRegisterSet {
                    ("tMRD", "mrs.mrd", &mrs.mrd)
                } else {
                    ("tMOD", "mrs.mode_delay", &mrs.mode_delay)
                };
                rules.push(interval(
                    &format!("MRS timing violation ({name})"),
                    "JESD238B.01 section 6.3.3.4; Figure 18 note 4",
                    K::ModeRegisterSet,
                    to,
                    R::SameChannel,
                    parameter.value,
                    Binding {
                        field,
                        parameter,
                        ck: c.raw().ck_period_fs,
                    },
                ));
            }
            for (from, name, field, parameter) in [
                (K::ReadStart, "tRDMRS", "mrs.read_to_mrs", &mrs.read_to_mrs),
                (
                    K::WriteStart,
                    "tWRMRS",
                    "mrs.write_to_mrs",
                    &mrs.write_to_mrs,
                ),
            ] {
                rules.push(interval(
                    &format!("MRS timing violation ({name})"),
                    "JESD238B.01 section 6.3.3.4",
                    from,
                    K::ModeRegisterSet,
                    R::SameChannel,
                    parameter.value,
                    Binding {
                        field,
                        parameter,
                        ck: c.raw().ck_period_fs,
                    },
                ));
            }
        }
        Family::Refresh => {
            let Some(refresh) = &c.raw().refresh else {
                return Ok(rules);
            };
            for to in [K::RefreshAll, K::RefreshBank] {
                rules.push(configured(c, Timing::Rc, K::Activate, to, R::SameBank)?);
            }
            for to in [
                K::Activate,
                K::ReadStart,
                K::WriteStart,
                K::Precharge,
                K::RefreshBank,
                K::RefreshAll,
            ] {
                rules.push(interval(
                    "tRFCab",
                    "JESD238B.01 section 6.3.2.5; Figure 18 note 4",
                    K::RefreshAll,
                    to,
                    R::SamePc,
                    refresh.rfc_ab.value,
                    Binding {
                        field: "refresh.rfc_ab",
                        parameter: &refresh.rfc_ab,
                        ck: c.raw().ck_period_fs,
                    },
                ));
                rules.push(interval(
                    "tRFCpb",
                    "JESD238B.01 section 6.3.2.6; Figure 18 note 4",
                    K::RefreshBank,
                    to,
                    R::SameBank,
                    refresh.rfc_pb.value,
                    Binding {
                        field: "refresh.rfc_pb",
                        parameter: &refresh.rfc_pb,
                        ck: c.raw().ck_period_fs,
                    },
                ));
            }
            // Table 93 tRREFD = MAX(3 x tCK, 8 ns): the profile holds the time
            // term (at least 8 ns); the 3 nCK term counts real edges.
            let three = crate::config::Parameter {
                value: 3,
                unit: crate::config::Unit::CkCycles,
                evidence: crate::config::Evidence {
                    kind: crate::config::EvidenceKind::Jedec,
                    document: "JESD238B.01".into(),
                    locator: "Table 93 tRREFD MAX(3 x tCK, 8 ns) (REF:11663)".into(),
                },
            };
            for to in [K::Activate, K::RefreshBank] {
                rules.push(interval(
                    "tRREFD.nCK",
                    "JESD238B.01 section 6.3.2.6; Table 93",
                    K::RefreshBank,
                    to,
                    R::DifferentBank,
                    3 * c.raw().ck_period_fs,
                    Binding {
                        field: "tRREFD.nCK",
                        parameter: &three,
                        ck: c.raw().ck_period_fs,
                    },
                ));
                rules.push(interval(
                    "tRREFD",
                    "JESD238B.01 section 6.3.2.6",
                    K::RefreshBank,
                    to,
                    R::DifferentBank,
                    refresh.rrefd.value,
                    Binding {
                        field: "refresh.rrefd",
                        parameter: &refresh.rrefd,
                        ck: c.raw().ck_period_fs,
                    },
                ));
            }
            for (t, relation) in [
                (Timing::RrdLong, R::SameGroupDifferentBank),
                (Timing::RrdShort, R::DifferentGroup),
            ] {
                rules.push(configured(c, t, K::Activate, K::RefreshBank, relation)?);
            }
            rules.push(faw(c, vec![K::Activate, K::RefreshBank])?);
        }
    }
    Ok(rules)
}
