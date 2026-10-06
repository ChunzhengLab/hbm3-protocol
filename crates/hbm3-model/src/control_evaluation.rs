//! Existing control commands prepare their typed, transactional successor
//! through the same assessment as ordinary commands. No live state changes.
use super::*;

impl Simulator {
    fn background_fact(
        &self,
        issued: &Issued,
        kind: crate::contracts::BackgroundKind,
        scope: Scope,
        until: Option<u64>,
        targets: Vec<BankKey>,
    ) -> Result<crate::contracts::BackgroundFact> {
        use crate::contracts::{
            BackgroundFact, BackgroundKind, EcsBinding, ParameterBinding, ParameterOrigin,
        };
        let suspends = kind == BackgroundKind::SelfRefresh;
        let (rule, source, durations) = if suspends {
            let c = self
                .config
                .raw()
                .self_refresh
                .as_ref()
                .ok_or("self refresh not enabled")?;
            (
                "self refresh execution",
                "JESD238B.01 sections 6.3.2.5/6.3.4.2; Table 93",
                vec![
                    ("self_refresh.minimum_stay", &c.minimum_stay),
                    ("self_refresh.command_disable", &c.command_disable),
                ],
            )
        } else {
            let c = self
                .config
                .raw()
                .refresh
                .as_ref()
                .ok_or("refresh not enabled")?;
            (
                "refresh execution",
                "JESD238B.01 sections 6.3.2.5/6.3.2.6; Table 35",
                vec![if kind == BackgroundKind::RefreshAll {
                    ("refresh.rfc_ab", &c.rfc_ab)
                } else {
                    ("refresh.rfc_pb", &c.rfc_pb)
                }],
            )
        };
        let parameters = durations
            .iter()
            .map(|(field, p)| ParameterBinding {
                name: (*field).into(),
                value: p.value,
                unit: p.unit,
                origin: ParameterOrigin::Profile {
                    field: (*field).into(),
                    evidence: Some(p.evidence.clone()),
                },
            })
            .collect::<Vec<_>>();
        // tCKSR = tCPDED + 6 tCK in the entry epoch (Table 93).
        let minimum_until = if suspends {
            Some(SimTime(Self::add(
                issued.start,
                self.config
                    .raw()
                    .self_refresh
                    .as_ref()
                    .ok_or("self refresh not enabled")?
                    .stay(self.ck())?,
            )?))
        } else {
            None
        };
        let enabled = issued.mr9.is_some_and(|mode| {
            !crate::ecc_test::enabled(Some(mode))
                && mode
                    & if suspends {
                        0x20
                    } else if kind == BackgroundKind::RefreshAll {
                        0x10
                    } else {
                        0
                    }
                    != 0
        });
        let ecs = self
            .config
            .raw()
            .ecs
            .as_ref()
            .filter(|_| enabled)
            .map(|config| {
                let mut parameters = config.parameter_bindings();
                parameters.extend(
                    self.registers
                        .column_parameters(&self.config)
                        .into_iter()
                        .filter(|p| matches!(p.name.as_str(), "ECSREF" | "ECSSRF" | "ECSCEM")),
                );
                EcsBinding {
                    mr9: issued.mr9.unwrap(),
                    config: config.clone(),
                    evidence: RuleRef::new(
                        "Auto ECS execution opportunity",
                        "JESD238B.01 section 6.9.4; Tables 55/56; Figure 74",
                    )
                    .with_parameters(parameters),
                }
            });
        Ok(BackgroundFact {
            operation: issued.id.clone(),
            kind,
            scope,
            started: SimTime(issued.start),
            until: until.map(SimTime),
            minimum_until,
            status: Status::Planned,
            evidence: RuleRef::new(rule, source).with_parameters(parameters),
            refresh_targets: targets,
            suspends_external_refresh: suspends,
            ecs,
            ecs_scan: None,
            ended_by: None,
        })
    }

    pub(in crate::device) fn assess_lifecycle(&self, issued: &Issued, out: &mut CommandDecision) {
        self.bind_request(issued, out);
        use crate::lifecycle::CommandReadiness as R;
        if !out
            .coverage
            .evaluated_domains
            .contains(&Domain::Initialization)
        {
            out.coverage.evaluated_domains.push(Domain::Initialization);
        }
        let readiness = self.lifecycle.command_readiness(
            issued.start,
            matches!(issued.command, Command::ModeRegisterSet { .. }),
            matches!(issued.command, Command::RowNop | Command::ColumnNop),
        );
        let (status, earliest) = match readiness {
            R::Ready => return,
            R::WaitUntil(at) => (S::BlockedUntil, Some(at)),
            R::NeedsInitialization(_) => (S::NeedsAction, None),
        };
        gate(
            out,
            status,
            "initialization ready / tINIT5",
            "JESD238B.01 section 4; Table 7",
            earliest,
            "command before initialization ready / tINIT5",
            vec![],
        );
        let blocker = out.blockers.last_mut().unwrap();
        blocker.evidence = Evidence::Initialization(readiness);
        blocker.facts = vec![self.source(StateSubject::Lifecycle)];
    }

    // Shared mode semantics; the caller supplies CA or wrapper timing/admission.
    pub(in crate::device) fn assess_mode_write(
        &self,
        address: u8,
        value: u8,
        issued: &Issued,
        out: &mut CommandDecision,
        proposed: &mut PreparedCommand,
    ) -> Result<()> {
        out.coverage.evaluated_domains.push(Domain::ModeRegisters);
        let (mut registers, violation) = proposed
            .registers
            .as_ref()
            .unwrap_or(&self.registers)
            .prepare_write(address, value, &self.config)?;
        if let Some(v) = violation {
            use crate::registers::RegisterFailure as K;
            let unsupported = matches!(v.kind, K::UnsupportedMode | K::UnimplementedRegister);
            out.coverage.unsupported_command |= unsupported;
            gate(
                out,
                if unsupported {
                    S::Unsupported
                } else if v.kind == K::UndeclaredSpeedBin {
                    S::Indeterminate
                } else {
                    S::NeedsAction
                },
                "mode register encoding/range",
                "JESD238B.01 Tables 10-27; configured AC minimum",
                None,
                &v.detail,
                vec![],
            );
            let blocker = out.blockers.last_mut().unwrap();
            blocker.facts = vec![
                self.source(StateSubject::Mode(address)),
                self.lifecycle.configuration_origin(),
            ];
            blocker.rule.parameters.extend(self.registers.column_parameters(&self.config).into_iter().filter(|p| matches!(p.origin, crate::contracts::ParameterOrigin::ModeRegister { address: a, .. } if a == address)));
            blocker.evidence = Evidence::ModeRegister(v);
        } else {
            if address == 8 && self.registers.read(8)?.map(|v| v & 0x30) != Some(value & 0x30) {
                for (bank, count) in self.raa.nonzero_banks() {
                    gate(
                        out,
                        S::NeedsAction,
                        "ARFM level change requires zero RAA",
                        "JESD238B.01 section 6.3.2.8; Table 36",
                        None,
                        "reduce every bank's RAA count to zero before changing ARFM level",
                        vec![],
                    );
                    let blocker = out.blockers.last_mut().unwrap();
                    blocker.scope = Scope::Bank(bank);
                    blocker.facts = vec![
                        self.source(StateSubject::Raa(bank)),
                        self.source(StateSubject::Mode(8)),
                    ];
                    blocker.evidence = Evidence::RefreshManagementLevelChange(
                        crate::rfm::RaaLevelChangeViolation {
                            bank,
                            count,
                            previous_level: self.rfm_level(),
                            requested_level: value >> 4 & 3,
                        },
                    );
                }
            }
            if address == 9 && self.config.raw().ecs.is_some() {
                if self.ecs.modes_locked
                    && value & 0x70 != issued.mr9.unwrap_or(0) & 0x70
                    && value & 0x80 == 0
                {
                    gate(
                        out,
                        S::NeedsAction,
                        "ECS mode change requires reset",
                        "JESD238B.01 section 6.9.4; Table 55",
                        None,
                        "ECS mode changes after the first operation require ECS reset",
                        vec![],
                    );
                }
                if value & 0x20 != 0 && self.config.raw().self_refresh.is_none() {
                    gate(
                        out,
                        S::Unsupported,
                        "ECSSRF requires self refresh support",
                        "JESD238B.01 Table 55",
                        None,
                        "enable self refresh support",
                        vec![],
                    );
                    out.coverage.unsupported_command = true;
                }
                proposed.ecs_reset = value & 0x80 != 0;
            }
            if address == 9 && value & 4 != 0 && !crate::ecc_test::enabled(issued.mr9) {
                if value & 2 == 0 {
                    gate(
                        out,
                        S::NeedsAction,
                        "ECC test requires SEVR",
                        "JESD238B.01 section 6.9.6; Figure 77 note 11",
                        None,
                        "enable SEVR when entering ECCTM",
                        vec![],
                    );
                }
                proposed.background = Some(crate::contracts::BackgroundFact {
                    operation: issued.id.clone(),
                    kind: crate::contracts::BackgroundKind::EccEngineTest,
                    scope: Scope::Channel,
                    started: SimTime(issued.start),
                    until: None,
                    minimum_until: None,
                    status: Status::Planned,
                    evidence: RuleRef::new(
                        "ECC test retention suspension",
                        "JESD238B.01 section 6.9.6; array retention not guaranteed during ECCTM",
                    ),
                    refresh_targets: vec![],
                    suspends_external_refresh: true,
                    ecs: None,
                    ecs_scan: None,
                    ended_by: None,
                });
                proposed.ecc_test_entry = Some(issued.id.clone());
                if self.self_refresh_entered.is_some() || self.power_down_entered.is_some() {
                    gate(
                        out,
                        S::NeedsAction,
                        "ECC test requires mission mode",
                        "JESD238B.01 section 6.9.6; Figure 77",
                        None,
                        "exit low power before entering ECCTM",
                        vec![self.source_cause(StateSubject::PowerDown)],
                    );
                } else if let Some(mut ledger) = self.project_refresh_accounting(issued.start)? {
                    ledger.freeze_for_ecc_test(issued.start)?;
                    proposed.refresh_accounting = Some(ledger);
                    proposed.discard_refresh_audits = true;
                }
            }
            if address == 9 && value & 4 == 0 && crate::ecc_test::enabled(issued.mr9) {
                let fact = self
                    .contracts
                    .active_ecc_test()
                    .ok_or("missing ECC test suspension fact")?;
                proposed.background_exit = Some((
                    fact.operation.clone(),
                    issued.id.clone(),
                    SimTime(issued.start),
                ));
                if let Some(mut ledger) = self.project_refresh_accounting(issued.start)? {
                    ledger.resume(issued.start)?;
                    if let Some(next) = ledger.next_deadline() {
                        proposed.events.push((
                            next,
                            crate::sim::Region::Audit,
                            Event::RefreshAudit,
                        ));
                    }
                    proposed.refresh_accounting = Some(ledger);
                }
            }
            registers.bind_programming(address, &issued.id, issued.start, self.now);
            proposed.registers = Some(registers);
            let mut lifecycle = proposed
                .lifecycle
                .clone()
                .unwrap_or_else(|| self.lifecycle.clone());
            lifecycle.record_mrs_origin(
                address,
                issued.start,
                FactRef {
                    operation: issued.id.clone(),
                    fact: FactKey::ModeProgramming,
                },
            );
            if let Some(fact) = proposed
                .control_facts
                .iter_mut()
                .find(|f| f.reference.operation == issued.id)
            {
                if let crate::contracts::ControlEvent::ModeProgramming { values, .. } =
                    &mut fact.event
                {
                    values.push((address, value));
                }
            } else {
                proposed.control_facts.push(crate::contracts::ControlFact {
                    reference: FactRef {
                        operation: issued.id.clone(),
                        fact: FactKey::ModeProgramming,
                    },
                    at: SimTime(self.now),
                    scope: Scope::Channel,
                    input: crate::contracts::ControlInputSource::ModeRegisterCommand,
                    event: crate::contracts::ControlEvent::ModeProgramming {
                        command_start: SimTime(issued.start),
                        values: vec![(address, value)],
                    },
                    constraints: vec![RuleRef::new(
                        "mode-register interpretation",
                        "JESD238B.01 Tables 10-27",
                    )],
                    evidence: RuleRef::new(
                        "accepted mode programming",
                        "JESD238B.01 Tables 10-27; CA section 6.3.3.4 / WDR section 13.5.13",
                    ),
                    dependencies: vec![
                        self.lifecycle.configuration_origin(),
                        self.lifecycle.mode_programming_origin(),
                    ],
                });
            }
            proposed.lifecycle = Some(lifecycle);
        }
        Ok(())
    }

    pub(in crate::device) fn assess_mode_composition(
        &self,
        registers: &crate::registers::ModeRegisters,
        out: &mut CommandDecision,
    ) -> Result<()> {
        if registers.read(8)?.is_some_and(|v| v & 10 == 10) {
            gate(
                out,
                S::Unsupported,
                "DCM/alignment simultaneous DERR selection",
                "SPEC digital training scope; JESD238B.01 sections 6.1.1/6.11.2",
                None,
                "simultaneous DCM and phase-detector output selection is not modeled",
                vec![],
            );
            out.coverage.unsupported_command = true;
        }
        if registers.read(8)?.is_some_and(|v| v & 2 != 0)
            && crate::ecc_test::enabled(registers.read(9)?)
        {
            gate(
                out,
                S::NeedsAction,
                "DCM/ECC test incompatible command sets",
                "JESD238B.01 sections 6.9.6/6.11.2",
                None,
                "exit ECC test before enabling DCM",
                vec![],
            );
        }
        if registers.read(8)?.is_some_and(|v| v & 8 != 0)
            && crate::ecc_test::enabled(registers.read(9)?)
        {
            gate(
                out,
                S::NeedsAction,
                "incompatible training modes",
                "JESD238B.01 sections 6.1.1/6.9.6",
                None,
                "WDQS alignment and ECC engine test have incompatible command sets",
                vec![],
            );
        }
        Ok(())
    }

    pub(super) fn assess_control(
        &self,
        issued: &Issued,
        out: &mut CommandDecision,
        proposed: &mut PreparedCommand,
    ) -> Result<()> {
        match issued.command {
            Command::Activate { bank, .. } => {
                if let Some(parameters) = self.rfm_parameters() {
                    out.coverage
                        .evaluated_domains
                        .push(Domain::RefreshManagement);
                    if self.registers.read(8)?.is_none() {
                        gate(
                            out,
                            S::NeedsAction,
                            "RFM mode initialization",
                            "JESD238B.01 sections 5,6.3.2.7; Table 20",
                            None,
                            "initialize MR8 default RFM level before ACT",
                            vec![],
                        );
                    }
                    if let Some(v) = self.raa.assess_activate(bank, parameters) {
                        gate(
                            out,
                            S::NeedsAction,
                            "RAAMMT",
                            "JESD238B.01 section 6.3.2.7; Table 120",
                            None,
                            "RAA maximum reached; REF or RFM must reduce this bank's count",
                            vec![],
                        );
                        let b = out.blockers.last_mut().unwrap();
                        b.scope = Scope::Bank(bank);
                        b.rule = self.rfm_rule();
                        b.facts = vec![
                            self.source(StateSubject::Raa(bank)),
                            self.source(StateSubject::Mode(8)),
                        ];
                        b.evidence = Evidence::RefreshManagement(v);
                    } else {
                        let mut raa = self.raa.clone();
                        raa.increment(bank);
                        proposed.raa = Some(raa);
                    }
                }
            }
            Command::ModeRegisterSet { address, value } => {
                self.assess_mode_write(address, value, issued, out, proposed)?;
                if let Some(registers) = &proposed.registers {
                    self.assess_mode_composition(registers, out)?;
                }
            }
            Command::RefreshAll { .. }
            | Command::RefreshBank { .. }
            | Command::RefreshManagementAll { .. }
            | Command::RefreshManagementBank { .. } => {
                let management = matches!(
                    issued.command,
                    Command::RefreshManagementAll { .. } | Command::RefreshManagementBank { .. }
                );
                out.coverage
                    .evaluated_domains
                    .extend([Domain::RefreshRounds, Domain::RefreshAccounting]);
                let config = self
                    .config
                    .raw()
                    .refresh
                    .as_ref()
                    .ok_or("refresh not enabled")?;
                let recovery = if matches!(
                    issued.command,
                    Command::RefreshAll { .. } | Command::RefreshManagementAll { .. }
                ) {
                    config.rfc_ab.value
                } else {
                    config.rfc_pb.value
                };
                if let Command::RefreshBank { bank } = issued.command {
                    let (rounds, violation) =
                        self.refresh_rounds
                            .prepare_accept(bank, issued.start, recovery)?;
                    proposed.refresh_rounds = Some(rounds);
                    if let Some(v) = violation {
                        gate(
                            out,
                            if v.waiting_for_completion {
                                S::BlockedUntil
                            } else {
                                S::NeedsAction
                            },
                            "REFpb round",
                            "JESD238B.01 section 6.3.2.6; Figure 27",
                            v.waiting_for_completion.then_some(v.barrier),
                            v.message(),
                            vec![],
                        );
                        let b = out.blockers.last_mut().unwrap();
                        b.scope = Scope::Bank(bank);
                        b.facts = vec![self.source(StateSubject::RefreshRound {
                            pc: bank.pc,
                            sid: bank.sid,
                        })];
                        b.evidence = Evidence::RefreshRound(v);
                    }
                } else if let Command::RefreshAll { pc } = issued.command {
                    let mut rounds = self.refresh_rounds.clone();
                    let mut sids: Vec<u8> = self.pc_banks(pc)?.iter().map(|b| b.sid).collect();
                    sids.dedup();
                    rounds.refresh_all(pc, &sids);
                    proposed.refresh_rounds = Some(rounds);
                } else if let Command::RefreshManagementBank { bank } = issued.command
                    && let Some(v) = self.refresh_rounds.assess_barrier(bank, issued.start)
                {
                    gate(
                        out,
                        S::BlockedUntil,
                        "REFpb round barrier before RFMpb",
                        "JESD238B.01 section 6.3.2.7; Table 35 note 4",
                        Some(v.barrier),
                        v.message(),
                        vec![],
                    );
                    let b = out.blockers.last_mut().unwrap();
                    b.scope = Scope::Bank(bank);
                    b.facts = vec![self.source(StateSubject::RefreshRound {
                        pc: bank.pc,
                        sid: bank.sid,
                    })];
                    b.evidence = Evidence::RefreshRound(v);
                }
                let targets = self.affected_banks(&issued.command)?;
                if !management {
                    let (kind, scope) = match issued.command {
                        Command::RefreshAll { pc } => (
                            crate::contracts::BackgroundKind::RefreshAll,
                            Scope::Dword(pc),
                        ),
                        Command::RefreshBank { bank } => (
                            crate::contracts::BackgroundKind::RefreshBank,
                            Scope::Bank(bank),
                        ),
                        _ => unreachable!(),
                    };
                    let fact = self.background_fact(
                        issued,
                        kind,
                        scope,
                        Some(Self::add(issued.start, recovery)?),
                        targets.clone(),
                    )?;
                    proposed.events.push((
                        fact.until.unwrap().0,
                        crate::sim::Region::Completion,
                        Event::BackgroundDone {
                            operation: fact.operation.clone(),
                        },
                    ));
                    proposed.background = Some(fact);
                }

                if let Some(parameters) = self.rfm_parameters() {
                    out.coverage
                        .evaluated_domains
                        .push(Domain::RefreshManagement);
                    if management && self.registers.read(8)?.is_none() {
                        gate(
                            out,
                            S::NeedsAction,
                            "RFM mode initialization",
                            "JESD238B.01 sections 5,6.3.2.7; Table 20",
                            None,
                            "initialize MR8 default RFM level before RFM",
                            vec![],
                        );
                    }
                    let amount = u64::from(parameters.initial_threshold)
                        / if !management && parameters.decrement_half {
                            2
                        } else {
                            1
                        };
                    let mut raa = self.raa.clone();
                    raa.decrement(&targets, amount);
                    proposed.raa = Some(raa);
                }
                if !management
                    && let Some(ledger) = self.project_refresh_accounting(issued.start)?
                {
                    let (accounting, violations) =
                        ledger.prepare_service_fact(proposed.background.as_ref().unwrap())?;
                    proposed.refresh_accounting = Some(accounting);
                    for v in violations {
                        gate(
                            out,
                            if v.earliest.is_some() {
                                S::BlockedUntil
                            } else {
                                S::NeedsAction
                            },
                            "refresh service",
                            "JESD238B.01 section 6.3.2.5; tREFI obligations and rate window",
                            v.earliest,
                            v.message(),
                            vec![],
                        );
                        let b = out.blockers.last_mut().unwrap();
                        b.scope = v.bank.map_or(Scope::Channel, Scope::Bank);
                        b.rule = self.refresh_obligation_rule();
                        b.facts = vec![self.source(StateSubject::RefreshAccounting)];
                        b.evidence = Evidence::RefreshAccounting(v);
                    }
                }
                let until = Self::add(issued.start, recovery)?;
                for bank in targets {
                    proposed.banks.push((bank, BankState::Refreshing { until }));
                    proposed.events.push((
                        until,
                        crate::sim::Region::Completion,
                        Event::RefreshDone { bank, until },
                    ));
                }
            }
            Command::SelfRefreshEnter => {
                out.coverage
                    .evaluated_domains
                    .extend([Domain::RefreshRounds, Domain::RefreshAccounting]);
                let fact = self.background_fact(
                    issued,
                    crate::contracts::BackgroundKind::SelfRefresh,
                    Scope::Channel,
                    None,
                    vec![],
                )?;
                proposed.background = Some(fact.clone());
                if self.contracts.active_self_refresh().is_some() {
                    gate(
                        out,
                        S::NeedsAction,
                        "self refresh entry state",
                        "JESD238B.01 section 6.3.4.2",
                        None,
                        "already in self refresh",
                        vec![self.source_cause(StateSubject::SelfRefresh)],
                    );
                } else if let Some(mut ledger) = self.project_refresh_accounting(issued.start)? {
                    let violations = ledger.assess_deadlines(issued.start)?;
                    if violations.is_empty() {
                        ledger.pause_for(&fact)?;
                        proposed.refresh_accounting = Some(ledger);
                    } else {
                        for v in violations {
                            gate(
                                out,
                                S::NeedsAction,
                                "self refresh debt",
                                "JESD238B.01 sections 6.3.2.5,6.3.4.2",
                                None,
                                v.message(),
                                vec![],
                            );
                            let b = out.blockers.last_mut().unwrap();
                            b.scope = v.bank.map_or(Scope::Channel, Scope::Bank);
                            b.rule = self.refresh_obligation_rule();
                            b.facts = vec![self.source(StateSubject::RefreshAccounting)];
                            b.evidence = Evidence::RefreshAccounting(v);
                        }
                    }
                }
                proposed.discard_refresh_audits = true;
                let mut rounds = self.refresh_rounds.clone();
                let mut keys = vec![];
                for pc in 0..2 {
                    keys.extend(self.pc_banks(pc)?.iter().map(|b| (b.pc, b.sid)));
                }
                keys.dedup();
                rounds.self_refresh_entry(&keys);
                proposed.refresh_rounds = Some(rounds);
                proposed.self_refresh = Some((Some(issued.start), None));
            }
            Command::SelfRefreshExit => {
                out.coverage
                    .evaluated_domains
                    .push(Domain::RefreshAccounting);
                if let Some(fact) = self.contracts.active_self_refresh() {
                    let entry = fact.started.0;
                    let until = fact
                        .minimum_until
                        .ok_or("missing self refresh stay fact")?
                        .0;
                    if issued.start < until {
                        gate(
                            out,
                            S::BlockedUntil,
                            "tCKSR/tCPDED",
                            "JESD238B.01 section 6.3.4.2; Figure 56; Table 93",
                            Some(until),
                            "tCKSR/tCPDED minimum self refresh stay not met",
                            vec![
                                Cause::Command {
                                    operation: fact.operation.clone(),
                                    start: fact.started,
                                },
                                self.command_cause(&fact.operation),
                            ],
                        );
                    }
                    proposed.background_exit = Some((
                        fact.operation.clone(),
                        issued.id.clone(),
                        SimTime(issued.start),
                    ));
                    if let Some(mut ledger) = self.project_refresh_accounting(issued.start)? {
                        ledger.resume_from(fact, SimTime(issued.start))?;
                        if let Some(next) = ledger.next_deadline() {
                            proposed.events.push((
                                next,
                                crate::sim::Region::Audit,
                                Event::RefreshAudit,
                            ));
                        }
                        proposed.refresh_accounting = Some(ledger);
                    }
                    proposed.self_refresh = Some((None, Some(issued.start)));
                    if self.rfm_required()
                        && let Some(reset) = self
                            .config
                            .raw()
                            .rfm
                            .as_ref()
                            .and_then(|r| r.self_refresh_reset.as_ref())
                        && issued.start - entry >= reset.value
                    {
                        let mut raa = self.raa.clone();
                        raa.clear();
                        proposed.raa = Some(raa);
                    }
                } else {
                    gate(
                        out,
                        S::NeedsAction,
                        "self refresh exit state",
                        "JESD238B.01 section 6.3.4.2",
                        None,
                        "SRX without SRE",
                        vec![self.source_cause(StateSubject::SelfRefresh)],
                    );
                }
            }
            Command::SelfRefreshHold => {
                if self.self_refresh_entered.is_none() {
                    gate(
                        out,
                        S::NeedsAction,
                        "self refresh hold state",
                        "JESD238B.01 section 6.3.4.2; Figure 56",
                        None,
                        "self refresh hold outside SRE",
                        vec![self.source_cause(StateSubject::SelfRefresh)],
                    );
                }
            }
            _ => {}
        }
        Ok(())
    }
}
