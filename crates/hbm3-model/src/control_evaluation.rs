//! Existing control commands prepare their typed, transactional successor
//! through the same assessment as ordinary commands. No live state changes.
use super::*;

impl Simulator {
    pub(in crate::device) fn assess_lifecycle(&self, issued: &Issued, out: &mut CommandDecision) {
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
        out.blockers.last_mut().unwrap().evidence = Evidence::Initialization(readiness);
    }

    pub(super) fn assess_control(
        &self,
        issued: &Issued,
        out: &mut CommandDecision,
        proposed: &mut PreparedCommand,
    ) -> Result<()> {
        match issued.command {
            Command::ModeRegisterSet { address, value } => {
                out.coverage.evaluated_domains.push(Domain::ModeRegisters);
                let (registers, violation) =
                    self.registers.prepare_write(address, value, &self.config)?;
                if let Some(v) = violation {
                    use crate::registers::RegisterFailure as K;
                    let unsupported =
                        matches!(v.kind, K::UnsupportedMode | K::UnimplementedRegister);
                    out.coverage.unsupported_command |= unsupported;
                    gate(
                        out,
                        if unsupported {
                            S::Unsupported
                        } else {
                            S::NeedsAction
                        },
                        "mode register encoding/range",
                        "JESD238B.01 Tables 10-17; configured AC minimum",
                        None,
                        &v.detail,
                        vec![],
                    );
                    out.blockers.last_mut().unwrap().evidence = Evidence::ModeRegister(v);
                } else {
                    proposed.registers = Some(registers);
                    let mut lifecycle = self.lifecycle.clone();
                    lifecycle.record_mrs(address, issued.start);
                    proposed.lifecycle = Some(lifecycle);
                }
            }
            Command::RefreshAll { .. } | Command::RefreshBank { .. } => {
                out.coverage
                    .evaluated_domains
                    .extend([Domain::RefreshRounds, Domain::RefreshAccounting]);
                let config = self
                    .config
                    .raw()
                    .refresh
                    .as_ref()
                    .ok_or("refresh not enabled")?;
                let recovery = if matches!(issued.command, Command::RefreshAll { .. }) {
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
                        b.evidence = Evidence::RefreshRound(v);
                    }
                } else if let Command::RefreshAll { pc } = issued.command {
                    let mut rounds = self.refresh_rounds.clone();
                    rounds.synchronize_pc(pc);
                    proposed.refresh_rounds = Some(rounds);
                }
                let targets = self.affected_banks(&issued.command)?;
                if let Some(ledger) = &self.refresh_accounting {
                    let (accounting, violations) =
                        ledger.prepare_service(issued.start, &targets)?;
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
                        b.evidence = Evidence::RefreshAccounting(v);
                    }
                }
                let until = Self::add(issued.start, recovery)?;
                for bank in targets {
                    proposed.banks.push((bank, BankState::Refreshing { until }));
                    proposed
                        .events
                        .push((until, 0, Event::RefreshDone { bank, until }));
                }
            }
            Command::SelfRefreshEnter => {
                out.coverage
                    .evaluated_domains
                    .extend([Domain::RefreshRounds, Domain::RefreshAccounting]);
                if self.self_refresh_entered.is_some() {
                    gate(
                        out,
                        S::NeedsAction,
                        "self refresh entry state",
                        "JESD238B.01 section 6.3.4.2",
                        None,
                        "already in self refresh",
                        vec![],
                    );
                } else if let Some(mut ledger) = self.refresh_accounting.clone() {
                    match ledger.pause(issued.start) {
                        Ok(()) => proposed.refresh_accounting = Some(ledger),
                        Err(message) => gate(
                            out,
                            S::NeedsAction,
                            "self refresh debt",
                            "JESD238B.01 sections 6.3.2.5,6.3.4.2",
                            None,
                            message,
                            vec![],
                        ),
                    }
                }
                proposed.discard_refresh_audits = true;
                let mut rounds = self.refresh_rounds.clone();
                rounds.synchronize_pc(0);
                rounds.synchronize_pc(1);
                proposed.refresh_rounds = Some(rounds);
                proposed.self_refresh = Some((Some(issued.start), None));
            }
            Command::SelfRefreshExit => {
                out.coverage
                    .evaluated_domains
                    .push(Domain::RefreshAccounting);
                if let Some(entry) = self.self_refresh_entered {
                    let config = self
                        .config
                        .raw()
                        .self_refresh
                        .as_ref()
                        .ok_or("self refresh not enabled")?;
                    let until = Self::add(
                        entry,
                        config.minimum_stay.value.max(config.command_disable.value),
                    )?;
                    if issued.start < until {
                        gate(
                            out,
                            S::BlockedUntil,
                            "tCKSR/tCPDED",
                            "JESD238B.01 section 6.3.4.2; Figure 56; Table 93",
                            Some(until),
                            "tCKSR/tCPDED minimum self refresh stay not met",
                            self.history
                                .iter()
                                .filter(|p| {
                                    p.start == entry
                                        && matches!(p.command, Command::SelfRefreshEnter)
                                })
                                .map(|p| Cause::Command {
                                    operation: p.id.clone(),
                                    start: SimTime(entry),
                                })
                                .collect(),
                        );
                    }
                    if let Some(mut ledger) = self.refresh_accounting.clone() {
                        ledger.resume(issued.start)?;
                        if let Some(next) = ledger.next_deadline() {
                            proposed.events.push((next, 4, Event::RefreshAudit));
                        }
                        proposed.refresh_accounting = Some(ledger);
                    }
                    proposed.self_refresh = Some((None, Some(issued.start)));
                } else {
                    gate(
                        out,
                        S::NeedsAction,
                        "self refresh exit state",
                        "JESD238B.01 section 6.3.4.2",
                        None,
                        "SRX without SRE",
                        vec![],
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
                        vec![],
                    );
                }
            }
            _ => {}
        }
        Ok(())
    }
}
