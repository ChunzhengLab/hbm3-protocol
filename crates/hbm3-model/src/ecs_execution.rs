//! Integration of completed vendor ECS cycles with mission-state and storage.
use super::*;
impl Simulator {
    pub(super) fn sync_ecs_log(&mut self) {
        if self.config.raw().ecs.is_some() {
            self.test_port
                .set_ecs_log(self.ecs.bits(self.test_port.supported_sids));
        }
    }
    pub fn enqueue_ecs_cycles(
        &mut self,
        at: SimTime,
        cycles: Vec<crate::ecs::Cycle>,
    ) -> Result<()> {
        if cycles.is_empty() {
            return Ok(());
        }
        if self.config.raw().ecs.is_none() {
            return Err("ECS outcomes require ECS support".into());
        }
        if self.closed.is_some_and(|closed| at.0 <= closed) || at.0 < self.now || self.stopped {
            return Err("closed timestamp or stopped ECS session".into());
        }
        self.schedule(at.0, 1, Event::EcsCycles(cycles))
    }
    pub(super) fn receive_ecs_cycles(
        &mut self,
        at: SimTime,
        cycles: &[crate::ecs::Cycle],
    ) -> ExecutionResult<()> {
        use crate::data_trust::{UnknownBits, UnknownCause};
        use crate::ecc::{DataOrigin, EccEvidence, Severity};
        if cycles.is_empty() {
            return Ok(());
        }
        let config = self
            .config
            .raw()
            .ecs
            .clone()
            .ok_or("ECS outcomes require ECS support")?;
        if crate::ecc_test::enabled(self.registers.read(9)?) {
            return Err("ECS cannot run during ECC engine test".into());
        }
        let mut state = self.ecs.clone();
        let mut memory = self.memory.clone();
        let catalog = Catalog::embedded()?;
        let mr9 = self.registers.read(9)?.ok_or("initialize MR9 before ECS")?;
        for cycle in cycles {
            cycle.validate()?;
            cycle
                .address
                .validate(&catalog, &self.config.raw().density_code)?;
            state.assess(cycle)?;
            let trigger = self
                .history
                .iter()
                .find(|i| i.id == cycle.trigger)
                .ok_or("ECS trigger must be an accepted REFab or SRE")?;
            if cycle.started.0 < trigger.start
                || at < cycle.started
                || at.0 - cycle.started.0 > config.completion_max.value
            {
                return Err("ECS completion outside observed start/tECSC maximum".into());
            }
            match trigger.command {
                Command::RefreshAll { pc } => {
                    let end = Self::add(
                        trigger.start,
                        self.config.raw().refresh.as_ref().unwrap().rfc_ab.value,
                    )?;
                    if pc != cycle.address.pc
                        || trigger.mr9.is_none_or(|m| m & 0x10 == 0)
                        || at.0 > end
                    {
                        return Err("ECS REFab requires enabled ECSREF, same PC and completion during REFab".into());
                    }
                }
                Command::SelfRefreshEnter => {
                    if self.self_refresh_entered != Some(trigger.start)
                        || trigger.mr9.is_none_or(|m| m & 0x20 == 0)
                    {
                        return Err("ECS self-refresh result requires active matching SRE with ECSSRF enabled".into());
                    }
                }
                _ => return Err("REFpb/RFM/ordinary commands do not trigger Auto ECS".into()),
            };
            if !memory.contains(cycle.address)
                || memory.read_evidence(cycle.address).iter().any(|e| {
                    e.unknown.iter().any(|u| {
                        matches!(
                            u.cause,
                            UnknownCause::Uninitialized
                                | UnknownCause::Mbist { .. }
                                | UnknownCause::Ieee1500 { .. }
                                | UnknownCause::EccEngineTest { .. }
                        )
                    })
                })
            {
                return Err("ECS cannot guarantee valid parity before the array access has been written; section 6.9.4".into());
            }
            state.record(cycle, &config)?;
            if matches!(cycle.severity, Severity::Ces)
                || cycle.severity == Severity::Cem && mr9 & 0x40 != 0
            {
                let old = memory.read_evidence(cycle.address);
                for (index, mut evidence) in old.into_iter().enumerate() {
                    let beat = cycle
                        .corrected
                        .map_or_else(Beat::default, |data| data[index]);
                    let outcome = EccEvidence {
                        severity: cycle.severity,
                        source: format!("ECS {}: {}", cycle.id, cycle.source),
                        ces_above_threshold: None,
                        returned_data: if cycle.corrected.is_some() {
                            DataOrigin::VendorOutcome
                        } else {
                            DataOrigin::Unknown
                        },
                    };
                    let cause = UnknownCause::OnDieEcc {
                        operation: cycle.id.clone(),
                        outcome: outcome.clone(),
                    };
                    evidence.unknown = if beat.known_mask == u32::MAX {
                        vec![]
                    } else {
                        vec![UnknownBits {
                            mask: !beat.known_mask,
                            cause: cause.clone(),
                        }]
                    };
                    evidence.set_metadata_unknown(
                        u32::from(beat.metadata.map_or(3, |md| !md.known_mask & 3)),
                        cause,
                    );
                    evidence.ecc = Some(outcome);
                    memory.write_with_evidence(cycle.address, index as u8, beat, evidence)?;
                }
            }
        }
        self.ecs = state;
        self.memory = memory;
        self.queue
            .retain(|_, event| !matches!(event, Event::EcsPeriod));
        if let Some(next) = self.ecs.next_period() {
            self.schedule(next.0, 0, Event::EcsPeriod)?;
        }
        self.sync_ecs_log();
        for cycle in cycles {
            self.observe(
                "EcsCycleCompleted",
                &cycle.id,
                serde_json::to_string(cycle).map_err(|e| Failure::internal(e.to_string()))?,
                None,
                None,
            );
        }
        Ok(())
    }
}

impl Simulator {
    /// Scan checkpoints use complete timestamp boundaries. This fixed-window
    /// realization checks average supply; it never caps each REFab gap.
    pub(super) fn synchronize_ecs_scan(&mut self) -> Result<()> {
        let Some(config) = self.config.raw().ecs.clone() else {
            return Ok(());
        };
        let modes = self.registers.read(9)?.unwrap_or(0);
        let enabled = self.lifecycle.state() == crate::lifecycle::InitState::Ready
            && self.ecs.logs_known
            && modes & 0x30 != 0
            && !crate::ecc_test::enabled(Some(modes));
        if self
            .ecs
            .scan
            .as_ref()
            .is_some_and(|s| enabled && s.view.modes == modes & 0x30)
        {
            return Ok(());
        }
        if let Some(scan) = self.ecs.scan.take() {
            self.observe(
                "EcsScanCancelled",
                "ECS",
                serde_json::to_string(&scan.view).map_err(|e| e.to_string())?,
                None,
                None,
            );
        }
        self.queue
            .retain(|_, event| !matches!(event, Event::EcsScanDue));
        if enabled {
            let catalog = Catalog::embedded()?;
            let scan = crate::ecs::Scan::new(
                SimTime(self.now),
                &config,
                catalog.profile(&self.config.raw().density_code)?,
                self.test_port.supported_sids,
                modes,
            )?;
            let deadline = scan.view.deadline;
            self.observe(
                "EcsScanStarted",
                "ECS",
                serde_json::to_string(&scan.view).map_err(|e| e.to_string())?,
                None,
                None,
            );
            self.ecs.scan = Some(scan);
            self.schedule(deadline.0, 4, Event::EcsScanDue)?;
            if self.self_refresh_entered.is_some() {
                self.ecs.scan.as_mut().unwrap().suspend(SimTime(self.now));
            }
        }
        Ok(())
    }
    pub(super) fn audit_ecs_scan(&mut self) -> Result<()> {
        use crate::contracts::{ParameterBinding, ParameterOrigin, RuleRef};
        let Some(scan) = self.ecs.scan.take() else {
            return Ok(());
        };
        if scan.view.deadline != SimTime(self.now) {
            return Err("internal ECS scan deadline mismatch".into());
        }
        let config = self
            .config
            .raw()
            .ecs
            .as_ref()
            .ok_or("ECS scan config missing")?
            .clone();
        let assessments = scan.assessments(SimTime(self.now), &config);
        self.ecs.last_scan = assessments.clone();
        self.synchronize_ecs_scan()?;
        for assessment in assessments {
            self.observe(
                "EcsScanAssessed",
                "ECS",
                serde_json::to_string(&assessment).map_err(|e| e.to_string())?,
                None,
                None,
            );
            // Supply is a PC-level host contract. Do not duplicate it for SID.
            if assessment.refab_supply_met == Some(false) && assessment.sid == 0 {
                let mut parameters: Vec<ParameterBinding> =
                    std::iter::once(("period", &config.period))
                        .chain(
                            config
                                .refresh_interval
                                .as_ref()
                                .map(|p| ("refresh_interval", p)),
                        )
                        .map(|(name, p)| ParameterBinding {
                            name: name.into(),
                            value: p.value,
                            unit: p.unit,
                            origin: ParameterOrigin::Profile {
                                field: format!("ecs.{name}"),
                                evidence: Some(p.evidence.clone()),
                            },
                        })
                        .collect();
                parameters.extend(
                    self.registers
                        .column_parameters(&self.config)
                        .into_iter()
                        .filter(|p| matches!(p.name.as_str(), "ECSREF" | "ECSSRF")),
                );
                self.record_diagnostic(Diagnostic{schema:DIAGNOSTIC_SCHEMA.into(),id:0,at:SimTime(self.now),kind:DiagnosticKind::EcsSupply,causes:vec![Cause::EcsScan(assessment.clone())],rules:vec![RuleRef::new("ECS average REFab supply","JESD238B.01 section 6.9.4; Table 55 note 2 / Table 56; SPEC fixed tECS checkpoint contract; SRF excluded from external REFab opportunity time").with_parameters(parameters)],evidence_complete:true,consequence:DeviceConsequence::EcsSupplyInsufficient{assessment},host_action:match self.report_policy {ReportPolicy::Continue=>HostAction::Continue,ReportPolicy::Pause=>HostAction::Pause},message:"average REFab supply insufficient for configured tECS coverage guarantee; refresh credit and array contents retained".into(),timing:vec![],decision:None})?;
            }
        }
        Ok(())
    }
}
