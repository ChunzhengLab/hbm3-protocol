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
        self.schedule(at.0, crate::sim::Region::Sample, Event::EcsCycles(cycles))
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
        if self.config.raw().ecs.is_none() {
            return Err("ECS outcomes require ECS support".into());
        }
        if crate::ecc_test::enabled(self.registers.read(9)?) {
            return Err("ECS cannot run during ECC engine test".into());
        }
        let mut state = self.ecs.clone();
        let mut memory = self.memory.clone();
        let catalog = Catalog::embedded()?;
        let mut effects = vec![];
        for cycle in cycles {
            cycle.validate()?;
            if self.contracts.ecs_effect(&cycle.id).is_some() {
                return Err("duplicate ECS cycle".into());
            }
            cycle
                .address
                .validate(&catalog, &self.config.raw().density_code)?;
            state.assess(cycle)?;
            let trigger = self.contracts.background(&cycle.trigger)?;
            let binding = trigger.ecs_binding(cycle.address, cycle.started, at)?;
            let mr9 = binding.mr9;
            effects.push(crate::contracts::EcsEffectFact {
                operation: cycle.id.clone(),
                trigger: trigger.operation.clone(),
                at,
                address: cycle.address,
                status: crate::contracts::Status::Confirmed,
                scan: self.contracts.active_ecs_scan().map(|scan| scan.id.clone()),
                vendor_source: cycle.source.clone(),
            });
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
            state.record(cycle, &binding.config)?;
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
        for effect in effects {
            self.contracts.confirm_ecs_effect(effect.clone())?;
            self.observe(
                "EcsEffectConfirmed",
                &effect.operation,
                serde_json::to_string(&effect).map_err(|e| Failure::internal(e.to_string()))?,
                None,
                None,
            );
        }
        self.ecs = state;
        self.memory = memory;
        self.queue
            .retain(|_, event| !matches!(event, Event::EcsPeriod));
        if let Some(next) = self.ecs.next_period() {
            self.schedule(next.0, crate::sim::Region::Completion, Event::EcsPeriod)?;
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
    pub(super) fn cancel_ecs_scan(&mut self, reason: &str) -> Result<()> {
        if let Some(view) = self.contracts.cancel_ecs_scan(SimTime(self.now), reason) {
            self.observe(
                "EcsScanCancelled",
                "ECS",
                serde_json::to_string(&view).map_err(|e| e.to_string())?,
                None,
                None,
            );
        }
        self.queue
            .retain(|_, event| !matches!(event, Event::EcsScanDue { .. }));
        Ok(())
    }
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
            .contracts
            .active_ecs_scan()
            .is_some_and(|s| enabled && s.modes == modes & 0x30)
        {
            return Ok(());
        }
        self.cancel_ecs_scan("ECS modes or execution eligibility changed")?;
        if enabled {
            let catalog = Catalog::embedded()?;
            let mut scan = crate::ecs::Scan::new(
                SimTime(self.now),
                &config,
                catalog.profile(&self.config.raw().density_code)?,
                self.test_port.supported_sids,
                modes,
            )?;
            scan.evidence.parameters.extend(
                self.registers
                    .column_parameters(&self.config)
                    .into_iter()
                    .filter(|p| matches!(p.name.as_str(), "ECSREF" | "ECSSRF" | "ECSCEM")),
            );
            let deadline = scan.deadline;
            let id = self.contracts.start_ecs_scan(scan)?;
            let active = self
                .contracts
                .active_ecs_scan()
                .ok_or("internal: the started ECS scan is not active")?;
            let view = self.contracts.ecs_scan_view(active, SimTime(self.now)).0;
            self.observe(
                "EcsScanStarted",
                "ECS",
                serde_json::to_string(&view).map_err(|e| e.to_string())?,
                None,
                None,
            );
            self.schedule(
                deadline.0,
                crate::sim::Region::Audit,
                Event::EcsScanDue { scan: id },
            )?;
        }
        Ok(())
    }
    pub(super) fn audit_ecs_scan(&mut self, id: &str) -> Result<()> {
        let assessments = self.contracts.finish_ecs_scan(id, SimTime(self.now))?;
        if assessments.is_empty() {
            return Ok(());
        }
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
                self.record_diagnostic(Diagnostic{schema:DIAGNOSTIC_SCHEMA.into(),id:0,at:SimTime(self.now),kind:DiagnosticKind::EcsSupply,causes:vec![Cause::EcsScan(assessment.clone())],rules:vec![assessment.evidence.clone()],evidence_complete:true,evidence_limit:None,consequence:DeviceConsequence::EcsSupplyInsufficient{assessment},host_action:match self.report_policy {ReportPolicy::Continue=>HostAction::Continue,ReportPolicy::Pause=>HostAction::Pause},message:"average REFab supply insufficient for configured tECS coverage guarantee; refresh credit and array contents retained".into(),timing:vec![],decision:None})?;
            }
        }
        Ok(())
    }
}
