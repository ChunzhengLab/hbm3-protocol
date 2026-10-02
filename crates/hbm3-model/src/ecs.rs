//! Auto ECS visible effects, JESD238B.01 §6.9.4/13.5.19, Tables 55–60/129.
//! The vendor selects codewords and supplies engine results. This module does
//! not invent a scan order, H-matrix, symbol layout, or full-array coverage.
use crate::{
    Result,
    config::Parameter,
    ecc::Severity,
    memory::{Beat, BurstAddress},
    pins::Logic,
    types::SimTime,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EcsConfig {
    pub initial_modes: Parameter,
    #[serde(default)]
    pub refresh_interval: Option<Parameter>,
    pub completion_max: Parameter,
    pub period: Parameter,
    pub threshold: Parameter,
}
impl EcsConfig {
    pub(crate) fn parameter_bindings(&self) -> Vec<crate::contracts::ParameterBinding> {
        use crate::contracts::{ParameterBinding, ParameterOrigin};
        [
            ("completion_max", &self.completion_max),
            ("period", &self.period),
            ("threshold", &self.threshold),
        ]
        .into_iter()
        .chain(
            self.refresh_interval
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
        .collect()
    }
}
/// A completed vendor internal cycle, not a controller command. `trigger`
/// names an accepted REFab or SRE. `started` is the vendor-observed start.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Cycle {
    pub id: String,
    pub trigger: String,
    pub started: SimTime,
    pub address: BurstAddress,
    pub severity: Severity,
    #[serde(default)]
    pub corrected: Option<[Beat; 8]>,
    pub source: String,
}
impl Cycle {
    pub fn validate(&self) -> Result<()> {
        if self.id.is_empty() || self.trigger.is_empty() || self.source.trim().is_empty() {
            return Err("ECS cycle requires identity, accepted trigger and vendor source".into());
        }
        if self.severity == Severity::Unknown {
            return Err("ECS cycle classification is unknown; concrete vendor evidence required to commit effects".into());
        }
        if matches!(
            self.severity,
            Severity::Ne | Severity::Ue | Severity::Unknown
        ) && self.corrected.is_some()
        {
            return Err("NE/UE/unknown ECS cycle cannot supply corrected writeback".into());
        }
        if let Some(data) = self.corrected {
            for beat in data {
                if let Some(md) = beat.metadata {
                    md.validate()?;
                }
            }
        }
        Ok(())
    }
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Counter {
    pub current: u64,
    pub previous: u64,
    /// Period phase starts with this PC/SID's first observed ECS cycle.
    pub next_period: Option<SimTime>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ErrorLog {
    pub address: BurstAddress,
    pub severity: Severity,
    pub cycle: String,
    pub source: String,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct EcsState {
    pub counters: [Counter; 8],
    pub logs: [Option<ErrorLog>; 8],
    /// Changes to MR9 OP[6:4] require an ECS reset after the first operation.
    pub modes_locked: bool,
    pub logs_known: bool,
    pub(crate) scan: Option<Scan>,
    pub(crate) last_scan: Vec<ScanAssessment>,
    pub(crate) last_cancelled_scan: Option<ScanView>,
    completed: BTreeSet<String>,
}
impl EcsState {
    pub fn new() -> Self {
        Self {
            logs_known: true,
            ..Self::default()
        }
    }
    pub(crate) fn index(address: BurstAddress) -> usize {
        usize::from(address.sid) * 2 + usize::from(address.pc)
    }
    pub fn threshold(&self, address: BurstAddress, threshold: u64) -> bool {
        let c = &self.counters[Self::index(address)];
        c.current > threshold || c.previous > threshold
    }
    pub(crate) fn assess(&self, cycle: &Cycle) -> Result<()> {
        if self.completed.contains(&cycle.id) {
            return Err("duplicate ECS cycle".into());
        }
        if !self.logs_known {
            return Err(
                "ECS state undefined after destructive IEEE1500 access; reset required".into(),
            );
        }
        Ok(())
    }
    pub(crate) fn record(&mut self, cycle: &Cycle, config: &EcsConfig) -> Result<()> {
        self.assess(cycle)?;
        self.completed.insert(cycle.id.clone());
        self.modes_locked = true;
        if let Some(scan) = &mut self.scan {
            scan.record(cycle.address);
        }
        let index = Self::index(cycle.address);
        let c = &mut self.counters[index];
        if c.next_period.is_none() {
            c.next_period = Some(
                cycle
                    .started
                    .checked_add(crate::types::SimDuration(config.period.value))?,
            );
        }
        if cycle.severity == Severity::Ces {
            c.current = c
                .current
                .checked_add(1)
                .ok_or("ECS error counter overflow")?;
        }
        let should_log = match cycle.severity {
            Severity::Ne => false,
            Severity::Ces => self.threshold(cycle.address, config.threshold.value),
            _ => true,
        };
        let rank = |s| match s {
            Severity::Ne => 0,
            Severity::Ces => 1,
            Severity::Cem => 2,
            Severity::Ue => 3,
            Severity::Unknown => 4,
        };
        if should_log
            && self.logs[index]
                .as_ref()
                .is_none_or(|old| rank(cycle.severity) >= rank(old.severity))
        {
            self.logs[index] = Some(ErrorLog {
                address: cycle.address,
                severity: cycle.severity,
                cycle: cycle.id.clone(),
                source: cycle.source.clone(),
            });
        }
        Ok(())
    }
    pub(crate) fn rollover(&mut self, at: SimTime, config: &EcsConfig) -> Result<()> {
        for counter in &mut self.counters {
            if counter.next_period == Some(at) {
                counter.previous = counter.current;
                counter.current = 0;
                counter.next_period =
                    Some(at.checked_add(crate::types::SimDuration(config.period.value))?);
            }
        }
        Ok(())
    }
    pub(crate) fn next_period(&self) -> Option<SimTime> {
        self.counters.iter().filter_map(|c| c.next_period).min()
    }
    pub(crate) fn reset_logs(&mut self) {
        self.logs = Default::default();
        self.logs_known = true;
        self.modes_locked = false;
    }
    pub(crate) fn clear_captured(&mut self, valid: [bool; 8]) {
        for (log, valid) in self.logs.iter_mut().zip(valid) {
            if valid {
                *log = None;
            }
        }
    }
    pub(crate) fn invalidate(&mut self) {
        self.scan = None;
        self.logs_known = false;
        self.logs = Default::default();
    }
    pub(crate) fn bits(&self, supported_sids: u8) -> Vec<Logic> {
        let mut bits = vec![Logic::Zero; 216];
        for index in 0..8 {
            if supported_sids & (1 << (index / 2)) == 0 {
                continue;
            }
            if !self.logs_known {
                bits[index * 27..(index + 1) * 27].fill(Logic::X);
                continue;
            }
            if let Some(log) = &self.logs[index] {
                bits[index * 27] = Logic::One;
                let severity = match log.severity {
                    Severity::Ne => 0,
                    Severity::Ces => 1,
                    Severity::Ue => 2,
                    Severity::Cem => 3,
                    Severity::Unknown => 0,
                };
                let value = (u64::from(log.address.bank) << 23)
                    | (u64::from(log.address.row) << 8)
                    | (u64::from(log.address.column) << 3)
                    | (severity << 1);
                for b in 1..27 {
                    bits[index * 27 + b] = if value & (1 << b) == 0 {
                        Logic::Zero
                    } else {
                        Logic::One
                    };
                }
                if log.severity == Severity::Unknown {
                    bits[index * 27 + 1..index * 27 + 3].fill(Logic::X);
                }
            }
        }
        bits
    }
}

/// Observed logical access coverage, not proof of vendor codeword mapping.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ScanAssessment {
    pub pc: u8,
    pub sid: u8,
    pub start: SimTime,
    pub end: SimTime,
    pub accesses_seen: u64,
    pub accesses_required: u64,
    pub logical_accesses_complete: bool,
    pub external_refab_time: u64,
    pub modes: u8,
    pub refab_count: u64,
    pub refab_required: Option<u64>,
    pub refab_supply_met: Option<bool>,
    pub vendor_codeword_coverage_checked: bool,
    pub supply_status: Option<crate::contracts::Status>,
    pub evidence: crate::contracts::RuleRef,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ScanView {
    pub start: SimTime,
    pub deadline: SimTime,
    pub accesses_required: u64,
    pub accesses_seen: [u64; 8],
    pub refab_count: [u64; 2],
    pub refab_dependencies: [Vec<String>; 2],
    pub modes: u8,
    pub suspended_since: Option<SimTime>,
    pub suspension_dependency: Option<String>,
    pub status: crate::contracts::Status,
    pub owner: crate::contracts::Responsibility,
    pub evidence: crate::contracts::RuleRef,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct Scan {
    pub view: ScanView,
    pub bound_config: EcsConfig,
    physical_rows: u64,
    supported_sids: u8,
    self_refresh_time: u64,
    seen: [Vec<u64>; 8],
}
impl Scan {
    pub fn new(
        start: SimTime,
        config: &EcsConfig,
        geometry: &crate::act::Profile,
        supported_sids: u8,
        modes: u8,
    ) -> Result<Self> {
        let rows = 1u64 << geometry.row_bits;
        let valid_rows = rows - (geometry.invalid_row_top2.len() as u64) * (rows / 4);
        let count = valid_rows * (1u64 << geometry.bank_bits) * 32;
        Ok(Self {
            view: ScanView {
                start,
                deadline: start.checked_add(crate::types::SimDuration(config.period.value))?,
                accesses_required: count,
                accesses_seen: [0; 8],
                refab_count: [0; 2],
                refab_dependencies: Default::default(),
                modes: modes & 0x30,
                suspended_since: None,
                suspension_dependency: None,
                status: crate::contracts::Status::Planned,
                owner: crate::contracts::Responsibility::Controller,
                evidence:crate::contracts::RuleRef::new("ECS average REFab supply", "JESD238B.01 section 6.9.4; Table 55 notes 1/2; Table 56; SPEC fixed tECS checkpoint contract; SRF excluded from external REFab opportunity time").with_parameters(config.parameter_bindings()),
            },
            bound_config: config.clone(),
            physical_rows: rows,
            supported_sids,
            self_refresh_time: 0,
            seen: std::array::from_fn(|_| vec![]),
        })
    }
    pub fn observe_background(&mut self, fact: &crate::contracts::BackgroundFact) -> Result<()> {
        if fact.suspends_external_refresh {
            self.suspend(fact.started);
            self.view.suspension_dependency = Some(fact.operation.clone());
        } else if fact.ecs.is_some()
            && !fact.refresh_targets.is_empty()
            && self.view.modes & 0x10 != 0
            && let crate::contracts::Scope::Dword(pc) = fact.scope
        {
            self.view.refab_count[usize::from(pc)] = self.view.refab_count[usize::from(pc)]
                .checked_add(1)
                .ok_or("ECS REFab count overflow")?;
            self.view.refab_dependencies[usize::from(pc)].push(fact.operation.clone());
        }
        Ok(())
    }
    pub fn record(&mut self, address: BurstAddress) {
        let scope = EcsState::index(address);
        let bit = (u64::from(address.bank) * self.physical_rows + u64::from(address.row)) * 32
            + u64::from(address.column);
        let words = &mut self.seen[scope];
        if words.is_empty() {
            words.resize((self.physical_rows * 16 * 32 / 64) as usize, 0);
        }
        let mask = 1u64 << (bit % 64);
        let word = &mut words[(bit / 64) as usize];
        if *word & mask == 0 {
            *word |= mask;
            self.view.accesses_seen[scope] += 1;
        }
    }
    pub fn suspend(&mut self, at: SimTime) {
        self.view.suspended_since.get_or_insert(at);
    }
    pub fn resume(&mut self, at: SimTime) {
        self.view.suspension_dependency = None;
        if let Some(start) = self.view.suspended_since.take() {
            self.self_refresh_time += at.0 - start.0;
        }
    }
    pub fn assessments(&self, at: SimTime) -> Vec<ScanAssessment> {
        let config = &self.bound_config;
        let suspended =
            self.self_refresh_time + self.view.suspended_since.map_or(0, |start| at.0 - start.0);
        let active = at.0 - self.view.start.0 - suspended;
        (0..8)
            .filter(|i| self.supported_sids & (1 << (i / 2)) != 0)
            .map(|i| {
                let needed = if self.view.modes & 0x10 == 0 {
                    Some(0)
                } else {
                    config
                        .refresh_interval
                        .as_ref()
                        .map(|p| active.div_ceil(p.value))
                };
                ScanAssessment {
                    pc: (i % 2) as u8,
                    sid: (i / 2) as u8,
                    start: self.view.start,
                    end: at,
                    accesses_seen: self.view.accesses_seen[i],
                    accesses_required: self.view.accesses_required,
                    logical_accesses_complete: self.view.accesses_seen[i]
                        == self.view.accesses_required,
                    external_refab_time: active,
                    modes: self.view.modes,
                    refab_count: self.view.refab_count[i % 2],
                    refab_required: needed,
                    refab_supply_met: needed.map(|needed| self.view.refab_count[i % 2] >= needed),
                    vendor_codeword_coverage_checked: false,
                    supply_status: needed.map(|needed| {
                        if at < self.view.deadline {
                            crate::contracts::Status::Planned
                        } else if self.view.refab_count[i % 2] >= needed {
                            crate::contracts::Status::Confirmed
                        } else {
                            crate::contracts::Status::Failed {
                                reason: "average REFab supply insufficient at bound tECS deadline"
                                    .into(),
                            }
                        }
                    }),
                    evidence: self.view.evidence.clone(),
                }
            })
            .collect()
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct EcsView {
    pub counters: [Counter; 8],
    pub logs: [Option<ErrorLog>; 8],
    pub modes_locked: bool,
    pub logs_known: bool,
    pub scan: Option<ScanView>,
    pub last_scan: Vec<ScanAssessment>,
    pub last_cancelled_scan: Option<ScanView>,
}
impl EcsState {
    pub fn view(&self) -> EcsView {
        EcsView {
            counters: self.counters.clone(),
            logs: self.logs.clone(),
            modes_locked: self.modes_locked,
            logs_known: self.logs_known,
            scan: self.scan.as_ref().map(|s| s.view.clone()),
            last_scan: self.last_scan.clone(),
            last_cancelled_scan: self.last_cancelled_scan.clone(),
        }
    }
}
