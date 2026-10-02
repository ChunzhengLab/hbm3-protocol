//! JESD238B.01 §6.4.1 Table 42: both CA edges contribute to one
//! channel-wide AERR pulse. Errors report; they never veto a command.
use crate::{
    Result,
    clocked::SampleFrame,
    config::Parameter,
    pins::{Edge, Logic},
    response::HostAction,
    types::SimTime,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub const TRANSITION_REALIZATION: &str = "enable_next_cycle_disable_at_tMOD";

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CaParityReport {
    pub cycle: SimTime,
    pub confirmed_at: SimTime,
    pub frames: Vec<SampleFrame>,
    pub value: Logic,
    pub checked: bool,
    pub invalid_apar: bool,
    pub output_from: Option<SimTime>,
    pub output_until: Option<SimTime>,
    pub report_delay: Parameter,
    pub source: String,
    pub host_action: HostAction,
    pub commands_execute: bool,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CaParityOutput {
    pub at: SimTime,
    pub value: Logic,
    /// Cycle identities link the output to its sampled-input reports.
    pub cycles: Vec<SimTime>,
}
#[derive(Clone, Serialize, Deserialize)]
pub struct CaParity {
    ck_fs: u64,
    report_delay: Parameter,
    enabled: bool,
    suspended: bool,
    mode_update: Option<(SimTime, bool)>,
    rising: Option<(SampleFrame, bool)>,
    pulses: BTreeMap<SimTime, [i32; 2]>,
    pending: BTreeMap<SimTime, CaParityReport>,
    active: [i32; 2],
    level: Logic,
    outputs: Vec<CaParityOutput>,
}
impl CaParity {
    pub(crate) fn set_ck(&mut self, ck_fs: u64) -> Result<()> {
        if ck_fs == 0 || !ck_fs.is_multiple_of(2) {
            return Err("CA parity requires integer half CK".into());
        }
        self.ck_fs = ck_fs;
        Ok(())
    }
    pub fn new(ck_fs: u64, report_delay: Parameter, enabled: bool) -> Result<Self> {
        if ck_fs == 0 || !ck_fs.is_multiple_of(2) {
            return Err("CA parity requires integer half CK".into());
        }
        Ok(Self {
            ck_fs,
            report_delay,
            enabled,
            suspended: false,
            mode_update: None,
            rising: None,
            pulses: BTreeMap::new(),
            pending: BTreeMap::new(),
            active: [0, 0],
            level: Logic::Zero,
            outputs: vec![CaParityOutput {
                at: SimTime(0),
                value: Logic::Zero,
                cycles: vec![],
            }],
        })
    }
    /// Earliest permitted deterministic enable; disable checks continue through
    /// tMOD. This selects one allowed implementation of the transition window.
    pub fn mode_change(&mut self, start: SimTime, enabled: bool, tmod_fs: u64) -> Result<()> {
        let requested = self.mode_update.map_or(self.enabled, |(_, value)| value);
        if requested == enabled {
            return Ok(());
        }
        let effective = start
            .0
            .checked_add(if enabled { self.ck_fs } else { tmod_fs })
            .ok_or("CAPAR mode time overflow")?;
        // A later MRS supersedes a transition that has not completed; an
        // unchanged CAPAR bit does not restart its pending tMOD interval.
        self.mode_update = Some((SimTime(effective), enabled));
        Ok(())
    }
    /// WDR programming uses tUPDMRS in the independent WRCK domain (§13.5.13).
    pub(crate) fn wrapper_mode_change(
        &mut self,
        start: SimTime,
        enabled: bool,
        update_delay_fs: u64,
    ) -> Result<()> {
        let requested = self.mode_update.map_or(self.enabled, |(_, value)| value);
        if requested != enabled {
            self.mode_update = Some((
                start.checked_add(crate::types::SimDuration(update_delay_fs))?,
                enabled,
            ));
        }
        Ok(())
    }
    fn enabled_at(&mut self, at: SimTime) -> bool {
        if let Some((time, enabled)) = self.mode_update
            && time <= at
        {
            self.enabled = enabled;
            self.mode_update = None;
        }
        self.enabled
    }
    fn parity(frame: &SampleFrame) -> Result<Logic> {
        if frame.lanes.len() != 20 {
            return Err("CA parity requires R[9:0], C[7:0], ARFU and APAR".into());
        }
        let mut odd = false;
        for lane in &frame.lanes {
            let Some(value) = lane.value.filter(|_| lane.faults.is_empty()) else {
                return Ok(Logic::X);
            };
            odd ^= value;
        }
        Ok(if odd { Logic::One } else { Logic::Zero })
    }
    /// Consume confirmed frames. Even edges remain silent; an unknown checksum
    /// conservatively reports X. A known error on either edge dominates X.
    pub fn push(&mut self, frame: SampleFrame) -> Result<Option<CaParityReport>> {
        let mut next = self.clone();
        let report = next.apply_frame(frame)?;
        *self = next;
        Ok(report)
    }
    fn apply_frame(&mut self, frame: SampleFrame) -> Result<Option<CaParityReport>> {
        if self.suspended {
            return Ok(None);
        }
        if frame.edge == Edge::Rising {
            let enabled = self.enabled_at(frame.at);
            self.rising = Some((frame, enabled));
            return Ok(None);
        }
        let cycle = SimTime(
            frame
                .at
                .0
                .checked_sub(self.ck_fs / 2)
                .ok_or("CA cycle underflow")?,
        );
        let (frames, enabled) = if let Some((rising, enabled)) = self.rising.take() {
            if rising.at != cycle {
                return Err("CA parity CK cycle mismatch".into());
            }
            (vec![rising, frame], enabled)
        } else {
            let enabled = self.enabled_at(cycle);
            (vec![frame], enabled)
        };
        self.assess_cycle(cycle, frames, enabled)
    }
    fn assess_cycle(
        &mut self,
        cycle: SimTime,
        frames: Vec<SampleFrame>,
        enabled: bool,
    ) -> Result<Option<CaParityReport>> {
        if frames.iter().any(|frame| frame.lanes.len() != 20) {
            return Err("CA parity requires R[9:0], C[7:0], ARFU and APAR".into());
        }
        // Tables 29/30 note 2 require valid APAR even with CAPAR off. An
        // uncertain APAR does not make known R/C bits undecodable; report it
        // without inventing a parity pulse while the checker is disabled.
        let invalid_apar = frames.iter().any(|frame| {
            let apar = &frame.lanes[19];
            apar.value.is_none() || !apar.faults.is_empty()
        });
        if !enabled && !invalid_apar {
            return Ok(None);
        }
        let mut value = Logic::Zero;
        for frame in frames.iter().filter(|_| enabled) {
            match Self::parity(frame)? {
                Logic::One => value = Logic::One,
                Logic::X if value != Logic::One => value = Logic::X,
                _ => {}
            }
        }
        if value == Logic::Zero && !invalid_apar {
            return Ok(None);
        }
        let from = cycle
            .0
            .checked_add(self.report_delay.value)
            .ok_or("AERR delay overflow")?;
        let until = from.checked_add(self.ck_fs).ok_or("AERR pulse overflow")?;
        let pulse = value != Logic::Zero;
        if pulse {
            let bucket = usize::from(value == Logic::X);
            self.pulses.entry(SimTime(from)).or_default()[bucket] += 1;
            self.pulses.entry(SimTime(until)).or_default()[bucket] -= 1;
        }
        let report = CaParityReport {
            cycle,
            confirmed_at: frames.last().unwrap().confirmed_at,
            frames,
            value,
            checked: enabled,
            invalid_apar,
            output_from: pulse.then_some(SimTime(from)),
            output_until: pulse.then_some(SimTime(until)),
            report_delay: self.report_delay.clone(),
            source:
                "JESD238B.01 section 6.4.1; Tables 29/30 note 2,42; Figures 58-60; Table 93 note 25"
                    .into(),
            host_action: HostAction::Continue,
            commands_execute: true,
        };
        if pulse {
            self.pending.insert(cycle, report.clone());
        }
        Ok(Some(report))
    }
    // For tPARAC < half CK, the falling edge can still change the result at
    // a nominal output time. Never close that time before its evidence arrives.
    fn pending_from(&self) -> Option<SimTime> {
        self.rising
            .as_ref()
            .filter(|(_, enabled)| *enabled)
            .and_then(|(frame, _)| frame.at.0.checked_add(self.report_delay.value).map(SimTime))
    }
    pub fn next_output(&self) -> Option<SimTime> {
        self.pulses
            .first_key_value()
            .map(|(at, _)| *at)
            .filter(|at| self.pending_from().is_none_or(|bound| *at < bound))
    }
    pub fn output_frontier(&self, through: SimTime) -> Option<SimTime> {
        match self.pending_from() {
            Some(bound) if bound <= through => bound.0.checked_sub(1).map(SimTime),
            _ => Some(through),
        }
    }
    pub fn advance_outputs(&mut self, through: SimTime) {
        while self.next_output().is_some_and(|at| at <= through) {
            let (at, delta) = self.pulses.pop_first().unwrap();
            for (active, delta) in self.active.iter_mut().zip(delta) {
                *active += delta;
            }
            let level = if self.active[0] > 0 {
                Logic::One
            } else if self.active[1] > 0 {
                Logic::X
            } else {
                Logic::Zero
            };
            if level != self.level {
                self.level = level;
                let cycles = self
                    .pending
                    .iter()
                    .filter(|(_, report)| {
                        report.output_from.is_some_and(|from| from <= at)
                            && report.output_until.is_some_and(|until| until >= at)
                    })
                    .map(|(cycle, _)| *cycle)
                    .collect();
                self.outputs.push(CaParityOutput {
                    at,
                    value: level,
                    cycles,
                });
            }
            self.pending
                .retain(|_, report| report.output_until.is_some_and(|until| until > at));
        }
    }
    pub fn level(&self) -> Logic {
        self.level
    }
    pub fn pending_reports(&self) -> Vec<&CaParityReport> {
        self.pending.values().collect()
    }
    pub fn drain_outputs(&mut self) -> Vec<CaParityOutput> {
        std::mem::take(&mut self.outputs)
    }
    /// Suspension preserves MR0 and its transition. A final active rising
    /// edge remains evidence even when tCPDED ends before its falling edge.
    pub(crate) fn suspend(&mut self, at: SimTime) -> Result<Option<CaParityReport>> {
        let report = if let Some((frame, enabled)) = self.rising.take() {
            if frame.at < at {
                self.assess_cycle(frame.at, vec![frame], enabled)?
            } else {
                None
            }
        } else {
            None
        };
        self.advance_outputs(at);
        self.suspended = true;
        self.pulses.clear();
        let cycles = self.pending.keys().copied().collect();
        self.pending.clear();
        self.active = [0, 0];
        self.level = Logic::Zero;
        self.outputs.push(CaParityOutput {
            at,
            value: Logic::Zero,
            cycles,
        });
        Ok(report)
    }
    pub(crate) fn resume(&mut self) {
        self.rising = None;
        self.suspended = false;
    }
    /// Functional reset cancels pending reports and drives AERR LOW (§6.4.1).
    pub fn reset(&mut self, at: SimTime) {
        self.enabled = false;
        self.suspended = false;
        self.mode_update = None;
        self.rising = None;
        self.pulses.clear();
        let cycles = self.pending.keys().copied().collect();
        self.pending.clear();
        self.active = [0, 0];
        self.level = Logic::Zero;
        self.outputs.push(CaParityOutput {
            at,
            value: Logic::Zero,
            cycles,
        });
    }
}
