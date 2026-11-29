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
/// Table 7 tINIT6 maximum: AERR is driven LOW at most 100 ns after reset.
const RESET_LOW_FS: u64 = 100_000_000;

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
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CaParity {
    ck_fs: u64,
    report_delay: Parameter,
    /// The n nCK part of tPARAC, bound to the CK of the reported cycle.
    #[serde(default)]
    report_cycles: u64,
    enabled: bool,
    suspended: bool,
    mode_update: Option<(SimTime, bool)>,
    rising: Option<(SampleFrame, bool)>,
    pulses: BTreeMap<SimTime, [i32; 2]>,
    pending: BTreeMap<SimTime, CaParityReport>,
    active: [i32; 2],
    level: Logic,
    outputs: Vec<CaParityOutput>,
    /// Low-power entry: cycles from here on are no longer device-checked;
    /// the host must still drive correct parity until `requirement_until`.
    #[serde(default)]
    check_off: Option<SimTime>,
    #[serde(default)]
    last_cycle: Option<SimTime>,
    /// AERR is undefined until this time after a reset assertion.
    #[serde(default)]
    undefined_until: Option<SimTime>,
    /// No CA parity support is configured: the checker can never be enabled
    /// and drives no AERR, but the host's APAR valid-level obligation
    /// (Tables 30/31 note 2) is still sampled and reported.
    #[serde(default)]
    monitor_only: bool,
    /// AWORD MISR modes re-enable the AWORD buffers and keep the parity
    /// logic active in power-down/self refresh (section 6.8.2 h, REF:6054).
    #[serde(default)]
    aword_loopback: bool,
}
impl CaParity {
    pub(crate) fn set_ck(&mut self, ck_fs: u64) -> Result<()> {
        if ck_fs == 0 || !ck_fs.is_multiple_of(2) {
            return Err("CA parity requires integer half CK".into());
        }
        self.ck_fs = ck_fs;
        Ok(())
    }
    /// tPARAC as n nCK + the analog `report_delay` (Table 93 note 25).
    pub fn with_report_cycles(mut self, cycles: u64) -> Self {
        self.report_cycles = cycles;
        self
    }
    fn delay(&self) -> Result<u64> {
        crate::config::parity_delay_at(self.report_cycles, self.report_delay.value, self.ck_fs)
    }
    pub fn new(ck_fs: u64, report_delay: Parameter, enabled: bool) -> Result<Self> {
        if ck_fs == 0 || !ck_fs.is_multiple_of(2) {
            return Err("CA parity requires integer half CK".into());
        }
        Ok(Self {
            ck_fs,
            report_delay,
            report_cycles: 0,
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
            check_off: None,
            last_cycle: None,
            undefined_until: None,
            monitor_only: false,
            aword_loopback: false,
        })
    }
    /// APAR valid-level monitor for a channel without CA parity support.
    pub fn monitor(ck_fs: u64) -> Result<Self> {
        let mut monitor = Self::new(
            ck_fs,
            Parameter {
                value: 0,
                unit: crate::config::Unit::Fs,
                evidence: crate::config::Evidence {
                    kind: crate::config::EvidenceKind::Synthetic,
                    document: "not configured".into(),
                    locator: "CA parity unsupported; APAR valid-level monitor only".into(),
                },
            },
            false,
        )?;
        monitor.monitor_only = true;
        monitor.outputs.clear();
        Ok(monitor)
    }
    /// Before power-up reset the output has no defined level (section 4.1).
    pub(crate) fn power_up_undefined(&mut self) {
        self.level = Logic::X;
        self.outputs = vec![CaParityOutput {
            at: SimTime(0),
            value: Logic::X,
            cycles: vec![],
        }];
    }
    /// Sections 6.3.4.1/2, Figures 48/56: the entry command cycle is checked;
    /// checking suspends from the next cycle while the host must keep correct
    /// parity through tCPDED. Already-detected pulses still drain.
    pub(crate) fn begin_low_power(&mut self, entry_cycle: SimTime) -> Result<()> {
        let check_off = entry_cycle.checked_add(crate::types::SimDuration(self.ck_fs))?;
        if self.last_cycle.is_some_and(|cycle| cycle >= check_off) {
            return Err("internal: CA cycle assessed before its low-power entry was known".into());
        }
        self.check_off = Some(check_off);
        Ok(())
    }
    /// Earliest permitted deterministic enable; disable checks continue through
    /// tMOD. This selects one allowed implementation of the transition window.
    pub fn mode_change(&mut self, start: SimTime, enabled: bool, tmod_fs: u64) -> Result<()> {
        if self.monitor_only && enabled {
            return Err("CAPAR enable without configured CA parity support".into());
        }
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
        if self.monitor_only && enabled {
            return Err("CAPAR enable without configured CA parity support".into());
        }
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
    /// Enter or leave the AWORD MISR modes (section 6.8.2 h): parity checks
    /// every CK cycle whatever the low-power state; leaving drops a half
    /// cycle left behind.
    pub(crate) fn set_aword_loopback(&mut self, active: bool) {
        if self.aword_loopback != active {
            self.rising = None;
        }
        self.aword_loopback = active;
    }
    fn apply_frame(&mut self, frame: SampleFrame) -> Result<Option<CaParityReport>> {
        if self.suspended && !self.aword_loopback {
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
        self.last_cycle = Some(cycle);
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
        // Checking is suspended, but the requirement is the host's; an
        // incorrect or unknown parity is an input violation, not an AERR.
        let requirement_only =
            !self.aword_loopback && self.check_off.is_some_and(|off| cycle >= off);
        if requirement_only && value != Logic::Zero {
            return Err(format!(
                "PDE/CNOP must carry correct CA parity through tCPDED (cycle {} fs, parity {value:?}); sections 6.3.4.1/2",
                cycle.0
            ));
        }
        if value == Logic::Zero && !invalid_apar {
            return Ok(None);
        }
        let from = cycle
            .0
            .checked_add(self.delay()?)
            .ok_or("AERR delay overflow")?;
        let until = from.checked_add(self.ck_fs).ok_or("AERR pulse overflow")?;
        let pulse = value != Logic::Zero;
        if pulse {
            let bucket = usize::from(value == Logic::X);
            self.pulses.entry(SimTime(from)).or_default()[bucket] += 1;
            self.pulses.entry(SimTime(until)).or_default()[bucket] -= 1;
        }
        let confirmed_at = frames
            .last()
            .ok_or("internal: CA parity cycle without sample frames")?
            .confirmed_at;
        let report = CaParityReport {
            cycle,
            confirmed_at,
            frames,
            value,
            checked: enabled,
            invalid_apar,
            output_from: pulse.then_some(SimTime(from)),
            output_until: pulse.then_some(SimTime(until)),
            report_delay: self.report_delay.clone(),
            source:
                "JESD238B.01 section 6.4.1; Tables 30/31 note 2, Table 42; Figures 58-60; Table 93 note 25"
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
            .and_then(|(frame, _)| frame.at.0.checked_add(self.delay().ok()?).map(SimTime))
    }
    pub fn next_output(&self) -> Option<SimTime> {
        self.pulses
            .first_key_value()
            .map(|(at, _)| *at)
            .filter(|at| self.pending_from().is_none_or(|bound| *at < bound))
            .into_iter()
            .chain(self.undefined_until)
            .min()
    }
    pub fn output_frontier(&self, through: SimTime) -> Option<SimTime> {
        match self.pending_from() {
            Some(bound) if bound <= through => bound.0.checked_sub(1).map(SimTime),
            _ => Some(through),
        }
    }
    pub fn advance_outputs(&mut self, through: SimTime) -> Result<()> {
        while self.next_output().is_some_and(|at| at <= through) {
            if let Some(low) = self.undefined_until.filter(|low| {
                *low <= through
                    && self
                        .pulses
                        .first_key_value()
                        .is_none_or(|(at, _)| *low <= *at)
            }) {
                self.undefined_until = None;
                self.level = Logic::Zero;
                self.outputs.push(CaParityOutput {
                    at: low,
                    value: Logic::Zero,
                    cycles: vec![],
                });
                continue;
            }
            // Not the undefined level, so the next output is a pulse edge.
            let (at, delta) = self
                .pulses
                .pop_first()
                .ok_or("internal: CA parity output due without a pulse edge")?;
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
        Ok(())
    }
    pub fn level(&self) -> Logic {
        self.level
    }
    pub fn pending_reports(&self) -> Vec<&CaParityReport> {
        self.pending.values().collect()
    }
    pub fn drain_outputs(&mut self) -> Vec<CaParityOutput> {
        let outputs = std::mem::take(&mut self.outputs);
        // Without CA parity support the device drives no modeled AERR.
        if self.monitor_only { vec![] } else { outputs }
    }
    pub fn monitor_only(&self) -> bool {
        self.monitor_only
    }
    /// End of tCPDED: stop sampling. Suspension preserves MR0 and its
    /// transition. A final active rising edge remains evidence even when
    /// tCPDED ends before its falling edge. Detected pulses still drain.
    pub(crate) fn suspend(&mut self, at: SimTime) -> Result<Option<CaParityReport>> {
        let report = self.close_rising(at)?;
        self.suspended = true;
        Ok(report)
    }
    fn close_rising(&mut self, at: SimTime) -> Result<Option<CaParityReport>> {
        Ok(match self.rising.take() {
            Some((frame, enabled)) if frame.at < at => {
                self.assess_cycle(frame.at, vec![frame], enabled)?
            }
            _ => None,
        })
    }
    /// Mission invalidation (destructive wrapper work) runs after all
    /// same-time mission work (SPEC section 6): a pulse that has started, at
    /// or before `at`, is delivered whole; pulses not yet started are
    /// cancelled. No zero-width pulse arises.
    pub(crate) fn cancel(&mut self, at: SimTime) -> Result<Option<CaParityReport>> {
        let report = self.close_rising(at)?;
        self.advance_outputs(at)?;
        self.suspended = true;
        self.pending
            .retain(|_, report| report.output_from.is_some_and(|from| from <= at));
        self.pulses.clear();
        for report in self.pending.values() {
            if let Some(until) = report.output_until {
                let bucket = usize::from(report.value == Logic::X);
                self.pulses.entry(until).or_default()[bucket] -= 1;
            }
        }
        Ok(report)
    }
    pub(crate) fn resume(&mut self) {
        self.rising = None;
        self.suspended = false;
        self.check_off = None;
    }
    /// Functional reset cancels pending reports; AERR is undefined until the
    /// Table 7 tINIT6 maximum, then LOW (section 6.4.1, Table 7).
    pub fn reset(&mut self, at: SimTime) {
        self.enabled = false;
        self.suspended = false;
        self.mode_update = None;
        self.rising = None;
        self.check_off = None;
        self.pulses.clear();
        let cycles = self.pending.keys().copied().collect();
        self.pending.clear();
        self.active = [0, 0];
        self.undefined_until = at.0.checked_add(RESET_LOW_FS).map(SimTime);
        if self.level != Logic::X {
            self.level = Logic::X;
            self.outputs.push(CaParityOutput {
                at,
                value: Logic::X,
                cycles,
            });
        }
    }
}
