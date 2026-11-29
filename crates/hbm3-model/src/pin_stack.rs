//! Pin-level stack, docs/architecture.md. One pin session per available channel
//! with its own CK, AWORD and DWORD pins (channels are independently clocked,
//! section 3); RESET_n, power and the IEEE1500 inputs are common to all
//! channels (section 3.1) and reach every channel's pins unchanged, while WSO
//! is per channel (section 13.2.3). Device-scoped state (merged reset
//! sources, CATTRIP, ARFM agreement) is the same `DeviceState` the
//! command-level stack uses.
//!
//! The stack advances in global physical time steps: every channel's due
//! work at a time runs in the same step. A step that carries common inputs
//! is a device transaction: if any channel fails, every channel returns to
//! the state before the step and the stack stops (docs/architecture.md; a model choice,
//! physical RESET_n or WRCK edges cannot be withdrawn).
//! A step that breaks a device-wide restriction (hard lane repair while a
//! channel is in normal operation, Table 133 note 4) is withdrawn the same way.
use crate::{
    Result,
    act_pin_session::ActPinSession,
    device::Observation,
    pins::{Logic, PinDrive},
    response::{
        DIAGNOSTIC_SCHEMA, DeviceConsequence, Diagnostic, DiagnosticKind, EvidenceLimit, HostAction,
    },
    stack::{ArfmAgreement, Cores, DeviceState, StackDiagnostic, StackFact, StackFactEvent},
    types::SimTime,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Pins common to all channels (section 3.1, Tables 1/2/106).
pub const SHARED_PINS: [&str; 8] = [
    "RESET_n",
    "WRCK",
    "WRST_n",
    "SelectWIR",
    "CaptureWR",
    "ShiftWR",
    "UpdateWR",
    "WSI",
];
/// All inputs of one physical timestamp.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PinStackStep {
    pub at: SimTime,
    /// Drives of the common pins.
    pub shared: Vec<PinDrive>,
    /// Each channel's own CK/AWORD/DWORD drives.
    pub channels: BTreeMap<u8, Vec<PinDrive>>,
    /// External assertion that supplies are stable (section 4.1).
    pub power_stable: bool,
    /// Supplies removed at `at`: every channel restarts from power-up; the
    /// host's drives in this step are its levels from then on.
    #[serde(default)]
    pub power_off: bool,
    /// Per channel: vendor ECC engine outcomes of native READs (Tables
    /// 59/60) and completed internal ECS cycles (section 6.9.4), the same
    /// external evidence a single pin session takes.
    #[serde(default)]
    pub ecc_reads: BTreeMap<u8, Vec<crate::ecc::ReadOutcome>>,
    #[serde(default)]
    pub ecs_cycles: BTreeMap<u8, Vec<crate::ecs::Cycle>>,
    /// Per channel: vendor repair evidence (outside the standard), taken
    /// before the channel's inputs at this time.
    #[serde(default)]
    pub repair_evidence: BTreeMap<u8, Vec<RepairEvidence>>,
}
/// Vendor evidence a channel's repair state can take (section 6.12 Table 68
/// SELF_REP outcomes; the result of a WRST_n-cut hard fuse store).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum RepairEvidence {
    SelfRepair(crate::row_repair::SelfRepairOutcome),
    Fuse(crate::device::FuseOutcome),
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PinStack {
    channels: BTreeMap<u8, ActPinSession>,
    frontier: Option<SimTime>,
    stopped: bool,
    device: DeviceState,
    /// Last driven level of the common RESET_n pin.
    reset_n: Option<Logic>,
    observations: Vec<(u8, Observation)>,
    /// Device-level thermal evidence, applied in the global step at its time.
    thermal: BTreeMap<SimTime, Vec<crate::thermal::ThermalEvidence>>,
    /// Section 13.1: when DA0 selected the DA test port, the IEEE1500
    /// input levels the host held while that port was off, and the device
    /// lock a DA session leaves until a later RESET_n LOW.
    #[serde(default)]
    da_selected: Option<SimTime>,
    #[serde(default)]
    da_wsp_held: BTreeMap<String, Logic>,
    #[serde(default)]
    da_lock: Option<crate::ieee1500::DestructiveAccess>,
    /// The host's last level on each common pin (DA0 included).
    #[serde(default)]
    shared_levels: BTreeMap<String, Logic>,
    /// Channels stopped by a failure of their own while the others go on
    /// (time and reason); only power removal rebuilds them.
    #[serde(default)]
    faulted: BTreeMap<u8, (SimTime, String)>,
    /// The last step with common inputs (their confirmation may still fail).
    #[serde(default)]
    last_shared: Option<SimTime>,
}
/// DA[39:1]: vendor-specific DA test port pins (section 13.1).
fn da_pin(pin: &str) -> bool {
    pin.strip_prefix("DA")
        .and_then(|n| n.parse::<u8>().ok())
        .is_some_and(|n| (1..=39).contains(&n))
}
/// The common-level and DA session change one step brings (see `advance`).
#[derive(Debug)]
struct DaTransition {
    held_levels: Vec<(String, Logic)>,
    selected: Option<SimTime>,
    lock: Option<crate::ieee1500::DestructiveAccess>,
    wsp_held: BTreeMap<String, Logic>,
    fact: Option<(String, bool)>,
}
impl PinStack {
    /// `channels` maps available channel indices (a = 0 .. p = 15) to their
    /// pin sessions; each session's wrapper takes that channel identity.
    /// CK may differ per channel; device-level fields must agree.
    pub fn new(channels: BTreeMap<u8, ActPinSession>) -> Result<Self> {
        let first = channels
            .values()
            .next()
            .ok_or("pin stack needs a channel")?
            .config()
            .raw()
            .clone();
        let identity = serde_json::to_value(&first.device_identity).map_err(|e| e.to_string())?;
        let wsp = serde_json::to_value(&first.wsp).map_err(|e| e.to_string())?;
        let mut sessions = BTreeMap::new();
        for (channel, session) in channels {
            let raw = session.config().raw();
            if channel > 15 {
                return Err("channel index beyond p; section 3".into());
            }
            if raw.density_code != first.density_code
                || raw.startup != first.startup
                || raw.wosc != first.wosc
                || serde_json::to_value(&raw.device_identity).map_err(|e| e.to_string())?
                    != identity
                || serde_json::to_value(&raw.wsp).map_err(|e| e.to_string())? != wsp
            {
                return Err(
                    "channels of one stack disagree on density, startup, DEVICE_ID or the common WSP".into(),
                );
            }
            sessions.insert(channel, session.on_channel(channel));
        }
        let mask = sessions.keys().fold(0u16, |m, c| m | (1 << c));
        for session in sessions.values_mut() {
            session.set_channel_available(mask);
        }
        let powered = first.startup == crate::config::Startup::Preinitialized;
        let mut stack = Self {
            channels: sessions,
            frontier: None,
            stopped: false,
            device: DeviceState::new(powered),
            reset_n: None,
            observations: vec![],
            thermal: BTreeMap::new(),
            da_selected: None,
            da_wsp_held: BTreeMap::new(),
            da_lock: None,
            shared_levels: BTreeMap::new(),
            faulted: BTreeMap::new(),
            last_shared: None,
        };
        let mut device = stack.device.clone();
        device.derive_facts(SimTime(0), &stack.cores());
        device.emit_thermal(0);
        stack.device = device;
        Ok(stack)
    }
    fn cores(&self) -> Cores<'_> {
        self.channels.iter().map(|(c, s)| (*c, s.core())).collect()
    }
    pub fn channel(&self, channel: u8) -> Option<&ActPinSession> {
        self.channels.get(&channel)
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    pub fn facts(&self) -> &[StackFact] {
        &self.device.facts
    }
    pub fn diagnostics(&self) -> &[StackDiagnostic] {
        &self.device.diagnostics
    }
    pub fn drain_observations(&mut self) -> Vec<(u8, Observation)> {
        std::mem::take(&mut self.observations)
    }
    /// Per-channel WSO (section 13.2.3); an unavailable channel drives LOW.
    /// While the DA test port is selected the IEEE1500 port is disabled:
    /// WSO stays a valid level, but the standard does not say which, so an
    /// available channel's WSO is X (unknown, not certified).
    pub fn wso(&self, channel: u8) -> Logic {
        if self.da_selected.is_some() && self.channels.contains_key(&channel) {
            return Logic::X;
        }
        // A faulted channel's wrapper is no longer evaluated (model unknown).
        if self.faulted.contains_key(&channel) {
            return Logic::X;
        }
        self.channels
            .get(&channel)
            .map_or(Logic::Zero, |s| s.wso().unwrap_or(Logic::Zero))
    }
    /// Channels stopped by their own failure, with time and reason.
    pub fn faulted(&self) -> &BTreeMap<u8, (SimTime, String)> {
        &self.faulted
    }
    /// Whether DA0 currently selects the DA test port (section 13.1).
    pub fn da_selected(&self) -> bool {
        self.da_selected.is_some()
    }
    /// The lock a DA session leaves on normal operation until RESET_n LOW
    /// after its exit (section 13.1).
    pub fn da_lock(&self) -> Option<&crate::ieee1500::DestructiveAccess> {
        self.da_lock.as_ref()
    }
    pub fn drain_wso(&mut self) -> Vec<(u8, crate::wsp::WsoOutput)> {
        self.channels
            .iter_mut()
            .flat_map(|(c, s)| s.drain_wso().into_iter().map(move |o| (*c, o)))
            .collect()
    }
    /// CATTRIP stays driven under the DA test port, but its state is not
    /// valid there (section 13.1).
    pub fn cattrip(&self) -> Logic {
        if self.da_selected.is_some() {
            return Logic::X;
        }
        let value = self
            .boundary_pin(crate::boundary::CATTRIP_CHANNEL, 120)
            .unwrap_or_else(|| self.device.cattrip_at(self.frontier.map_or(0, |t| t.0)));
        // A faulted channel's MR7 force bit is no longer known: only a HIGH
        // that does not depend on it stays certified.
        if !self.faulted.is_empty() && value == Logic::Zero {
            return Logic::X;
        }
        value
    }
    /// A mid-stack bump under EXTEST on its channel (Table 110 bits
    /// 120/121): Z under EXTEST_RX, the WBR under EXTEST_TX.
    fn boundary_pin(&self, channel: u8, bit: usize) -> Option<Logic> {
        let session = self.channels.get(&channel)?;
        let port = session.core().test_port();
        if !port.selected() || port.reset_asserted {
            return None;
        }
        match port.instruction {
            crate::ieee1500::Instruction::ExtestRx { .. } => Some(Logic::Z),
            crate::ieee1500::Instruction::ExtestTx { .. } => session
                .boundary_outputs(self.frontier.unwrap_or(SimTime(0)))
                .get(bit)
                .map(|(_, v)| *v),
            _ => None,
        }
    }
    pub fn arfm_agreement(&self) -> ArfmAgreement {
        DeviceState::arfm_agreement(&self.cores())
    }
    /// The earliest time any channel or the device has due work.
    pub fn next_completion(&self) -> Option<SimTime> {
        let after = self.frontier.map_or(0, |f| f.0);
        self.channels
            .iter()
            .filter(|(c, _)| !self.faulted.contains_key(c))
            .filter_map(|(_, s)| s.next_completion())
            .chain(self.thermal.keys().copied())
            .chain(self.device.next_thermal_wake(after).map(SimTime))
            .min()
    }
    /// External device-level thermal evidence (section 6.6) taking effect at
    /// `at`; it is applied in the global step at that time.
    pub fn thermal(
        &mut self,
        at: SimTime,
        evidence: crate::thermal::ThermalEvidence,
    ) -> Result<()> {
        if self.stopped || self.frontier.is_some_and(|f| at <= f) {
            return Err("thermal evidence at a processed time or in a stopped stack".into());
        }
        if let crate::thermal::ThermalEvidence::RefreshBand { source, .. } = &evidence
            && source.trim().is_empty()
        {
            return Err("refresh band evidence requires a source".into());
        }
        self.thermal.entry(at).or_default().push(evidence);
        Ok(())
    }
    /// TEMP[1:0] at the frontier, as [TEMP1, TEMP0].
    pub fn temp(&self) -> [Logic; 2] {
        if self.da_selected.is_some() {
            return [Logic::X, Logic::X];
        }
        let [t1, t0] = self.device.temp();
        [
            self.boundary_pin(crate::boundary::TEMP_CHANNEL, 120)
                .unwrap_or(t1),
            self.boundary_pin(crate::boundary::TEMP_CHANNEL, 121)
                .unwrap_or(t0),
        ]
    }
    /// TEMP and CATTRIP output changes at the times they took effect.
    pub fn drain_thermal_outputs(&mut self) -> Vec<crate::thermal::ThermalOutput> {
        self.device.drain_thermal_outputs()
    }
    /// Deliver one timestamp of drives. Work that falls due earlier in any
    /// channel runs first, one global time at a time. Nothing of the step
    /// (common levels, a DA entry or exit) stays applied if it is withdrawn.
    pub fn advance(&mut self, mut step: PinStackStep) -> Result<()> {
        if self.stopped {
            return Err("pin stack stopped after a failure".into());
        }
        self.ensure_not_paused()?;
        if self.frontier.is_some_and(|f| step.at <= f) {
            return Err("pin stack timestamp already processed".into());
        }
        if step.power_off {
            return self.power_off(step);
        }
        // The common levels the host now holds; recorded with the step, so a
        // withdrawn step does not leave them behind.
        let held_levels: Vec<(String, Logic)> = step
            .shared
            .iter()
            .map(|d| (d.pin.clone(), d.value))
            .collect();
        // DA0 is a device input checked after earlier work has settled.
        let da0 = step
            .shared
            .iter()
            .position(|d| d.pin == "DA0")
            .map(|i| step.shared.remove(i));
        let da_pins: Vec<PinDrive> = step
            .shared
            .iter()
            .filter(|d| da_pin(&d.pin))
            .cloned()
            .collect();
        step.shared.retain(|d| !da_pin(&d.pin));
        if step
            .shared
            .iter()
            .any(|d| !SHARED_PINS.contains(&d.pin.as_str()))
        {
            return Err("a per-channel pin was driven as a common pin".into());
        }
        if let Some(channel) = step
            .ecc_reads
            .keys()
            .chain(step.ecs_cycles.keys())
            .chain(step.repair_evidence.keys())
            .find(|c| !self.channels.contains_key(c))
        {
            return Err(format!(
                "ECC/ECS evidence for channel {channel}, which is not available in this stack"
            ));
        }
        for (channel, drives) in &step.channels {
            if !self.channels.contains_key(channel) {
                // Table 94 note 2: the host floats an unavailable channel's
                // AWORD/DWORD pins; only Z is a legal drive there.
                let bumps = crate::boundary::wbr_pins(*channel);
                if *channel > 15 {
                    return Err("channel index beyond p; section 3".into());
                }
                if let Some(drive) = drives
                    .iter()
                    .find(|d| !bumps.iter().flatten().any(|b| *b == d.pin))
                {
                    return Err(format!(
                        "unknown pin {} on unavailable channel {channel}",
                        drive.pin
                    ));
                }
                if let Some(drive) = drives.iter().find(|d| d.value != Logic::Z) {
                    return Err(format!(
                        "channel {channel} is not available in this stack: the host floats its pins (Table 94 note 2), but drove {} {:?}",
                        drive.pin, drive.value
                    ));
                }
                continue;
            }
            if drives.iter().any(|d| SHARED_PINS.contains(&d.pin.as_str())) {
                return Err(format!(
                    "channel {channel} drove a common pin; RESET_n and IEEE1500 inputs are shared (section 3.1)"
                ));
            }
        }
        while let Some(due) = self.next_completion().filter(|t| *t < step.at) {
            if self.frontier.is_some_and(|f| due <= f) {
                return Err("internal: channel completion behind the stack frontier".into());
            }
            self.step(PinStackStep {
                at: due,
                ..Default::default()
            })?;
            // A report pause ends the host call between global steps; the
            // requested step is delivered again after resume (docs/architecture.md).
            self.ensure_not_paused()?;
        }
        // Section 13.1: DA0 (internal pull-down: Z reads LOW) selects the
        // DA test port unless MR8 OP0 has locked it out (section 13.1.1).
        // The selection shell is modeled; DA functions are vendor specific.
        let mut selected = self.da_selected;
        if let Some(da0) = da0 {
            if !self
                .channels
                .values()
                .any(|s| s.config().raw().direct_access.is_some())
            {
                return Err("DA0 driven but the DA port shell is not configured".into());
            }
            let locked = self.channels.values().any(|s| s.core().da_locked());
            let level = if da0.value == Logic::Z {
                Logic::Zero
            } else {
                da0.value
            };
            if !locked {
                match level {
                    Logic::X => {
                        return Err(
                            "DA0 level unknown while the DA port is not locked out; section 13.1"
                                .into(),
                        );
                    }
                    Logic::One if selected.is_none() => {
                        self.device.da_enable_ready(step.at.0)?;
                        selected = Some(step.at);
                    }
                    Logic::Zero => selected = None,
                    _ => {}
                }
            }
        }
        // DA[39:1] float (receivers off) while DA0 is LOW; driven while the
        // port is selected they start vendor-specific operations.
        if selected.is_some()
            && let Some(drive) = da_pins.iter().find(|d| d.value != Logic::Z)
        {
            return Err(format!(
                "unsupported: {} driven while the DA test port is selected; DA functions are vendor specific; section 13.1",
                drive.pin
            ));
        }
        // The DA session state this step moves to. It is applied inside the
        // step's transaction, so a withdrawn step leaves it as it was.
        let mut da = DaTransition {
            held_levels,
            selected,
            lock: self.da_lock.clone(),
            wsp_held: self.da_wsp_held.clone(),
            fact: None,
        };
        if selected.is_some() != self.da_selected.is_some() {
            // Entering, and again leaving, the DA session locks normal
            // operation until a RESET_n LOW after the exit (the stable-power
            // initialization, section 13.1).
            let operation = format!("$stack:da:{}", step.at.0);
            da.fact = Some((operation.clone(), selected.is_some()));
            da.lock = Some(crate::ieee1500::DestructiveAccess {
                operation,
                at: step.at,
                instruction: crate::ieee1500::DA_ACCESS.into(),
            });
            if selected.is_none() {
                // The IEEE1500 receivers return at the levels held now.
                let fresh: Vec<String> = step.shared.iter().map(|d| d.pin.clone()).collect();
                for (pin, value) in std::mem::take(&mut da.wsp_held) {
                    if !fresh.contains(&pin) {
                        step.shared.push(PinDrive {
                            pin,
                            driver: crate::pins::Driver::Controller,
                            value,
                        });
                    }
                }
            }
        }
        if selected.is_some() {
            // The IEEE1500 port is disabled: its inputs are not sampled
            // (Don't Care), not even WRST_n.
            let held = &mut da.wsp_held;
            step.shared.retain(|d| {
                if d.pin == "RESET_n" {
                    return true;
                }
                held.insert(d.pin.clone(), d.value);
                false
            });
        }
        let reset_low = step
            .shared
            .iter()
            .rev()
            .find(|d| d.pin == "RESET_n")
            .map(|d| d.value)
            .or(self.reset_n)
            == Some(Logic::Zero);
        if selected.is_none() && reset_low {
            da.lock = None;
        }
        self.step_with(step, Some(da))
    }
    /// Supplies removed (sections 6.7, 6.12, 13.1.1, 13.5.6): every channel
    /// is rebuilt from power-up with its fuses (hard lane/row images, their
    /// uncertainty, consumed resources); soft repairs, self-repair runs, the
    /// MR8 DA lockout, a DA session and its lock, CATTRIP's sensor latch,
    /// channel disables and every pending event are gone. The host keeps
    /// driving: its held levels reach the new receivers unpowered. A fuse
    /// still being blown is outside the model (unsupported, as in Stack).
    fn power_off(&mut self, step: PinStackStep) -> Result<()> {
        if step.power_stable
            || !step.ecc_reads.is_empty()
            || !step.ecs_cycles.is_empty()
            || !step.repair_evidence.is_empty()
            || step.channels.values().any(|d| !d.is_empty())
        {
            return Err("a power-off step carries only common-pin levels".into());
        }
        if self.frontier.is_some_and(|f| step.at <= f) {
            return Err("pin stack timestamp already processed".into());
        }
        while let Some(due) = self.next_completion().filter(|t| *t < step.at) {
            self.step(PinStackStep {
                at: due,
                ..Default::default()
            })?;
            self.ensure_not_paused()?;
        }
        let at = step.at;
        if let Some((channel, until, what)) = self.channels.iter().find_map(|(c, s)| {
            let core = s.core();
            core.lane_repair()
                .hard_in_progress(at)
                .map(|p| (p.until, "hard lane repair"))
                .or(core
                    .row_repair()
                    .hard_in_progress(at)
                    .map(|p| (p.until, "hard repair")))
                .or(core
                    .row_repair()
                    .self_repair_running(at)
                    .map(|u| (u, "self repair")))
                .map(|(until, what)| (*c, until, what))
        }) {
            return Err(format!(
                "channel {channel}: power removed at {} fs before the {what} completes at {} fs leaves the fuses unknown; unsupported",
                at.0, until.0
            ));
        }
        for drive in &step.shared {
            self.shared_levels.insert(drive.pin.clone(), drive.value);
        }
        let mask = self.channels.keys().fold(0u16, |m, c| m | (1 << c));
        let mut sessions = BTreeMap::new();
        for (&channel, old) in &self.channels {
            let mut session = old.powered_off()?;
            session.restore_fuses(old, at);
            session.set_channel_available(mask);
            let mut drives: Vec<PinDrive> = self
                .shared_levels
                .iter()
                .filter(|(pin, _)| SHARED_PINS.contains(&pin.as_str()))
                .map(|(pin, value)| PinDrive {
                    pin: pin.clone(),
                    driver: crate::pins::Driver::Controller,
                    value: *value,
                })
                .collect();
            drives.extend(old.held_channel_levels());
            session
                .advance_with_power(at, &drives, &[], &[], false)
                .map_err(|e| format!("channel {channel}: {e}"))?;
            sessions.insert(channel, session);
        }
        self.channels = sessions;
        self.device.power_off(at.0);
        self.device
            .stack_fact("", at.0, StackFactEvent::Power { stable: false }, vec![]);
        let mut device = self.device.clone();
        device.derive_facts(at, &self.cores());
        self.device = device;
        self.da_selected = None;
        self.da_wsp_held.clear();
        self.da_lock = None;
        self.faulted.clear();
        self.frontier = Some(at);
        Ok(())
    }
    fn ensure_not_paused(&self) -> Result<()> {
        match self
            .channels
            .iter()
            .find(|(_, s)| s.core().paused_after_report().is_some())
        {
            Some((channel, _)) => Err(format!(
                "pin stack paused after a non-rejecting diagnostic on channel {channel}"
            )),
            None => Ok(()),
        }
    }
    pub fn set_report_policy(&mut self, policy: crate::response::ReportPolicy) {
        for session in self.channels.values_mut() {
            session.set_report_policy(policy);
        }
    }
    pub fn resume_after_report(&mut self, channel: u8) -> Result<()> {
        self.channels
            .get_mut(&channel)
            .ok_or_else(|| format!("channel {channel} is not available in this stack"))?
            .resume_after_report()
    }
    fn step(&mut self, step: PinStackStep) -> Result<()> {
        self.step_with(step, None)
    }
    /// One global step. `da` (from `advance`) is the common-level and DA
    /// session change the step brings; it takes effect inside the step's
    /// transaction and is undone with it.
    fn step_with(&mut self, step: PinStackStep, da: Option<DaTransition>) -> Result<()> {
        let at = step.at;
        let evidence = self.thermal.get(&at).cloned().unwrap_or_default();
        let broadcast = !step.shared.is_empty() || step.power_stable || !evidence.is_empty();
        // With a channel faulted, a common input would reach a wrapper and
        // receivers the model no longer evaluates: not certified.
        if broadcast && !self.faulted.is_empty() {
            self.stopped = true;
            return Err(format!(
                "common input at {} fs while channel(s) {:?} are faulted cannot be certified; only power removal rebuilds them",
                at.0,
                self.faulted.keys().collect::<Vec<_>>()
            ));
        }
        if broadcast {
            self.last_shared = Some(at);
        }
        let backup = self.clone();
        if let Some(da) = da {
            for (pin, value) in da.held_levels {
                self.shared_levels.insert(pin, value);
            }
            if let Some((operation, selected)) = da.fact {
                self.device.stack_fact(
                    &operation,
                    at.0,
                    StackFactEvent::DirectAccess { selected },
                    vec![],
                );
            }
            self.da_selected = da.selected;
            self.da_lock = da.lock;
            self.da_wsp_held = da.wsp_held;
        }
        let facts_before = self.device.facts.len();
        self.thermal.remove(&at);
        self.device.begin_step();
        let levels = DeviceState::level_snapshot(&self.cores());
        let first = self.observations.len();
        // Device view of the common inputs; each channel samples the same
        // drives through its own receivers.
        let level = |pin: &str| {
            step.shared
                .iter()
                .rev()
                .find(|d| d.pin == pin)
                .map(|d| d.value)
        };
        if let Some(wrst) = level("WRST_n") {
            self.device.wrst_low = wrst == Logic::Zero;
        }
        if let Some(reset) = level("RESET_n") {
            self.reset_n = Some(reset);
        }
        if step.power_stable {
            self.device
                .power_stable(at.0, self.reset_n != Some(Logic::One), self.device.wrst_low);
            self.device
                .stack_fact("", at.0, StackFactEvent::Power { stable: true }, vec![]);
        } else if let Some(reset) = level("RESET_n")
            && (reset == Logic::Zero) != self.device.reset_n_low
        {
            self.device.reset_n(at.0, reset == Logic::Zero);
            self.device.stack_fact(
                "",
                at.0,
                StackFactEvent::ResetN {
                    low: reset == Logic::Zero,
                },
                vec![],
            );
        }
        // Supply and reset take effect before same-time thermal evidence.
        let mut bands = vec![];
        for item in evidence {
            match item {
                crate::thermal::ThermalEvidence::CattripSensorTrip => {
                    self.device.cattrip_sensor_trip();
                    self.device
                        .stack_fact("", at.0, StackFactEvent::CattripSensorTrip, vec![]);
                }
                crate::thermal::ThermalEvidence::RefreshBand { band, source } => {
                    if self.device.set_refresh_band(band) {
                        self.device.stack_fact(
                            "",
                            at.0,
                            StackFactEvent::RefreshBand { band },
                            vec![],
                        );
                        bands.push((band, source));
                    }
                }
            }
        }
        let lock = DeviceState::repair_lock(&self.cores())
            .into_iter()
            .chain(self.da_lock.clone())
            .min_by_key(|l| l.at);
        for session in self.channels.values_mut() {
            session.set_device_repair_lock(lock.clone());
        }
        let mut failures = vec![];
        for (&channel, session) in &mut self.channels {
            if self.faulted.contains_key(&channel) {
                if step.channels.get(&channel).is_some_and(|d| !d.is_empty())
                    || step.ecc_reads.contains_key(&channel)
                    || step.ecs_cycles.contains_key(&channel)
                    || step.repair_evidence.contains_key(&channel)
                {
                    self.observations.push((
                        channel,
                        crate::device::Observation {
                            command: None,
                            at,
                            kind: "FaultedChannelInputIgnored".into(),
                            id: String::new(),
                            detail: "the channel stopped on its own failure; its inputs are not evaluated".into(),
                            beat: None,
                            data_evidence: None,
                            index: None,
                        },
                    ));
                }
                continue;
            }
            // The reported band is evidence for every channel (6.6.1).
            if let Some(error) = bands
                .iter()
                .find_map(|(band, source)| session.enqueue_refresh_band(at, *band, source).err())
            {
                failures.push((channel, error, None));
                continue;
            }
            if let Some(error) = step
                .repair_evidence
                .get(&channel)
                .into_iter()
                .flatten()
                .find_map(|e| session.declare_repair_evidence(at, e).err())
            {
                failures.push((channel, error, None));
                continue;
            }
            let mut drives = step.shared.clone();
            drives.extend(step.channels.get(&channel).cloned().unwrap_or_default());
            let diagnostics_before = session.diagnostics().len();
            let result = session.advance_with_power(
                at,
                &drives,
                step.ecc_reads.get(&channel).map_or(&[], Vec::as_slice),
                step.ecs_cycles.get(&channel).map_or(&[], Vec::as_slice),
                step.power_stable,
            );
            for observation in session.drain_observations() {
                self.observations.push((channel, observation));
            }
            if let Err(error) = result {
                // Only a stopping diagnostic this step recorded explains the
                // failure; an older one (say a CA-parity report the step
                // continued past) must not stand in for it.
                let diagnostic = session
                    .diagnostics()
                    .get(diagnostics_before..)
                    .and_then(|new| new.iter().rev().find(|d| d.host_action == HostAction::Stop))
                    .cloned();
                failures.push((channel, error, diagnostic));
            }
        }
        // A device-wide restriction is not any one channel's input: the
        // whole step is withdrawn, so the outcome does not depend on how the
        // inputs were batched.
        // An asynchronous WRST_n that cut a repair already executed in its
        // channel; its stop cannot withdraw the reset (Table 106).
        let executed = failures.iter().all(|(_, _, d)| {
            d.as_ref()
                .is_some_and(|d| matches!(d.consequence, DeviceConsequence::RepairInterrupted(_)))
        });
        let mut withdraw = broadcast && !executed;
        // Other failures in the step do not mask it.
        if let Some((channel, error)) = DeviceState::hard_repair_conflict(&self.cores()) {
            failures.push((channel, error, None));
            withdraw = true;
        }
        // A failed check cannot certify the step either: withdraw it.
        match DeviceState::row_repair_conflict(&self.cores()) {
            Ok(None) => {}
            Ok(Some((channel, error))) => {
                failures.push((channel, error, None));
                withdraw = true;
            }
            Err(error) => {
                let channel = self.channels.keys().next().copied().unwrap_or(0);
                failures.push((channel, error, None));
                withdraw = true;
            }
        }
        if !failures.is_empty() && !withdraw && self.isolatable(at, &failures) {
            // Limited continue: these channels' own failures stop only them.
            for (channel, error, diagnostic) in failures {
                self.faulted.insert(channel, (at, error));
                if let Some(diagnostic) = diagnostic {
                    self.device.diagnostics.push(StackDiagnostic {
                        channel: Some(channel),
                        diagnostic,
                        withdrawn: false,
                        attempt: vec![],
                    });
                }
            }
            self.frontier = Some(at);
            self.settle_device(at, &levels, first);
            return self.check_faulted_device(facts_before);
        }
        if !failures.is_empty() {
            let mut attempt = vec![];
            if withdraw {
                attempt = self.observations.split_off(first);
                let observations = std::mem::take(&mut self.observations);
                *self = backup;
                self.observations = observations;
            }
            self.stopped = true;
            if !withdraw {
                // Channels that committed keep their work; the device view
                // must include it.
                self.frontier = Some(at);
                self.settle_device(at, &levels, first);
            }
            let mut message = vec![];
            for (channel, error, diagnostic) in failures {
                message.push(format!("channel {channel}: {error}"));
                let diagnostic = diagnostic.unwrap_or_else(|| Diagnostic {
                    schema: DIAGNOSTIC_SCHEMA.into(),
                    id: 0,
                    at,
                    kind: DiagnosticKind::InputError,
                    causes: vec![],
                    rules: vec![crate::contracts::RuleRef::new(
                        "model.input-evidence",
                        "docs/architecture.md and docs/profiles-and-adaptation.md: rejected pin evidence never becomes a ledger fact",
                    )],
                    evidence_complete: false,
                    evidence_limit: Some(EvidenceLimit::InputEvidence),
                    consequence: DeviceConsequence::InputEvidenceRejected,
                    host_action: HostAction::Stop,
                    message: error.clone(),
                    timing: vec![],
                    decision: None,
                });
                self.device.diagnostics.push(StackDiagnostic {
                    channel: Some(channel),
                    diagnostic,
                    withdrawn: withdraw,
                    attempt: attempt.clone(),
                });
            }
            return Err(message.join("; "));
        }
        self.frontier = Some(at);
        self.settle_device(at, &levels, first);
        self.check_faulted_device(facts_before)
    }
    /// Whether the failures of a non-broadcast step may stop only their
    /// channels: no common input still awaiting confirmation, and nothing
    /// device-level that depends on those channels (CATTRIP force, ARFM
    /// levels, EXTEST on the mid-stack channels, repairs and their locks,
    /// a DA session).
    fn isolatable(&self, at: SimTime, failures: &[(u8, String, Option<Diagnostic>)]) -> bool {
        let window = self
            .channels
            .values()
            .map(|s| s.input_hold().0)
            .max()
            .unwrap_or(0);
        // A device-wide lock (repair or DA session) is device-level, and a
        // stack with no healthy channel left has nothing to continue.
        let healthy = self
            .channels
            .keys()
            .any(|c| !self.faulted.contains_key(c) && failures.iter().all(|(f, _, _)| f != c));
        if self
            .last_shared
            .is_some_and(|t| at.0 <= t.0.saturating_add(window))
            || self.da_selected.is_some()
            || self.da_lock.is_some()
            || DeviceState::repair_lock(&self.cores()).is_some()
            || !healthy
        {
            return false;
        }
        let arfm = self.channels.values().any(|s| {
            s.core()
                .mode_register(8)
                .ok()
                .flatten()
                .is_some_and(|v| (v >> 4) & 3 != 0)
        });
        !arfm
            && failures.iter().all(|(channel, _, _)| {
                let Some(session) = self.channels.get(channel) else {
                    return false;
                };
                let core = session.core();
                let port = core.test_port();
                let mid_stack_scan = matches!(
                    *channel,
                    crate::boundary::TEMP_CHANNEL | crate::boundary::CATTRIP_CHANNEL
                ) && matches!(
                    port.instruction,
                    crate::ieee1500::Instruction::ExtestRx { .. }
                        | crate::ieee1500::Instruction::ExtestTx { .. }
                ) && port.selected();
                let rows = core.row_repair();
                core.known_mode_bit(7, 7) == Some(false)
                    && !mid_stack_scan
                    && rows.pending.is_none()
                    && rows.reset_required.is_none()
                    && !matches!(
                        rows.self_repair.run,
                        crate::row_repair::SelfRepairRun::Running { .. }
                    )
                    && core.lane_repair().pending.is_none()
            })
    }
    /// While a channel is faulted, an ARFM level change elsewhere would need
    /// its (unknown) level to agree (section 6.3.2.8): not certified.
    fn check_faulted_device(&mut self, facts_before: usize) -> Result<()> {
        if self.faulted.is_empty() {
            return Ok(());
        }
        if self.device.facts[facts_before..]
            .iter()
            .any(|f| matches!(f.event, StackFactEvent::ArfmLevel { .. }))
        {
            self.stopped = true;
            return Err("an ARFM level changed while a channel is faulted; device-wide agreement cannot be certified".into());
        }
        Ok(())
    }
    /// Fold a step's committed channel work into the device state.
    fn settle_device(
        &mut self,
        at: SimTime,
        levels: &BTreeMap<u8, (Option<u8>, crate::contracts::FactRef)>,
        first: usize,
    ) {
        let cores: Cores<'_> = self.channels.iter().map(|(c, s)| (*c, s.core())).collect();
        let committed = &self.observations[first..];
        self.device.settle_hbm_reset(at.0, &cores, committed);
        self.device.check_arfm(at.0, levels, committed, &cores);
        self.device.derive_facts(at, &cores);
        self.device.settle_cattrip(at.0);
        self.device.emit_thermal(at.0);
    }
    pub fn snapshot_bytes(&self, compatibility: &str) -> Result<Vec<u8>> {
        crate::snapshot::encode(b"HBM3-PINSTACK-35\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let stack: Self = crate::snapshot::decode(b"HBM3-PINSTACK-35\0", bytes, compatibility)?;
        for session in stack.channels.values() {
            session.core().validate_snapshot_frontier()?;
        }
        Ok(stack)
    }
}
