//! Stack container, docs/architecture.md. One channel Simulator per available
//! channel plus the device-scoped facts that couple them. Channels never read
//! each other's state: cross-channel consequences come only from broadcast
//! inputs (power, RESET_n, the IEEE1500 port) and from stack facts derived
//! from channel facts (CATTRIP, ARFM level agreement). No cross-channel timing
//! is invented (Table 93 note 1, Table 134 note 1).
use crate::{
    Result,
    config::{Config, Startup},
    contracts::{FactKey, FactRef, RuleRef, Scope},
    device::{Command, CommandInput, InputBatch, Observation, Simulator},
    ieee1500::PortEvent,
    lifecycle::InitAction,
    pins::Logic,
    response::{
        Cause, DIAGNOSTIC_SCHEMA, DeviceConsequence, Diagnostic, DiagnosticKind, EvidenceLimit,
        HostAction,
    },
    types::SimTime,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Table 7: precharged power-down time after RESET_n deassertion.
pub const T_INIT3_FS: u64 = 4_000_000_000_000;
/// Table 7: CATTRIP driven LOW at most tINIT6 after RESET_n assertion.
pub const T_INIT6_FS: u64 = 100_000_000;
/// tINIT1 (Table 7): 200 us after stable power.
pub const T_INIT1_FS: u64 = 200_000_000_000;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum StackEvent {
    /// External assertion that supplies are stable (section 4.1 steps 1-2).
    PowerStable { reset_low: bool, wrst_low: bool },
    /// Supplies removed: every channel loses its state and CATTRIP clears
    /// (section 6.6.2). Voltage ramps are not modeled.
    PowerOff,
    /// The shared RESET_n level.
    ResetN { low: bool },
    /// An IEEE1500 port input; every channel's wrapper receives it (13.2).
    Port(PortEvent),
    /// External evidence that a die exceeded the catastrophic trip point.
    /// The model does not compute temperatures.
    CattripSensorTrip,
    /// External evidence of the Table 44 band the stack reports (6.6.1).
    RefreshBand {
        band: crate::thermal::RefreshBand,
        source: String,
    },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StackInput {
    pub id: String,
    pub event: StackEvent,
}
/// All inputs of one timestamp: stack-wide inputs and per-channel batches
/// (whose `at` must equal the stack batch's).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StackBatch {
    pub at: SimTime,
    pub stack: Vec<StackInput>,
    pub channels: BTreeMap<u8, InputBatch>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum StackFactEvent {
    Power {
        stable: bool,
    },
    ResetN {
        low: bool,
    },
    HbmReset {
        asserted: bool,
    },
    Port,
    CattripSensorTrip,
    CattripForce {
        channel: u8,
        forced: Option<bool>,
    },
    ArfmLevel {
        channel: u8,
        level: Option<u8>,
    },
    RefreshBand {
        band: crate::thermal::RefreshBand,
    },
    /// DA0 selected (true) or released (false) the DA test port (13.1).
    DirectAccess {
        selected: bool,
    },
}
/// A device-scoped fact. `sources` are channel facts it derives from.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StackFact {
    pub reference: FactRef,
    pub at: SimTime,
    pub scope: Scope,
    pub event: StackFactEvent,
    pub sources: Vec<(u8, FactRef)>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StackDiagnostic {
    /// The channel the diagnostic belongs to, if any.
    pub channel: Option<u8>,
    pub diagnostic: Diagnostic,
    /// The step was rolled back in every channel (docs/architecture.md). The diagnostic
    /// and its causes describe the withdrawn attempt, which no ledger holds.
    pub withdrawn: bool,
    /// Observations of the withdrawn attempt, kept out of the committed trace.
    pub attempt: Vec<(u8, Observation)>,
}
/// What the stack knows about section 6.3.2.8's same-RFM-level requirement.
/// No diagnostic is not evidence of agreement: ask for this explicitly.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ArfmAgreement {
    /// Every available channel's level is known and equal.
    Consistent(u8),
    /// At least two known levels differ; `(channel, level)` per known channel.
    Inconsistent(Vec<(u8, u8)>),
    /// Known levels agree but some channels' levels are unknown.
    Unknown {
        known: Vec<(u8, u8)>,
        unknown: Vec<u8>,
    },
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
enum CattripPhase {
    Unpowered,
    /// Power-up: undefined until tINIT6 after reset assertion, then LOW
    /// until tINIT3 after release (section 4.1 steps 2/4).
    PowerUp {
        reset_at: u64,
        released: Option<u64>,
    },
    /// Functional reset: the pre-reset value is kept until tINIT3 after
    /// release (Figure 5 footnote 1); the sensor latch is not cleared (4.3).
    Hold {
        value: Logic,
        released: Option<u64>,
    },
    Valid,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
struct Cattrip {
    phase: CattripPhase,
    /// Sticky until power-off (section 6.6.2).
    sensor: bool,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Stack {
    configs: BTreeMap<u8, Config>,
    channels: BTreeMap<u8, Simulator>,
    pending: BTreeMap<u64, StackBatch>,
    now: u64,
    closed: Option<u64>,
    stopped: bool,
    device: DeviceState,
    observations: Vec<(u8, Observation)>,
}
/// Device-scoped state shared by the command-level and the pin-level stack:
/// the merged reset sources, CATTRIP, channel-derived facts and device
/// diagnostics. It reads channel cores; it never writes them.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeviceState {
    pub(crate) reset_n_low: bool,
    pub(crate) wrst_low: bool,
    pub(crate) hbm_reset: bool,
    cattrip: Cattrip,
    forced: BTreeMap<u8, Option<bool>>,
    levels: BTreeMap<u8, Option<u8>>,
    pub(crate) facts: Vec<StackFact>,
    pub(crate) diagnostics: Vec<StackDiagnostic>,
    /// Latest external Table 44 band evidence; cleared at power-off.
    band: Option<crate::thermal::RefreshBand>,
    /// TEMP1, TEMP0, CATTRIP as last delivered, with the last change time.
    emitted: Option<(u64, [Logic; 3])>,
    thermal_outputs: Vec<crate::thermal::ThermalOutput>,
    /// The thermal state at the start of the current step, and the force-bit
    /// changes this step derived with their own effect times.
    #[serde(skip)]
    step_start: Option<ThermalState>,
    #[serde(skip)]
    force_changes: Vec<(u64, u8, Option<bool>)>,
    /// Start of the current power cycle: no channel fact before it can be
    /// the cause of a device change (a re-created core's configuration).
    power_epoch: u64,
    /// When supplies were declared stable in this power cycle; None for a
    /// preinitialized device (powered long before the simulation).
    #[serde(default)]
    power_stable_at: Option<u64>,
}
/// CATTRIP state, reported band and per-channel force bits.
type ThermalState = (
    Cattrip,
    Option<crate::thermal::RefreshBand>,
    BTreeMap<u8, Option<bool>>,
);
/// A channel's CATTRIP force bit and ARFM level with their source facts.
type ChannelModes = (u8, Option<bool>, Option<u8>, FactRef, FactRef);
/// Level-dependent commands for the ARFM agreement check (docs/architecture.md choice):
/// ACT increments RAA against the level's thresholds; RFM services them.
fn arfm_dependent(command: &Command) -> bool {
    matches!(
        command,
        Command::Activate { .. }
            | Command::RefreshManagementAll { .. }
            | Command::RefreshManagementBank { .. }
    )
}
/// Channel cores by channel index, as the device state reads them.
pub type Cores<'a> = BTreeMap<u8, &'a Simulator>;
impl DeviceState {
    pub(crate) fn new(powered: bool) -> Self {
        Self {
            reset_n_low: false,
            wrst_low: false,
            hbm_reset: false,
            cattrip: Cattrip {
                phase: if powered {
                    CattripPhase::Valid
                } else {
                    CattripPhase::Unpowered
                },
                sensor: false,
            },
            forced: BTreeMap::new(),
            levels: BTreeMap::new(),
            facts: vec![],
            diagnostics: vec![],
            band: None,
            emitted: None,
            thermal_outputs: vec![],
            step_start: None,
            force_changes: vec![],
            power_epoch: 0,
            power_stable_at: None,
        }
    }
    /// Section 13.1: the DA test port may be enabled after stable power
    /// (tINIT0) and at least tINIT1; RESET_n is irrelevant.
    pub(crate) fn da_enable_ready(&self, at: u64) -> Result<()> {
        if self.cattrip.phase == CattripPhase::Unpowered {
            return Err("DA test port enabled before stable power (tINIT0); section 13.1".into());
        }
        if self
            .power_stable_at
            .is_some_and(|stable| at < stable.saturating_add(T_INIT1_FS))
        {
            return Err(
                "DA test port enabled before tINIT1 after stable power; section 13.1".into(),
            );
        }
        Ok(())
    }
    /// Record the pre-step thermal state.
    pub(crate) fn begin_step(&mut self) {
        self.step_start = Some((self.cattrip.clone(), self.band, self.forced.clone()));
        self.force_changes.clear();
    }
    /// Accept band evidence only while powered; the caller forwards it to
    /// the channels only when accepted, so both layers agree (6.6.1).
    pub(crate) fn set_refresh_band(&mut self, band: crate::thermal::RefreshBand) -> bool {
        let powered = self.cattrip.phase != CattripPhase::Unpowered;
        if powered {
            self.band = Some(band);
        }
        powered
    }
    /// TEMP[1:0] (Table 44) as [TEMP1, TEMP0]: unknown without power or
    /// without band evidence; never a default code.
    pub(crate) fn temp(&self) -> [Logic; 2] {
        match self.band {
            Some(band) if self.cattrip.phase != CattripPhase::Unpowered => band.temp_code(),
            _ => [Logic::X, Logic::X],
        }
    }
    /// The next CATTRIP phase boundary after `after` (tINIT6 after the
    /// power-up reset, tINIT3 after release), so the output changes at its
    /// own time even without other work.
    pub(crate) fn next_thermal_wake(&self, after: u64) -> Option<u64> {
        let mut candidates = vec![];
        match self.cattrip.phase {
            CattripPhase::PowerUp { reset_at, released } => {
                candidates.push(reset_at.saturating_add(T_INIT6_FS));
                candidates.extend(released.map(|r| r.saturating_add(T_INIT3_FS)));
            }
            CattripPhase::Hold { released, .. } => {
                candidates.extend(released.map(|r| r.saturating_add(T_INIT3_FS)));
            }
            _ => {}
        }
        candidates.into_iter().filter(|t| *t > after).min()
    }
    fn emit_levels(&mut self, at: u64, now: [Logic; 3]) {
        let before = self.emitted.map(|(_, levels)| levels);
        if before == Some(now) {
            // Unchanged output: no record, and no later timestamp, so the
            // result does not depend on how often the host steps.
            return;
        }
        let at = self.emitted.map_or(at, |(last, _)| at.max(last));
        use crate::thermal::ThermalPin as P;
        for (index, pin) in [P::Temp1, P::Temp0, P::Cattrip].into_iter().enumerate() {
            if before.is_none_or(|levels| levels[index] != now[index]) {
                self.thermal_outputs.push(crate::thermal::ThermalOutput {
                    at: SimTime(at),
                    pin,
                    value: now[index],
                });
            }
        }
        self.emitted = Some((at, now));
    }
    /// Deliver this step's output changes at their own times: force-bit
    /// changes confirmed late (pin hold) take effect at their fact time on
    /// the pre-step device state; all same-time changes are applied together
    /// (no channel-order glitch); the step time shows the full state.
    pub(crate) fn emit_thermal(&mut self, at: u64) {
        if let Some((cattrip, band, mut forced)) = self.step_start.take() {
            let mut changes = std::mem::take(&mut self.force_changes);
            changes.sort();
            let mut index = 0;
            while index < changes.len() && changes[index].0 < at {
                let time = changes[index].0;
                while index < changes.len() && changes[index].0 == time {
                    forced.insert(changes[index].1, changes[index].2);
                    index += 1;
                }
                let temp = match band {
                    Some(band) if cattrip.phase != CattripPhase::Unpowered => band.temp_code(),
                    _ => [Logic::X, Logic::X],
                };
                let level = Self::cattrip_of(&cattrip, &forced, time);
                self.emit_levels(time, [temp[0], temp[1], level]);
            }
        }
        let [temp1, temp0] = self.temp();
        let level = self.cattrip_at(at);
        self.emit_levels(at, [temp1, temp0, level]);
    }
    pub(crate) fn drain_thermal_outputs(&mut self) -> Vec<crate::thermal::ThermalOutput> {
        std::mem::take(&mut self.thermal_outputs)
    }
    /// Supplies became stable (section 4.1 steps 1-2).
    pub(crate) fn power_stable(&mut self, at: u64, reset_low: bool, wrst_low: bool) {
        self.power_epoch = self.power_epoch.max(at);
        self.power_stable_at = Some(at);
        self.reset_n_low = reset_low;
        self.wrst_low = wrst_low;
        self.cattrip.phase = CattripPhase::PowerUp {
            reset_at: at,
            released: None,
        };
    }
    pub(crate) fn power_off(&mut self, at: u64) {
        self.power_epoch = at;
        self.power_stable_at = None;
        self.cattrip = Cattrip {
            phase: CattripPhase::Unpowered,
            sensor: false,
        };
        self.band = None;
        self.reset_n_low = false;
        self.hbm_reset = false;
    }
    pub(crate) fn cattrip_sensor_trip(&mut self) {
        if self.cattrip.phase != CattripPhase::Unpowered {
            self.cattrip.sensor = true;
        }
    }
    /// The shared RESET_n level changed.
    pub(crate) fn reset_n(&mut self, at: u64, low: bool) {
        let before = self.reset_n_low || self.hbm_reset;
        self.reset_n_low = low;
        self.reset_edge(at, before);
    }
    /// After a step, the channels' wrappers report HBM_RESET (a global
    /// instruction every channel receives); record a change of the OR at
    /// the physical time the wrapper took it, which a pin channel may only
    /// confirm later (its hold window).
    pub(crate) fn settle_hbm_reset(
        &mut self,
        at: u64,
        cores: &Cores<'_>,
        observations: &[(u8, Observation)],
    ) {
        let hbm_reset = cores.values().any(|s| s.test_port().hbm_reset);
        if hbm_reset != self.hbm_reset {
            let at = observations
                .iter()
                .filter(|(_, o)| o.kind == "TestPortEvent")
                .filter(|(_, o)| {
                    serde_json::from_str::<crate::ieee1500::PortReport>(&o.detail)
                        .is_ok_and(|r| r.functional_reset == Some(hbm_reset))
                })
                .map(|(_, o)| o.at.0)
                .min()
                .unwrap_or(at);
            let before = self.reset_n_low || self.hbm_reset;
            self.hbm_reset = hbm_reset;
            self.reset_edge(at, before);
            self.stack_fact(
                "",
                at,
                StackFactEvent::HbmReset {
                    asserted: hbm_reset,
                },
                vec![],
            );
        }
    }
    fn live_cattrip_of(cattrip: &Cattrip, forced: &BTreeMap<u8, Option<bool>>) -> Logic {
        if cattrip.sensor || forced.values().any(|f| *f == Some(true)) {
            Logic::One
        } else if forced.values().any(Option::is_none) {
            Logic::X
        } else {
            Logic::Zero
        }
    }
    fn cattrip_of(cattrip: &Cattrip, forced: &BTreeMap<u8, Option<bool>>, at: u64) -> Logic {
        let settled = |released: Option<u64>| released.is_some_and(|r| at >= r + T_INIT3_FS);
        match cattrip.phase {
            CattripPhase::Unpowered => Logic::X,
            CattripPhase::PowerUp { reset_at, released } => {
                if settled(released) {
                    Self::live_cattrip_of(cattrip, forced)
                } else if at < reset_at + T_INIT6_FS {
                    Logic::X
                } else {
                    Logic::Zero
                }
            }
            CattripPhase::Hold { value, released } => {
                if settled(released) {
                    Self::live_cattrip_of(cattrip, forced)
                } else if cattrip.sensor {
                    // A real trip during the reset hold drives HIGH at once
                    // and stays (6.6.2); the hold only keeps the old level
                    // from being cleared.
                    Logic::One
                } else {
                    value
                }
            }
            CattripPhase::Valid => Self::live_cattrip_of(cattrip, forced),
        }
    }
    pub(crate) fn cattrip_at(&self, at: u64) -> Logic {
        Self::cattrip_of(&self.cattrip, &self.forced, at)
    }

    pub(crate) fn stack_fact(
        &mut self,
        id: &str,
        at: u64,
        event: StackFactEvent,
        sources: Vec<(u8, FactRef)>,
    ) {
        let operation = if id.is_empty() {
            format!("$stack:{at}:{}", self.facts.len())
        } else {
            id.to_string()
        };
        self.facts.push(StackFact {
            reference: FactRef {
                operation,
                fact: FactKey::StackFact,
            },
            at: SimTime(at),
            scope: Scope::Device,
            event,
            sources,
        });
    }

    pub(crate) fn settle_cattrip(&mut self, at: u64) {
        if let CattripPhase::PowerUp { released, .. } | CattripPhase::Hold { released, .. } =
            self.cattrip.phase
            && released.is_some_and(|r| at >= r + T_INIT3_FS)
        {
            self.cattrip.phase = CattripPhase::Valid;
        }
    }

    pub(crate) fn reset_edge(&mut self, at: u64, asserted_before: bool) {
        let asserted = self.reset_n_low || self.hbm_reset;
        if asserted == asserted_before {
            return;
        }
        if asserted {
            let value = self.cattrip_at(at);
            self.cattrip.phase = match self.cattrip.phase {
                CattripPhase::Unpowered => CattripPhase::Unpowered,
                CattripPhase::PowerUp { reset_at, .. } => CattripPhase::PowerUp {
                    reset_at,
                    released: None,
                },
                CattripPhase::Hold { value, .. } => CattripPhase::Hold {
                    value,
                    released: None,
                },
                CattripPhase::Valid => CattripPhase::Hold {
                    value,
                    released: None,
                },
            };
        } else {
            match &mut self.cattrip.phase {
                CattripPhase::PowerUp { released, .. } | CattripPhase::Hold { released, .. } => {
                    *released = Some(at);
                }
                _ => {}
            }
        }
    }

    pub(crate) fn record(&mut self, channel: Option<u8>, mut diagnostic: Diagnostic) {
        diagnostic.id = self.diagnostics.len() as u64;
        self.diagnostics.push(StackDiagnostic {
            channel,
            diagnostic,
            withdrawn: false,
            attempt: vec![],
        });
    }

    pub(crate) fn arfm_agreement(cores: &Cores<'_>) -> ArfmAgreement {
        let levels = Self::level_snapshot(cores);
        let known: Vec<(u8, u8)> = levels
            .iter()
            .filter_map(|(c, (l, _))| l.map(|l| (*c, l)))
            .collect();
        let unknown: Vec<u8> = levels
            .iter()
            .filter(|(_, (l, _))| l.is_none())
            .map(|(c, _)| *c)
            .collect();
        if known.windows(2).any(|w| w[0].1 != w[1].1) {
            ArfmAgreement::Inconsistent(known)
        } else if !unknown.is_empty() || known.is_empty() {
            ArfmAgreement::Unknown { known, unknown }
        } else {
            ArfmAgreement::Consistent(known[0].1)
        }
    }

    pub(crate) fn level_snapshot(cores: &Cores<'_>) -> BTreeMap<u8, (Option<u8>, FactRef)> {
        cores
            .iter()
            .map(|(&c, s)| {
                let level = s.mode_register(8).ok().flatten().map(|v| (v >> 4) & 3);
                (c, (level, s.mode_source(8)))
            })
            .collect()
    }

    /// docs/architecture.md choice for section 6.3.2.8: a level-dependent command that
    /// executes while known levels disagree is reported, not rejected.
    pub(crate) fn check_arfm(
        &mut self,
        at: u64,
        levels: &BTreeMap<u8, (Option<u8>, FactRef)>,
        committed: &[(u8, Observation)],
        cores: &Cores<'_>,
    ) {
        let known: Vec<(u8, u8)> = levels
            .iter()
            .filter_map(|(c, (l, _))| l.map(|l| (*c, l)))
            .collect();
        let disagree = known.windows(2).any(|w| w[0].1 != w[1].1);
        let committed: Vec<(u8, String)> = committed
            .iter()
            .filter(|(_, o)| o.kind == "CommandCommitted")
            .filter_map(|(c, o)| {
                let command = &o.command.as_ref()?.command;
                arfm_dependent(command).then(|| (*c, o.id.clone()))
            })
            .collect();
        if !disagree {
            return;
        }
        for (channel, operation) in committed {
            let execution = FactRef {
                operation: operation.clone(),
                fact: FactKey::CommandExecution,
            };
            let mut causes = vec![Cause::ChannelFact {
                channel,
                fact: execution,
            }];
            for (&c, (level, source)) in levels {
                if level.is_some() {
                    causes.push(Cause::ChannelFact {
                        channel: c,
                        fact: source.clone(),
                    });
                }
            }
            let resolved = causes.iter().all(|cause| match cause {
                Cause::ChannelFact { channel, fact } => {
                    cores.get(channel).is_some_and(|s| s.has_fact(fact))
                }
                _ => true,
            });
            let diagnostic = Diagnostic {
                schema: DIAGNOSTIC_SCHEMA.into(),
                id: 0,
                at: SimTime(at),
                kind: DiagnosticKind::DeviceCoupling,
                causes,
                rules: vec![RuleRef::new(
                    "ARFM level agreement",
                    "JESD238B.01 section 6.3.2.8 (same RFM level on all channels); docs/architecture.md report choice",
                )],
                evidence_complete: resolved,
                evidence_limit: (!resolved).then_some(EvidenceLimit::UnstructuredRule),
                consequence: DeviceConsequence::ArfmLevelMismatch {
                    channel,
                    operation: operation.clone(),
                    levels: known.clone(),
                },
                host_action: HostAction::Continue,
                message: format!(
                    "channel {channel} {operation} executed while known ARFM levels disagree: {known:?}"
                ),
                timing: vec![],
                decision: None,
            };
            self.record(Some(channel), diagnostic);
        }
    }

    /// Table 133 note 4: while a hard lane repair runs or awaits its chip
    /// reset, no channel may be in normal operation.
    /// Table 133 note 4: the earliest hard or self repair restriction of any
    /// channel; it bars normal operation on every channel (read from the
    /// pre-step state).
    pub(crate) fn repair_lock(cores: &Cores<'_>) -> Option<crate::ieee1500::DestructiveAccess> {
        cores
            .values()
            .filter_map(|s| s.row_repair().reset_required.clone())
            .min_by_key(|l| l.at)
    }
    /// Device-wide row repair restrictions, judged by protocol time after
    /// each committed step (a pin session's core trails the container by
    /// its input hold, and holds may differ per channel): note 4 against
    /// normal operation another channel accepted at or after a repair's
    /// start, every channel idle while HARD_REPAIR is loaded (section
    /// 13.5.6), the selected group idle under SELF_REP and never both groups
    /// running (section 6.12).
    pub(crate) fn row_repair_conflict(cores: &Cores<'_>) -> Result<Option<(u8, String)>> {
        use crate::ieee1500::Instruction;
        for (&c, s) in cores {
            let Some(lock) = s.row_repair().reset_required.as_ref() else {
                continue;
            };
            if let Some((&o, _)) = cores
                .iter()
                .find(|(o, t)| **o != c && t.last_mission_at().is_some_and(|m| m >= lock.at))
            {
                return Ok(Some((
                    c,
                    format!(
                        "hard or self repair on channel {c} started at {} fs while channel {o} operated normally at or after it; JESD238B.01 Table 133 note 4",
                        lock.at.0
                    ),
                )));
            }
        }
        for (&c, s) in cores {
            let (group, rule) = match s.test_port().instruction {
                Instruction::HardRepair { .. } => (
                    0xffff,
                    "HARD_REPAIR requires all channels idle; JESD238B.01 section 13.5.6",
                ),
                Instruction::SelfRep { channels, .. } if s.test_port().selected() => (
                    channels,
                    "SELF_REP requires its 8 channels idle; JESD238B.01 section 6.12",
                ),
                _ => continue,
            };
            let Some(loaded) = s.row_repair().loaded_at else {
                continue;
            };
            for (&o, t) in cores {
                if group & (1 << o) != 0
                    && let Some(bank) = t.busy_since(loaded.0)?
                {
                    return Ok(Some((
                        c,
                        format!("{rule}; channel {o} {bank:?} is not idle"),
                    )));
                }
            }
        }
        let at = cores
            .values()
            .map(|s| SimTime(s.frontier()))
            .max()
            .unwrap_or(SimTime(0));
        let running: std::collections::BTreeSet<u8> = cores
            .values()
            .filter(|s| s.row_repair().self_repair_running(at).is_some())
            .filter_map(|s| match s.test_port().instruction {
                Instruction::SelfRep { channel_select, .. } => Some(channel_select),
                _ => None,
            })
            .collect();
        if running.len() > 1 {
            let c = *cores.keys().next().unwrap_or(&0);
            return Ok(Some((
                c,
                "self repair on both channel groups in parallel is not supported; JESD238B.01 section 6.12".into(),
            )));
        }
        Ok(None)
    }
    pub(crate) fn hard_repair_conflict(cores: &Cores<'_>) -> Option<(u8, String)> {
        let repairing = cores.iter().find(|(_, s)| {
            let lanes = s.lane_repair();
            lanes.reset_required
                || lanes
                    .pending
                    .as_ref()
                    .is_some_and(|p| p.kind == crate::lane_repair::RepairKind::Hard)
        })?;
        let ready = cores
            .iter()
            .find(|(_, s)| s.initialization_state() == crate::lifecycle::InitState::Ready)?;
        Some((
            *repairing.0,
            format!(
                "hard lane repair on channel {} while channel {} is in normal operation; JESD238B.01 Table 133 note 4",
                repairing.0, ready.0
            ),
        ))
    }
    /// Record changes of channel-derived stack facts (CATTRIP force bits and
    /// ARFM levels) with the channel facts they come from.
    pub(crate) fn derive_facts(&mut self, at: SimTime, cores: &Cores<'_>) {
        let channels: Vec<ChannelModes> = cores
            .iter()
            .map(|(&c, s)| {
                // MR7 OP7 has a known reset default 0 (Table 18) even
                // before MR7 is programmed.
                let mr7 = s.known_mode_bit(7, 7);
                let level = s.mode_register(8).ok().flatten().map(|v| (v >> 4) & 3);
                (c, mr7, level, s.mode_source(7), s.mode_source(8))
            })
            .collect();
        // A derived fact takes the time of the channel fact that changed the
        // mode (MRS commit, wrapper update, reset), not the time the stack
        // step confirmed it: pin channels confirm inputs one hold later.
        // Never before the current power cycle: a re-created core's
        // configuration source dates from time 0 but takes effect now. A pin
        // channel's fact may predate the previous step (confirmed one hold
        // later), so the previous frontier is not a bound.
        let since = self.power_epoch;
        let effect = |channel: u8, source: &FactRef| {
            cores
                .get(&channel)
                .and_then(|core| core.fact_time(source))
                .filter(|t| *t <= at && t.0 >= since)
                .unwrap_or(at)
        };
        for (channel, forced, level, mr7, mr8) in channels {
            if self.forced.get(&channel) != Some(&forced) {
                self.forced.insert(channel, forced);
                let when = effect(channel, &mr7);
                self.stack_fact(
                    "",
                    when.0,
                    StackFactEvent::CattripForce { channel, forced },
                    vec![(channel, mr7)],
                );
                self.force_changes.push((when.0, channel, forced));
            }
            if self.levels.get(&channel) != Some(&level) {
                self.levels.insert(channel, level);
                let when = effect(channel, &mr8);
                self.stack_fact(
                    "",
                    when.0,
                    StackFactEvent::ArfmLevel { channel, level },
                    vec![(channel, mr8)],
                );
            }
        }
    }
}
impl Stack {
    /// `channels` maps available channel indices (a = 0 .. p = 15) to their
    /// profiles; CK may differ per channel. Stack-level fields must agree.
    pub fn new(channels: BTreeMap<u8, Config>) -> Result<Self> {
        let first = channels.values().next().ok_or("stack needs a channel")?;
        let identity = serde_json::to_value(&first.device_identity).map_err(|e| e.to_string())?;
        for (&channel, config) in &channels {
            if channel > 15 {
                return Err("channel index beyond p; section 3".into());
            }
            if config.density_code != first.density_code
                || config.startup != first.startup
                || config.wosc != first.wosc
                || serde_json::to_value(&config.device_identity).map_err(|e| e.to_string())?
                    != identity
            {
                return Err(
                    "channels of one stack disagree on density, startup or DEVICE_ID".into(),
                );
            }
        }
        let mut sims = BTreeMap::new();
        for (&channel, config) in &channels {
            sims.insert(
                channel,
                Simulator::with_channel(config.clone().validate()?, channel),
            );
        }
        let mask = sims.keys().fold(0u16, |m, c| m | (1 << c));
        for sim in sims.values_mut() {
            sim.set_channel_available(mask);
        }
        let powered = first.startup == Startup::Preinitialized;
        let mut stack = Self {
            configs: channels,
            channels: sims,
            pending: BTreeMap::new(),
            now: 0,
            closed: None,
            stopped: false,
            device: DeviceState::new(powered),
            observations: vec![],
        };
        let cores = stack.cores();
        let mut device = stack.device.clone();
        device.derive_facts(SimTime(0), &cores);
        device.emit_thermal(0);
        stack.device = device;
        Ok(stack)
    }
    /// Vendor evidence for a channel's running SELF_REP (Table 68).
    pub fn declare_self_repair_outcome(
        &mut self,
        channel: u8,
        outcome: crate::row_repair::SelfRepairOutcome,
    ) -> Result<()> {
        self.channels
            .get_mut(&channel)
            .ok_or_else(|| format!("channel {channel} is not available in this stack"))?
            .declare_self_repair_outcome(outcome)
    }
    /// Vendor evidence for a channel's WRST_n-cut hard fuse store.
    pub fn declare_fuse_outcome(
        &mut self,
        channel: u8,
        evidence: crate::device::FuseOutcome,
    ) -> Result<()> {
        self.channels
            .get_mut(&channel)
            .ok_or_else(|| format!("channel {channel} is not available in this stack"))?
            .declare_fuse_outcome(evidence)
    }
    pub fn channel(&self, channel: u8) -> Option<&Simulator> {
        self.channels.get(&channel)
    }
    pub fn channels(&self) -> impl Iterator<Item = (u8, &Simulator)> {
        self.channels.iter().map(|(c, s)| (*c, s))
    }
    pub fn facts(&self) -> &[StackFact] {
        &self.device.facts
    }
    pub fn diagnostics(&self) -> &[StackDiagnostic] {
        &self.device.diagnostics
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    pub fn drain_observations(&mut self) -> Vec<(u8, Observation)> {
        std::mem::take(&mut self.observations)
    }
    /// Per-channel WSO (section 13.2.3): an unavailable channel drives LOW.
    pub fn wso(&self, channel: u8) -> Logic {
        self.channels
            .get(&channel)
            .map_or(Logic::Zero, |s| s.test_port().serial_head())
    }
    /// The CATTRIP pin at the current frontier.
    pub fn cattrip(&self) -> Logic {
        self.boundary_pin(crate::boundary::CATTRIP_CHANNEL, 120)
            .unwrap_or_else(|| self.device.cattrip_at(self.now))
    }
    /// A mid-stack bump under EXTEST on its channel (Table 110 bits
    /// 120/121): Z under EXTEST_RX; the WBR under EXTEST_TX (normalized
    /// input has no physical output timing).
    fn boundary_pin(&self, channel: u8, bit: usize) -> Option<Logic> {
        let port = self.channels.get(&channel)?.test_port();
        if !port.selected() || port.reset_asserted {
            return None;
        }
        match port.instruction {
            crate::ieee1500::Instruction::ExtestRx { .. } => Some(Logic::Z),
            crate::ieee1500::Instruction::ExtestTx { .. } => port.boundary_bits().get(bit).copied(),
            _ => None,
        }
    }
    pub fn enqueue(&mut self, batch: StackBatch) -> Result<()> {
        if self.stopped {
            return Err("the stack has stopped".into());
        }
        if let Some(closed) = self.closed.filter(|c| batch.at.0 <= *c) {
            return Err(format!(
                "stack batch at {} fs is not after the closed frontier ({closed} fs)",
                batch.at.0
            ));
        }
        if self.pending.contains_key(&batch.at.0) {
            return Err(format!(
                "a stack batch at {} fs was already submitted",
                batch.at.0
            ));
        }
        for (channel, input) in &batch.channels {
            if !self.channels.contains_key(channel) {
                return Err(format!("channel {channel} is not available in this stack"));
            }
            if input.at != batch.at {
                return Err(format!(
                    "channel {channel} batch at {} fs differs from the stack batch at {} fs",
                    input.at.0, batch.at.0
                ));
            }
        }
        self.pending.insert(batch.at.0, batch);
        Ok(())
    }
    fn next_time(&self) -> Option<u64> {
        self.pending
            .keys()
            .next()
            .copied()
            .into_iter()
            .chain(
                self.channels
                    .values()
                    .filter_map(|s| s.next_event_at().map(|t| t.0)),
            )
            .chain(
                self.channels
                    .values()
                    .filter_map(|s| s.next_lane_repair_at().map(|t| t.0)),
            )
            .chain(self.device.next_thermal_wake(self.now))
            .min()
    }
    pub fn run_until(&mut self, at: SimTime) -> Result<()> {
        if self.stopped {
            return Err("stack stopped after a failure".into());
        }
        if at.0 < self.now || self.closed.is_some_and(|c| at.0 < c) {
            return Err("cannot run backwards".into());
        }
        while let Some(next) = self.next_time().filter(|t| *t <= at.0) {
            self.step(next)?;
        }
        // Channels advance only on global steps. Moving idle channels to the
        // caller's boundary would stamp later forwarded inputs with a receipt
        // time that depends on how the caller partitioned the run.
        self.now = at.0;
        self.closed = Some(at.0);
        self.device.settle_cattrip(self.now);
        Ok(())
    }
    /// Rebuild every channel as freshly powered; on error, the channel whose
    /// profile cannot start from reset, and nothing is changed.
    fn power_off(&mut self, at: u64) -> std::result::Result<(), (u8, String)> {
        let mut channels = BTreeMap::new();
        for (&channel, config) in &self.configs {
            let mut config = config.clone();
            config.startup = Startup::Reset;
            let config = config.validate().map_err(|e| {
                (
                    channel,
                    format!(
                        "power-off at {at} fs: channel {channel} cannot restart from reset (section 4.1): {e}"
                    ),
                )
            })?;
            let mut sim = Simulator::with_channel(config, channel);
            // Fused lane repairs survive power removal (section 6.7).
            if let Some(old) = self.channels.get(&channel) {
                let mut lanes = old.lane_repair().clone();
                lanes.settle(SimTime(at));
                sim.restore_hard_lanes(&lanes);
                let mut rows = old.row_repair().clone();
                rows.settle(SimTime(at));
                sim.restore_hard_rows(&rows);
            }
            channels.insert(channel, sim);
        }
        let mask = channels.keys().fold(0u16, |m, c| m | (1 << c));
        for sim in channels.values_mut() {
            sim.set_channel_available(mask);
        }
        self.channels = channels;
        self.device.power_off(at);
        self.now = at;
        Ok(())
    }
    /// One global timestamp. Stack checks read the pre-step snapshot; a step
    /// with stack-wide inputs is a transaction over all channels.
    fn step(&mut self, at: u64) -> Result<()> {
        let backup = self.clone();
        self.device.begin_step();
        let lock = DeviceState::repair_lock(&self.cores());
        for sim in self.channels.values_mut() {
            sim.set_device_repair_lock(lock.clone());
        }
        let batch = self.pending.remove(&at);
        let broadcast = batch.as_ref().is_some_and(|b| !b.stack.is_empty());
        let levels = DeviceState::level_snapshot(&self.cores());
        let mut channel_inputs: BTreeMap<u8, InputBatch> = BTreeMap::new();
        let mut bands = vec![];
        let mut failures = vec![];
        if let Some(batch) = batch {
            for input in &batch.stack {
                let command = match &input.event {
                    StackEvent::PowerOff => {
                        // Section 13.5.15: tHLREP lets the device store the
                        // vector permanently; power removed earlier leaves
                        // the fuses unknown, which is not modeled.
                        if let Some((channel, until, what, source)) =
                            self.channels.iter().find_map(|(c, s)| {
                                s.lane_repair()
                                    .hard_in_progress(SimTime(at))
                                    .map(|p| {
                                        (
                                            p.until,
                                            "hard lane repair",
                                            "section 13.5.15, Table 134 note 18",
                                        )
                                    })
                                    .or(s.row_repair().hard_in_progress(SimTime(at)).map(|p| {
                                        (
                                            p.until,
                                            "hard repair",
                                            "section 13.5.6, Table 134 note 10",
                                        )
                                    }))
                                    .or(s
                                        .row_repair()
                                        .self_repair_running(SimTime(at))
                                        .map(|u| (u, "self repair", "section 6.12, Table 67")))
                                    .map(|(until, what, source)| (*c, until, what, source))
                            })
                        {
                            failures.push((
                                channel,
                                format!(
                                    "power removed at {at} fs before the {what} completes at {} fs leaves the fuses unknown; unsupported (JESD238B.01 {source})",
                                    until.0
                                ),
                                None,
                            ));
                            break;
                        }
                        // A channel that cannot be rebuilt refuses the step
                        // like the repair check above: withdrawn, diagnosed,
                        // stopped; nothing of the step stays applied.
                        if let Err((channel, error)) = self.power_off(at) {
                            failures.push((channel, error, None));
                            break;
                        }
                        self.device.stack_fact(
                            &input.id,
                            at,
                            StackFactEvent::Power { stable: false },
                            vec![],
                        );
                        continue;
                    }
                    StackEvent::CattripSensorTrip => {
                        self.device.cattrip_sensor_trip();
                        self.device.stack_fact(
                            &input.id,
                            at,
                            StackFactEvent::CattripSensorTrip,
                            vec![],
                        );
                        continue;
                    }
                    StackEvent::RefreshBand { band, source } => {
                        if self.device.set_refresh_band(*band) {
                            self.device.stack_fact(
                                &input.id,
                                at,
                                StackFactEvent::RefreshBand { band: *band },
                                vec![],
                            );
                            bands.push((*band, source.clone()));
                        }
                        continue;
                    }
                    StackEvent::PowerStable {
                        reset_low,
                        wrst_low,
                    } => {
                        self.device.power_stable(at, *reset_low, *wrst_low);
                        self.device.stack_fact(
                            &input.id,
                            at,
                            StackFactEvent::Power { stable: true },
                            vec![],
                        );
                        Command::Initialize {
                            action: InitAction::PowerStable {
                                reset_low: *reset_low,
                                wrst_low: *wrst_low,
                            },
                        }
                    }
                    StackEvent::ResetN { low } => {
                        self.device.reset_n(at, *low);
                        self.device.stack_fact(
                            &input.id,
                            at,
                            StackFactEvent::ResetN { low: *low },
                            vec![],
                        );
                        Command::Initialize {
                            action: if *low {
                                InitAction::FunctionalReset {
                                    wrst_low: self.device.wrst_low,
                                }
                            } else {
                                InitAction::ReleaseReset
                            },
                        }
                    }
                    StackEvent::Port(event) => {
                        match event {
                            PortEvent::Reset => self.device.wrst_low = true,
                            PortEvent::ReleaseReset => self.device.wrst_low = false,
                            _ => {}
                        }
                        self.device
                            .stack_fact(&input.id, at, StackFactEvent::Port, vec![]);
                        Command::TestPort {
                            event: event.clone(),
                        }
                    }
                };
                for &channel in self.channels.keys() {
                    channel_inputs
                        .entry(channel)
                        .or_insert_with(|| empty(at))
                        .commands
                        .push(CommandInput {
                            id: input.id.clone(),
                            command: command.clone(),
                        });
                }
            }
            for (channel, input) in batch.channels {
                let merged = channel_inputs.entry(channel).or_insert_with(|| empty(at));
                merged.commands.extend(input.commands);
                merged.writes.extend(input.writes);
                merged.parities.extend(input.parities);
                merged.ecc_reads.extend(input.ecc_reads);
                merged.ecs_cycles.extend(input.ecs_cycles);
            }
        }
        let first_observation = self.observations.len();
        let refused = !failures.is_empty();
        for (&channel, sim) in self.channels.iter_mut().filter(|_| !refused) {
            // The band the stack reports is evidence for every channel's
            // refresh obligation (the hottest die decides, 6.6.1).
            if let Some(error) = bands.iter().find_map(|(band, source)| {
                sim.enqueue_refresh_band(SimTime(at), *band, source).err()
            }) {
                failures.push((channel, error, None));
                continue;
            }
            if let Some(input) = channel_inputs.remove(&channel)
                && let Err(error) = sim.enqueue_batch(input)
            {
                failures.push((channel, error, None));
                continue;
            }
            if let Err(error) = sim.run_until(SimTime(at)) {
                failures.push((channel, error, sim.diagnostics().last().cloned()));
            }
            for observation in sim.drain_observations() {
                self.observations.push((channel, observation));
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
        if !failures.is_empty() {
            let mut attempt = vec![];
            if withdraw {
                // Stack-wide inputs take effect in every channel or none. The
                // trace keeps only committed work; the attempt is kept apart.
                attempt = self.observations.split_off(first_observation);
                *self = backup;
                self.pending.remove(&at);
            }
            self.stopped = true;
            if !withdraw {
                // Channels that committed keep their work; the device view
                // must include it.
                self.now = at;
                self.settle_device(at, &levels, first_observation);
            }
            let mut message = vec![];
            for (channel, error, diagnostic) in failures {
                message.push(format!("channel {channel}: {error}"));
                let diagnostic = diagnostic.unwrap_or_else(|| Diagnostic {
                    schema: DIAGNOSTIC_SCHEMA.into(),
                    id: 0,
                    at: SimTime(at),
                    kind: DiagnosticKind::InputError,
                    causes: vec![],
                    rules: vec![RuleRef::new(
                        "model.input-evidence",
                        "docs/architecture.md and docs/profiles-and-adaptation.md: rejected input evidence never becomes a ledger fact; the input item is the cause",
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
        self.now = at;
        self.settle_device(at, &levels, first_observation);
        Ok(())
    }
    /// Fold a step's committed channel work into the device state.
    fn settle_device(
        &mut self,
        at: u64,
        levels: &BTreeMap<u8, (Option<u8>, FactRef)>,
        first_observation: usize,
    ) {
        let cores: Cores<'_> = self.channels.iter().map(|(c, s)| (*c, s)).collect();
        let committed = &self.observations[first_observation..];
        self.device.settle_hbm_reset(at, &cores, committed);
        self.device.check_arfm(at, levels, committed, &cores);
        self.device.derive_facts(SimTime(at), &cores);
        self.device.settle_cattrip(at);
        self.device.emit_thermal(at);
    }
    fn cores(&self) -> Cores<'_> {
        self.channels.iter().map(|(c, s)| (*c, s)).collect()
    }
    /// TEMP[1:0] at the current frontier, as [TEMP1, TEMP0].
    pub fn temp(&self) -> [Logic; 2] {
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
    /// What the stack knows about section 6.3.2.8's same-RFM-level
    /// requirement; no diagnostic is not evidence of agreement.
    pub fn arfm_agreement(&self) -> ArfmAgreement {
        DeviceState::arfm_agreement(&self.cores())
    }
    pub fn snapshot_bytes(&self, compatibility: &str) -> Result<Vec<u8>> {
        crate::snapshot::encode(b"HBM3-STACK-29\0", self, compatibility)
    }
    pub fn from_snapshot_bytes(bytes: &[u8], compatibility: &str) -> Result<Self> {
        let stack: Self = crate::snapshot::decode(b"HBM3-STACK-29\0", bytes, compatibility)?;
        for sim in stack.channels.values() {
            sim.validate_snapshot_frontier()?;
        }
        Ok(stack)
    }
}
fn empty(at: u64) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
