//! Normalized IEEE1500 control events, JESD238B.01 sections 13.2–13.6.
//! This models the instruction/register shell, not port AC timing or a vendor
//! MBIST engine or a thermal simulation. Temperature readings are host inputs.
use crate::{Result, pins::Logic, types::SimTime};
use serde::{Deserialize, Serialize};

#[derive(Debug)]
pub(crate) struct PortViolation {
    pub status: crate::decision::DecisionStatus,
    pub rule: crate::contracts::RuleRef,
    pub detail: String,
}
impl PortViolation {
    fn new(
        status: crate::decision::DecisionStatus,
        rule: &str,
        source: &str,
        detail: impl Into<String>,
    ) -> Self {
        Self {
            status,
            rule: crate::contracts::RuleRef::new(rule, source),
            detail: detail.into(),
        }
    }
    fn needs(rule: &str, source: &str, detail: impl Into<String>) -> Self {
        Self::new(
            crate::decision::DecisionStatus::NeedsAction,
            rule,
            source,
            detail,
        )
    }
    fn unknown(rule: &str, source: &str, detail: impl Into<String>) -> Self {
        Self::new(
            crate::decision::DecisionStatus::Indeterminate,
            rule,
            source,
            detail,
        )
    }
    fn unsupported(rule: &str, source: &str, detail: impl Into<String>) -> Self {
        Self::new(
            crate::decision::DecisionStatus::Unsupported,
            rule,
            source,
            detail,
        )
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PortEvent {
    /// Environmental input, not a WRCK edge. Per-SID values are the maximum
    /// channel temperature across the dies sharing that SID (Table 126 note 3).
    Sensors {
        readings: SensorReadings,
    },
    /// Asynchronous WRST_n assertion: no WRCK edge is needed.
    Reset,
    ReleaseReset,
    Rising {
        select_wir: bool,
        capture: bool,
        shift: bool,
        input: Logic,
    },
    Falling {
        select_wir: bool,
        update: bool,
    },
}
impl PortEvent {
    /// Whether the event acts on the WIR side (or on the whole wrapper):
    /// WRCK edges with SelectWIR HIGH, WRST_n, and environmental readings
    /// reach every channel's wrapper; WDR edges only selected channels.
    pub fn select_wir(&self) -> bool {
        match self {
            PortEvent::Rising { select_wir, .. } | PortEvent::Falling { select_wir, .. } => {
                *select_wir
            }
            PortEvent::Sensors { .. } | PortEvent::Reset | PortEvent::ReleaseReset => true,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Instruction {
    Bypass,
    HbmReset,
    ChannelId {
        channel_select: u8,
    },
    Mbist {
        channel_select: u8,
    },
    Temperature,
    ChannelTemperature {
        channel_select: u8,
    },
    DeviceId {
        channel_select: u8,
    },
    EcsErrorLog {
        channel_select: u8,
    },
    ModeRegisterDumpSet {
        channel_select: u8,
    },
    /// 12h/13h (section 13.5.15): one channel only, no 1Fh form.
    SoftLaneRepair {
        channel_select: u8,
    },
    HardLaneRepair {
        channel_select: u8,
    },
    /// 07h/08h/19h (Table 108): one channel only.
    SoftRepair {
        channel_select: u8,
    },
    HardRepair {
        channel_select: u8,
    },
    HsRepCap {
        channel_select: u8,
    },
    /// 1Ah/1Bh: WIR[12:8] = 1Ch/1Dh selects a vendor-defined group of 8
    /// channels (Table 108 notes 4/5), resolved into `channels` at decode.
    SelfRep {
        channel_select: u8,
        channels: u16,
    },
    SelfRepResults {
        channel_select: u8,
        channels: u16,
    },
    /// 09h/0Ah/0Dh/11h (Table 108): one channel or all (1Fh).
    DwordMisr {
        channel_select: u8,
    },
    AwordMisr {
        channel_select: u8,
    },
    AwordMisrConfig {
        channel_select: u8,
    },
    ReadLfsrCompareSticky {
        channel_select: u8,
    },
    /// 01h/02h (Table 108): one channel or all (1Fh).
    ExtestRx {
        channel_select: u8,
    },
    ExtestTx {
        channel_select: u8,
    },
    /// 14h: one channel or, where supported, all (1Fh).
    ChannelDisable {
        channel_select: u8,
    },
    /// 16h/17h: global (WIR[12:8] don't care).
    WoscRun,
    WoscCount,
}
impl Instruction {
    /// Table 108 / section 13.2.3: global instructions (WIR[12:8] = Xh) act on
    /// every channel; a channel-specific one acts when WIR[12:8] names this
    /// channel or all channels (1Fh). Unselected channels ignore
    /// Capture/Shift/Update.
    pub fn selects(&self, channel: u8) -> bool {
        match *self {
            Instruction::Bypass
            | Instruction::HbmReset
            | Instruction::Temperature
            | Instruction::WoscRun
            | Instruction::WoscCount => true,
            Instruction::ChannelId { channel_select }
            | Instruction::Mbist { channel_select }
            | Instruction::ChannelTemperature { channel_select }
            | Instruction::DeviceId { channel_select }
            | Instruction::EcsErrorLog { channel_select }
            | Instruction::ModeRegisterDumpSet { channel_select }
            | Instruction::SoftLaneRepair { channel_select }
            | Instruction::HardLaneRepair { channel_select }
            | Instruction::SoftRepair { channel_select }
            | Instruction::HardRepair { channel_select }
            | Instruction::HsRepCap { channel_select }
            | Instruction::DwordMisr { channel_select }
            | Instruction::AwordMisr { channel_select }
            | Instruction::AwordMisrConfig { channel_select }
            | Instruction::ReadLfsrCompareSticky { channel_select }
            | Instruction::ExtestRx { channel_select }
            | Instruction::ExtestTx { channel_select }
            | Instruction::ChannelDisable { channel_select } => {
                Self::names(channel_select, channel)
            }
            Instruction::SelfRep { channels, .. }
            | Instruction::SelfRepResults { channels, .. } => channels & (1 << channel) != 0,
        }
    }
    /// WIR[12:8] names `channel` directly or selects all channels (1Fh).
    pub(crate) fn names(channel_select: u8, channel: u8) -> bool {
        channel_select == channel || channel_select == 0x1f
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct TemperatureReading {
    pub celsius: i16,
    pub valid: bool,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SensorReadings {
    /// None means no observation: both TEMP and VALID remain unknown.
    pub global: Option<TemperatureReading>,
    pub by_sid: [Option<TemperatureReading>; 4],
}
impl TemperatureReading {
    fn bits(self) -> Result<u64> {
        let code = u8::try_from(i32::from(self.celsius) + 40)
            .map_err(|_| "temperature cannot be encoded in Tables 121/126 (-40..215 C)")?;
        Ok((u64::from(code) << 1) | u64::from(self.valid))
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum MbistState {
    NotAccessed,
    /// WDR length/fields, engine clock, running status, duration and results
    /// are all vendor specific. No completion or pass result is invented.
    VendorSpecific,
    Terminated {
        at: SimTime,
    },
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DestructiveAccess {
    pub operation: String,
    pub at: SimTime,
    pub instruction: String,
}
/// `DestructiveAccess::instruction` of the device lock a DA test port
/// session leaves (section 13.1); its operation is a stack fact.
pub const DA_ACCESS: &str = "DA test port";
impl DestructiveAccess {
    /// The rule source and the cited fact kind of this access's lock.
    pub(crate) fn lock_rule(&self) -> (&'static str, crate::contracts::FactKey) {
        if self.instruction == DA_ACCESS {
            (
                "JESD238B.01 section 13.1",
                crate::contracts::FactKey::StackFact,
            )
        } else {
            (
                "JESD238B.01 Table 133 note 4",
                crate::contracts::FactKey::TestPortAction,
            )
        }
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct LoopbackViews {
    pub dword: Vec<Logic>,
    pub aword: Vec<Logic>,
    pub sticky: Vec<Logic>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct RowRepairViews {
    pub hs_cap: Vec<Logic>,
    pub progress: [Logic; 2],
    pub results: Vec<Logic>,
    /// Channel masks of 1Ch and 1Dh; None when self repair is not declared.
    pub groups: Option<(u16, u16)>,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChannelIdOutput {
    /// DWORD bidirectional outputs; RDQS/DERR remain in default mode.
    pub requested_high: bool,
    pub drive_high: bool,
    pub deadline: Option<SimTime>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PortState {
    pub reset_asserted: bool,
    /// Table 111's update stage; stays asserted across instruction changes.
    pub hbm_reset: bool,
    pub instruction: Instruction,
    pub wir_value: u16,
    pub wir_known_mask: u16,
    pub serial_out: Logic,
    pub mbist: MbistState,
    /// WRST_n returns the wrapper to BYPASS but does not establish the
    /// functional reset required by Table 133 after a destructive instruction.
    pub reset_required: Option<DestructiveAccess>,
    pub sensors: SensorReadings,
    /// Table 4 geometry; reserved SID values are excluded.
    pub supported_sids: u8,
    device_identity: Vec<Logic>,
    device_id_shift: Vec<Logic>,
    ecs_log: Option<Vec<Logic>>,
    mode_registers: Option<Vec<Logic>>,
    mode_register_shift: Vec<Logic>,
    /// The channel's lane repair shadow (Table 124), set by the core before
    /// each event; None when lane repair is not configured.
    #[serde(default)]
    lane_shadow: Option<Vec<Logic>>,
    #[serde(default)]
    lane_shift: Vec<Logic>,
    /// Row repair views set by the core before each event (None when row
    /// repair is not configured): HS_REP_CAP (Table 130), SR_PROGRESS and
    /// SELF_REP_RESULTS (Tables 131/132), and the 1Ch/1Dh channel groups.
    #[serde(default)]
    row_views: Option<RowRepairViews>,
    #[serde(default)]
    row_shift: Vec<Logic>,
    #[serde(default)]
    hs_cap_shift: Vec<Logic>,
    #[serde(default)]
    self_shift: Vec<Logic>,
    #[serde(default)]
    results_shift: Vec<Logic>,
    /// Loopback views set by the core before each event (None when loopback
    /// is not configured): DWORD/AWORD MISR and sticky (Tables 116/117/123).
    #[serde(default)]
    loopback_views: Option<LoopbackViews>,
    #[serde(default)]
    dword_misr_shift: Vec<Logic>,
    #[serde(default)]
    aword_misr_shift: Vec<Logic>,
    #[serde(default)]
    aword_config_shift: Vec<Logic>,
    #[serde(default)]
    sticky_shift: Vec<Logic>,
    /// Physical bump levels in WBR order, set by the pin layer before each
    /// event (None when EXTEST is not configured; normalized input has no
    /// physical evidence, so its capture is X).
    #[serde(default)]
    boundary_view: Option<Vec<Logic>>,
    #[serde(default)]
    boundary_shift: Vec<Logic>,
    /// CHANNEL_DISABLE (section 13.5.16): the channel ignores EXTEST and
    /// CHANNEL_ID and drives WSO statically LOW.
    #[serde(default)]
    pub disabled: bool,
    #[serde(default)]
    channel_disable_shift: Option<Logic>,
    #[serde(default)]
    wosc_run_shift: Option<Logic>,
    /// WOSC_COUNT capture value (bit 0 VALID, bits 24:1 COUNT), set by the
    /// core before each event; None when WOSC is not configured.
    #[serde(default)]
    wosc_view: Option<Vec<Logic>>,
    #[serde(default)]
    wosc_count_shift: Vec<Logic>,
    /// Whether CHANNEL_DISABLE / its all-channel form are configured.
    #[serde(default)]
    channel_disable_support: Option<bool>,
    ecs_log_shift: Vec<Logic>,
    temperature_shift: u64,
    temperature_known: u64,
    channel_temperature_shift: u64,
    channel_temperature_known: u64,
    select_wir: bool,
    bypass: Logic,
    reset_shift: Logic,
    channel_id_shift: Logic,
    channel_id_enable: bool,
    pub channel_id_output: ChannelIdOutput,
    origin: Option<crate::contracts::FactRef>,
    channel_id_config: Option<crate::config::ChannelIdConfig>,
    /// This wrapper's channel (a = 0). Every channel receives the same port
    /// inputs; WIR[12:8] decides which channels act on them.
    #[serde(default)]
    channel: u8,
}
impl Default for PortState {
    fn default() -> Self {
        Self {
            reset_asserted: false,
            hbm_reset: false,
            instruction: Instruction::Bypass,
            wir_value: 0,
            wir_known_mask: 0x1fff,
            serial_out: Logic::X,
            mbist: MbistState::NotAccessed,
            reset_required: None,
            sensors: SensorReadings::default(),
            supported_sids: 1,
            device_identity: crate::device_id::bits(0, None),
            device_id_shift: vec![Logic::X; 160],
            ecs_log: None,
            mode_registers: None,
            mode_register_shift: vec![Logic::X; 128],
            lane_shadow: None,
            lane_shift: vec![Logic::X; 40],
            row_views: None,
            row_shift: vec![Logic::X; 26],
            hs_cap_shift: vec![Logic::X; 256],
            self_shift: vec![Logic::X; 9],
            results_shift: vec![Logic::X; 8],
            loopback_views: None,
            dword_misr_shift: vec![Logic::X; 320],
            aword_misr_shift: vec![Logic::X; 38],
            aword_config_shift: vec![Logic::X; 8],
            sticky_shift: vec![Logic::X; 99],
            boundary_view: None,
            boundary_shift: vec![Logic::X; crate::boundary::WBR_BITS],
            disabled: false,
            channel_disable_shift: None,
            wosc_run_shift: None,
            wosc_view: None,
            wosc_count_shift: vec![Logic::X; 25],
            channel_disable_support: None,
            ecs_log_shift: vec![Logic::X; 216],
            temperature_shift: 0,
            temperature_known: 0,
            channel_temperature_shift: 0,
            channel_temperature_known: 0,
            select_wir: false,
            bypass: Logic::X,
            reset_shift: Logic::Zero,
            channel_id_shift: Logic::X,
            channel_id_enable: false,
            channel_id_output: ChannelIdOutput::default(),
            channel_id_config: None,
            origin: None,
            channel: 0,
        }
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PortReport {
    pub event: PortEvent,
    pub state: PortState,
    pub destructive: bool,
    pub functional_reset: Option<bool>,
    pub source: String,
    pub ac_timing_checked: bool,
    #[serde(default)]
    pub initialization_timing_checked: bool,
}
impl PortState {
    /// The physical WSO is the current head after capture/shift, not the
    /// logical previous bit returned by a ShiftWR event (Figure 106).
    pub(crate) fn serial_head(&self) -> Logic {
        // Section 13.5.16: a disabled channel drives WSO statically LOW.
        if self.disabled {
            return Logic::Zero;
        }
        if self.select_wir {
            return if self.wir_known_mask & 1 == 0 {
                Logic::X
            } else if self.wir_value & 1 == 0 {
                Logic::Zero
            } else {
                Logic::One
            };
        }
        match self.instruction {
            Instruction::Bypass => self.bypass,
            Instruction::HbmReset => self.reset_shift,
            Instruction::ChannelId { .. } => self.channel_id_shift,
            Instruction::Mbist { .. } => Logic::X,
            Instruction::DeviceId { .. } => self.device_id_shift[0],
            Instruction::ModeRegisterDumpSet { .. } => self.mode_register_shift[0],
            Instruction::SoftLaneRepair { .. } | Instruction::HardLaneRepair { .. } => {
                self.lane_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::EcsErrorLog { .. } => self.ecs_log_shift[0],
            // Write-only WDRs shift out their content (section 13.3.2).
            Instruction::SoftRepair { .. } | Instruction::HardRepair { .. } => {
                self.row_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::HsRepCap { .. } => self.hs_cap_shift.first().copied().unwrap_or(Logic::X),
            Instruction::SelfRep { .. } => self.self_shift.first().copied().unwrap_or(Logic::X),
            Instruction::SelfRepResults { .. } => {
                self.results_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::DwordMisr { .. } => {
                self.dword_misr_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::AwordMisr { .. } => {
                self.aword_misr_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::AwordMisrConfig { .. } => {
                self.aword_config_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::ReadLfsrCompareSticky { .. } => {
                self.sticky_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::ExtestRx { .. } | Instruction::ExtestTx { .. } => {
                self.boundary_shift.first().copied().unwrap_or(Logic::X)
            }
            Instruction::ChannelDisable { .. } => self.channel_disable_shift.unwrap_or(Logic::X),
            Instruction::WoscRun => self.wosc_run_shift.unwrap_or(Logic::X),
            Instruction::WoscCount => self.wosc_count_shift.first().copied().unwrap_or(Logic::X),
            Instruction::Temperature => {
                if self.temperature_known & 1 == 0 {
                    Logic::X
                } else if self.temperature_shift & 1 == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                }
            }
            Instruction::ChannelTemperature { .. } => {
                if self.channel_temperature_known & 1 == 0 {
                    Logic::X
                } else if self.channel_temperature_shift & 1 == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                }
            }
        }
    }
    pub(crate) fn configured(
        supported_sids: u8,
        density: u8,
        identity: Option<&crate::device_id::DeviceIdentity>,
    ) -> Self {
        Self {
            supported_sids,
            device_identity: crate::device_id::bits(density, identity),
            ..Self::default()
        }
    }
    pub fn channel(&self) -> u8 {
        self.channel
    }
    /// This wrapper's channel; alone, it is the only available channel.
    pub(crate) fn set_channel(&mut self, channel: u8) {
        self.channel = channel;
        if channel < 16 {
            self.set_channel_available(1 << channel);
        }
    }
    /// DEVICE_ID CHANNEL_AVAILABLE (Table 120, bit 8 = channel a .. bit 23
    /// = p): the stack's topology, not the CHANNEL_DISABLE state.
    pub(crate) fn set_channel_available(&mut self, mask: u16) {
        crate::device_id::set_channel_available(&mut self.device_identity, mask);
    }
    /// Whether the active instruction acts on this wrapper's channel. A
    /// disabled channel ignores EXTEST and CHANNEL_ID (section 13.5.16).
    pub fn selected(&self) -> bool {
        if self.disabled
            && matches!(
                self.instruction,
                Instruction::ExtestRx { .. }
                    | Instruction::ExtestTx { .. }
                    | Instruction::ChannelId { .. }
            )
        {
            return false;
        }
        self.instruction.selects(self.channel)
    }
    pub(crate) fn set_mode_registers(&mut self, bits: Vec<Logic>) {
        self.mode_registers = Some(bits);
    }
    pub(crate) fn shifted_mode_registers(&self) -> &[Logic] {
        &self.mode_register_shift
    }
    pub(crate) fn set_lane_shadow(&mut self, bits: Vec<Logic>) {
        self.lane_shadow = Some(bits);
    }
    pub(crate) fn shifted_lanes(&self) -> &[Logic] {
        &self.lane_shift
    }
    pub(crate) fn set_row_views(&mut self, views: RowRepairViews) {
        self.row_views = Some(views);
    }
    pub(crate) fn shifted_rows(&self) -> &[Logic] {
        &self.row_shift
    }
    pub(crate) fn shifted_self_repair(&self) -> &[Logic] {
        &self.self_shift
    }
    pub(crate) fn set_loopback_views(&mut self, views: LoopbackViews) {
        self.loopback_views = Some(views);
    }
    pub(crate) fn shifted_dword_misr(&self) -> &[Logic] {
        &self.dword_misr_shift
    }
    pub(crate) fn shifted_aword_config(&self) -> &[Logic] {
        &self.aword_config_shift
    }
    pub(crate) fn set_wosc_view(&mut self, view: Vec<Logic>) {
        self.wosc_view = Some(view);
    }
    pub(crate) fn set_channel_disable_support(&mut self, all_channels: Option<bool>) {
        self.channel_disable_support = all_channels;
    }
    pub(crate) fn shifted_channel_disable(&self) -> Option<Logic> {
        self.channel_disable_shift
    }
    pub(crate) fn shifted_wosc_run(&self) -> Option<Logic> {
        self.wosc_run_shift
    }
    pub(crate) fn set_boundary_view(&mut self, view: Vec<Logic>) {
        self.boundary_view = Some(view);
    }
    /// A bump that changed inside the tHEXT window of the last capture: its
    /// captured bit is not certified.
    pub(crate) fn invalidate_boundary_bits(&mut self, bits: &[usize]) {
        for &bit in bits {
            if let Some(value) = self.boundary_shift.get_mut(bit) {
                *value = Logic::X;
            }
        }
    }
    /// The WBR shift stage; under EXTEST_TX it drives the bumps (there is
    /// no update stage, section 13.5.2).
    pub fn boundary_bits(&self) -> &[Logic] {
        &self.boundary_shift
    }
    pub(crate) fn set_ecs_log(&mut self, bits: Vec<Logic>) {
        self.ecs_log = Some(bits);
    }
    pub(crate) fn captured_ecs_valid(&self) -> [bool; 8] {
        std::array::from_fn(|i| self.ecs_log_shift[i * 27] == Logic::One)
    }
    pub(crate) fn configure_channel_id(&mut self, config: Option<crate::config::ChannelIdConfig>) {
        self.channel_id_config = config;
    }
    pub(crate) fn confirm_channel_id_output(&mut self, at: SimTime) -> bool {
        let output = &mut self.channel_id_output;
        if output.deadline != Some(at) {
            return false;
        }
        output.drive_high = output.requested_high;
        output.deadline = None;
        true
    }
    pub fn wrapper_reset(&mut self, at: SimTime) {
        let config = self.channel_id_config.clone();
        let ecs_log = self.ecs_log.clone();
        let mode_registers = self.mode_registers.clone();
        let sensors = self.sensors.clone();
        let supported_sids = self.supported_sids;
        let identity = self.device_identity.clone();
        let required = self.reset_required.clone();
        let channel = self.channel;
        // Section 13.3.4: WRST_n leaves the SOFT_REPAIR/HARD_REPAIR register
        // content unchanged.
        let row_shift = self.row_shift.clone();
        // Section 13.5.16: WRST_n alone does not re-enable a channel.
        let disabled = self.disabled;
        // Section 13.3.4: the AWORD MISR is disabled by clearing bit 2.
        let mut aword_config = self.aword_config_shift.clone();
        if let Some(bit) = aword_config.get_mut(2) {
            *bit = Logic::Zero;
        }
        let mbist = if self.mbist == MbistState::VendorSpecific {
            MbistState::Terminated { at }
        } else {
            self.mbist.clone()
        };
        *self = Self::default();
        self.channel_id_config = config;
        self.ecs_log = ecs_log;
        self.mode_registers = mode_registers;
        self.reset_asserted = true;
        self.reset_required = required;
        self.mbist = mbist;
        self.sensors = sensors;
        self.supported_sids = supported_sids;
        self.device_identity = identity;
        self.channel = channel;
        self.row_shift = row_shift;
        self.aword_config_shift = aword_config;
        self.disabled = disabled;
    }
    pub(crate) fn functional_reset(&mut self, at: SimTime) {
        self.wrapper_reset(at);
        self.reset_required = None;
    }
    fn select(&mut self, select: bool, active: bool) -> std::result::Result<(), PortViolation> {
        if self.select_wir != select && active {
            return Err(PortViolation::needs(
                "SelectWIR inactive transition",
                "JESD238B.01 Figure 100",
                "SelectWIR must change with CaptureWR/ShiftWR/UpdateWR inactive; JESD238B.01 Figure 100",
            ));
        }
        self.select_wir = select;
        Ok(())
    }
    /// The physical receiver already checks SelectWIR's asynchronous change
    /// against inactive controls. Its next sample need not be an idle cycle.
    pub(crate) fn confirm_sampled_select(&mut self, event: &PortEvent) {
        if let PortEvent::Rising { select_wir, .. } = event {
            self.select_wir = *select_wir;
        }
    }
    /// Atomic control event. Indeterminate or unimplemented defined instructions
    /// are rejected before altering the active instruction. RFU selects BYPASS.
    pub fn apply(&mut self, at: SimTime, id: &str, event: &PortEvent) -> Result<PortReport> {
        let report = self.prepare(at, id, event).map_err(|e| e.detail)?;
        *self = report.state.clone();
        Ok(report)
    }
    pub(crate) fn bind_evidence(&mut self, reference: crate::contracts::FactRef) {
        self.origin = Some(reference);
    }
    pub(crate) fn evidence_ref(&self) -> crate::contracts::FactRef {
        self.origin
            .clone()
            .unwrap_or_else(|| crate::contracts::FactRef {
                operation: "$configuration".into(),
                fact: crate::contracts::FactKey::Configuration,
            })
    }
    pub(crate) fn prepare(
        &self,
        at: SimTime,
        id: &str,
        event: &PortEvent,
    ) -> std::result::Result<PortReport, PortViolation> {
        let mut next = self.clone();
        let mut destructive = false;
        let own = self.channel;
        let chosen = |channel: u8| Instruction::names(channel, own);
        match *event {
            PortEvent::Sensors { ref readings } => {
                for reading in readings
                    .global
                    .iter()
                    .chain(readings.by_sid.iter().flatten())
                {
                    reading.bits().map_err(|e| {
                        PortViolation::needs(
                            "sensor temperature encoding",
                            "JESD238B.01 Tables 121/126",
                            e,
                        )
                    })?;
                }
                for (sid, reading) in readings.by_sid.iter().enumerate() {
                    if reading.is_some() && next.supported_sids & (1 << sid) == 0 {
                        return Err(PortViolation::needs(
                            "sensor SID",
                            "JESD238B.01 Table 4",
                            "sensor reading for unsupported SID; JESD238B.01 Table 4",
                        ));
                    }
                }
                next.sensors = readings.clone();
            }
            PortEvent::Reset => next.wrapper_reset(at),
            PortEvent::ReleaseReset => next.reset_asserted = false,
            PortEvent::Rising { .. } | PortEvent::Falling { .. } if next.reset_asserted => {}
            PortEvent::Rising {
                select_wir,
                capture,
                shift,
                input,
            } => {
                next.select(select_wir, capture || shift)?;
                if capture && shift {
                    return Err(PortViolation::unsupported(
                        "simultaneous wrapper controls",
                        "IEEE1500 event input contract; JESD238B.01 Figure 100",
                        "simultaneous CaptureWR and ShiftWR are not supported",
                    ));
                }
                if select_wir {
                    // Section 13.4: CaptureWR has no effect on the WIR.
                    if shift {
                        next.serial_out = if next.wir_known_mask & 1 == 0 {
                            Logic::X
                        } else if next.wir_value & 1 == 0 {
                            Logic::Zero
                        } else {
                            Logic::One
                        };
                        next.wir_value >>= 1;
                        next.wir_known_mask >>= 1;
                        if let Some(bit) = input.known() {
                            next.wir_value |= u16::from(bit) << 12;
                            next.wir_known_mask |= 1 << 12;
                        }
                    }
                } else {
                    match next.instruction {
                        Instruction::Bypass if shift => {
                            next.serial_out = next.bypass;
                            next.bypass = if input.known().is_some() {
                                input
                            } else {
                                Logic::X
                            };
                        }
                        Instruction::ChannelId { channel_select }
                            if shift && chosen(channel_select) && !next.disabled =>
                        {
                            // Section 13.3.2: a write-only WDR shifts out
                            // its content (Table 118 has no capture).
                            next.serial_out = next.channel_id_shift;
                            next.channel_id_shift = if input.known().is_some() {
                                input
                            } else {
                                Logic::X
                            };
                        }
                        Instruction::HbmReset if shift => {
                            next.serial_out = next.reset_shift;
                            next.reset_shift = if input.known().is_some() {
                                input
                            } else {
                                Logic::X
                            };
                        }
                        Instruction::Mbist { channel_select } if chosen(channel_select) => {
                            if capture || shift {
                                next.serial_out = Logic::X;
                            }
                        }
                        Instruction::ModeRegisterDumpSet { channel_select }
                            if chosen(channel_select) =>
                        {
                            if capture {
                                next.mode_register_shift =
                                    next.mode_registers.clone().ok_or_else(|| {
                                        PortViolation::unsupported(
                                            "mode-register port configuration",
                                            "JESD238B.01 section 13.5.13; Table 134",
                                            "MODE_REGISTER_DUMP_SET not configured",
                                        )
                                    })?;
                            } else if shift {
                                next.serial_out = next.mode_register_shift.remove(0);
                                next.mode_register_shift.push(if input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::SoftLaneRepair { channel_select }
                        | Instruction::HardLaneRepair { channel_select }
                            if chosen(channel_select) =>
                        {
                            // CaptureWR loads the shadow, not the fuses
                            // (section 13.5.15); ShiftWR is LSB first.
                            if capture {
                                next.lane_shift = next.lane_shadow.clone().ok_or_else(|| {
                                    PortViolation::unsupported(
                                        "lane repair configuration",
                                        "JESD238B.01 section 13.5.15; Table 134",
                                        "lane repair requires declared tSLREP/tHLREP",
                                    )
                                })?;
                            } else if shift {
                                if next.lane_shift.len() != 40 {
                                    next.lane_shift = vec![Logic::X; 40];
                                }
                                next.serial_out = next.lane_shift.remove(0);
                                next.lane_shift.push(if input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::SoftRepair { channel_select }
                        | Instruction::HardRepair { channel_select }
                            if chosen(channel_select) =>
                        {
                            // CaptureWR has no effect (sections 13.5.5/6).
                            if shift {
                                if next.row_shift.len() != 26 {
                                    next.row_shift = vec![Logic::X; 26];
                                }
                                next.serial_out = next.row_shift.remove(0);
                                next.row_shift.push(if input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::HsRepCap { channel_select } if chosen(channel_select) => {
                            if capture {
                                next.hs_cap_shift = next
                                    .row_views
                                    .as_ref()
                                    .map(|v| v.hs_cap.clone())
                                    .ok_or_else(|| {
                                        PortViolation::unsupported(
                                            "row repair configuration",
                                            "JESD238B.01 section 13.5.20",
                                            "HS_REP_CAP requires declared row repair support",
                                        )
                                    })?;
                            } else if shift {
                                if next.hs_cap_shift.len() != 256 {
                                    next.hs_cap_shift = vec![Logic::X; 256];
                                }
                                next.serial_out = next.hs_cap_shift.remove(0);
                                next.hs_cap_shift.push(Logic::X); // Read-only (§13.3.1).
                            }
                        }
                        Instruction::SelfRep { .. } if next.instruction.selects(own) => {
                            if next.self_shift.len() != 9 {
                                next.self_shift = vec![Logic::X; 9];
                            }
                            if capture {
                                // Only SR_PROGRESS is captured (section 13.5.21).
                                let progress =
                                    next.row_views.as_ref().map(|v| v.progress).ok_or_else(
                                        || {
                                            PortViolation::unsupported(
                                                "row repair configuration",
                                                "JESD238B.01 section 13.5.21",
                                                "SELF_REP requires declared self repair support",
                                            )
                                        },
                                    )?;
                                next.self_shift[0] = progress[0];
                                next.self_shift[1] = progress[1];
                            } else if shift {
                                next.serial_out = next.self_shift.remove(0);
                                next.self_shift.push(if input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::SelfRepResults { .. } if next.instruction.selects(own) => {
                            if capture {
                                next.results_shift = next
                                    .row_views
                                    .as_ref()
                                    .map(|v| v.results.clone())
                                    .ok_or_else(|| {
                                        PortViolation::unsupported(
                                            "row repair configuration",
                                            "JESD238B.01 section 13.5.21",
                                            "SELF_REP_RESULTS requires declared self repair support",
                                        )
                                    })?;
                            } else if shift {
                                if next.results_shift.len() != 8 {
                                    next.results_shift = vec![Logic::X; 8];
                                }
                                next.serial_out = next.results_shift.remove(0);
                                next.results_shift.push(Logic::X); // Read-only (§13.3.1).
                            }
                        }
                        Instruction::DwordMisr { channel_select }
                        | Instruction::AwordMisr { channel_select }
                        | Instruction::ReadLfsrCompareSticky { channel_select }
                            if chosen(channel_select) =>
                        {
                            let (width, writable) = match next.instruction {
                                Instruction::DwordMisr { .. } => (320, true),
                                Instruction::AwordMisr { .. } => (38, false),
                                _ => (99, false),
                            };
                            let views = next.loopback_views.clone().ok_or_else(|| {
                                PortViolation::unsupported(
                                    "loopback configuration",
                                    "JESD238B.01 sections 13.5.7/13.5.8/13.5.14; Table 134",
                                    "loopback test modes require declared tSMISR/tCMISR",
                                )
                            })?;
                            let register = match next.instruction {
                                Instruction::DwordMisr { .. } => &mut next.dword_misr_shift,
                                Instruction::AwordMisr { .. } => &mut next.aword_misr_shift,
                                _ => &mut next.sticky_shift,
                            };
                            if capture {
                                *register = match next.instruction {
                                    Instruction::DwordMisr { .. } => views.dword,
                                    Instruction::AwordMisr { .. } => views.aword,
                                    _ => views.sticky,
                                };
                            } else if shift {
                                if register.len() != width {
                                    *register = vec![Logic::X; width];
                                }
                                next.serial_out = register.remove(0);
                                // Read-only fields discard WSI (section 13.3.1).
                                register.push(if writable && input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::ExtestRx { channel_select }
                        | Instruction::ExtestTx { channel_select }
                            if chosen(channel_select) && !next.disabled =>
                        {
                            let rx = matches!(next.instruction, Instruction::ExtestRx { .. });
                            if next.boundary_shift.len() != crate::boundary::WBR_BITS {
                                next.boundary_shift = vec![Logic::X; crate::boundary::WBR_BITS];
                            }
                            // RX samples the bumps; TX CaptureWR has no
                            // effect (section 13.5.2).
                            if capture && rx {
                                next.boundary_shift = next
                                    .boundary_view
                                    .clone()
                                    .unwrap_or_else(|| vec![Logic::X; crate::boundary::WBR_BITS]);
                            } else if shift {
                                next.serial_out = next.boundary_shift.remove(0);
                                // RX is read-only and ignores WSI (Table 108,
                                // section 13.3.1).
                                next.boundary_shift.push(if !rx && input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::ChannelDisable { channel_select }
                            if chosen(channel_select) =>
                        {
                            // Write-only 1-bit WDR (Table 125).
                            if shift {
                                next.serial_out = next.channel_disable_shift.unwrap_or(Logic::X);
                                next.channel_disable_shift = Some(if input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::WoscRun => {
                            if shift {
                                next.serial_out = next.wosc_run_shift.unwrap_or(Logic::X);
                                next.wosc_run_shift = Some(if input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::WoscCount => {
                            if capture {
                                next.wosc_count_shift =
                                    next.wosc_view.clone().ok_or_else(|| {
                                        PortViolation::unsupported(
                                            "WOSC configuration",
                                            "JESD238B.01 section 13.5.18",
                                            "WOSC requires declared oscillator support",
                                        )
                                    })?;
                            } else if shift {
                                if next.wosc_count_shift.len() != 25 {
                                    next.wosc_count_shift = vec![Logic::X; 25];
                                }
                                next.serial_out = next.wosc_count_shift.remove(0);
                                next.wosc_count_shift.push(Logic::X); // Read-only (§13.3.1).
                            }
                        }
                        Instruction::AwordMisrConfig { channel_select }
                            if chosen(channel_select) =>
                        {
                            // Write-only (Table 119): Capture has no effect.
                            if shift {
                                if next.aword_config_shift.len() != 8 {
                                    next.aword_config_shift = vec![Logic::X; 8];
                                }
                                next.serial_out = next.aword_config_shift.remove(0);
                                next.aword_config_shift.push(if input.known().is_some() {
                                    input
                                } else {
                                    Logic::X
                                });
                            }
                        }
                        Instruction::EcsErrorLog { channel_select } if chosen(channel_select) => {
                            if capture {
                                next.ecs_log_shift = next.ecs_log.clone().ok_or_else(|| {
                                    PortViolation::unsupported(
                                        "ECS log support",
                                        "JESD238B.01 section 13.5.19",
                                        "ECS_ERROR_LOG not enabled",
                                    )
                                })?;
                            } else if shift {
                                next.serial_out = next.ecs_log_shift.remove(0);
                                next.ecs_log_shift.push(Logic::X); // Read-only: WSI is ignored (§13.3.1).
                            }
                        }
                        Instruction::DeviceId { channel_select } if chosen(channel_select) => {
                            if capture {
                                next.device_id_shift.clone_from(&next.device_identity);
                            } else if shift {
                                next.serial_out = next.device_id_shift.remove(0);
                                next.device_id_shift.push(Logic::X); // Read-only: WSI is ignored (§13.3.1).
                            }
                        }
                        Instruction::Temperature | Instruction::ChannelTemperature { .. }
                            if next.instruction.selects(own) =>
                        {
                            let width = if next.instruction == Instruction::Temperature {
                                9
                            } else {
                                36
                            };
                            let (value, known) = if width == 9 {
                                (&mut next.temperature_shift, &mut next.temperature_known)
                            } else {
                                (
                                    &mut next.channel_temperature_shift,
                                    &mut next.channel_temperature_known,
                                )
                            };
                            if capture {
                                *value = 0;
                                *known = 0;
                                for sid in 0..(width / 9) {
                                    let reading = if width == 9 {
                                        next.sensors.global
                                    } else {
                                        next.sensors.by_sid[sid]
                                    };
                                    let unsupported =
                                        width == 36 && next.supported_sids & (1 << sid) == 0;
                                    if unsupported || reading.is_some() {
                                        *value |= reading
                                            .map(TemperatureReading::bits)
                                            .transpose()
                                            .map_err(|e| {
                                                PortViolation::needs(
                                                    "sensor temperature encoding",
                                                    "JESD238B.01 Tables 121/126",
                                                    e,
                                                )
                                            })?
                                            .unwrap_or(0)
                                            << (9 * sid);
                                        *known |= 0x1ff << (9 * sid);
                                    }
                                }
                            } else if shift {
                                next.serial_out = if *known & 1 == 0 {
                                    Logic::X
                                } else if *value & 1 == 0 {
                                    Logic::Zero
                                } else {
                                    Logic::One
                                };
                                *value >>= 1;
                                *known >>= 1;
                                // Read-only fields discard serial input (§13.3.1).
                            }
                        }
                        _ => {}
                    }
                }
            }
            PortEvent::Falling { select_wir, update } => {
                next.select(select_wir, update)?;
                if update && select_wir {
                    if next.wir_known_mask & 0xff != 0xff {
                        return Err(PortViolation::unknown(
                            "WIR opcode evidence",
                            "JESD238B.01 section 13.4; Table 108",
                            "IEEE1500 instruction is indeterminate: WIR contains unknown bits",
                        ));
                    }
                    let opcode = next.wir_value as u8;
                    let channel = (next.wir_value >> 8) as u8;
                    if matches!(
                        opcode,
                        1 | 2
                            | 6
                            | 7
                            | 8
                            | 9
                            | 0x0a
                            | 0x0b
                            | 0x14
                            | 0x0d
                            | 0x0e
                            | 0x10
                            | 0x11
                            | 0x12
                            | 0x13
                            | 0x15
                            | 0x18
                            | 0x19
                            | 0x1a
                            | 0x1b
                    ) && next.wir_known_mask & 0x1f00 != 0x1f00
                    {
                        return Err(PortViolation::unknown(
                            "WIR channel evidence",
                            "JESD238B.01 Table 108",
                            "IEEE1500 channel selection is indeterminate; JESD238B.01 Table 108",
                        ));
                    }
                    next.instruction = match opcode {
                        0 => Instruction::Bypass,
                        5 => Instruction::HbmReset,
                        0x0b if channel <= 0x0f || channel == 0x1f => {
                            if chosen(channel) && !next.disabled && next.channel_id_config.is_none()
                            {
                                return Err(PortViolation::unsupported(
                                    "CHANNEL_ID output timing",
                                    "JESD238B.01 Tables 118/134",
                                    "CHANNEL_ID needs declared tOVCHN/tOZCHN; Tables 118/134",
                                ));
                            }
                            Instruction::ChannelId {
                                channel_select: channel,
                            }
                        }
                        0x0b => {
                            return Err(PortViolation::needs(
                                "CHANNEL_ID channel selection",
                                "JESD238B.01 Tables 107/108",
                                "reserved CHANNEL_ID selection; Tables 107/108",
                            ));
                        }
                        0x10 if channel <= 0x0f || channel == 0x1f => {
                            if chosen(channel) && next.mode_registers.is_none() {
                                return Err(PortViolation::unsupported(
                                    "mode-register port timing",
                                    "JESD238B.01 section 13.5.13; Table 134",
                                    "MODE_REGISTER_DUMP_SET requires explicit tUPDMRS",
                                ));
                            }
                            Instruction::ModeRegisterDumpSet {
                                channel_select: channel,
                            }
                        }
                        0x10 => {
                            return Err(PortViolation::needs(
                                "mode-register channel selection",
                                "JESD238B.01 Table 108",
                                "reserved MODE_REGISTER_DUMP_SET selection; Table 108",
                            ));
                        }
                        // Table 108: ECS_ERROR_LOG selects one channel only;
                        // 1Fh is reserved for it.
                        0x18 if channel <= 0x0f => {
                            if chosen(channel) && next.ecs_log.is_none() {
                                return Err(PortViolation::unsupported(
                                    "ECS log support",
                                    "JESD238B.01 section 13.5.19",
                                    "ECS_ERROR_LOG requires ECS support",
                                ));
                            }
                            Instruction::EcsErrorLog {
                                channel_select: channel,
                            }
                        }
                        0x18 => {
                            return Err(PortViolation::needs(
                                "ECS log channel selection",
                                "JESD238B.01 Table 108",
                                "reserved ECS_ERROR_LOG channel selection; Table 108",
                            ));
                        }
                        0x0f => Instruction::Temperature,
                        0x0e if channel <= 0x0f || channel == 0x1f => Instruction::DeviceId {
                            channel_select: channel,
                        },
                        0x0e => {
                            return Err(PortViolation::needs(
                                "DEVICE_ID channel selection",
                                "JESD238B.01 Tables 107/108",
                                "reserved DEVICE_ID channel selection; JESD238B.01 Tables 107/108",
                            ));
                        }
                        0x15 if channel <= 0x0f || channel == 0x1f => {
                            Instruction::ChannelTemperature {
                                channel_select: channel,
                            }
                        }
                        0x15 => {
                            return Err(PortViolation::needs(
                                "temperature channel selection",
                                "JESD238B.01 Tables 107/108",
                                "reserved CHANNEL_TEMPERATURE channel selection; JESD238B.01 Tables 107/108",
                            ));
                        }
                        0x12 | 0x13 if channel <= 0x0f => {
                            if chosen(channel) && next.lane_shadow.is_none() {
                                return Err(PortViolation::unsupported(
                                    "lane repair configuration",
                                    "JESD238B.01 section 13.5.15; Table 134",
                                    "lane repair requires declared tSLREP/tHLREP",
                                ));
                            }
                            if opcode == 0x12 {
                                Instruction::SoftLaneRepair {
                                    channel_select: channel,
                                }
                            } else {
                                Instruction::HardLaneRepair {
                                    channel_select: channel,
                                }
                            }
                        }
                        0x12 | 0x13 => {
                            return Err(PortViolation::needs(
                                "lane repair channel selection",
                                "JESD238B.01 Table 108",
                                "lane repair selects one channel (00h-0Fh); 1Fh is reserved; Table 108",
                            ));
                        }
                        0x14 if channel <= 0x0f || channel == 0x1f => {
                            match next.channel_disable_support {
                                None if chosen(channel) => {
                                    return Err(PortViolation::unsupported(
                                        "CHANNEL_DISABLE configuration",
                                        "JESD238B.01 section 13.5.16",
                                        "CHANNEL_DISABLE requires declared support",
                                    ));
                                }
                                Some(false) if channel == 0x1f => {
                                    return Err(PortViolation::unsupported(
                                        "all-channel CHANNEL_DISABLE",
                                        "JESD238B.01 Table 108; section 13.5.16",
                                        "the all-channel CHANNEL_DISABLE form is optional and not declared",
                                    ));
                                }
                                _ => {}
                            }
                            Instruction::ChannelDisable {
                                channel_select: channel,
                            }
                        }
                        0x14 => {
                            return Err(PortViolation::needs(
                                "CHANNEL_DISABLE channel selection",
                                "JESD238B.01 Table 108",
                                "CHANNEL_DISABLE selects one channel (00h-0Fh) or all (1Fh)",
                            ));
                        }
                        0x16 | 0x17 => {
                            if next.wosc_view.is_none() {
                                return Err(PortViolation::unsupported(
                                    "WOSC configuration",
                                    "JESD238B.01 section 13.5.18",
                                    "WOSC requires declared oscillator support",
                                ));
                            }
                            if opcode == 0x16 {
                                Instruction::WoscRun
                            } else {
                                Instruction::WoscCount
                            }
                        }
                        1 | 2 if channel <= 0x0f || channel == 0x1f => {
                            if chosen(channel) && !next.disabled && next.boundary_view.is_none() {
                                return Err(PortViolation::unsupported(
                                    "EXTEST configuration",
                                    "JESD238B.01 section 13.5.2; Table 134",
                                    "EXTEST requires a declared tOVEXT",
                                ));
                            }
                            if opcode == 1 {
                                Instruction::ExtestRx {
                                    channel_select: channel,
                                }
                            } else {
                                Instruction::ExtestTx {
                                    channel_select: channel,
                                }
                            }
                        }
                        1 | 2 => {
                            return Err(PortViolation::needs(
                                "EXTEST channel selection",
                                "JESD238B.01 Table 108",
                                "EXTEST selects one channel (00h-0Fh) or all (1Fh); Table 108",
                            ));
                        }
                        9 | 0x0a | 0x0d | 0x11 if channel <= 0x0f || channel == 0x1f => {
                            if chosen(channel) && next.loopback_views.is_none() {
                                return Err(PortViolation::unsupported(
                                    "loopback configuration",
                                    "JESD238B.01 sections 6.8/13.5.7/13.5.8/13.5.10/13.5.14; Table 134",
                                    "loopback test modes require declared tSMISR/tCMISR",
                                ));
                            }
                            let channel_select = channel;
                            match opcode {
                                9 => Instruction::DwordMisr { channel_select },
                                0x0a => Instruction::AwordMisr { channel_select },
                                0x0d => Instruction::AwordMisrConfig { channel_select },
                                _ => Instruction::ReadLfsrCompareSticky { channel_select },
                            }
                        }
                        9 | 0x0a | 0x0d | 0x11 => {
                            return Err(PortViolation::needs(
                                "loopback channel selection",
                                "JESD238B.01 Table 108",
                                "MISR instructions select one channel (00h-0Fh) or all (1Fh); Table 108",
                            ));
                        }
                        7 | 8 | 0x19 if channel <= 0x0f => {
                            if chosen(channel) && next.row_views.is_none() {
                                return Err(PortViolation::unsupported(
                                    "row repair configuration",
                                    "JESD238B.01 sections 13.5.5/13.5.6/13.5.20; Table 134",
                                    "row repair requires declared tSREP/tHREP",
                                ));
                            }
                            match opcode {
                                7 => Instruction::SoftRepair {
                                    channel_select: channel,
                                },
                                8 => Instruction::HardRepair {
                                    channel_select: channel,
                                },
                                _ => Instruction::HsRepCap {
                                    channel_select: channel,
                                },
                            }
                        }
                        7 | 8 | 0x19 => {
                            return Err(PortViolation::needs(
                                "row repair channel selection",
                                "JESD238B.01 Table 108",
                                "SOFT_REPAIR/HARD_REPAIR/HS_REP_CAP select one channel (00h-0Fh); Table 108",
                            ));
                        }
                        0x1a | 0x1b if matches!(channel, 0x1c | 0x1d) => {
                            // The groups are vendor specific: without them no
                            // wrapper can tell whether it is selected.
                            let Some((c, d)) = next.row_views.as_ref().and_then(|v| v.groups)
                            else {
                                return Err(PortViolation::unsupported(
                                    "self repair channel groups",
                                    "JESD238B.01 Table 108 notes 4/5; section 6.12",
                                    "SELF_REP/SELF_REP_RESULTS need the declared 1Ch/1Dh channel groups",
                                ));
                            };
                            let channels = if channel == 0x1c { c } else { d };
                            if opcode == 0x1a {
                                Instruction::SelfRep {
                                    channel_select: channel,
                                    channels,
                                }
                            } else {
                                Instruction::SelfRepResults {
                                    channel_select: channel,
                                    channels,
                                }
                            }
                        }
                        0x1a | 0x1b => {
                            return Err(PortViolation::needs(
                                "self repair channel selection",
                                "JESD238B.01 Table 108 notes 4/5",
                                "SELF_REP/SELF_REP_RESULTS select 1Ch or 1Dh; Table 108",
                            ));
                        }
                        // Table 108 note 1: unsupported standard encodings
                        // select BYPASS. Vendor-defined codes remain unknown.
                        3 | 4 | 0x0c | 0x1c..=0x3f => Instruction::Bypass,
                        6 if channel <= 0x0f || channel == 0x1f => Instruction::Mbist {
                            channel_select: channel,
                        },
                        6 => {
                            return Err(PortViolation::needs(
                                "MBIST channel selection",
                                "JESD238B.01 Tables 107/108",
                                "reserved MBIST channel selection; JESD238B.01 Tables 107/108",
                            ));
                        }
                        _ => {
                            return Err(PortViolation::unsupported(
                                "IEEE1500 instruction coverage",
                                "JESD238B.01 Table 108; project modeled instruction scope",
                                format!(
                                    "IEEE1500 opcode {opcode:02x} is not implemented; JESD238B.01 Table 108"
                                ),
                            ));
                        }
                    };
                    // Only selected channels are affected; selecting another or
                    // an unavailable channel has no effect here (section 13.2.3).
                    // Table 133 third group: interface state and core
                    // memory content are not defined; a reset follows.
                    let destructive_name = match next.instruction {
                        Instruction::Mbist { .. } => Some("MBIST"),
                        Instruction::ChannelId { .. } => Some("CHANNEL_ID"),
                        Instruction::HardLaneRepair { .. } => Some("HARD_LANE_REPAIR"),
                        Instruction::HardRepair { .. } => Some("HARD_REPAIR"),
                        Instruction::SelfRep { .. } => Some("SELF_REP"),
                        Instruction::ExtestRx { .. } => Some("EXTEST_RX"),
                        Instruction::ExtestTx { .. } => Some("EXTEST_TX"),
                        Instruction::ChannelDisable { .. } => Some("CHANNEL_DISABLE"),
                        _ => None,
                    };
                    if let Some(name) = destructive_name
                        && next.selected()
                    {
                        destructive = true;
                        if matches!(next.instruction, Instruction::Mbist { .. }) {
                            next.mbist = MbistState::VendorSpecific;
                        }
                        next.reset_required = Some(DestructiveAccess {
                            operation: id.into(),
                            at,
                            instruction: name.into(),
                        });
                    }
                } else if update
                    && matches!(next.instruction, Instruction::ChannelId { .. })
                    && next.selected()
                {
                    next.channel_id_enable = next.channel_id_shift.known().ok_or_else(|| {
                        PortViolation::unknown(
                            "CHANNEL_ID WDR evidence",
                            "JESD238B.01 Table 118",
                            "CHANNEL_ID enable bit unknown; Table 118",
                        )
                    })?;
                } else if update && next.instruction == Instruction::HbmReset {
                    next.hbm_reset = next.reset_shift.known().ok_or_else(|| PortViolation::unknown("HBM_RESET WDR evidence", "JESD238B.01 Tables 111/112", "HBM_RESET update is indeterminate: WDR bit unknown; JESD238B.01 Table 111"))?;
                } else if update
                    && matches!(next.instruction, Instruction::Mbist { .. })
                    && next.selected()
                {
                    // An unknown vendor WDR is connected, so UpdateWR is
                    // represented without inventing its writable fields.
                    next.serial_out = Logic::X;
                }
            }
        }
        let requested_high = next.channel_id_enable
            && matches!(next.instruction, Instruction::ChannelId { .. })
            && next.selected();
        // Section 13.3.4 makes WRST_n asynchronous: wrapper_reset already
        // returned the pins to functional mode and cleared pending requests.
        if !matches!(event, PortEvent::Reset)
            && requested_high != self.channel_id_output.requested_high
        {
            let config = next.channel_id_config.as_ref().ok_or_else(|| {
                PortViolation::unsupported(
                    "CHANNEL_ID output timing",
                    "JESD238B.01 Table 134",
                    "missing CHANNEL_ID output timings",
                )
            })?;
            let delay = if requested_high {
                config.drive_high_max.value
            } else {
                config.return_default_max.value
            };
            // Deterministic realization at the declared maximum, not a universal device delay.
            next.channel_id_output = ChannelIdOutput {
                requested_high,
                drive_high: self.channel_id_output.drive_high,
                deadline: Some(
                    at.checked_add(crate::types::SimDuration(delay))
                        .map_err(|e| {
                            PortViolation::unsupported(
                                "CHANNEL_ID output deadline",
                                "JESD238B.01 Table 134",
                                e,
                            )
                        })?,
                ),
            };
        }
        let functional_reset = (self.hbm_reset != next.hbm_reset).then_some(next.hbm_reset);
        // An event without visible effect keeps the fact that explains the
        // current state; only a real transition becomes the new causal origin.
        next.origin.clone_from(&self.origin);
        if next != *self {
            next.origin = Some(crate::contracts::FactRef {
                operation: id.into(),
                fact: crate::contracts::FactKey::TestPortAction,
            });
        }
        Ok(PortReport {
            event: event.clone(),
            state: next,
            destructive,
            functional_reset,
            source:
                "JESD238B.01 sections 13.2.3,13.3.4,13.4,13.5.3,13.5.4,13.5.9,13.5.11,13.5.12,13.5.13,13.5.17,13.5.19; Tables 108,111,112,113,118,120,121,122,126,129,133,134; Figure 100; Sensors events are explicit host observations"
                    .into(),
            ac_timing_checked: false,
            initialization_timing_checked: false,
        })
    }
}
