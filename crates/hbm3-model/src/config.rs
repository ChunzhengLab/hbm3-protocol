//! Explicit parameter provenance; missing or unsupported inputs never acquire defaults.
use crate::{
    Result,
    act::{Catalog, SOURCE_HASH},
    types::SimDuration,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EvidenceKind {
    Jedec,
    Vendor,
    System,
    Synthetic,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Evidence {
    pub kind: EvidenceKind,
    pub document: String,
    pub locator: String,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Unit {
    Fs,
    CkCycles,
    Encoding,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Parameter {
    pub value: u64,
    pub unit: Unit,
    pub evidence: Evidence,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Timing {
    Rc,
    Ras,
    RcdRead,
    RcdWrite,
    RrdLong,
    RrdShort,
    Faw,
    Rtp,
    Rp,
    Wr,
    Ppd,
    CcdLong,
    CcdShort,
    CcdReadSid,
    WtrLong,
    WtrShort,
    Rtw,
}
impl Timing {
    pub const ALL: [Self; 17] = [
        Self::Rc,
        Self::Ras,
        Self::RcdRead,
        Self::RcdWrite,
        Self::RrdLong,
        Self::RrdShort,
        Self::Faw,
        Self::Rtp,
        Self::Rp,
        Self::Wr,
        Self::Ppd,
        Self::CcdLong,
        Self::CcdShort,
        Self::CcdReadSid,
        Self::WtrLong,
        Self::WtrShort,
        Self::Rtw,
    ];
    fn unit(self) -> Unit {
        match self {
            Self::Rtp
            | Self::Ppd
            | Self::CcdLong
            | Self::CcdShort
            | Self::CcdReadSid
            | Self::WtrLong
            | Self::WtrShort => Unit::CkCycles,
            _ => Unit::Fs,
        }
    }
    fn vendor_required(self) -> bool {
        !matches!(self, Self::Ppd | Self::CcdLong | Self::CcdShort | Self::Rtw)
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ProfileKind {
    Synthetic,
    Device,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum InputMode {
    Command,
    Pins,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Startup {
    Preinitialized,
    Reset,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ViolationPolicy {
    StrictStop,
    RejectAndContinue,
}
/// Explicit digital debugging contract, independent of candidate rejection.
/// Failed WRITE slots become unknown; dependent facts stay failed, remaining
/// slots and unrelated operations may proceed. This is not DRAM fault behavior.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum TransferFailurePolicy {
    #[default]
    Stop,
    InvalidateBeatAndContinue,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutoPrechargeConfig {
    pub ras_cycles: u64,
    pub rtp_cycles: u64,
    pub wr_cycles: u64,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RefreshConfig {
    pub rfc_ab: Parameter,
    pub rfc_pb: Parameter,
    pub rrefd: Parameter,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RefreshAccountingConfig {
    /// The effective tREFI of a fixed-temperature profile, or the base
    /// (TEMP 00, 1 x tREFI) interval when `temperature` is declared.
    pub interval: Parameter,
    pub epoch_fs: u64,
    /// Table 44 refresh bands from explicit external evidence. Without it
    /// the profile is fixed-temperature and band evidence is unsupported.
    #[serde(default)]
    pub temperature: Option<TemperatureRefresh>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TemperatureRefresh {
    /// The band in effect at the refresh epoch, with its evidence source.
    pub initial: crate::thermal::RefreshBand,
    pub evidence: String,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RfmConfig {
    /// Vendor tRAASRF. Required when both RFM and self refresh are enabled.
    pub self_refresh_reset: Option<Parameter>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MrsConfig {
    pub mrd: Parameter,
    pub mode_delay: Parameter,
    pub read_to_mrs: Parameter,
    pub write_to_mrs: Parameter,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SelfRefreshConfig {
    pub minimum_stay: Parameter,
    pub exit_delay: Parameter,
    pub exit_mrs_delay: Parameter,
    pub read_to_entry: Parameter,
    pub command_disable: Parameter,
    /// Vendor tXSMRSF (Table 93 leaves it blank): SRX to MRS after a CK
    /// frequency change. Absent, such an MRS is Indeterminate.
    #[serde(default)]
    pub exit_mrs_delay_after_frequency_change: Option<Parameter>,
}
/// Table 93 low-power bounds as functions of the clock epoch's tCK. Profile
/// values are the time terms; the standard's cycle terms use `ck`:
/// tCPDED = MAX(10 tCK, t), tPD/tCKSR = tCPDED + 6 tCK, tXP = MAX(10 tCK, t),
/// tXS = MAX(10 tCK, t), tXSMRS = MAX(10 tCK, t), tCKPDE/tCKSRE =
/// RU(tCPDED/tCK) + 1 cycles.
pub fn ten_cycles_or(time: u64, ck: u64) -> Result<u64> {
    Ok(ck.checked_mul(10).ok_or("tCK bound overflow")?.max(time))
}
pub fn low_power_stay(stay: u64, command_disable: u64, ck: u64) -> Result<u64> {
    Ok(ten_cycles_or(command_disable, ck)?
        .checked_add(ck.checked_mul(6).ok_or("tCK bound overflow")?)
        .ok_or("tCK bound overflow")?
        .max(stay))
}
pub fn clock_stop_cycles(command_disable: u64, ck: u64) -> Result<u64> {
    ten_cycles_or(command_disable, ck)?
        .div_ceil(ck)
        .checked_add(1)
        .ok_or_else(|| "tCKPDE/tCKSRE overflow".into())
}
impl SelfRefreshConfig {
    pub fn cpded(&self, ck: u64) -> Result<u64> {
        ten_cycles_or(self.command_disable.value, ck)
    }
    pub fn stay(&self, ck: u64) -> Result<u64> {
        low_power_stay(self.minimum_stay.value, self.command_disable.value, ck)
    }
    pub fn exit(&self, ck: u64) -> Result<u64> {
        ten_cycles_or(self.exit_delay.value, ck)
    }
    pub fn exit_mrs(&self, ck: u64) -> Result<u64> {
        ten_cycles_or(self.exit_mrs_delay.value, ck)
    }
}
impl PowerDownConfig {
    pub fn cpded(&self, ck: u64) -> Result<u64> {
        ten_cycles_or(self.command_disable.value, ck)
    }
    pub fn stay(&self, ck: u64) -> Result<u64> {
        low_power_stay(self.minimum_stay.value, self.command_disable.value, ck)
    }
    pub fn exit(&self, ck: u64) -> Result<u64> {
        ten_cycles_or(self.exit_delay.value, ck)
    }
}
/// CK periods the controller may use (sections 6.3.4.2, 6.5): the profile's
/// `ck_period_fs` must be one of them; a self-refresh frequency change may
/// move to another. Absent, the clock period cannot change.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockEpochConfig {
    pub periods_fs: Vec<u64>,
    pub evidence: Evidence,
    /// Speed-bin data (vendor): the RL/WL codes valid at each declared
    /// period. After a frequency change the current MR configuration is
    /// applicable only where declared (section 6.5); see SPEC section 6.
    #[serde(default)]
    pub latency_ranges: Vec<LatencyRange>,
}
/// Inclusive MR3 WR / MR4 RAS / MR5 RTP code ranges a device supports.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MrSupportConfig {
    #[serde(default)]
    pub wr: Option<[u64; 2]>,
    #[serde(default)]
    pub ras: Option<[u64; 2]>,
    #[serde(default)]
    pub rtp: Option<[u64; 2]>,
    pub evidence: Evidence,
}
impl MrSupportConfig {
    /// The declared range of MR `address` (3, 4 or 5).
    pub fn range(&self, address: u8) -> Option<[u64; 2]> {
        match address {
            3 => self.wr,
            4 => self.ras,
            5 => self.rtp,
            _ => None,
        }
    }
}
/// Inclusive MR2 RL and MR1 WL ranges a device supports at one CK period,
/// and optionally its MR1 PL range there (section 6.4.3, REF:6054: the
/// supported PL "may be interface speed specific"). Without it the
/// `data_parity` range is certified only at the profile's own period.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LatencyRange {
    pub period_fs: u64,
    pub read_latency: [u64; 2],
    pub write_latency: [u64; 2],
    #[serde(default)]
    pub parity_latency: Option<[u64; 2]>,
    /// tCCDR at this period, nCK (Table 93 note 17: vendor specific and
    /// frequency dependent, within tCCDS + 1..=tCCDS + 2).
    #[serde(default)]
    pub ccdr: Option<u64>,
    pub evidence: Evidence,
}
impl ClockEpochConfig {
    /// The speed-bin range declared for `period`.
    pub fn range_at(&self, period: u64) -> Option<&LatencyRange> {
        self.latency_ranges.iter().find(|r| r.period_fs == period)
    }
}
/// Table 92 command/address input timings (REF:10169–10201) as digital
/// times: tIS before and tIH after each sampling CK edge, and tCIPW, the
/// narrowest level a CA input may hold. The VIH/VIL and VREFCA references
/// of notes 5 and 27 are analog and not modeled. The values are speed-bin
/// data: the top level holds the profile's own period, `periods` the other
/// clock epoch periods; a period without values leaves CA input timing
/// unknown there.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaInputConfig {
    pub setup: Parameter,
    pub hold: Parameter,
    pub pulse_width: Parameter,
    #[serde(default)]
    pub periods: Vec<CaInputPeriod>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaInputPeriod {
    pub period_fs: u64,
    pub setup: Parameter,
    pub hold: Parameter,
    pub pulse_width: Parameter,
}
/// CA input timing at one CK period, in fs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CaTiming {
    pub setup: u64,
    pub hold: u64,
    pub pulse_width: u64,
}
impl CaTiming {
    /// How long after its edge a sample stays provisional: its hold, or
    /// until the sampled level has lasted tCIPW (the level began at least
    /// tIS before the edge).
    pub fn confirmation(&self) -> u64 {
        self.hold.max(self.pulse_width.saturating_sub(self.setup))
    }
}
impl CaInputConfig {
    /// The timing at `period`; `own` is the profile's own period.
    pub fn at(&self, own: u64, period: u64) -> Option<CaTiming> {
        let timing = |s: &Parameter, h: &Parameter, w: &Parameter| CaTiming {
            setup: s.value,
            hold: h.value,
            pulse_width: w.value,
        };
        if period == own {
            return Some(timing(&self.setup, &self.hold, &self.pulse_width));
        }
        // Without an entry for `period`, the top level applies only if it
        // was written for that period (a profile re-based to an epoch).
        self.periods
            .iter()
            .find(|p| p.period_fs == period)
            .map(|p| timing(&p.setup, &p.hold, &p.pulse_width))
    }
    fn validate(&self, c: &Config) -> Result<()> {
        let mut seen = std::collections::BTreeSet::new();
        // The top level belongs to the profile's own period, also after a
        // clock epoch moved `ck_period_fs`.
        let own = c.profile_ck_fs.unwrap_or(c.ck_period_fs);
        let entries = std::iter::once((own, &self.setup, &self.hold, &self.pulse_width)).chain(
            self.periods
                .iter()
                .map(|p| (p.period_fs, &p.setup, &p.hold, &p.pulse_width)),
        );
        for (period, setup, hold, width) in entries {
            for (field, p) in [("setup", setup), ("hold", hold), ("pulse_width", width)] {
                validate_parameter(&format!("ca_input.{field} at {period} fs"), p, c.kind)?;
                if p.unit != Unit::Fs || p.value == 0 {
                    return Err("ca_input: tIS/tIH/tCIPW are positive fs values (Table 92)".into());
                }
            }
            let declared = period == own
                || c.clock_epochs
                    .as_ref()
                    .is_some_and(|e| e.periods_fs.contains(&period));
            let timing = CaTiming {
                setup: setup.value,
                hold: hold.value,
                pulse_width: width.value,
            };
            // Consecutive CA edges are half a CK apart: a sample must be
            // confirmed before the next edge's setup window opens.
            // The same period may be listed twice (a profile whose own period
            // is also an epoch entry) only with the same values.
            let repeated = !seen.insert(period) && self.at(own, period) != Some(timing);
            if !declared
                || repeated
                || timing.setup.saturating_add(timing.confirmation()) >= period / 2
            {
                return Err(
                    "ca_input: one entry per declared CK period, with tIS + max(tIH, tCIPW - tIS) below half a CK".into(),
                );
            }
        }
        Ok(())
    }
}
/// WRITE data input timing of the unmatched WDQS-DQ path (section 6.3.3.3,
/// REF:3848–3862; Table 92 REF:10300–10445; Figure 86). `wdqs2dq_i` is the
/// device's internal WDQS-to-latch delay (tWDQS2DQ_I, 150–900 ps);
/// `lane_offsets` are fixed per-lane latch offsets (signed fs, by DWORD-local
/// pin name, applied to both PCs), limited by Table 92 tDQ2DQtra_I within a
/// Table 39 de-skew group and tDQ2DQter_I across the DWORD, each lane's
/// own delay staying within the tWDQS2DQ_I range. tDIVW (0.30 UI)
/// and tDIPW (0.55 UI) are the standard's own values, the data UI being
/// tCK/4.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WriteInputConfig {
    pub wdqs2dq_i: Parameter,
    #[serde(default)]
    pub lane_offsets: std::collections::BTreeMap<String, i64>,
    pub offsets_evidence: Evidence,
}
/// Table 39 write de-skew groups of one DWORD (DWORD-local names; REF:4028–4064).
pub const WRITE_DESKEW_GROUPS: [&[&str]; 6] = [
    &["DQ0", "DQ1", "DQ2", "DQ8", "DQ9", "DQ10", "ECC0", "ECC1"],
    &["DQ3", "DQ4", "DQ11", "DQ12", "RD0", "DPAR"],
    &["DQ5", "DQ6", "DQ7", "DQ13", "DQ14", "DQ15", "DBI0", "DBI1"],
    &["DQ16", "DQ17", "DQ18", "DQ24", "DQ25", "DQ26"],
    &["DQ19", "DQ20", "DQ27", "DQ28", "RD1"],
    &[
        "DQ21", "DQ22", "DQ23", "DQ29", "DQ30", "DQ31", "DBI2", "DBI3",
    ],
];
/// Table 92: tDQ2DQtra_I and tDQ2DQter_I (max, fs).
pub const WRITE_SKEW_INTRA_FS: i64 = 10_000;
pub const WRITE_SKEW_INTER_FS: i64 = 40_000;
/// Table 92 write data window at `ck`: (setup, hold) split of tDIVW = 0.30
/// UI around the latch (rounded up, setup + hold = tDIVW), and tDIPW =
/// 0.55 UI; the data UI is tCK/4.
pub fn write_data_window(ck: u64) -> (u64, u64, u64) {
    let ui = ck / 4;
    let divw = (ui * 30).div_ceil(100);
    let setup = divw.div_ceil(2);
    let pulse = (ui * 55).div_ceil(100);
    (setup, divw - setup, pulse)
}
impl WriteInputConfig {
    pub fn offset(&self, lane: &str) -> i64 {
        self.lane_offsets.get(lane).copied().unwrap_or(0)
    }
    /// Earliest and latest latch delay (tWDQS2DQ_I + offset) of the DQ, DBI
    /// and ECC lanes (`parity` false) or of DPAR.
    /// Validation bounds each delay to 150..=900 ps, so the i64 is exact.
    pub fn latch_range(&self, parity: bool) -> (i64, i64) {
        let base = i64::try_from(self.wdqs2dq_i.value).unwrap_or(i64::MAX);
        let delays = WRITE_DESKEW_GROUPS
            .iter()
            .flat_map(|g| g.iter())
            .filter(|l| (**l == "DPAR") == parity && !l.starts_with("RD"))
            .map(|l| base.saturating_add(self.offset(l)));
        // Both selections are non-empty: the Table 39 groups hold DPAR and
        // DQ lanes; `base` is an unreachable fallback.
        (
            delays.clone().min().unwrap_or(base),
            delays.max().unwrap_or(base),
        )
    }
    fn validate(&self, kind: ProfileKind) -> Result<()> {
        validate_parameter("write_input.wdqs2dq_i", &self.wdqs2dq_i, kind)?;
        if self.wdqs2dq_i.unit != Unit::Fs || !(150_000..=900_000).contains(&self.wdqs2dq_i.value) {
            return Err(
                "write_input.wdqs2dq_i is tWDQS2DQ_I in fs, 150..=900 ps (Table 92)".into(),
            );
        }
        if self.offsets_evidence.document.trim().is_empty()
            || self.offsets_evidence.locator.trim().is_empty()
            || (kind == ProfileKind::Device && self.offsets_evidence.kind != EvidenceKind::Vendor)
        {
            return Err("write_input.lane_offsets requires concrete source evidence".into());
        }
        let all: Vec<&str> = WRITE_DESKEW_GROUPS
            .iter()
            .flat_map(|g| g.iter().copied())
            .collect();
        if self.lane_offsets.keys().any(|k| !all.contains(&k.as_str())) {
            return Err("write_input.lane_offsets names a pin outside the Table 39 groups".into());
        }
        // In i128: declared offsets are arbitrary i64 until checked here.
        let spread = |lanes: &[&str]| {
            let values = lanes.iter().map(|l| i128::from(self.offset(l)));
            values.clone().max().unwrap_or(0) - values.min().unwrap_or(0)
        };
        if WRITE_DESKEW_GROUPS
            .iter()
            .any(|g| spread(g) > i128::from(WRITE_SKEW_INTRA_FS))
            || spread(&all) > i128::from(WRITE_SKEW_INTER_FS)
        {
            return Err(
                "write_input.lane_offsets exceed Table 92 tDQ2DQtra_I (10 ps within a Table 39 group) or tDQ2DQter_I (40 ps across the DWORD)".into(),
            );
        }
        // Each lane's own latch delay is a tWDQS2DQ_I and keeps its range.
        if all.iter().any(|l| {
            !(150_000..=900_000)
                .contains(&(i128::from(self.wdqs2dq_i.value) + i128::from(self.offset(l))))
        }) {
            return Err("write_input.lane_offsets move a lane's latch outside tWDQS2DQ_I 150..=900 ps (Table 92)".into());
        }
        Ok(())
    }
}
/// Physical strobe offsets of the pin path (Table 93 tDQSS; Table 92
/// tWDQS2DQ_O; Figures 31/40). Absent, the pin path uses the nominal
/// zero offsets of the figures (their notes call these illustrations).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PinTimingConfig {
    /// tDQSS the controller applies to WRITE and READ WDQS trains, signed:
    /// MAX(-200 ps, -0.2 tCK) ..= MIN(200 ps, 0.2 tCK) in every declared epoch.
    pub dqss_fs: i64,
    pub dqss_evidence: Evidence,
    /// tWDQS2DQ_O this device shows (RDQS and read data after WDQS), within
    /// its declared range: 0.5..=2.5 ns, at most 1.5 ns wide (notes 33/35).
    pub read_output: Parameter,
    pub read_output_min: Parameter,
    pub read_output_max: Parameter,
    /// Fixed per-lane position of the latest valid data transition after
    /// its RDQS edge (signed fs, DWORD-local Table 38 names, both PCs);
    /// absent lanes transition on the edge. RDQS itself is the reference.
    #[serde(default)]
    pub read_lane_offsets: std::collections::BTreeMap<String, i64>,
    /// Required when `read_lane_offsets` is declared.
    #[serde(default)]
    pub read_offsets_evidence: Option<Evidence>,
}
/// Table 38 read de-skew groups of one DWORD (DWORD-local names; REF:3776–3820);
/// RDQS is a regular output of T4 (REF:3780).
pub const READ_DESKEW_GROUPS: [&[&str]; 6] = [
    &["DQ0", "DQ1", "DQ2", "DQ8", "DQ9", "DQ10", "ECC0", "ECC1"],
    &["DQ3", "DQ4", "DQ11", "DQ12", "RD0", "DPAR"],
    &["DQ5", "DQ6", "DQ7", "DQ13", "DQ14", "DQ15", "DBI0", "DBI1"],
    &[
        "DQ16", "DQ17", "DQ18", "DQ24", "DQ25", "DQ26", "SEV0", "SEV1",
    ],
    &["DQ19", "DQ20", "DQ27", "DQ28", "RD1", "RDQS"],
    &[
        "DQ21", "DQ22", "DQ23", "DQ29", "DQ30", "DQ31", "DBI2", "DBI3",
    ],
];
/// Table 92: tCK maximum (fs), the same in every speed bin.
pub const TCK_MAX_FS: u64 = 20_000_000;
/// Table 92: tDQ2DQtra_O and tDQ2DQter_O (max, fs).
pub const READ_SKEW_INTRA_FS: i64 = 10_000;
pub const READ_SKEW_INTER_FS: i64 = 30_000;
/// Table 92 READ data window at `ck` under ideal WDQS (tWQSH = tWQSL = 1
/// UI, UI = tCK/4): (tQH(min), tQW(min)) with tQSH = tQSL = UI - 0.08
/// tWDQS = 0.84 UI, tQH = min(tQSH, tQSL), tQW = tQH - 0.07 UI; rounded up.
pub fn read_data_window(ck: u64) -> (u64, u64) {
    let ui = ck / 4;
    ((ui * 84).div_ceil(100), (ui * 77).div_ceil(100))
}
/// The guaranteed data window of a lane whose latest valid transition is
/// `offset` after its RDQS edge: (valid from, invalid from), relative to
/// the edge. The earliest permitted invalid transition is the later of
/// tQH(min) from the edge and tQW(min) after the valid transition.
pub fn read_lane_window(ck: u64, offset: i64) -> (i64, i64) {
    let (qh, qw) = read_data_window(ck);
    (
        offset,
        fs_signed(qh).max(offset.saturating_add(fs_signed(qw))),
    )
}
/// A duration within one tCK (at most 20 ns once validated) as signed fs.
pub(crate) fn fs_signed(fs: u64) -> i64 {
    i64::try_from(fs).unwrap_or(i64::MAX)
}
/// Table 92 window classes of the READ output pins at `ck`: the logical
/// DQ/DBI/ECC lanes grouped by declared offset (ascending), each class's
/// (valid, invalid) window, and DPAR's window. Without `pin_timing` every
/// lane transitions on its RDQS edge.
#[expect(
    clippy::type_complexity,
    reason = "lane offset tables built and consumed in this module"
)]
pub fn read_window_classes(
    pin: Option<&PinTimingConfig>,
    ck: u64,
) -> (Vec<(i64, i64)>, Vec<Vec<String>>, (i64, i64)) {
    let offset = |lane: &str| pin.map_or(0, |p| p.read_offset(lane));
    let mut classes = std::collections::BTreeMap::<i64, Vec<String>>::new();
    for lane in (0..32)
        .map(|i| format!("DQ{i}"))
        .chain((0..4).map(|i| format!("DBI{i}")))
        .chain((0..2).map(|i| format!("ECC{i}")))
    {
        classes.entry(offset(&lane)).or_default().push(lane);
    }
    let windows = classes.keys().map(|&o| read_lane_window(ck, o)).collect();
    (
        windows,
        classes.into_values().collect(),
        read_lane_window(ck, offset("DPAR")),
    )
}
/// Table 93 tDQSS(max) = MIN(200 ps, 0.2 tCK); tDQSS(min) is its negative.
pub fn dqss_limit_fs(ck_fs: u64) -> u64 {
    (ck_fs / 5).min(200_000)
}
/// RU((tDQSS(max) + tWDQS2DQ_O(max)) / tCK): the output tail of tRDPDE and
/// tRDMRS beyond RL + PL + 2 (Table 93).
pub fn read_output_tail_cycles(ck_fs: u64, read_output_max_fs: u64) -> Result<u64> {
    dqss_limit_fs(ck_fs)
        .checked_add(read_output_max_fs)
        .map(|v| v.div_ceil(ck_fs))
        .ok_or_else(|| "read output tail overflow".into())
}
impl PinTimingConfig {
    pub fn read_offset(&self, lane: &str) -> i64 {
        self.read_lane_offsets.get(lane).copied().unwrap_or(0)
    }
    /// Table 38 groups with the Table 92 skews, and at every declared
    /// period a window that closes before the lane's next beat opens.
    fn validate_read_lanes(&self, kind: ProfileKind, periods: &[u64]) -> Result<()> {
        if !self.read_lane_offsets.is_empty() {
            let evidence = self
                .read_offsets_evidence
                .as_ref()
                .filter(|e| !e.document.trim().is_empty() && !e.locator.trim().is_empty())
                .filter(|e| kind != ProfileKind::Device || e.kind == EvidenceKind::Vendor);
            if evidence.is_none() {
                return Err(
                    "pin_timing.read_lane_offsets requires concrete source evidence".into(),
                );
            }
        }
        let all: Vec<&str> = READ_DESKEW_GROUPS
            .iter()
            .flat_map(|g| g.iter().copied())
            .collect();
        if self
            .read_lane_offsets
            .keys()
            .any(|k| k == "RDQS" || !all.contains(&k.as_str()))
        {
            return Err(
                "pin_timing.read_lane_offsets names a pin outside the Table 38 data groups".into(),
            );
        }
        // In i128 as for the write offsets. RDQS (never keyed) is the zero
        // reference in `all`, so this also bounds every offset.
        let spread = |lanes: &[&str]| {
            let values = lanes.iter().map(|l| i128::from(self.read_offset(l)));
            values.clone().max().unwrap_or(0) - values.min().unwrap_or(0)
        };
        if READ_DESKEW_GROUPS
            .iter()
            .any(|g| spread(g) > i128::from(READ_SKEW_INTRA_FS))
            || spread(&all) > i128::from(READ_SKEW_INTER_FS)
        {
            // tDQSQtra (20 ps, T4 to RDQS) is implied: RDQS is the zero
            // reference inside T4, which tDQ2DQtra_O already limits to 10 ps.
            return Err(
                "pin_timing.read_lane_offsets exceed Table 92 tDQ2DQtra_O (10 ps within a Table 38 group) or tDQ2DQter_O (30 ps across the DWORD with RDQS)".into(),
            );
        }
        for &ck in periods {
            for lane in &all {
                let offset = self.read_offset(lane);
                let (_, invalid) = read_lane_window(ck, offset);
                if invalid >= fs_signed(ck / 4).saturating_add(offset) {
                    return Err(format!(
                        "pin_timing.read_lane_offsets: {lane} at {offset} fs leaves no tQW window before its next beat at tCK {ck} fs (Table 92)"
                    ));
                }
            }
        }
        Ok(())
    }
    fn validate(&self, c: &Config) -> Result<()> {
        if self.dqss_evidence.document.trim().is_empty()
            || self.dqss_evidence.locator.trim().is_empty()
            || (c.kind == ProfileKind::Device && self.dqss_evidence.kind == EvidenceKind::Synthetic)
        {
            return Err("pin_timing.dqss_fs requires concrete source evidence".into());
        }
        let (output, min, max) = (
            &self.read_output,
            &self.read_output_min,
            &self.read_output_max,
        );
        for (field, p) in [
            ("pin_timing.read_output", output),
            ("pin_timing.read_output_min", min),
            ("pin_timing.read_output_max", max),
        ] {
            validate_parameter(field, p, c.kind)?;
            if p.unit != Unit::Fs {
                return Err("pin_timing read output offsets require fs".into());
            }
        }
        if min.value < 500_000
            || max.value > 2_500_000
            || min.value > output.value
            || output.value > max.value
            || max.value - min.value > 1_500_000
        {
            return Err(
                "tWDQS2DQ_O must lie in min..=max within 0.5..=2.5 ns, at most 1.5 ns wide (Table 92; notes 33/35)"
                    .into(),
            );
        }
        let periods: Vec<u64> = c
            .clock_epochs
            .as_ref()
            .map_or_else(|| vec![c.ck_period_fs], |e| e.periods_fs.clone());
        self.validate_read_lanes(c.kind, &periods)?;
        for &ck in &periods {
            if self.dqss_fs.unsigned_abs() > dqss_limit_fs(ck) {
                return Err(format!(
                    "tDQSS {} fs outside MAX(-200 ps, -0.2 tCK)..MIN(200 ps, 0.2 tCK) at tCK {ck} fs (Table 93)",
                    self.dqss_fs
                ));
            }
        }
        // tRDPDE and tRDMRS end RU((tDQSS(max) + tWDQS2DQ_O(max)) / tCK)
        // after RL + PL + 2: the configured tails must be that value at the
        // profile's tCK and cover it at every other declared period.
        let ck = c.ck_period_fs;
        for (name, tail) in [
            (
                "power_down.read_tail_cycles",
                c.power_down.as_ref().map(|p| p.read_tail_cycles.value),
            ),
            (
                "data_parity.read_tail_cycles",
                c.data_parity.as_ref().map(|p| p.read_tail_cycles.value),
            ),
        ] {
            let Some(tail) = tail else { continue };
            for &period in &periods {
                let required = read_output_tail_cycles(period, max.value)?;
                if tail < required || (period == ck && tail != required) {
                    return Err(format!(
                        "{name} = {tail} differs from RU((tDQSS(max) + tWDQS2DQ_O(max)) / tCK) = {required} at tCK {period} fs (Table 93 tRDPDE/tRDMRS)"
                    ));
                }
            }
        }
        let rl = c.read_latency.value;
        let wl = c.write_latency.value;
        let tail = read_output_tail_cycles(ck, max.value)?;
        if let Some(mrs) = &c.mrs {
            let required = (rl + 2 + tail).checked_mul(ck).ok_or("tRDMRS overflow")?;
            if mrs.read_to_mrs.value < required {
                return Err(format!(
                    "mrs.read_to_mrs below (RL + 2 + RU((tDQSS(max) + tWDQS2DQ_O(max)) / tCK)) tCK = {required} fs (Table 93 tRDMRS, PL 0)"
                ));
            }
        }
        // Table 93 note 18: tRTW(min) = RU((RL + BL/4 - WL + 0.5) tCK +
        // tWDQS2DQ_O(max) - tWDQS2DQ_I(min)). tWDQS2DQ_I(min) is taken as 0,
        // the largest requirement: a single declared write_input delay does
        // not establish the device's minimum (Table 93 note 34).
        let span = (2 * (rl + 2) * ck + max.value * 2).saturating_sub(2 * wl * ck) + ck;
        let required = span.div_ceil(2 * ck) * ck;
        if let Some(rtw) = c.timings.get(&Timing::Rtw)
            && rtw.value < required
        {
            return Err(format!(
                "Rtw {} fs below Table 93 note 18 turnaround {required} fs with tWDQS2DQ_O(max) and tWDQS2DQ_I = 0",
                rtw.value
            ));
        }
        Ok(())
    }
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PowerDownConfig {
    pub command_disable: Parameter,
    pub minimum_stay: Parameter,
    pub exit_delay: Parameter,
    pub read_tail_cycles: Parameter,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaParityConfig {
    /// The analog part of tPARAC in fs (Table 93 note 25).
    pub report_delay: Parameter,
    /// The n nCK part of tPARAC (note 25: "a combination of n clock cycles
    /// and an analog delay"); its source is `report_delay`'s. Required: the
    /// split is the device's, so 0 is declared, not assumed.
    pub report_delay_cycles: u64,
}
/// tPARAC/tPARDQ at `ck`: n nCK + the analog part (Table 93 notes 25/26).
pub fn parity_delay_at(cycles: u64, analog_fs: u64, ck: u64) -> Result<u64> {
    cycles
        .checked_mul(ck)
        .and_then(|d| d.checked_add(analog_fs))
        .ok_or_else(|| "parity report delay overflow".into())
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DataParityConfig {
    pub latency: Parameter,
    pub latency_min: Parameter,
    pub latency_max: Parameter,
    /// Rounded tDQSS(max) + tWDQS2DQ_O(max) tail, Table 93 tRDMRS.
    pub read_tail_cycles: Parameter,
    /// The analog part of tPARDQ in fs (Table 93 note 26).
    pub report_delay: Parameter,
    /// The n nCK part of tPARDQ (note 26); its source is `report_delay`'s.
    /// Required, as for CA parity.
    pub report_delay_cycles: u64,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModeRegisterPortConfig {
    /// Vendor tUPDMRS, Table 134 note 14, independently of CA tMOD.
    pub update_delay: Parameter,
}
/// SOFT_LANE_REPAIR / HARD_LANE_REPAIR (section 13.5.15). Table 134 leaves
/// tSLREP and tHLREP blank; both need a sourced value.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaneRepairConfig {
    pub soft_delay: Parameter,
    pub hard_delay: Parameter,
}
/// CHANNEL_DISABLE (section 13.5.16).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChannelDisableConfig {
    /// The all-channel (1Fh) form is optional (Table 108); declared support.
    #[serde(default)]
    pub all_channels: Option<Evidence>,
    /// tCHDIS (Table 134 notes 19/20): the buffers are off at the latest
    /// this long after the UpdateWR; this digital realization chooses the
    /// declared maximum. Undeclared, they turn off at the UpdateWR.
    #[serde(default)]
    pub buffer_disable: Option<Parameter>,
}
/// WOSC_RUN/WOSC_COUNT (section 6.10.1, 13.5.18). The oscillator period is
/// vendor specific; without it COUNT and VALID stay unknown.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WoscConfig {
    #[serde(default)]
    pub period: Option<Parameter>,
}
/// DA test port shell (section 13.1): only selection and the MR8 OP0
/// lockout are modeled; DA functions are vendor specific.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DirectAccessConfig {
    pub evidence: Evidence,
}
/// EXTEST boundary scan (section 13.5.2). tOVEXT has no standard value.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExtestConfig {
    /// tOVEXT (Table 134 note 7): output valid after the ShiftWR edge.
    pub output_valid: Parameter,
    /// tSEXT/tHEXT (Table 134 note 6): bump setup/hold around the WRCK
    /// rising edge of the EXTEST_RX CaptureWR cycle. Without them no
    /// captured bump value is certified.
    #[serde(default)]
    pub input_setup: Option<Parameter>,
    #[serde(default)]
    pub input_hold: Option<Parameter>,
}
impl ExtestConfig {
    pub fn new(output_valid: Parameter) -> Self {
        Self {
            output_valid,
            input_setup: None,
            input_hold: None,
        }
    }
    /// (tSEXT, tHEXT) in fs when both are declared.
    pub fn input_window(&self) -> Option<(u64, u64)> {
        Some((
            self.input_setup.as_ref()?.value,
            self.input_hold.as_ref()?.value,
        ))
    }
}
/// Loopback test modes (section 6.8). Timings have no standard value.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoopbackConfig {
    /// tSMISR (Table 134 note 11).
    pub capture_delay: Parameter,
    /// tCMISR (Table 134 note 16).
    pub config_delay: Parameter,
    /// Table 19 note 2: which half of a register-mode write is kept; None
    /// keeps the vendor's choice unknown.
    #[serde(default)]
    pub register_storage: Option<RegisterStorageDeclaration>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RegisterStorageDeclaration {
    pub storage: crate::loopback::RegisterStorage,
    pub evidence: Evidence,
}
/// Memory array repair (sections 13.5.5/13.5.6/6.12). Resource counts,
/// timings and self repair channel groups are vendor specific.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RowRepairConfig {
    /// tSREP / tHREP (Table 134 notes 9/10).
    pub soft_delay: Parameter,
    pub hard_delay: Parameter,
    /// Resources each bank reports before any hard repair; None keeps
    /// HS_REP_CAP unknown and refuses repairs that need the count.
    #[serde(default)]
    pub resources_per_bank: Option<RepairResources>,
    #[serde(default)]
    pub self_repair: Option<SelfRepairConfig>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RepairResources {
    pub count: u8,
    pub evidence: Evidence,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SelfRepairConfig {
    /// Channels of WIR[12:8] = 1Ch and 1Dh (Table 108 notes 4/5).
    pub group_1c: Vec<u8>,
    pub group_1d: Vec<u8>,
    pub groups_evidence: Evidence,
    /// Table 67 maxima: tSELF_HEAL (11b), tSELF_REP (10b), tSELF_NR (01b),
    /// tSELF_CANCEL.
    pub heal_max: Parameter,
    pub repair_max: Parameter,
    pub test_max: Parameter,
    pub cancel_max: Parameter,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChannelIdConfig {
    pub drive_high_max: Parameter,
    pub return_default_max: Parameter,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    #[serde(default)]
    pub wsp: Option<crate::wsp::WspConfig>,
    #[serde(default)]
    pub ecs: Option<crate::ecs::EcsConfig>,
    #[serde(default)]
    pub wdqs_alignment: Option<crate::wdqs_alignment::AlignmentConfig>,
    #[serde(default)]
    pub duty_cycle: Option<crate::duty_cycle::DutyConfig>,
    #[serde(default)]
    pub device_identity: Option<crate::device_id::DeviceIdentity>,
    #[serde(default)]
    pub clock_epochs: Option<ClockEpochConfig>,
    /// Vendor-supported MR3 WR, MR4 RAS and MR5 RTP codes (Tables 14-16:
    /// "supported min-to-max ranges must be contiguous"), independent of
    /// tCK. Absent, every legal code is assumed supported.
    #[serde(default)]
    pub mr_support: Option<MrSupportConfig>,
    #[serde(default)]
    pub pin_timing: Option<PinTimingConfig>,
    #[serde(default)]
    pub ca_input: Option<CaInputConfig>,
    #[serde(default)]
    pub write_input: Option<WriteInputConfig>,
    pub schema: String,
    pub standard: String,
    pub source_sha256: String,
    pub kind: ProfileKind,
    pub density_code: String,
    pub ck_period_fs: u64,
    /// Phase reference of the current clock epoch: a CK rising edge. Zero
    /// for the profile's initial epoch; set by a clock epoch change.
    #[serde(default)]
    pub ck_origin_fs: u64,
    /// The profile's own tCK once a clock epoch moved to another period;
    /// its initial AP cycle fields are checked there, and their fit at the
    /// current tCK is judged per command (SPEC section 6). Kept in
    /// snapshots (bincode needs every field); a profile file leaves it out.
    #[serde(default)]
    pub profile_ck_fs: Option<u64>,
    pub read_latency: Parameter,
    pub write_latency: Parameter,
    pub timings: BTreeMap<Timing, Parameter>,
    pub features: Vec<String>,
    #[serde(default)]
    pub auto_precharge: Option<AutoPrechargeConfig>,
    #[serde(default)]
    pub refresh: Option<RefreshConfig>,
    #[serde(default)]
    pub refresh_accounting: Option<RefreshAccountingConfig>,
    #[serde(default)]
    pub rfm: Option<RfmConfig>,
    #[serde(default)]
    pub mrs: Option<MrsConfig>,
    #[serde(default)]
    pub self_refresh: Option<SelfRefreshConfig>,
    #[serde(default)]
    pub power_down: Option<PowerDownConfig>,
    #[serde(default)]
    pub ca_parity: Option<CaParityConfig>,
    #[serde(default)]
    pub data_parity: Option<DataParityConfig>,
    #[serde(default)]
    pub channel_id: Option<ChannelIdConfig>,
    #[serde(default)]
    pub mode_register_port: Option<ModeRegisterPortConfig>,
    #[serde(default)]
    pub lane_repair: Option<LaneRepairConfig>,
    #[serde(default)]
    pub row_repair: Option<RowRepairConfig>,
    #[serde(default)]
    pub loopback: Option<LoopbackConfig>,
    #[serde(default)]
    pub extest: Option<ExtestConfig>,
    #[serde(default)]
    pub channel_disable: Option<ChannelDisableConfig>,
    #[serde(default)]
    pub wosc: Option<WoscConfig>,
    #[serde(default)]
    pub direct_access: Option<DirectAccessConfig>,
    pub input_mode: InputMode,
    pub startup: Startup,
    pub violation_policy: ViolationPolicy,
    #[serde(default)]
    pub transfer_failure_policy: TransferFailurePolicy,
}
/// A profile feature flag. Profiles list them by name; code asks
/// [`Config::has`] with a variant, so a misspelt name is a compile error in
/// code and a validation error naming the flag in a profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Feature {
    AutoPrecharge,
    Refresh,
    Rfm,
    Mrs,
    SelfRefresh,
    PowerDown,
    WriteDbi,
    ReadDbi,
    Mbist,
    CaParity,
    DataParity,
    Metadata,
    OnDieEcc,
    EccEngineTest,
}
impl Feature {
    pub const ALL: [Self; 14] = [
        Self::AutoPrecharge,
        Self::Refresh,
        Self::Rfm,
        Self::Mrs,
        Self::SelfRefresh,
        Self::PowerDown,
        Self::WriteDbi,
        Self::ReadDbi,
        Self::Mbist,
        Self::CaParity,
        Self::DataParity,
        Self::Metadata,
        Self::OnDieEcc,
        Self::EccEngineTest,
    ];
    /// The name a profile uses for the flag.
    pub fn name(self) -> &'static str {
        match self {
            Self::AutoPrecharge => "auto_precharge",
            Self::Refresh => "refresh",
            Self::Rfm => "rfm",
            Self::Mrs => "mrs",
            Self::SelfRefresh => "self_refresh",
            Self::PowerDown => "power_down",
            Self::WriteDbi => "write_dbi",
            Self::ReadDbi => "read_dbi",
            Self::Mbist => "mbist",
            Self::CaParity => "ca_parity",
            Self::DataParity => "data_parity",
            Self::Metadata => "metadata",
            Self::OnDieEcc => "on_die_ecc",
            Self::EccEngineTest => "ecc_engine_test",
        }
    }
}
impl Config {
    /// Whether the profile lists `feature`.
    pub fn has(&self, feature: Feature) -> bool {
        self.features.iter().any(|f| f == feature.name())
    }
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(try_from = "Config", into = "Config")]
pub struct ValidatedConfig {
    raw: Config,
    timings: BTreeMap<Timing, SimDuration>,
}
/// CK edge grid of one clock epoch: rising edges at `origin + k * ck`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CkGrid {
    pub origin: u64,
    pub ck: u64,
}
impl CkGrid {
    /// Whether `t` lies on the `grid`-spaced edges of this epoch.
    pub fn on(&self, t: u64, grid: u64) -> bool {
        t >= self.origin && (t - self.origin).is_multiple_of(grid)
    }
    pub fn rising(&self, t: u64) -> bool {
        self.on(t, self.ck)
    }
    /// The first `grid` edge at or after `t`.
    pub fn next(&self, t: u64, grid: u64) -> Result<u64> {
        if t <= self.origin {
            return Ok(self.origin);
        }
        let rem = (t - self.origin) % grid;
        t.checked_add(if rem == 0 { 0 } else { grid - rem })
            .ok_or_else(|| "CK grid overflow".into())
    }
}
impl Config {
    pub fn ck_grid(&self) -> CkGrid {
        CkGrid {
            origin: self.ck_origin_fs,
            ck: self.ck_period_fs,
        }
    }
    pub fn validate(self) -> Result<ValidatedConfig> {
        if self.schema != "hbm3-profile-0.1"
            || self.standard != "JESD238B.01"
            || self.source_sha256 != SOURCE_HASH
        {
            return Err("unknown profile schema or source identity".into());
        }
        let c = Catalog::embedded()?;
        let p = c.profile(&self.density_code)?;
        if self.ck_period_fs == 0 || !self.ck_period_fs.is_multiple_of(4) {
            return Err("command clock requires positive integer-fs quarter periods; use explicit rational clock adapter otherwise".into());
        }
        // Table 92: tCK at most 20 ns (fCK at least 50 MHz) in every speed
        // bin. It also keeps every cycle-to-fs product far from overflow.
        if let Some(period) = std::iter::once(&self.ck_period_fs)
            .chain(self.clock_epochs.iter().flat_map(|e| &e.periods_fs))
            .find(|p| **p > TCK_MAX_FS)
        {
            return Err(format!(
                "CK period {period} fs exceeds the Table 92 tCK maximum of 20 ns"
            ));
        }
        if let Some(epochs) = &self.clock_epochs
            && (!epochs.periods_fs.contains(&self.ck_period_fs)
                || epochs
                    .periods_fs
                    .iter()
                    .any(|p| *p == 0 || !p.is_multiple_of(4))
                || epochs.evidence.document.trim().is_empty()
                || epochs.evidence.locator.trim().is_empty())
        {
            return Err(
                "clock_epochs requires sourced quarter-fs periods including ck_period_fs".into(),
            );
        }
        // A phase-only restart keeps the profile's own period, which needs
        // no clock_epochs declaration.
        if self.profile_ck_fs.is_some_and(|p| {
            p != self.ck_period_fs
                && self
                    .clock_epochs
                    .as_ref()
                    .is_none_or(|e| !e.periods_fs.contains(&p))
        }) {
            return Err("profile_ck_fs must be a declared clock_epochs period".into());
        }
        if let Some(epochs) = &self.clock_epochs {
            let mut seen = std::collections::BTreeSet::new();
            // tCCDR is checked against the profile's tCCDS, which must be
            // declared (no default stands in for it).
            let ccds = if epochs.latency_ranges.iter().any(|r| r.ccdr.is_some()) {
                self.timings
                    .get(&Timing::CcdShort)
                    .ok_or("missing required timing CcdShort")?
                    .value
            } else {
                0
            };
            for range in &epochs.latency_ranges {
                let [rl_min, rl_max] = range.read_latency;
                let [wl_min, wl_max] = range.write_latency;
                if !epochs.periods_fs.contains(&range.period_fs)
                    || !seen.insert(range.period_fs)
                    || !(4..=90).contains(&rl_min)
                    || !(rl_min..=90).contains(&rl_max)
                    || !(4..=19).contains(&wl_min)
                    || !(wl_min..=19).contains(&wl_max)
                    || range
                        .parity_latency
                        .is_some_and(|[min, max]| min > max || max > 4)
                    || range.ccdr.is_some_and(|v| !ccdr_supported(ccds, v))
                    || range.evidence.document.trim().is_empty()
                    || range.evidence.locator.trim().is_empty()
                    || (self.kind == ProfileKind::Device
                        && range.evidence.kind != EvidenceKind::Vendor)
                {
                    return Err(
                        "clock_epochs.latency_ranges: one sourced entry per declared period with RL within 4..=90 and WL within 4..=19 (Tables 12/13)"
                            .into(),
                    );
                }
            }
            // The profile's own MR configuration must be one its own speed
            // bin supports, where that bin is declared (Tables 12/13).
            let own = self.profile_ck_fs.unwrap_or(self.ck_period_fs);
            if let Some(range) = epochs.range_at(own) {
                let pl = self.data_parity.as_ref().map(|p| p.latency.value);
                if !(range.read_latency[0]..=range.read_latency[1])
                    .contains(&self.read_latency.value)
                    || !(range.write_latency[0]..=range.write_latency[1])
                        .contains(&self.write_latency.value)
                    || range
                        .parity_latency
                        .zip(pl)
                        .is_some_and(|([min, max], pl)| !(min..=max).contains(&pl))
                {
                    return Err(format!(
                        "profile RL/WL/PL outside the speed-bin range declared for its own tCK {own} fs (clock_epochs.latency_ranges)"
                    ));
                }
            }
        }
        if let Some(support) = &self.mr_support {
            let bad = |range: Option<[u64; 2]>, codes: std::ops::RangeInclusive<u64>| {
                range.is_some_and(|[min, max]| {
                    min > max || !codes.contains(&min) || !codes.contains(&max)
                })
            };
            if bad(support.wr, 4..=63)
                || bad(support.ras, 4..=63)
                || bad(support.rtp, 2..=15)
                || support.evidence.document.trim().is_empty()
                || support.evidence.locator.trim().is_empty()
                || (self.kind == ProfileKind::Device
                    && support.evidence.kind != EvidenceKind::Vendor)
            {
                return Err("mr_support: sourced contiguous WR/RAS within 4..=63 and RTP within 2..=15 (Tables 14-16)".into());
            }
            if let Some(ap) = &self.auto_precharge
                && [(3, ap.wr_cycles), (4, ap.ras_cycles), (5, ap.rtp_cycles)]
                    .into_iter()
                    .any(|(a, v)| {
                        support
                            .range(a)
                            .is_some_and(|[min, max]| !(min..=max).contains(&v))
                    })
            {
                return Err(
                    "auto_precharge MR3/MR4/MR5 codes outside mr_support (Tables 14-16)".into(),
                );
            }
        }
        if self.input_mode != InputMode::Command {
            return Err(format!(
                "input_mode {:?} is not implemented; profiles use Command",
                self.input_mode
            ));
        }
        if let Some(unknown) = self
            .features
            .iter()
            .find(|f| !Feature::ALL.iter().any(|k| k.name() == f.as_str()))
        {
            return Err(format!(
                "unknown feature \"{unknown}\"; known: {}",
                Feature::ALL.map(Feature::name).join(", ")
            ));
        }
        if let Some(duty) = &self.duty_cycle {
            if self.mrs.is_none() {
                return Err("DCM/DCA requires MRS timings".into());
            }
            duty.validate(self.kind)?;
        }
        if let Some(alignment) = &self.wdqs_alignment {
            if self.mrs.is_none() {
                return Err("WDQS alignment requires MRS timings".into());
            }
            validate_parameter(
                "wdqs_alignment.detector_delay",
                &alignment.detector_delay,
                self.kind,
            )?;
            if alignment.detector_delay.unit != Unit::Fs {
                return Err("tWDQS2PD requires fs".into());
            }
            self.ck_period_fs
                .checked_mul(13)
                .ok_or("WDQS phase search range overflow")?;
            for p in &alignment.divider_initial {
                if p.unit != Unit::Encoding
                    || p.value > 1
                    || p.evidence.document.trim().is_empty()
                    || p.evidence.locator.trim().is_empty()
                    || self.kind == ProfileKind::Device
                        && p.evidence.kind == EvidenceKind::Synthetic
                {
                    return Err("WDQS divider initial state requires sourced 0/1 Encoding".into());
                }
            }
        }
        if let Some(ecs) = &self.ecs {
            if self.mrs.is_none()
                || self.refresh.is_none()
                || !self.has(Feature::OnDieEcc)
                || !self.has(Feature::Mbist)
            {
                return Err(
                    "ECS requires MRS, refresh, on_die_ecc and IEEE1500 wrapper support".into(),
                );
            }
            for (field, p) in [
                ("ecs.completion_max", &ecs.completion_max),
                ("ecs.period", &ecs.period),
            ] {
                validate_parameter(field, p, self.kind)?;
            }
            for p in [&ecs.threshold, &ecs.initial_modes] {
                if p.unit != Unit::Encoding
                    || p.evidence.document.trim().is_empty()
                    || p.evidence.locator.trim().is_empty()
                    || self.kind == ProfileKind::Device
                        && p.evidence.kind == EvidenceKind::Synthetic
                {
                    return Err("ECS encoding requires concrete source and Encoding unit".into());
                }
            }
            if ecs.initial_modes.value & !0x70 != 0
                || ecs.initial_modes.value & 0x20 != 0 && self.self_refresh.is_none()
            {
                return Err("ECS initial_modes requires MR9 OP[6:4] and supported ECSSRF".into());
            }
            if let Some(p) = &ecs.refresh_interval {
                validate_parameter("ecs.refresh_interval", p, self.kind)?;
                if p.unit != Unit::Fs || p.value > ecs.period.value {
                    return Err("ECS refresh_interval requires positive fs <= tECS".into());
                }
            }
            if [&ecs.completion_max, &ecs.period]
                .iter()
                .any(|p| p.unit != Unit::Fs || p.value == 0)
                || ecs.threshold.unit != Unit::Encoding
                || ecs.completion_max.value >= ecs.period.value
            {
                return Err(
                    "ECS needs positive fs timings, completion < period, and an Encoding threshold"
                        .into(),
                );
            }
        }
        if self.has(Feature::EccEngineTest) && !self.has(Feature::OnDieEcc) {
            return Err("ecc_engine_test requires on_die_ecc READ/SEV support".into());
        }
        if self.has(Feature::OnDieEcc) && self.mrs.is_none() {
            return Err("on_die_ecc requires MR9 mode control".into());
        }
        if self.has(Feature::Metadata) && self.mrs.is_none() {
            return Err("metadata requires MR9 mode control".into());
        }
        if self.has(Feature::CaParity) != self.ca_parity.is_some() {
            return Err("ca_parity requires explicit tPARAC configuration and feature flag".into());
        }
        if let Some(ca) = &self.ca_parity {
            let p = &ca.report_delay;
            // Zero is permitted here: section 6.4.1 Figure 57 illustrates it.
            if p.unit != Unit::Fs
                || p.evidence.document.trim().is_empty()
                || p.evidence.locator.trim().is_empty()
                || (self.kind == ProfileKind::Device && p.evidence.kind != EvidenceKind::Vendor)
                || p.value.checked_add(self.ck_period_fs).is_none()
            {
                return Err("tPARAC requires fs delay, concrete source and vendor evidence for a device profile".into());
            }
        }
        if self.has(Feature::DataParity) != self.data_parity.is_some() {
            return Err("data_parity requires explicit PL range and tPARDQ configuration".into());
        }
        if let Some(parity) = &self.data_parity {
            if self.mrs.is_none() {
                return Err("data parity requires MRS mode control".into());
            }
            for p in [
                &parity.latency,
                &parity.latency_min,
                &parity.latency_max,
                &parity.report_delay,
                &parity.read_tail_cycles,
            ] {
                if p.evidence.document.trim().is_empty()
                    || p.evidence.locator.trim().is_empty()
                    || (self.kind == ProfileKind::Device && p.evidence.kind != EvidenceKind::Vendor)
                {
                    return Err("data parity parameters require explicit source evidence".into());
                }
            }
            if [&parity.latency, &parity.latency_min, &parity.latency_max]
                .iter()
                .any(|p| p.unit != Unit::CkCycles || p.value > 4)
                || parity.latency_min.value > parity.latency.value
                || parity.latency.value > parity.latency_max.value
                || parity.read_tail_cycles.unit != Unit::CkCycles
                || parity
                    .read_tail_cycles
                    .value
                    .checked_mul(self.ck_period_fs)
                    .is_none()
                || parity.report_delay.unit != Unit::Fs
                || parity
                    .report_delay
                    .value
                    .checked_add(self.ck_period_fs)
                    .is_none()
            {
                return Err(
                    "data parity requires contiguous supported PL within 0..4 and tPARDQ in fs"
                        .into(),
                );
            }
        }
        // Each report delay is n nCK + the analog part at every declared
        // period; none may overflow.
        let periods: Vec<u64> = std::iter::once(self.ck_period_fs)
            .chain(
                self.clock_epochs
                    .iter()
                    .flat_map(|e| e.periods_fs.iter().copied()),
            )
            .collect();
        for (field, delay) in [
            (
                "ca_parity",
                self.ca_parity
                    .as_ref()
                    .map(|c| (c.report_delay_cycles, c.report_delay.value)),
            ),
            (
                "data_parity",
                self.data_parity
                    .as_ref()
                    .map(|d| (d.report_delay_cycles, d.report_delay.value)),
            ),
        ] {
            let Some((cycles, analog)) = delay else {
                continue;
            };
            for &period in &periods {
                parity_delay_at(cycles, analog, period)
                    .map_err(|e| format!("{field}.report_delay_cycles at tCK {period} fs: {e}"))?;
            }
        }
        if self.has(Feature::Mbist) && self.mrs.is_none() {
            return Err(
                "MBIST support requires the MRS initialization path for functional reset recovery"
                    .into(),
            );
        }
        for (name, param) in [("RL", &self.read_latency), ("WL", &self.write_latency)] {
            validate_parameter(name, param, self.kind)?;
            if param.unit != Unit::CkCycles
                || param.value < 4
                || (name == "RL" && param.value > 90)
                || (name == "WL" && param.value > 19)
            {
                return Err(format!(
                    "{name} must be standard MR encoding (RL 4..90, WL 4..19)"
                ));
            }
            if self.kind == ProfileKind::Device && param.evidence.kind != EvidenceKind::Vendor {
                return Err(format!("{name} requires vendor-supported operating point"));
            }
        }
        let mut timings = BTreeMap::new();
        if let Some(identity) = &self.device_identity {
            identity.validate(self.kind)?;
        }
        for t in Timing::ALL {
            if t == Timing::CcdReadSid && p.sid_bits == 0 && !self.timings.contains_key(&t) {
                continue;
            }
            let param = self
                .timings
                .get(&t)
                .ok_or_else(|| format!("missing required timing {t:?}"))?;
            validate_parameter(&format!("timings.{t:?}"), param, self.kind)?;
            if param.unit != t.unit() {
                return Err(format!("incorrect unit for {t:?}"));
            }
            if self.kind == ProfileKind::Device
                && t.vendor_required()
                && param.evidence.kind != EvidenceKind::Vendor
            {
                return Err(format!(
                    "{t:?}: JEDEC Table 93 does not supply a complete device value; vendor evidence required"
                ));
            }
            if self.kind == ProfileKind::Device
                && t == Timing::Rtw
                && param.evidence.kind != EvidenceKind::System
            {
                return Err("Rtw requires system turnaround evidence".into());
            }
            let fs = match param.unit {
                Unit::Encoding => {
                    return Err("timing parameter cannot use register encoding units".into());
                }
                Unit::Fs => param.value,
                Unit::CkCycles => param
                    .value
                    .checked_mul(self.ck_period_fs)
                    .ok_or("timing conversion overflow")?,
            };
            timings.insert(t, SimDuration(fs));
        }
        let ck = self.ck_period_fs;
        // Explicit JEDEC minima, including ceil(2.5 ns/tCK) for integer cycle fields.
        for (t, cycles) in [
            (Timing::Ppd, 2),
            (Timing::CcdShort, 2),
            (Timing::CcdLong, 4u64.max(2_500_000u64.div_ceil(ck))),
        ] {
            let min = cycles.checked_mul(ck).ok_or("timing minimum overflow")?;
            if timings[&t].0 < min {
                return Err(format!("{t:?} below Table 93 minimum"));
            }
        }
        // Table 93 note 17: "a range of tCCDS + 1 to 2nCK is supported", read
        // as tCCDS + 1..=tCCDS + 2 (JEDEC-REVIEW).
        if let Some(ccdr) = self.timings.get(&Timing::CcdReadSid)
            && !ccdr_supported(self.timings[&Timing::CcdShort].value, ccdr.value)
        {
            return Err("CcdReadSid outside tCCDS + 1..=tCCDS + 2 nCK (Table 93 note 17)".into());
        }
        self.read_latency
            .value
            .checked_mul(ck)
            .and_then(|v| v.checked_add(ck.checked_mul(2)?))
            .ok_or("read duration overflow")?;
        self.write_latency
            .value
            .checked_mul(ck)
            .and_then(|v| v.checked_add(ck.checked_mul(2)?))
            .ok_or("write duration overflow")?;
        if let Some(twice) = self
            .features
            .iter()
            .enumerate()
            .find_map(|(i, f)| self.features[..i].contains(f).then_some(f))
        {
            return Err(format!("feature \"{twice}\" is listed twice"));
        }
        if self.has(Feature::AutoPrecharge) != self.auto_precharge.is_some() {
            return Err(
                "auto_precharge requires explicit MR cycle configuration and feature flag".into(),
            );
        }
        if let Some(ap) = &self.auto_precharge {
            let profile_ck = self.profile_ck_fs.unwrap_or(ck);
            for (cycles, timing) in [
                (ap.ras_cycles, Timing::Ras),
                (ap.rtp_cycles, Timing::Rtp),
                (ap.wr_cycles, Timing::Wr),
            ] {
                // tRTP is itself in cycles; tWR/tRAS are times.
                let bound = if timing == Timing::Rtp {
                    (timings[&timing].0 / ck)
                        .checked_mul(profile_ck)
                        .ok_or("AP cycle conversion overflow")?
                } else {
                    timings[&timing].0
                };
                if cycles == 0
                    || cycles > 63
                    || cycles
                        .checked_mul(profile_ck)
                        .ok_or("AP cycle conversion overflow")?
                        < bound
                {
                    return Err("AP MR cycles below AC minimum or outside supported range".into());
                }
            }
            if ap.rtp_cycles > 15 {
                return Err("MR5 RTP field outside four bits".into());
            }
        }
        if self.has(Feature::Refresh) != self.refresh.is_some() {
            return Err("refresh requires explicit timings and feature flag".into());
        }
        if self.has(Feature::Rfm) != self.rfm.is_some() {
            return Err("RFM requires explicit configuration and feature flag".into());
        }
        if let Some(port) = &self.mode_register_port {
            if self.mrs.is_none() || !self.has(Feature::Mbist) {
                return Err(
                    "MODE_REGISTER_DUMP_SET requires MRS and IEEE1500 wrapper support".into(),
                );
            }
            validate_parameter(
                "mode_register_port.update_delay",
                &port.update_delay,
                self.kind,
            )?;
            if port.update_delay.unit != Unit::Fs {
                return Err("tUPDMRS requires fs".into());
            }
        }
        if let Some(lanes) = &self.lane_repair {
            if !self.has(Feature::Mbist) {
                return Err("lane repair requires IEEE1500 wrapper support (mbist feature)".into());
            }
            for (field, p) in [
                ("lane_repair.soft_delay", &lanes.soft_delay),
                ("lane_repair.hard_delay", &lanes.hard_delay),
            ] {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("tSLREP/tHLREP require fs".into());
                }
            }
        }
        for (name, present) in [
            ("CHANNEL_DISABLE", self.channel_disable.is_some()),
            ("WOSC", self.wosc.is_some()),
            ("DA lockout", self.direct_access.is_some()),
        ] {
            if present && !self.has(Feature::Mbist) {
                return Err(format!(
                    "{name} requires IEEE1500 wrapper support (mbist feature)"
                ));
            }
        }
        if let Some(all) = self
            .channel_disable
            .as_ref()
            .and_then(|c| c.all_channels.as_ref())
        {
            validate_parameter_source(
                &Parameter {
                    value: 1,
                    unit: Unit::Fs,
                    evidence: all.clone(),
                },
                self.kind,
            )?;
        }
        if let Some(delay) = self
            .channel_disable
            .as_ref()
            .and_then(|c| c.buffer_disable.as_ref())
        {
            validate_parameter("channel_disable.buffer_disable", delay, self.kind)?;
            if delay.unit != Unit::Fs {
                return Err("tCHDIS requires fs".into());
            }
        }
        if let Some(period) = self.wosc.as_ref().and_then(|w| w.period.as_ref()) {
            validate_parameter("wosc.period", period, self.kind)?;
            if period.unit != Unit::Fs {
                return Err("WOSC period requires fs".into());
            }
        }
        if let Some(da) = &self.direct_access {
            validate_parameter_source(
                &Parameter {
                    value: 1,
                    unit: Unit::Fs,
                    evidence: da.evidence.clone(),
                },
                self.kind,
            )?;
        }
        if let Some(extest) = &self.extest {
            if !self.has(Feature::Mbist) {
                return Err("EXTEST requires IEEE1500 wrapper support (mbist feature)".into());
            }
            validate_parameter("extest.output_valid", &extest.output_valid, self.kind)?;
            if extest.output_valid.unit != Unit::Fs {
                return Err("tOVEXT requires fs".into());
            }
            if extest.input_setup.is_some() != extest.input_hold.is_some() {
                return Err("tSEXT and tHEXT are declared together".into());
            }
            for (field, p) in [
                ("extest.input_setup", &extest.input_setup),
                ("extest.input_hold", &extest.input_hold),
            ] {
                let Some(p) = p else { continue };
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("tSEXT/tHEXT require fs".into());
                }
            }
            // The hold window must close before the next WRCK rising edge
            // can shift the captured value out.
            if let (Some(hold), Some(wsp)) = (&extest.input_hold, &self.wsp)
                && hold.value >= wsp.period.value
            {
                return Err("tHEXT must be shorter than the declared WRCK period".into());
            }
        }
        if let Some(loopback) = &self.loopback {
            if !self.has(Feature::Mbist) {
                return Err("loopback requires IEEE1500 wrapper support (mbist feature)".into());
            }
            for (field, p) in [
                ("loopback.capture_delay", &loopback.capture_delay),
                ("loopback.config_delay", &loopback.config_delay),
            ] {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("tSMISR/tCMISR require fs".into());
                }
            }
            if let Some(storage) = &loopback.register_storage {
                validate_parameter_source(
                    &Parameter {
                        value: 1,
                        unit: Unit::Fs,
                        evidence: storage.evidence.clone(),
                    },
                    self.kind,
                )?;
            }
        }
        if let Some(rows) = &self.row_repair {
            if !self.has(Feature::Mbist) {
                return Err("row repair requires IEEE1500 wrapper support (mbist feature)".into());
            }
            let mut parameters = vec![
                ("row_repair.soft_delay", &rows.soft_delay),
                ("row_repair.hard_delay", &rows.hard_delay),
            ];
            if let Some(resources) = &rows.resources_per_bank {
                validate_parameter_source(
                    &Parameter {
                        value: 1,
                        unit: Unit::Fs,
                        evidence: resources.evidence.clone(),
                    },
                    self.kind,
                )?;
            }
            if let Some(selfr) = &rows.self_repair {
                parameters.extend([
                    ("row_repair.self_repair.heal_max", &selfr.heal_max),
                    ("row_repair.self_repair.repair_max", &selfr.repair_max),
                    ("row_repair.self_repair.test_max", &selfr.test_max),
                    ("row_repair.self_repair.cancel_max", &selfr.cancel_max),
                ]);
                validate_parameter_source(
                    &Parameter {
                        value: 1,
                        unit: Unit::Fs,
                        evidence: selfr.groups_evidence.clone(),
                    },
                    self.kind,
                )?;
                let mut all: Vec<u8> = selfr
                    .group_1c
                    .iter()
                    .chain(&selfr.group_1d)
                    .copied()
                    .collect();
                all.sort_unstable();
                if selfr.group_1c.len() != 8
                    || selfr.group_1d.len() != 8
                    || all != (0..16).collect::<Vec<u8>>()
                {
                    return Err(
                        "self repair groups 1Ch/1Dh must split channels 0-15 into two sets of 8; Table 108 notes 4/5"
                            .into(),
                    );
                }
            }
            for (field, p) in parameters {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("row repair timings require fs".into());
                }
            }
        }
        if let Some(channel_id) = &self.channel_id {
            if !self.has(Feature::Mbist) {
                return Err("CHANNEL_ID requires IEEE1500 wrapper support (mbist feature)".into());
            }
            for (field, p) in [
                ("channel_id.drive_high_max", &channel_id.drive_high_max),
                (
                    "channel_id.return_default_max",
                    &channel_id.return_default_max,
                ),
            ] {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("tOVCHN/tOZCHN require fs".into());
                }
            }
        }
        if let Some(rfm) = &self.rfm {
            let identity = self
                .device_identity
                .as_ref()
                .ok_or("RFM needs DEVICE_ID declarations")?;
            let required = identity.rfm.ok_or("RFM capability is unknown")?;
            if required && (identity.rfm_levels[0].is_none() || self.refresh.is_none()) {
                return Err(
                    "required RFM needs default DEVICE_ID thresholds and refresh timings".into(),
                );
            }
            if identity.arfm == Some(true)
                && (identity.rfm_levels[1..].iter().any(Option::is_none) || self.refresh.is_none())
            {
                return Err(
                    "ARFM needs DEVICE_ID thresholds for levels A/B/C and refresh timings".into(),
                );
            }
            if (required || identity.arfm == Some(true))
                && self.self_refresh.is_some()
                && rfm.self_refresh_reset.is_none()
            {
                return Err("RFM with self refresh needs vendor tRAASRF".into());
            }
            if let Some(p) = &rfm.self_refresh_reset {
                validate_parameter("rfm.self_refresh_reset", p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("tRAASRF requires fs".into());
                }
            }
        }
        if let Some(refresh) = &self.refresh {
            for (field, p) in [
                ("refresh.rfc_ab", &refresh.rfc_ab),
                ("refresh.rfc_pb", &refresh.rfc_pb),
                ("refresh.rrefd", &refresh.rrefd),
            ] {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("refresh recovery parameters require fs".into());
                }
            }
            // Table 93 tRREFD = MAX(3 x tCK, 8 ns) (REF:11663): the time term
            // is a floor; the 3 nCK term is its own cycle-counted rule.
            if refresh.rrefd.value < 8_000_000 {
                return Err("refresh.rrefd below the Table 93 tRREFD time term 8 ns".into());
            }
        }
        if let Some(accounting) = &self.refresh_accounting {
            if self.refresh.is_none() {
                return Err("refresh accounting needs refresh feature".into());
            }
            validate_parameter(
                "refresh_accounting.interval",
                &accounting.interval,
                self.kind,
            )?;
            if accounting.interval.unit != Unit::Fs || accounting.epoch_fs != 0 {
                return Err(
                    "current Preinitialized accounting requires fs interval and epoch 0".into(),
                );
            }
            accounting
                .interval
                .value
                .checked_mul(9)
                .ok_or("refresh deadline overflow")?;
            if let Some(temperature) = &accounting.temperature
                && (temperature.evidence.trim().is_empty()
                    || !accounting.interval.value.is_multiple_of(4))
            {
                return Err(
                    "temperature refresh bands need an evidence source and a base tREFI divisible by 4"
                        .into(),
                );
            }
        }
        if self.has(Feature::Mrs) != self.mrs.is_some() {
            return Err("mrs feature requires explicit timing parameters".into());
        }
        if let Some(mrs) = &self.mrs {
            for (field, p) in [
                ("mrs.mrd", &mrs.mrd),
                ("mrs.mode_delay", &mrs.mode_delay),
                ("mrs.read_to_mrs", &mrs.read_to_mrs),
                ("mrs.write_to_mrs", &mrs.write_to_mrs),
            ] {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("MRS durations require explicit fs".into());
                }
            }
        }
        if let Some(ap) = &self.auto_precharge
            && (!(4..=63).contains(&ap.ras_cycles)
                || !(4..=63).contains(&ap.wr_cycles)
                || !(2..=15).contains(&ap.rtp_cycles))
        {
            return Err("AP cycle field uses reserved MR3/MR4/MR5 encoding".into());
        }
        if self.startup == Startup::Reset && self.mrs.is_none() {
            return Err("Reset startup requires MRS support and timings".into());
        }
        if self.has(Feature::SelfRefresh) != self.self_refresh.is_some() {
            return Err("self refresh needs explicit timings and feature".into());
        }
        if let Some(sr) = &self.self_refresh {
            if self.refresh.is_none() {
                return Err("self refresh requires refresh support".into());
            }
            for (field, p) in [
                ("self_refresh.minimum_stay", &sr.minimum_stay),
                ("self_refresh.exit_delay", &sr.exit_delay),
                ("self_refresh.exit_mrs_delay", &sr.exit_mrs_delay),
                ("self_refresh.read_to_entry", &sr.read_to_entry),
                ("self_refresh.command_disable", &sr.command_disable),
            ] {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("self refresh times require fs".into());
                }
            }
        }
        // Profile values are Table 93 time terms; the cycle terms are applied
        // per clock epoch at run time, so a declared period change cannot
        // invalidate them.
        if let Some(sr) = &self.self_refresh {
            let xs = self
                .refresh
                .as_ref()
                .ok_or("refresh missing")?
                .rfc_ab
                .value
                .checked_add(10_000_000)
                .ok_or("SR bound overflow")?;
            if sr.command_disable.value < 7_500_000
                || sr.minimum_stay.value < sr.command_disable.value
                || sr.exit_delay.value < xs
                || sr.exit_mrs_delay.value < 15_000_000
            {
                return Err("self-refresh profile below Table 93 minima".into());
            }
            if let Some(p) = &sr.exit_mrs_delay_after_frequency_change {
                validate_parameter(
                    "self_refresh.exit_mrs_delay_after_frequency_change",
                    p,
                    self.kind,
                )?;
                if p.unit != Unit::Fs {
                    return Err("tXSMRSF requires fs".into());
                }
            }
        }
        if self.has(Feature::PowerDown) != self.power_down.is_some() {
            return Err("power_down requires explicit timings and feature".into());
        }
        if let Some(pd) = &self.power_down {
            for (field, p) in [
                ("power_down.command_disable", &pd.command_disable),
                ("power_down.minimum_stay", &pd.minimum_stay),
                ("power_down.exit_delay", &pd.exit_delay),
            ] {
                validate_parameter(field, p, self.kind)?;
                if p.unit != Unit::Fs {
                    return Err("power-down durations require fs".into());
                }
            }
            validate_parameter(
                "power_down.read_tail_cycles",
                &pd.read_tail_cycles,
                self.kind,
            )?;
            if pd.read_tail_cycles.unit != Unit::CkCycles {
                return Err("power-down read tail requires cycles".into());
            }
            if pd.command_disable.value < 7_500_000
                || pd.exit_delay.value < 7_500_000
                || pd.minimum_stay.value < pd.command_disable.value
            {
                return Err("power-down timings below Table 93 minima".into());
            }
        }
        if let Some(pin) = &self.pin_timing {
            pin.validate(&self)?;
        }
        if let Some(ca) = &self.ca_input {
            ca.validate(&self)?;
        }
        if let Some(write) = &self.write_input {
            write.validate(self.kind)?;
        }
        if let Some(wsp) = &self.wsp {
            if !self.has(Feature::Mbist) {
                return Err("WSP pins require IEEE1500 wrapper support (mbist feature)".into());
            }
            wsp.validate(self.kind)?;
        }
        // Device profiles remain unavailable until speed-bin/MR and system-offset validation is implemented.
        if self.kind == ProfileKind::Device {
            return Err("device profile acceptance pending speed-bin/MR and strobe-offset validation; cannot claim validated device timing".into());
        }
        Ok(ValidatedConfig { raw: self, timings })
    }
}
/// Table 93 note 17: tCCDR within tCCDS + 1..=tCCDS + 2 nCK.
fn ccdr_supported(ccds: u64, ccdr: u64) -> bool {
    ccdr.checked_sub(ccds).is_some_and(|d| (1..=2).contains(&d))
}
/// A profile parameter: positive, with a concrete source. `field` names it
/// in the error.
fn validate_parameter(field: &str, p: &Parameter, kind: ProfileKind) -> Result<()> {
    if p.value == 0 {
        return Err(format!("{field}: value must be positive"));
    }
    validate_parameter_source(p, kind).map_err(|e| format!("{field}: {e}"))
}
pub(crate) fn validate_parameter_source(p: &Parameter, kind: ProfileKind) -> Result<()> {
    if p.evidence.document.trim().is_empty() || p.evidence.locator.trim().is_empty() {
        return Err("evidence needs a concrete source (document and locator)".into());
    }
    if kind == ProfileKind::Device && p.evidence.kind == EvidenceKind::Synthetic {
        return Err("synthetic evidence in a device profile".into());
    }
    Ok(())
}
impl ValidatedConfig {
    pub fn raw(&self) -> &Config {
        &self.raw
    }
    /// The same profile in a clock epoch of `period_fs` whose rising edges
    /// are referenced to `origin_fs`; a changed period must be declared, and
    /// cycle-denominated timings are recompiled.
    pub fn with_clock_epoch(&self, origin_fs: u64, period_fs: u64) -> Result<Self> {
        if period_fs != self.raw.ck_period_fs
            && !self
                .raw
                .clock_epochs
                .as_ref()
                .is_some_and(|e| e.periods_fs.contains(&period_fs))
        {
            return Err(format!(
                "CK period {period_fs} fs is not a declared clock_epochs period"
            ));
        }
        let mut raw = self.raw.clone();
        raw.profile_ck_fs = Some(raw.profile_ck_fs.unwrap_or(raw.ck_period_fs));
        raw.ck_period_fs = period_fs;
        raw.ck_origin_fs = origin_fs;
        raw.validate()
    }
    pub fn timing(&self, t: Timing) -> Result<SimDuration> {
        self.timings
            .get(&t)
            .copied()
            .ok_or_else(|| format!("timing {t:?} not applicable or absent"))
    }
}

impl TryFrom<Config> for ValidatedConfig {
    type Error = String;
    fn try_from(config: Config) -> Result<Self> {
        config.validate()
    }
}
impl From<ValidatedConfig> for Config {
    fn from(config: ValidatedConfig) -> Self {
        config.raw
    }
}
