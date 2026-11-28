//! BL8 WRITE WDQS/DQ trains, JESD238B.01 6.3.3.3 and Figures 40–42.
//! Fixed CK and explicit tDQSS; overlapping pre/postamble edges are shared.
use crate::{
    Result,
    clocked::{ClockedConfig, ClockedSampler},
    device::WriteInput,
    memory::Beat,
    pins::{Direction, Edge, PinBus, PinDrive},
    sampling::SampleReport,
    types::{SimDuration, SimTime},
};
/// Physical evidence retains its detection time independently of the logical
/// confirmation frontier. Only unfinished members of this shared train are
/// affected; an earlier completed train member is not retroactively failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum StrobeFaultKind {
    MissingEdge,
    UnexpectedPhase,
    ExtraEdge,
    InvalidDifferential,
}
/// Which data direction owed the WDQS train. READ trains are controller input
/// obligations too: the device derives RDQS and read data from them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum StrobeDirection {
    #[default]
    Write,
    Read,
}
/// A typed physical WDQS fault for either direction. `wl_cycles` carries the
/// bound latency of the owning train: WL for WRITE, RL for READ.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct PhysicalWriteFault {
    #[serde(default)]
    pub direction: StrobeDirection,
    pub kind: StrobeFaultKind,
    pub operations: Vec<String>,
    pub expected_at: Option<SimTime>,
    pub expected_edge: Option<Edge>,
    pub actual_edge: Option<Edge>,
    pub detected_at: SimTime,
    pub ck_fs: u64,
    pub wl_cycles: u64,
    pub dqss_fs: i64,
    pub source: String,
}
impl PhysicalWriteFault {
    pub(crate) fn message(&self) -> String {
        if self.direction == StrobeDirection::Read {
            return match self.kind {
                StrobeFaultKind::MissingEdge => format!(
                    "missing READ WDQS edge at {} fs",
                    self.expected_at.unwrap_or(self.detected_at).0
                ),
                StrobeFaultKind::UnexpectedPhase => "unexpected READ WDQS phase/polarity".into(),
                StrobeFaultKind::ExtraEdge => "extra READ WDQS edge after train".into(),
                StrobeFaultKind::InvalidDifferential => {
                    "invalid READ WDQS differential state".into()
                }
            };
        }
        match self.kind {
            StrobeFaultKind::MissingEdge => format!(
                "missing WDQS edge at {} fs",
                self.expected_at.unwrap_or(self.detected_at).0
            ),
            StrobeFaultKind::UnexpectedPhase => "unexpected WDQS phase or polarity".into(),
            StrobeFaultKind::ExtraEdge => "extra WDQS edge after WRITE train".into(),
            StrobeFaultKind::InvalidDifferential => "invalid differential WDQS".into(),
        }
    }
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct WriteStrobeConfig {
    pub ck: SimDuration,
    pub wl: u64,
    pub dqss_fs: i64,
    pub setup: SimDuration,
    pub hold: SimDuration,
    pub source: String,
    /// Minimum data level width (Table 92 tDIPW); zero for none.
    #[serde(default)]
    pub pulse_width: SimDuration,
    /// Internal WDQS-to-latch delay (Table 92 tWDQS2DQ_I); zero samples on
    /// the WDQS edge (component fixtures only; profiles declare 150–900 ps).
    #[serde(default)]
    pub latch: SimDuration,
    /// Fixed per-lane latch offsets (DWORD-local names), signed fs.
    #[serde(default)]
    pub lane_offsets: std::collections::BTreeMap<String, i64>,
}
impl WriteStrobeConfig {
    /// The latch delay of `lane`: tWDQS2DQ_I plus its offset.
    fn lane_latch(&self, lane: &str) -> Result<SimDuration> {
        let d = self.latch.0 as i64 + self.lane_offsets.get(lane).copied().unwrap_or(0);
        u64::try_from(d)
            .map(SimDuration)
            .map_err(|_| "negative WRITE latch delay".into())
    }
    /// How long after its latch a sample stays provisional.
    fn confirmation(&self) -> u64 {
        self.hold
            .0
            .max(self.pulse_width.0.saturating_sub(self.setup.0))
    }
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ReceivedWriteBeat {
    pub at: SimTime,
    pub confirmed_at: SimTime,
    pub input: WriteInput,
    pub lane_reports: Vec<SampleReport>,
    #[serde(default)]
    pub metadata_reports: Vec<SampleReport>,
    /// DWORD loopback: the SEV lanes, sampled as raw data (section 6.8.2 f).
    #[serde(default)]
    pub raw_reports: Vec<SampleReport>,
    /// Set when an asynchronous reset at this time ended the hold window.
    #[serde(default)]
    pub reset_at: Option<SimTime>,
}
/// Produced from the receiver's exact schedule, never recomputed by consumers.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct WriteSampleDeclaration {
    pub index: u8,
    pub at: SimTime,
    pub setup_fs: u64,
    pub hold_until: SimTime,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct WriteEdgeDeclaration {
    pub operation: String,
    pub edges: Vec<(SimTime, Edge)>,
    pub data_last_edge: SimTime,
    pub samples: Vec<WriteSampleDeclaration>,
    pub source: String,
    pub timing: WriteStrobeConfig,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ReceivedWriteParity {
    pub at: SimTime,
    pub confirmed_at: SimTime,
    pub input: crate::data_parity::WriteParityInput,
    pub report: SampleReport,
    /// Set when an asynchronous reset at this time ended the hold window.
    #[serde(default)]
    pub reset_at: Option<SimTime>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct WriteStrobeBatch {
    pub beats: Vec<ReceivedWriteBeat>,
    pub parities: Vec<ReceivedWriteParity>,
    pub completed: bool,
    pub edge: Option<Edge>,
    pub invalid_clock: bool,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct WriteStrobeReceiver {
    sampler: ClockedSampler,
    config: WriteStrobeConfig,
    wdbi: bool,
    metadata: bool,
    /// DWORD loopback (MR7 OP0): DQ/DBI/ECC/SEV are raw data, nothing is
    /// DBI-decoded (section 6.8.2 f).
    #[serde(default)]
    loopback: bool,
    parity_latency: Option<u8>,
    parity_slots: std::collections::BTreeMap<SimTime, (String, u8)>,
    data_dbi: std::collections::BTreeMap<(String, u8), [crate::pins::Logic; 4]>,
    first_edge: SimTime,
    expected: std::collections::BTreeMap<SimTime, Edge>,
    data_slots: std::collections::BTreeMap<SimTime, (String, u8)>,
    ids: std::collections::BTreeSet<String>,
    frontier: Option<SimTime>,
    completed: bool,
    stopped: bool,
    contracts: std::collections::BTreeMap<String, (SimTime, SimTime)>,
    last_fault: Option<PhysicalWriteFault>,
    declarations: Vec<WriteEdgeDeclaration>,
}
impl WriteStrobeReceiver {
    pub fn new(transfer: String, command_at: SimTime, config: WriteStrobeConfig) -> Result<Self> {
        Self::new_with_dbi(transfer, command_at, config, false)
    }
    pub fn new_with_dbi(
        transfer: String,
        command_at: SimTime,
        config: WriteStrobeConfig,
        wdbi: bool,
    ) -> Result<Self> {
        Self::new_with_parity(transfer, command_at, config, wdbi, None)
    }
    pub fn new_with_parity(
        transfer: String,
        command_at: SimTime,
        config: WriteStrobeConfig,
        wdbi: bool,
        parity_latency: Option<u8>,
    ) -> Result<Self> {
        Self::new_with_metadata(transfer, command_at, config, wdbi, parity_latency, false)
    }
    pub fn new_with_metadata(
        transfer: String,
        command_at: SimTime,
        config: WriteStrobeConfig,
        wdbi: bool,
        parity_latency: Option<u8>,
        metadata: bool,
    ) -> Result<Self> {
        Self::build(
            transfer,
            command_at,
            config,
            wdbi,
            parity_latency,
            metadata,
            false,
        )
    }
    /// DWORD loopback WRITE (section 6.8.2 f, REF:6030–6042): the same WDQS
    /// train, latch and windows; DQ, DBI (with WDBI on), ECC and SEV are all
    /// sampled as raw lanes and none is decoded.
    pub fn new_loopback(
        transfer: String,
        command_at: SimTime,
        config: WriteStrobeConfig,
        wdbi: bool,
        parity_latency: Option<u8>,
    ) -> Result<Self> {
        Self::build(
            transfer,
            command_at,
            config,
            wdbi,
            parity_latency,
            true,
            true,
        )
    }
    fn build(
        transfer: String,
        command_at: SimTime,
        config: WriteStrobeConfig,
        wdbi: bool,
        parity_latency: Option<u8>,
        metadata: bool,
        loopback: bool,
    ) -> Result<Self> {
        if parity_latency.is_some_and(|pl| pl > 4) {
            return Err("reserved WRITE parity latency".into());
        }
        if transfer.trim().is_empty()
            || config.ck.0 == 0
            || !config.ck.0.is_multiple_of(4)
            || !(4..=19).contains(&config.wl)
            || config.setup.0 == 0
            || config.hold.0 == 0
            || config
                .setup
                .0
                .checked_add(config.hold.0)
                .is_none_or(|v| v >= config.ck.0 / 4)
        {
            return Err("invalid WRITE strobe contract".into());
        }
        let nominal = command_at
            .0
            .checked_add(
                (config.wl - 1)
                    .checked_mul(config.ck.0)
                    .ok_or("WL overflow")?,
            )
            .ok_or("WRITE strobe time overflow")?;
        let first = if config.dqss_fs >= 0 {
            nominal.checked_add(config.dqss_fs as u64)
        } else {
            nominal.checked_sub(config.dqss_fs.unsigned_abs())
        }
        .ok_or("tDQSS time overflow")?;
        if first < command_at.0 {
            return Err("WDQS preamble predates WRITE".into());
        }
        let end = first
            .checked_add(
                (config.ck.0 / 4)
                    .checked_mul(15 + u64::from(parity_latency.unwrap_or(0)) * 4)
                    .ok_or("burst overflow")?,
            )
            .ok_or("burst overflow")?;
        end.checked_add(config.hold.0)
            .and_then(|e| e.checked_add(config.latch.0))
            .ok_or("hold overflow")?;
        let mut definitions = vec![
            ("WDQS_t".into(), Direction::Input),
            ("WDQS_c".into(), Direction::Input),
        ];
        definitions.extend((0..32).map(|i| (format!("DQ{i}"), Direction::Bidirectional)));
        definitions.extend((0..4).map(|i| (format!("DBI{i}"), Direction::Bidirectional)));
        let mut lanes: Vec<_> = (0..32).map(|i| format!("DQ{i}")).collect();
        if wdbi {
            lanes.extend((0..4).map(|i| format!("DBI{i}")));
        }
        definitions.extend((0..2).map(|i| (format!("ECC{i}"), Direction::Bidirectional)));
        if metadata {
            lanes.extend((0..2).map(|i| format!("ECC{i}")));
        }
        definitions.extend((0..2).map(|i| (format!("SEV{i}"), Direction::Bidirectional)));
        if loopback {
            lanes.extend((0..2).map(|i| format!("SEV{i}")));
        }
        definitions.push(("DPAR".into(), Direction::Bidirectional));
        if parity_latency.is_some() {
            lanes.push("DPAR".into());
        }
        // Section 6.3.3.3: unmatched path, each lane latched tWDQS2DQ_I
        // (plus its fixed offset) after its WDQS edge.
        let latch: Vec<SimDuration> = if config.latch.0 == 0 && config.lane_offsets.is_empty() {
            vec![]
        } else {
            lanes
                .iter()
                .map(|lane| config.lane_latch(lane))
                .collect::<Result<Vec<_>>>()?
        };
        // A frame is confirmed once its latest lane is.
        let frame_confirmation =
            latch.iter().map(|d| d.0).max().unwrap_or(0) + config.confirmation();
        let sampler = ClockedSampler::new(
            PinBus::new(definitions)?,
            ClockedConfig {
                positive: "WDQS_t".into(),
                negative: "WDQS_c".into(),
                lanes,
                setup: config.setup,
                hold: config.hold,
                pulse_width: config.pulse_width,
                latch,
                rule: "WRITE tDIVW/tDIPW around the tWDQS2DQ_I latch (Table 92)".into(),
                source: config.source.clone(),
            },
        )?;
        let expected: std::collections::BTreeMap<SimTime, Edge> = (0..16
            + u64::from(parity_latency.unwrap_or(0)) * 4)
            .map(|i| {
                (
                    SimTime(first + i * (config.ck.0 / 4)),
                    if i % 2 == 0 {
                        Edge::Rising
                    } else {
                        Edge::Falling
                    },
                )
            })
            .collect();
        let data_slots: std::collections::BTreeMap<SimTime, (String, u8)> = (0..8u8)
            .map(|i| {
                (
                    SimTime(first + (u64::from(i) + 4) * (config.ck.0 / 4)),
                    (transfer.clone(), i),
                )
            })
            .collect();
        let parity_slots: std::collections::BTreeMap<_, _> = if let Some(pl) = parity_latency {
            (0..8u8)
                .map(|i| {
                    (
                        SimTime(
                            first
                                + config.ck.0 * u64::from(pl)
                                + (u64::from(i) + 4) * config.ck.0 / 4,
                        ),
                        (transfer.clone(), i),
                    )
                })
                .collect()
        } else {
            Default::default()
        };
        let declaration = WriteEdgeDeclaration {
            operation: transfer.clone(),
            data_last_edge: SimTime(first + 15 * config.ck.0 / 4),
            edges: expected.iter().map(|(at, edge)| (*at, *edge)).collect(),
            samples: data_slots
                .iter()
                .map(|(at, (_, index))| (*index, *at))
                .chain(
                    parity_slots
                        .iter()
                        .map(|(at, (_, index))| (*index + 8, *at)),
                )
                .map(|(index, at)| WriteSampleDeclaration {
                    index,
                    at,
                    setup_fs: config.setup.0,
                    hold_until: SimTime(at.0 + frame_confirmation),
                })
                .collect(),
            source: format!("JESD238B.01 §6.4.2/Figures 62–63; {}", config.source),
            timing: config.clone(),
        };
        Ok(Self {
            declarations: vec![declaration],
            sampler,
            wdbi,
            metadata,
            loopback,
            parity_latency,
            parity_slots,
            data_dbi: Default::default(),
            config,
            first_edge: SimTime(first),
            expected,
            data_slots,
            ids: std::collections::BTreeSet::from([transfer.clone()]),
            contracts: std::collections::BTreeMap::from([(
                transfer,
                (SimTime(first), SimTime(end)),
            )]),
            last_fault: None,
            frontier: None,
            completed: false,
            stopped: false,
        })
    }
    /// Add a command before its preamble starts. Data slots may not overlap;
    /// matching pre/postamble edges merge into a shared continuous WDQS train.
    /// tCCD and bank legality remain the protocol core's responsibility.
    pub fn append(&mut self, transfer: String, command_at: SimTime) -> Result<()> {
        if self.stopped || self.completed || self.ids.contains(&transfer) {
            return Err("closed train or duplicate WRITE transfer".into());
        }
        let candidate = Self::build(
            transfer.clone(),
            command_at,
            self.config.clone(),
            self.wdbi,
            self.parity_latency,
            self.metadata,
            self.loopback,
        )?;
        if self.frontier.is_some_and(|at| candidate.first_edge <= at)
            || candidate.first_edge.0.abs_diff(self.first_edge.0) % self.config.ck.0 != 0
        {
            return Err("WRITE train begins in closed time or incompatible CK phase".into());
        }
        if candidate
            .data_slots
            .keys()
            .any(|at| self.data_slots.contains_key(at))
        {
            return Err("overlapping WRITE data slots".into());
        }
        if candidate
            .expected
            .iter()
            .any(|(at, edge)| self.expected.get(at).is_some_and(|old| old != edge))
        {
            return Err("conflicting WRITE strobe polarity".into());
        }
        if candidate
            .parity_slots
            .keys()
            .any(|at| self.parity_slots.contains_key(at))
        {
            return Err("overlapping WRITE parity slots".into());
        }
        self.parity_slots.extend(candidate.parity_slots);
        self.declarations.extend(candidate.declarations);
        self.expected.extend(candidate.expected);
        self.data_slots.extend(candidate.data_slots);
        self.contracts.extend(candidate.contracts);
        self.ids.insert(transfer);
        Ok(())
    }

    pub(crate) fn take_declarations(&mut self) -> Vec<WriteEdgeDeclaration> {
        std::mem::take(&mut self.declarations)
    }
    pub fn last_fault(&self) -> Option<&PhysicalWriteFault> {
        self.last_fault.as_ref()
    }
    fn physical_failure(
        &mut self,
        at: SimTime,
        kind: StrobeFaultKind,
        actual_edge: Option<Edge>,
        message: String,
        expected: Option<(SimTime, Edge)>,
    ) -> String {
        let reference = expected.map_or(at, |(t, _)| t);
        let mut operations: Vec<_> = self
            .contracts
            .iter()
            .filter(|(_, (_, end))| *end >= reference)
            .map(|(id, _)| id.clone())
            .collect();
        if operations.is_empty()
            && let Some(last) = self.contracts.values().map(|(_, end)| *end).max()
        {
            operations = self
                .contracts
                .iter()
                .filter(|(_, (_, end))| *end == last)
                .map(|(id, _)| id.clone())
                .collect();
        }
        self.last_fault = Some(PhysicalWriteFault {
            direction: StrobeDirection::Write,
            kind,
            operations,
            expected_at: expected.map(|(t, _)| t),
            expected_edge: expected.map(|(_, edge)| edge),
            actual_edge,
            detected_at: at,
            ck_fs: self.config.ck.0,
            wl_cycles: self.config.wl,
            dqss_fs: self.config.dqss_fs,
            source: format!(
                "JESD238B.01 section 6.3.3.3; Figures 40-42; {}",
                self.config.source
            ),
        });
        message
    }
    pub fn stopped(&self) -> bool {
        self.stopped
    }
    pub fn next_completion(&self) -> Option<SimTime> {
        self.expected
            .first_key_value()
            .map(|(at, _)| *at)
            .into_iter()
            .chain(self.sampler.next_completion())
            .min()
    }

    /// The WDQS edge of the earliest frame whose latched evidence is not yet
    /// complete: the protocol frontier must stay before it.
    pub(crate) fn earliest_open_frame(&self) -> Option<SimTime> {
        self.sampler.earliest_open_frame()
    }
    pub(crate) fn next_sample_completion(&self) -> Option<SimTime> {
        self.sampler.next_completion()
    }
    pub fn advance(&mut self, at: SimTime, drives: &[PinDrive]) -> Result<WriteStrobeBatch> {
        let expected = self
            .expected
            .first_key_value()
            .map(|(at, edge)| (*at, *edge));
        self.advance_inner(at, drives, expected, true)
    }
    /// Integrated execution samples only. The common ledger independently
    /// assesses its declared obligations, including ticks without any drives.
    pub(crate) fn sample_managed(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
    ) -> Result<WriteStrobeBatch> {
        self.advance_inner(at, drives, None, false)
    }
    /// Functional reset at `at`: settle the samples taken before it on the
    /// evidence up to `at`, so their beats reach the ledger before the reset.
    pub(crate) fn settle_before_reset(&mut self, at: SimTime) -> Result<WriteStrobeBatch> {
        self.sampler.truncate_holds(at);
        let mut output = self.advance_inner(at, &[], None, false)?;
        for beat in &mut output.beats {
            beat.reset_at = Some(at);
        }
        for parity in &mut output.parities {
            parity.reset_at = Some(at);
        }
        Ok(output)
    }
    fn advance_inner(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
        expected: Option<(SimTime, Edge)>,
        check_contract: bool,
    ) -> Result<WriteStrobeBatch> {
        if self.stopped {
            return Err("WRITE strobe receiver stopped".into());
        }
        let batch = self.sampler.advance(at, drives)?;
        self.frontier = Some(at);
        let mut beats = Vec::new();
        let mut parities = Vec::new();
        for mut frame in batch.frames {
            if let Some((transfer, index)) = self.data_slots.remove(&frame.at) {
                let mut beat = Beat::default();
                for (lane, report) in frame.lanes.iter().take(32).enumerate() {
                    if let Some(value) = report.value.filter(|_| report.faults.is_empty()) {
                        beat.known_mask |= 1 << lane;
                        if value {
                            beat.value |= 1 << lane;
                        }
                    }
                }
                // JESD238B.01 6.2.1: DBI HIGH inverts its byte; ECC is
                // independent. Unknown/faulty DBI makes only that byte unknown.
                // DWORD loopback keeps the wire value (section 6.8.2 f).
                if self.wdbi && !self.loopback {
                    for byte in 0..4 {
                        let mask = 0xffu32 << (byte * 8);
                        let report = &frame.lanes[32 + byte];
                        match report.value.filter(|_| report.faults.is_empty()) {
                            Some(true) => beat.value ^= mask & beat.known_mask,
                            Some(false) => {}
                            None => {
                                beat.known_mask &= !mask;
                                beat.value &= !mask;
                            }
                        }
                    }
                }
                if self.wdbi && self.parity_latency.is_some() {
                    self.data_dbi.insert(
                        (transfer.clone(), index),
                        std::array::from_fn(|byte| {
                            let report = &frame.lanes[32 + byte];
                            match report.value.filter(|_| report.faults.is_empty()) {
                                Some(true) => crate::pins::Logic::One,
                                Some(false) => crate::pins::Logic::Zero,
                                None => crate::pins::Logic::X,
                            }
                        }),
                    );
                }
                let data_lane_count = if self.wdbi { 36 } else { 32 };
                let metadata_reports = if self.metadata {
                    frame.lanes[data_lane_count..data_lane_count + 2].to_vec()
                } else {
                    vec![]
                };
                if self.metadata {
                    let mut md = crate::memory::Metadata::default();
                    for (lane, r) in metadata_reports.iter().enumerate() {
                        if let Some(high) = r.value.filter(|_| r.faults.is_empty()) {
                            md.known_mask |= 1 << lane;
                            if high {
                                md.value |= 1 << lane;
                            }
                        }
                    }
                    beat.metadata = Some(md);
                }
                let data_reports = frame.lanes[..data_lane_count].to_vec();
                // DWORD loopback raw lanes: DBI as received (0 is assumed
                // with WDBI off, REF:6034), SEV as received (REF:6036).
                let (raw, raw_reports) = if self.loopback {
                    let mut raw = crate::loopback::RawLanes::default();
                    let known = |r: &SampleReport| r.value.filter(|_| r.faults.is_empty());
                    for byte in 0..4 {
                        let value = if self.wdbi {
                            known(&frame.lanes[32 + byte])
                        } else {
                            Some(false)
                        };
                        if let Some(high) = value {
                            raw.dbi_known |= 1 << byte;
                            raw.dbi |= u8::from(high) << byte;
                        }
                    }
                    let sev = frame.lanes[data_lane_count + 2..data_lane_count + 4].to_vec();
                    for (lane, r) in sev.iter().enumerate() {
                        if let Some(high) = known(r) {
                            raw.sev_known |= 1 << lane;
                            raw.sev |= u8::from(high) << lane;
                        }
                    }
                    (Some(raw), sev)
                } else {
                    (None, vec![])
                };
                beats.push(ReceivedWriteBeat {
                    at: frame.at,
                    confirmed_at: frame.confirmed_at,
                    input: WriteInput {
                        transfer,
                        index,
                        beat,
                        raw,
                    },
                    lane_reports: data_reports,
                    metadata_reports,
                    raw_reports,
                    reset_at: None,
                });
            }
            if let Some((transfer, index)) = self.parity_slots.remove(&frame.at) {
                let report = frame.lanes.pop().expect("declared DPAR sampling lane");
                let value = match report.value.filter(|_| report.faults.is_empty()) {
                    Some(true) => crate::pins::Logic::One,
                    Some(false) => crate::pins::Logic::Zero,
                    None => crate::pins::Logic::X,
                };
                let dbi = if self.wdbi {
                    self.data_dbi.remove(&(transfer.clone(), index))
                } else {
                    None
                };
                parities.push(ReceivedWriteParity {
                    at: frame.at,
                    confirmed_at: frame.confirmed_at,
                    input: crate::data_parity::WriteParityInput {
                        transfer,
                        index,
                        value,
                        dbi,
                    },
                    report,
                    reset_at: None,
                });
            }
        }
        let result = (|| {
            if !check_contract {
                if batch.edge.is_some() {
                    self.expected.remove(&at);
                }
                return Ok(self.expected.is_empty()
                    && self.data_slots.is_empty()
                    && self.parity_slots.is_empty()
                    && self.sampler.next_completion().is_none());
            }
            if batch.invalid_clock {
                return Err(self.physical_failure(
                    at,
                    StrobeFaultKind::InvalidDifferential,
                    batch.edge,
                    "invalid differential WDQS".into(),
                    expected,
                ));
            }
            if let Some((expected_at, polarity)) = expected {
                let expected = expected_at;
                if at > expected || (at == expected && batch.edge.is_none()) {
                    return Err(self.physical_failure(
                        at,
                        StrobeFaultKind::MissingEdge,
                        batch.edge,
                        format!("missing WDQS edge at {} fs", expected.0),
                        Some((expected, polarity)),
                    ));
                }
                if let Some(edge) = batch.edge {
                    if at != expected || edge != polarity {
                        return Err(self.physical_failure(
                            at,
                            StrobeFaultKind::UnexpectedPhase,
                            Some(edge),
                            "unexpected WDQS phase or polarity".into(),
                            Some((expected, polarity)),
                        ));
                    }
                    self.expected.remove(&expected);
                }
            } else if batch.edge.is_some() {
                return Err(self.physical_failure(
                    at,
                    StrobeFaultKind::ExtraEdge,
                    batch.edge,
                    "extra WDQS edge after WRITE train".into(),
                    None,
                ));
            }
            let finished = self.expected.is_empty()
                && self.data_slots.is_empty()
                && self.parity_slots.is_empty()
                && self.sampler.next_completion().is_none();
            let completed = finished && !self.completed;
            self.completed |= finished;
            Ok(completed)
        })();
        match result {
            Ok(completed) => Ok(WriteStrobeBatch {
                beats,
                parities,
                completed,
                edge: batch.edge,
                invalid_clock: batch.invalid_clock,
            }),
            Err(error) => {
                self.stopped = true;
                Err(error)
            }
        }
    }
}
