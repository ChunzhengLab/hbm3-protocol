//! Resolved nominal READ output pins, including byte-staggered predrive.
use crate::{
    Result,
    memory::Beat,
    pins::{Direction, Driver, Edge, Logic, PinBus, PinDrive, ResolvedPin, drive_dword},
    types::SimTime,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub enum ReadPinAction {
    /// EXTEST (section 13.5.2): the device drives exactly these physical
    /// bus pins (Z under EXTEST_RX, the WBR under EXTEST_TX); None leaves
    /// boundary scan.
    Boundary(Option<BTreeMap<String, Logic>>),
    Rdqs(Edge),
    PreconditionOdd,
    PreconditionEven,
    Data(Beat),
    /// DWORD loopback READ beat (section 6.8.2 f/g): raw DQ, DBI (driven
    /// only with RDBI), ECC and SEV, nothing encoded; DPAR carries the copy.
    LoopbackData(Beat, crate::loopback::RawLanes, Logic),
    /// Table 92 window class `c` takes the cached beat (see `set_windows`).
    DataValid(u8),
    /// Window class `c` leaves its guaranteed window: driven lanes go X.
    DataInvalid(u8),
    Release,
    LowPower,
    Wake,
    ParityPrecondition,
    Parity(Logic),
    ParityValid,
    ParityInvalid,
    ParityRelease,
    Derr(Logic),
    AlignmentMode(bool),
    AlignmentResult(Logic),
    DcmMode(bool),
    DcmResult(Logic),
    ResetHistory,
    ReadDbi(bool),
    ReadMetadata(bool),
    ReadSeverity(bool),
    Severity([Logic; 2]),
    InterfaceUndefined,
    InterfaceDefault,
    ChannelIdentification(bool),
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReadPinSnapshot {
    pub at: SimTime,
    pub pins: BTreeMap<String, ResolvedPin>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ReadPinBus {
    bus: PinBus,
    #[serde(default)]
    boundary: Option<BTreeMap<String, Logic>>,
    /// Lane repair (section 6.7.2): logical -> physical names and repaired
    /// bumps; empty means the identity mapping.
    #[serde(default)]
    lane_out: BTreeMap<String, String>,
    #[serde(default)]
    lane_disabled: std::collections::BTreeSet<String>,
    /// Logical DQ/DBI/ECC lanes of each Table 92 window class; empty: a beat
    /// drives every lane at once and holds until the next.
    #[serde(default)]
    windows: Vec<Vec<String>>,
    /// The current beat's lane values (and parity), driven class by class.
    #[serde(default)]
    pending: BTreeMap<String, Logic>,
    #[serde(default)]
    pending_parity: Option<Logic>,
    /// A loopback READ drives DPAR with its DQ2 copy until release.
    #[serde(default)]
    loopback_dpar: bool,
    encoder: crate::dbi::DbiEncoder,
    last_parity: Logic,
    normal_derr: Logic,
    alignment: bool,
    dcm: bool,
    low_power: bool,
    initialized: bool,
    rdbi: bool,
    metadata: bool,
    last_metadata: [Logic; 2],
    severity: bool,
    last_severity: [Logic; 2],
    interface_undefined: bool,
    channel_identification: Option<bool>,
}
impl ReadPinBus {
    pub fn new() -> Result<Self> {
        Ok(Self {
            boundary: None,
            bus: PinBus::new(
                [
                    ("RDQS_t".into(), Direction::Output),
                    ("RDQS_c".into(), Direction::Output),
                    ("DPAR".into(), Direction::Bidirectional),
                    ("DERR".into(), Direction::Output),
                ]
                .into_iter()
                .chain((0..32).map(|i| (format!("DQ{i}"), Direction::Bidirectional)))
                .chain((0..4).map(|i| (format!("DBI{i}"), Direction::Bidirectional)))
                .chain((0..2).map(|i| (format!("ECC{i}"), Direction::Bidirectional)))
                .chain((0..2).map(|i| (format!("SEV{i}"), Direction::Bidirectional)))
                .chain((0..2).map(|i| (format!("RD{i}"), Direction::Bidirectional))),
            )?,
            encoder: Default::default(),
            last_parity: Logic::X,
            normal_derr: Logic::Zero,
            alignment: false,
            dcm: false,
            low_power: false,
            initialized: false,
            rdbi: false,
            metadata: false,
            last_metadata: [Logic::Zero; 2],
            severity: false,
            last_severity: [Logic::Zero; 2],
            interface_undefined: false,
            channel_identification: None,
            lane_out: BTreeMap::new(),
            lane_disabled: Default::default(),
            windows: vec![],
            pending: BTreeMap::new(),
            pending_parity: None,
            loopback_dpar: false,
        })
    }
    /// Install the Table 92 window classes (logical lanes per class).
    pub(crate) fn set_windows(&mut self, windows: Vec<Vec<String>>) {
        self.windows = windows;
    }
    /// Install this PC's lane repair view (logical -> physical, repaired).
    pub(crate) fn set_lane_map(
        &mut self,
        out: BTreeMap<String, String>,
        disabled: std::collections::BTreeSet<String>,
    ) {
        self.lane_out = out;
        self.lane_disabled = disabled;
    }
    fn physical(&self, logical: &str) -> String {
        self.lane_out
            .get(logical)
            .cloned()
            .unwrap_or_else(|| logical.to_string())
    }
    /// Physical byte parity of a DWORD bump (section 6.7.2: RD0 sits in an
    /// even byte, RD1 in an odd one); None for non-DWORD pins.
    fn physical_odd(pin: &str) -> Option<bool> {
        let number = |prefix: &str| {
            pin.strip_prefix(prefix)
                .and_then(|n| n.parse::<usize>().ok())
        };
        number("DQ")
            .map(|i| (i / 8) % 2 == 1)
            .or_else(|| number("DBI").map(|b| b % 2 == 1))
            .or_else(|| number("ECC").map(|l| l == 1))
            .or_else(|| number("SEV").map(|l| l == 1))
            .or_else(|| number("RD").map(|r| r == 1))
    }
    pub fn inspect(&self, pin: &str) -> Result<&ResolvedPin> {
        self.bus.inspect(pin)
    }
    pub fn advance(
        &mut self,
        at: SimTime,
        controller: &[PinDrive],
        actions: &[ReadPinAction],
    ) -> Result<ReadPinSnapshot> {
        let mut staged = self.clone();
        let result = staged.apply(at, controller, actions)?;
        *self = staged;
        Ok(result)
    }
    fn apply(
        &mut self,
        at: SimTime,
        controller: &[PinDrive],
        actions: &[ReadPinAction],
    ) -> Result<ReadPinSnapshot> {
        if controller.iter().any(|d| {
            d.driver != Driver::Controller
                || (!d.pin.starts_with("DQ")
                    && !d.pin.starts_with("DBI")
                    && d.pin != "DPAR"
                    && !d.pin.starts_with("ECC")
                    && !d.pin.starts_with("SEV")
                    && !matches!(d.pin.as_str(), "RD0" | "RD1"))
        }) {
            return Err(
                "external READ bus updates must be controller DQ/DBI/ECC/SEV/DPAR/RD drives".into(),
            );
        }
        let mut device = BTreeMap::new();
        if !self.initialized {
            device.insert("RDQS_t".into(), Logic::Zero);
            device.insert("RDQS_c".into(), Logic::One);
            device.insert("DERR".into(), Logic::Zero);
        }
        // A window class takes the beat cached at the same instant, whatever
        // order the session collected the beat and its window events in.
        let entering = |a: &&ReadPinAction| {
            matches!(a, ReadPinAction::DataValid(_) | ReadPinAction::ParityValid)
        };
        for action in actions
            .iter()
            .filter(|a| !entering(a))
            .chain(actions.iter().filter(entering))
        {
            match action {
                ReadPinAction::Boundary(map) => {
                    self.boundary.clone_from(map);
                }
                ReadPinAction::InterfaceUndefined => {
                    self.interface_undefined = true;
                    self.channel_identification = None;
                }
                ReadPinAction::InterfaceDefault => {
                    self.interface_undefined = false;
                    self.channel_identification = None;
                    self.encoder = Default::default();
                    self.pending.clear();
                    self.pending_parity = None;
                    self.normal_derr = Logic::Zero;
                    device.insert("RDQS_t".into(), Logic::Zero);
                    device.insert("RDQS_c".into(), Logic::One);
                    device.insert("DERR".into(), Logic::Zero);
                    for name in dword_pins() {
                        device.insert(name, Logic::Z);
                    }
                }
                ReadPinAction::ChannelIdentification(high) => {
                    self.interface_undefined = false;
                    self.channel_identification = Some(*high);
                }
                ReadPinAction::Rdqs(edge) => {
                    device.insert(
                        "RDQS_t".into(),
                        if *edge == Edge::Rising {
                            Logic::One
                        } else {
                            Logic::Zero
                        },
                    );
                    device.insert(
                        "RDQS_c".into(),
                        if *edge == Edge::Rising {
                            Logic::Zero
                        } else {
                            Logic::One
                        },
                    );
                }
                ReadPinAction::PreconditionOdd | ReadPinAction::PreconditionEven => {
                    // Output drivers of a physical byte enable together; a
                    // remapped lane follows the byte of its bump (RD0 even,
                    // RD1 odd; section 6.7.2), not of its logical lane.
                    let odd = matches!(action, ReadPinAction::PreconditionOdd);
                    let mut values = BTreeMap::new();
                    for (lane, value) in drive_dword(self.encoder.last).into_iter().enumerate() {
                        values.insert(format!("DQ{lane}"), value);
                    }
                    for lane in 0..2 {
                        values.insert(
                            format!("SEV{lane}"),
                            if self.severity {
                                self.last_severity[lane]
                            } else {
                                Logic::Z
                            },
                        );
                        values.insert(
                            format!("ECC{lane}"),
                            if self.metadata {
                                self.last_metadata[lane]
                            } else {
                                Logic::Z
                            },
                        );
                    }
                    for byte in 0..4 {
                        values.insert(
                            format!("DBI{byte}"),
                            if self.rdbi {
                                self.encoder.last_dbi[byte]
                            } else {
                                Logic::Z
                            },
                        );
                    }
                    for (logical, value) in values {
                        if Self::physical_odd(&self.physical(&logical)) == Some(odd) {
                            device.insert(logical, value);
                        }
                    }
                }
                ReadPinAction::Data(beat) => {
                    // Encoded once per beat (DBI history), then driven at
                    // once or cached for the window classes.
                    let mut values = BTreeMap::new();
                    if self.metadata {
                        self.last_metadata = beat.metadata.unwrap_or_default().logic();
                    }
                    for lane in 0..2 {
                        values.insert(
                            format!("ECC{lane}"),
                            if self.metadata {
                                self.last_metadata[lane]
                            } else {
                                Logic::Z
                            },
                        );
                    }
                    let (encoded, dbi) = self.encoder.encode(*beat, self.rdbi)?;
                    for (byte, value) in dbi.into_iter().enumerate() {
                        values.insert(
                            format!("DBI{byte}"),
                            if self.rdbi { value } else { Logic::Z },
                        );
                    }
                    for (lane, value) in drive_dword(encoded).into_iter().enumerate() {
                        values.insert(format!("DQ{lane}"), value);
                    }
                    if self.windows.is_empty() {
                        device.extend(values);
                    } else {
                        self.pending = values;
                    }
                }
                ReadPinAction::LoopbackData(beat, raw, dpar) => {
                    let bit = |known: u8, value: u8, i: usize| {
                        if known >> i & 1 == 0 {
                            Logic::X
                        } else if value >> i & 1 != 0 {
                            Logic::One
                        } else {
                            Logic::Zero
                        }
                    };
                    let md = beat.metadata.unwrap_or_default();
                    let mut values = BTreeMap::new();
                    for (lane, value) in drive_dword(*beat).into_iter().enumerate() {
                        values.insert(format!("DQ{lane}"), value);
                    }
                    for byte in 0..4 {
                        values.insert(
                            format!("DBI{byte}"),
                            if self.rdbi {
                                bit(raw.dbi_known, raw.dbi, byte)
                            } else {
                                Logic::Z
                            },
                        );
                    }
                    for lane in 0..2 {
                        values.insert(format!("ECC{lane}"), bit(md.known_mask, md.value, lane));
                        device.insert(format!("SEV{lane}"), bit(raw.sev_known, raw.sev, lane));
                    }
                    device.insert("DPAR".into(), *dpar);
                    self.loopback_dpar = true;
                    if self.windows.is_empty() {
                        device.extend(values);
                    } else {
                        self.pending = values;
                    }
                }
                ReadPinAction::DataValid(class) => {
                    for lane in self
                        .windows
                        .get(usize::from(*class))
                        .ok_or("unknown READ window class")?
                    {
                        if let Some(value) = self.pending.get(lane) {
                            device.insert(lane.clone(), *value);
                        }
                    }
                }
                ReadPinAction::DataInvalid(class) => {
                    for lane in self
                        .windows
                        .get(usize::from(*class))
                        .ok_or("unknown READ window class")?
                    {
                        if self.pending.get(lane).is_some_and(|v| *v != Logic::Z) {
                            device.insert(lane.clone(), Logic::X);
                        }
                    }
                }
                ReadPinAction::Release | ReadPinAction::LowPower => {
                    if matches!(action, ReadPinAction::LowPower) {
                        self.low_power = true;
                        self.normal_derr = Logic::Zero;
                        device.insert("RDQS_t".into(), Logic::Zero);
                        device.insert("RDQS_c".into(), Logic::One);
                        device.insert("DERR".into(), Logic::Zero);
                        device.insert("DPAR".into(), Logic::Z);
                    }
                    for lane in 0..2 {
                        device.insert(format!("SEV{lane}"), Logic::Z);
                    }
                    for lane in 0..2 {
                        device.insert(format!("ECC{lane}"), Logic::Z);
                    }
                    if std::mem::take(&mut self.loopback_dpar) {
                        device.insert("DPAR".into(), Logic::Z);
                    }
                    for lane in 0..32 {
                        device.insert(format!("DQ{lane}"), Logic::Z);
                    }
                    for byte in 0..4 {
                        device.insert(format!("DBI{byte}"), Logic::Z);
                    }
                }
                ReadPinAction::Wake => {
                    self.low_power = false;
                    self.normal_derr = Logic::Zero;
                    device.insert(
                        "DERR".into(),
                        if self.dcm || self.alignment {
                            Logic::X
                        } else {
                            Logic::Zero
                        },
                    );
                }
                ReadPinAction::ParityPrecondition => {
                    device.insert("DPAR".into(), self.last_parity);
                }
                ReadPinAction::Parity(value) => {
                    self.last_parity = *value;
                    if self.windows.is_empty() {
                        device.insert("DPAR".into(), *value);
                    } else {
                        self.pending_parity = Some(*value);
                    }
                }
                ReadPinAction::ParityValid => {
                    if let Some(value) = self.pending_parity {
                        device.insert("DPAR".into(), value);
                    }
                }
                ReadPinAction::ParityInvalid => {
                    if self.pending_parity.is_some() {
                        device.insert("DPAR".into(), Logic::X);
                    }
                }
                ReadPinAction::ParityRelease => {
                    device.insert("DPAR".into(), Logic::Z);
                }
                ReadPinAction::Derr(value) => {
                    self.normal_derr = *value;
                    if !self.low_power && !self.alignment && !self.dcm {
                        device.insert("DERR".into(), *value);
                    }
                }
                ReadPinAction::AlignmentMode(enabled) => {
                    self.alignment = *enabled;
                    if !self.low_power && (*enabled || !self.dcm) {
                        device.insert(
                            "DERR".into(),
                            if *enabled { Logic::X } else { self.normal_derr },
                        );
                    }
                }
                ReadPinAction::AlignmentResult(value) => {
                    if !self.low_power && self.alignment && !self.dcm {
                        device.insert("DERR".into(), *value);
                    }
                }
                ReadPinAction::DcmMode(enabled) => {
                    self.dcm = *enabled;
                    if !self.low_power && (*enabled || !self.alignment) {
                        device.insert(
                            "DERR".into(),
                            if *enabled { Logic::X } else { self.normal_derr },
                        );
                    }
                }
                ReadPinAction::DcmResult(value) => {
                    if !self.low_power && self.dcm {
                        device.insert("DERR".into(), *value);
                    }
                }
                ReadPinAction::ReadSeverity(enabled) => {
                    self.severity = *enabled;
                    if !enabled {
                        for lane in 0..2 {
                            device.insert(format!("SEV{lane}"), Logic::Z);
                        }
                    }
                }
                ReadPinAction::Severity(values) => {
                    if self.severity {
                        self.last_severity = *values;
                    }
                    for (lane, value) in values.iter().enumerate() {
                        device.insert(
                            format!("SEV{lane}"),
                            if self.severity { *value } else { Logic::Z },
                        );
                    }
                }
                ReadPinAction::ReadMetadata(enabled) => {
                    self.metadata = *enabled;
                    if !enabled {
                        for lane in 0..2 {
                            device.insert(format!("ECC{lane}"), Logic::Z);
                        }
                    }
                }
                ReadPinAction::ReadDbi(enabled) => {
                    self.rdbi = *enabled;
                    if !enabled {
                        for byte in 0..4 {
                            device.insert(format!("DBI{byte}"), Logic::Z);
                        }
                    }
                }
                ReadPinAction::ResetHistory => {
                    self.encoder = Default::default();
                    self.last_parity = Logic::X;
                    self.last_metadata = [Logic::Zero; 2];
                    self.last_severity = [Logic::Zero; 2];
                }
            }
        }
        if self.interface_undefined {
            for name in dword_pins().chain(["RDQS_t", "RDQS_c", "DERR"].map(str::to_owned)) {
                device.insert(name, Logic::X);
            }
        } else if let Some(high) = self.channel_identification {
            for name in dword_pins() {
                device.insert(name, if high { Logic::One } else { Logic::Z });
            }
            device.insert("RDQS_t".into(), Logic::Zero);
            device.insert("RDQS_c".into(), Logic::One);
            device.insert("DERR".into(), Logic::Zero);
        }
        // Logical lanes onto their bumps; repaired bumps are tri-stated
        // (section 6.7.2). Non-DWORD names pass through unchanged.
        let mut physical: BTreeMap<String, Logic> = BTreeMap::new();
        for (pin, value) in device {
            physical.insert(self.physical(&pin), value);
        }
        for pin in &self.lane_disabled {
            physical.insert(pin.clone(), Logic::Z);
        }
        // Boundary scan acts on the bumps themselves, repaired ones included.
        if let Some(boundary) = &self.boundary {
            for name in dword_pins().chain(["RDQS_t", "RDQS_c", "DERR"].map(str::to_owned)) {
                physical.insert(
                    name.clone(),
                    boundary.get(&name).copied().unwrap_or(Logic::Z),
                );
            }
        }
        let mut updates = controller.to_vec();
        updates.extend(physical.into_iter().map(|(pin, value)| PinDrive {
            pin,
            driver: Driver::Device,
            value,
        }));
        let pins = self.bus.resolve(at, &updates)?;
        self.initialized = true;
        Ok(ReadPinSnapshot { at, pins })
    }
}
fn dword_pins() -> impl Iterator<Item = String> {
    (0..32)
        .map(|i| format!("DQ{i}"))
        .chain((0..4).map(|i| format!("DBI{i}")))
        .chain((0..2).map(|i| format!("ECC{i}")))
        .chain((0..2).map(|i| format!("SEV{i}")))
        .chain((0..2).map(|i| format!("RD{i}")))
        .chain(Some("DPAR".into()))
}
