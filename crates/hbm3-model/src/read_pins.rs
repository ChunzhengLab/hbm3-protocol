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
    Rdqs(Edge),
    PreconditionOdd,
    PreconditionEven,
    Data(Beat),
    Release,
    ResetHistory,
    ReadDbi(bool),
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReadPinSnapshot {
    pub at: SimTime,
    pub pins: BTreeMap<String, ResolvedPin>,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct ReadPinBus {
    bus: PinBus,
    last: Beat,
    initialized: bool,
    rdbi: bool,
    last_dbi: [Logic; 4],
}
impl ReadPinBus {
    pub fn new() -> Result<Self> {
        Ok(Self {
            bus: PinBus::new(
                [
                    ("RDQS_t".into(), Direction::Output),
                    ("RDQS_c".into(), Direction::Output),
                ]
                .into_iter()
                .chain((0..32).map(|i| (format!("DQ{i}"), Direction::Bidirectional)))
                .chain((0..4).map(|i| (format!("DBI{i}"), Direction::Bidirectional))),
            )?,
            last: Beat {
                value: 0,
                known_mask: u32::MAX,
            },
            initialized: false,
            rdbi: false,
            last_dbi: [Logic::Zero; 4],
        })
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
                || (!d.pin.starts_with("DQ") && !d.pin.starts_with("DBI"))
        }) {
            return Err("external READ bus updates must be controller DQ/DBI drives".into());
        }
        let mut device = BTreeMap::new();
        if !self.initialized {
            device.insert("RDQS_t".into(), Logic::Zero);
            device.insert("RDQS_c".into(), Logic::One);
        }
        for action in actions {
            match action {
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
                    let odd = matches!(action, ReadPinAction::PreconditionOdd);
                    for (lane, value) in drive_dword(self.last).into_iter().enumerate() {
                        if (lane / 8) % 2 == usize::from(odd) {
                            device.insert(format!("DQ{lane}"), value);
                        }
                    }
                    for byte in 0..4 {
                        if byte % 2 == usize::from(odd) {
                            device.insert(
                                format!("DBI{byte}"),
                                if self.rdbi {
                                    self.last_dbi[byte]
                                } else {
                                    Logic::Z
                                },
                            );
                        }
                    }
                }
                ReadPinAction::Data(beat) => {
                    let mut encoded = *beat;
                    if self.rdbi {
                        for byte in 0..4 {
                            let shift = byte * 8;
                            let mask = 0xffu32 << shift;
                            let comparable =
                                (self.last.known_mask & beat.known_mask & mask) >> shift;
                            let fixed = (((self.last.value ^ beat.value) >> shift) & comparable)
                                .count_ones();
                            let uncertain = 8 - comparable.count_ones();
                            let mut choice = None;
                            let mut ambiguous = false;
                            for count in fixed..=fixed + uncertain {
                                for prior in [false, true] {
                                    if self.last_dbi[byte]
                                        .known()
                                        .is_some_and(|known| known != prior)
                                    {
                                        continue;
                                    }
                                    let invert = count > 4 || (count == 4 && prior);
                                    if choice.is_some_and(|previous| previous != invert) {
                                        ambiguous = true;
                                    }
                                    choice = Some(invert);
                                }
                            }
                            if ambiguous {
                                encoded.known_mask &= !mask;
                                encoded.value &= !mask;
                                self.last_dbi[byte] = Logic::X;
                            } else {
                                let invert = choice.unwrap();
                                self.last_dbi[byte] = if invert { Logic::One } else { Logic::Zero };
                                if invert {
                                    encoded.value ^= mask & encoded.known_mask;
                                }
                            }
                            device.insert(format!("DBI{byte}"), self.last_dbi[byte]);
                        }
                    } else {
                        self.last_dbi = [Logic::Zero; 4];
                        for byte in 0..4 {
                            device.insert(format!("DBI{byte}"), Logic::Z);
                        }
                    }
                    self.last = encoded;
                    for (lane, value) in drive_dword(encoded).into_iter().enumerate() {
                        device.insert(format!("DQ{lane}"), value);
                    }
                }
                ReadPinAction::Release => {
                    for lane in 0..32 {
                        device.insert(format!("DQ{lane}"), Logic::Z);
                    }
                    for byte in 0..4 {
                        device.insert(format!("DBI{byte}"), Logic::Z);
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
                    self.last_dbi = [Logic::Zero; 4];
                    self.last = Beat {
                        value: 0,
                        known_mask: u32::MAX,
                    }
                }
            }
        }
        let mut updates = controller.to_vec();
        updates.extend(device.into_iter().map(|(pin, value)| PinDrive {
            pin,
            driver: Driver::Device,
            value,
        }));
        let pins = self.bus.resolve(at, &updates)?;
        self.initialized = true;
        Ok(ReadPinSnapshot { at, pins })
    }
}
