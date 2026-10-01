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
                .chain((0..32).map(|i| (format!("DQ{i}"), Direction::Bidirectional))),
            )?,
            last: Beat {
                value: 0,
                known_mask: u32::MAX,
            },
            initialized: false,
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
        if controller
            .iter()
            .any(|d| d.driver != Driver::Controller || !d.pin.starts_with("DQ"))
        {
            return Err("external READ bus updates must be controller DQ drives".into());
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
                }
                ReadPinAction::Data(beat) => {
                    self.last = *beat;
                    for (lane, value) in drive_dword(*beat).into_iter().enumerate() {
                        device.insert(format!("DQ{lane}"), value);
                    }
                }
                ReadPinAction::Release => {
                    for lane in 0..32 {
                        device.insert(format!("DQ{lane}"), Logic::Z);
                    }
                }
                ReadPinAction::ResetHistory => {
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
