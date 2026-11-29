//! Digital resolution primitives. These do not model analog thresholds or drive strength.
use crate::{Result, types::SimTime};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Logic {
    Zero,
    One,
    X,
    Z,
}
impl Logic {
    pub fn known(self) -> Option<bool> {
        match self {
            Self::Zero => Some(false),
            Self::One => Some(true),
            _ => None,
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Driver {
    Controller,
    Device,
}
/// Direction is relative to the HBM device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Direction {
    Input,
    Output,
    Bidirectional,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PinDrive {
    pub pin: String,
    pub driver: Driver,
    pub value: Logic,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ResolvedPin {
    pub value: Logic,
    /// Multiple non-Z drivers are a conflict even when their values agree.
    pub contention: bool,
    pub drivers: BTreeMap<Driver, Logic>,
    pub changed_at: Option<SimTime>,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Pin {
    direction: Direction,
    state: ResolvedPin,
}
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct PinBus {
    pins: BTreeMap<String, Pin>,
    frontier: Option<SimTime>,
}
impl PinBus {
    pub fn new(definitions: impl IntoIterator<Item = (String, Direction)>) -> Result<Self> {
        let mut bus = Self::default();
        for (name, direction) in definitions {
            if name.is_empty() || bus.pins.contains_key(&name) {
                return Err("empty or duplicate pin name".into());
            }
            bus.pins.insert(
                name,
                Pin {
                    direction,
                    state: ResolvedPin {
                        value: Logic::Z,
                        contention: false,
                        drivers: BTreeMap::new(),
                        changed_at: None,
                    },
                },
            );
        }
        Ok(bus)
    }
    pub fn inspect(&self, pin: &str) -> Result<&ResolvedPin> {
        self.pins
            .get(pin)
            .map(|p| &p.state)
            .ok_or_else(|| format!("unknown pin {pin}"))
    }
    /// One complete physical-time drive batch; validate before mutating anything.
    /// Electrical faults remain observable states, rather than rejected inputs.
    pub fn resolve(
        &mut self,
        at: SimTime,
        drives: &[PinDrive],
    ) -> Result<BTreeMap<String, ResolvedPin>> {
        if self.frontier.is_some_and(|previous| at <= previous) {
            return Err("pin batch must be later than closed frontier".into());
        }
        let mut seen = BTreeSet::new();
        for drive in drives {
            let pin = self
                .pins
                .get(&drive.pin)
                .ok_or_else(|| format!("unknown pin {}", drive.pin))?;
            if !seen.insert((&drive.pin, drive.driver)) {
                return Err("duplicate driver update in pin batch".into());
            }
            if !matches!(
                (pin.direction, drive.driver),
                (Direction::Bidirectional, _)
                    | (Direction::Input, Driver::Controller)
                    | (Direction::Output, Driver::Device)
            ) {
                return Err(format!("driver direction mismatch on {}", drive.pin));
            }
        }
        for drive in drives {
            let pin = self.pins.get_mut(&drive.pin).expect("validated pin");
            if drive.value == Logic::Z {
                pin.state.drivers.remove(&drive.driver);
            } else {
                pin.state.drivers.insert(drive.driver, drive.value);
            }
        }
        for pin in self.pins.values_mut() {
            let contention = pin.state.drivers.len() > 1;
            let value = pin
                .state
                .drivers
                .values()
                .copied()
                .reduce(|a, b| if a == b { a } else { Logic::X })
                .unwrap_or(Logic::Z);
            if value != pin.state.value || contention != pin.state.contention {
                pin.state.changed_at = Some(at);
            }
            pin.state.value = value;
            pin.state.contention = contention;
        }
        self.frontier = Some(at);
        Ok(self
            .pins
            .iter()
            .map(|(name, p)| (name.clone(), p.state.clone()))
            .collect())
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Edge {
    Rising,
    Falling,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct DifferentialSample {
    pub edge: Option<Edge>,
    pub invalid: bool,
}
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct DifferentialReceiver {
    previous: Option<bool>,
}
impl DifferentialReceiver {
    /// Only a direct transition between complementary, uncontended states is an edge.
    /// Unknown/invalid states erase history, preventing an invented recovery edge.
    pub fn sample(&mut self, positive: &ResolvedPin, negative: &ResolvedPin) -> DifferentialSample {
        let current = match (positive.value.known(), negative.value.known()) {
            (Some(p), Some(n)) if p != n && !positive.contention && !negative.contention => Some(p),
            _ => None,
        };
        let edge = match (self.previous, current) {
            (Some(false), Some(true)) => Some(Edge::Rising),
            (Some(true), Some(false)) => Some(Edge::Falling),
            _ => None,
        };
        self.previous = current;
        DifferentialSample {
            edge,
            invalid: current.is_none(),
        }
    }
}

/// Sample one DWORD, least significant lane first. Contended lanes are poisoned
/// even when digital resolution gives a known level (conservative fault policy).
/// The index in a numbered pin name such as `DQ17`: the digits after
/// `prefix`, in canonical form only (no sign, no leading zero), so `DQ017`
/// or `DQ+1` names no pin rather than aliasing `DQ17` or `DQ1`.
pub fn pin_number(name: &str, prefix: &str) -> Option<usize> {
    let digits = name.strip_prefix(prefix)?;
    let canonical = !digits.is_empty()
        && digits.bytes().all(|b| b.is_ascii_digit())
        && (digits == "0" || !digits.starts_with('0'));
    canonical.then(|| digits.parse().ok()).flatten()
}
pub fn sample_dword(pins: [&ResolvedPin; 32]) -> crate::memory::Beat {
    let mut beat = crate::memory::Beat::default();
    for (lane, pin) in pins.into_iter().enumerate() {
        if let Some(bit) = pin.value.known().filter(|_| !pin.contention) {
            beat.known_mask |= 1 << lane;
            if bit {
                beat.value |= 1 << lane;
            }
        }
    }
    beat
}
/// Unknown stored data drives X; releasing DQ to Z is a separate bus action.
pub fn drive_dword(beat: crate::memory::Beat) -> [Logic; 32] {
    std::array::from_fn(|lane| {
        if beat.known_mask & (1 << lane) == 0 {
            Logic::X
        } else if beat.value & (1 << lane) == 0 {
            Logic::Zero
        } else {
            Logic::One
        }
    })
}
