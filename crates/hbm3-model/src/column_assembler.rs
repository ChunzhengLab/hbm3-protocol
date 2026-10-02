//! JESD238B.01 Table 31: column address assembly over rising/falling CK.
use crate::{
    Result,
    act::Catalog,
    clocked::SampleFrame,
    device::{BankKey, Command},
    pins::Edge,
    types::{Address, SimDuration, SimTime},
};
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct SampledColumn {
    pub command: Command,
    pub start_rise: SimTime,
    pub decode_complete: SimTime,
    pub confirmed_at: SimTime,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct ColumnAssembler {
    catalog: Catalog,
    density: String,
    half: SimDuration,
    pending: Option<SampleFrame>,
    frontier: Option<SimTime>,
}
impl ColumnAssembler {
    pub(crate) fn set_half_period(&mut self, half: SimDuration) -> Result<()> {
        if half.0 == 0 {
            return Err("column half period must be positive".into());
        }
        self.half = half;
        Ok(())
    }
    pub fn new(density: &str, half: SimDuration) -> Result<Self> {
        let catalog = Catalog::embedded()?;
        catalog.profile(density)?;
        if half.0 == 0 {
            return Err("column half period must be positive".into());
        }
        Ok(Self {
            catalog,
            density: density.into(),
            half,
            pending: None,
            frontier: None,
        })
    }
    pub fn invalidate_clock(&mut self) {
        self.pending = None;
    }
    pub fn push(&mut self, frame: SampleFrame) -> Result<Option<SampledColumn>> {
        if self.frontier.is_some_and(|at| frame.at <= at) {
            return Err("column frame out of order".into());
        }
        self.frontier = Some(frame.at);
        let result = self.assemble(frame);
        if result.is_err() {
            self.pending = None;
        }
        result
    }
    fn assemble(&mut self, frame: SampleFrame) -> Result<Option<SampledColumn>> {
        if frame.lanes.len() != 8
            || frame.confirmed_at < frame.at
            || frame.lanes.iter().enumerate().any(|(i, l)| {
                l.pin != format!("C{i}")
                    || l.sampled_at != frame.at
                    || l.finalized_at != frame.confirmed_at
                    || l.value.is_none()
                    || !l.faults.is_empty()
            })
        {
            return Err("column sample contains unknown level or sampling violation".into());
        }
        let bits = |f: &SampleFrame| -> [bool; 8] {
            std::array::from_fn(|i| f.lanes[i].value == Some(true))
        };
        let Some(first) = self.pending.take() else {
            if frame.edge != Edge::Rising {
                return Err("column falling edge without first rising edge".into());
            }
            let b = bits(&frame);
            if !matches!(
                (b[0], b[1], b[2]),
                (true, true, true) | (true, false, _) | (false, false, false)
            ) {
                return Err("reserved column encoding".into());
            }
            self.pending = Some(frame);
            return Ok(None);
        };
        if frame.edge != Edge::Falling || frame.at != first.at.checked_add(self.half)? {
            return Err("missing or mistimed column falling edge".into());
        }
        let r = bits(&first);
        let f = bits(&frame);
        let command = if r[0] && r[1] && r[2] {
            Command::ColumnNop
        } else if !r[0] && !r[1] && !r[2] {
            let address = u8::from(r[7])
                | (u8::from(f[0]) << 1)
                | (u8::from(f[1]) << 2)
                | (u8::from(f[2]) << 3)
                | (u8::from(r[3]) << 4);
            let value = (0..5).fold(0, |v, i| v | (u8::from(f[i + 3]) << i))
                | (u8::from(r[4]) << 5)
                | (u8::from(r[5]) << 6)
                | (u8::from(r[6]) << 7);
            Command::ModeRegisterSet { address, value }
        } else {
            let pc = u8::from(r[4]);
            let width = self.catalog.profile(&self.density)?.sid_bits;
            let sid = (0..width).fold(0, |v, i| v | (u8::from(r[usize::from(i) + 5]) << i));
            let bank = u8::from(r[7])
                | (u8::from(f[0]) << 1)
                | (u8::from(f[1]) << 2)
                | (u8::from(f[2]) << 3);
            let column = (0..5).fold(0, |v, i| v | (u8::from(f[i + 3]) << i));
            self.catalog.validate_address(
                &self.density,
                Address {
                    channel: 0,
                    pc,
                    sid,
                    bank,
                    row: 0,
                },
            )?;
            let bank = BankKey { pc, sid, bank };
            match (r[2], r[3]) {
                (true, false) => Command::Read { bank, column },
                (true, true) => Command::ReadAuto { bank, column },
                (false, false) => Command::Write { bank, column },
                (false, true) => Command::WriteAuto { bank, column },
            }
        };
        Ok(Some(SampledColumn {
            command,
            start_rise: first.at,
            decode_complete: frame.at,
            confirmed_at: frame.confirmed_at,
        }))
    }
}
