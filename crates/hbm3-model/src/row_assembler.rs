//! JESD238B.01 Table 30 ACT/RNOP/PRE/REF subset, with Table 4 SID geometry.
use crate::{
    Result,
    act::Catalog,
    act_assembler::{ActAssembler, SampledAct},
    clocked::SampleFrame,
    device::{BankKey, Command},
    pins::Edge,
    types::{Address, SimDuration, SimTime},
};
pub enum SampledRow {
    Act(SampledAct),
    Half { at: SimTime, command: Command },
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct RowAssembler {
    act: ActAssembler,
    catalog: Catalog,
    density: String,
    frontier: Option<SimTime>,
}
impl RowAssembler {
    pub fn new(density: &str, half: SimDuration) -> Result<Self> {
        Ok(Self {
            act: ActAssembler::new(density, half)?,
            catalog: Catalog::embedded()?,
            density: density.into(),
            frontier: None,
        })
    }
    pub fn invalidate_clock(&mut self) {
        self.act.invalidate_clock();
    }
    pub fn push(&mut self, frame: SampleFrame) -> Result<Option<SampledRow>> {
        if self.frontier.is_some_and(|at| frame.at <= at) {
            return Err("row frame out of order".into());
        }
        self.frontier = Some(frame.at);
        let result = self.assemble(frame);
        if result.is_err() {
            self.act.invalidate_clock();
        }
        result
    }
    fn assemble(&mut self, frame: SampleFrame) -> Result<Option<SampledRow>> {
        if self.act.is_pending() {
            return self.act.push(frame).map(|r| r.map(SampledRow::Act));
        }
        if frame.lanes.len() != 10
            || frame.confirmed_at < frame.at
            || frame.lanes.iter().enumerate().any(|(i, l)| {
                l.pin != format!("R{i}")
                    || l.sampled_at != frame.at
                    || l.finalized_at != frame.confirmed_at
                    || l.value.is_none()
                    || !l.faults.is_empty()
            })
        {
            return Err("row sample contains unknown level or sampling violation".into());
        }
        let bits: [bool; 10] = std::array::from_fn(|i| frame.lanes[i].value == Some(true));
        let command = match (bits[0], bits[1], bits[2]) {
            (false, true, true) if frame.edge == Edge::Rising => {
                return self.act.push(frame).map(|r| r.map(SampledRow::Act));
            }
            (true, true, true) if bits[3] => Command::RowNop,
            (true, false, true) => Command::PrechargeAll {
                pc: u8::from(bits[3]),
            },
            (true, true, false) if frame.edge == Edge::Rising && !bits[8] => Command::RefreshAll {
                pc: u8::from(bits[3]),
            },
            (pre, false, false) if pre || frame.edge == Edge::Rising => {
                let width = self.catalog.profile(&self.density)?.sid_bits;
                let sid = (0..width).fold(0, |v, i| v | (u8::from(bits[usize::from(i) + 4]) << i));
                let bank = (0..4).fold(0, |v, i| v | (u8::from(bits[i + 6]) << i));
                let pc = u8::from(bits[3]);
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
                if pre {
                    Command::Precharge { bank }
                } else {
                    Command::RefreshBank { bank }
                }
            }
            _ => return Err("unsupported or reserved row command encoding".into()),
        };
        Ok(Some(SampledRow::Half {
            at: frame.at,
            command,
        }))
    }
}
