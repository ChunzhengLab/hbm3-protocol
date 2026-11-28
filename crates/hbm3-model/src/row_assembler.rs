//! JESD238B.01 Table 30 ACT/RNOP/PRE/REF/RFM subset, with Table 4 SID geometry.
use crate::{
    Result,
    act::Catalog,
    act_assembler::{ActAssembler, SampledAct},
    clocked::SampleFrame,
    device::{BankKey, Command},
    pins::Edge,
    types::{Address, SimDuration, SimTime},
};
#[derive(Debug)]
pub enum SampledRow {
    Act(SampledAct),
    Half {
        at: SimTime,
        command: Command,
    },
    Power {
        start: SimTime,
        decoded: SimTime,
        confirmed: SimTime,
        command: Command,
    },
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct RowAssembler {
    act: ActAssembler,
    catalog: Catalog,
    density: String,
    frontier: Option<SimTime>,
    half: SimDuration,
    power: Option<(SimTime, Command)>,
}
impl RowAssembler {
    pub fn new(density: &str, half: SimDuration) -> Result<Self> {
        Ok(Self {
            act: ActAssembler::new(density, half)?,
            catalog: Catalog::embedded()?,
            density: density.into(),
            frontier: None,
            half,
            power: None,
        })
    }
    pub(crate) fn set_half_period(&mut self, half: SimDuration) -> Result<()> {
        self.act.set_half_period(half)?;
        self.half = half;
        Ok(())
    }
    pub fn invalidate_clock(&mut self) {
        self.act.invalidate_clock();
        self.power = None;
    }
    pub(crate) fn pending_power(&self) -> Option<(SimTime, Command)> {
        self.power.clone()
    }
    pub fn push(&mut self, frame: SampleFrame) -> Result<Option<SampledRow>> {
        if self.frontier.is_some_and(|at| frame.at <= at) {
            return Err("row frame out of order".into());
        }
        self.frontier = Some(frame.at);
        let result = self.assemble(frame);
        if result.is_err() {
            self.invalidate_clock();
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
            return Err(crate::sampling::frame_error(&frame.lanes, "row"));
        }
        let bits: [bool; 10] = std::array::from_fn(|i| frame.lanes[i].value == Some(true));
        if let Some((start, command)) = self.power.take() {
            let expected_sr = matches!(command, Command::SelfRefreshEnter);
            if frame.edge != Edge::Falling
                || frame.at != start.checked_add(self.half)?
                || bits[..3] != [false, true, false]
                || bits[3] == expected_sr
            {
                return Err(
                    "PDE/SRE requires matching rising and falling command edges; Table 30".into(),
                );
            }
            return Ok(Some(SampledRow::Power {
                start,
                decoded: frame.at,
                confirmed: frame.confirmed_at,
                command,
            }));
        }
        if bits[..3] == [false, true, false] {
            if frame.edge != Edge::Rising {
                return Err("PDE/SRE requires a rising first edge; Table 30".into());
            }
            self.power = Some((
                frame.at,
                if bits[3] {
                    Command::PowerDownEnter
                } else {
                    Command::SelfRefreshEnter
                },
            ));
            return Ok(None);
        }
        let command = match (bits[0], bits[1], bits[2]) {
            (false, true, true) if frame.edge == Edge::Rising => {
                return self.act.push(frame).map(|r| r.map(SampledRow::Act));
            }
            (true, true, true) if bits[3] => Command::RowNop,
            (true, false, true) => Command::PrechargeAll {
                pc: u8::from(bits[3]),
            },
            (true, true, false) if frame.edge == Edge::Rising => {
                let pc = u8::from(bits[3]);
                if bits[8] {
                    Command::RefreshManagementAll { pc }
                } else {
                    Command::RefreshAll { pc }
                }
            }
            (pre, false, management)
                if (pre && !management) || (!pre && frame.edge == Edge::Rising) =>
            {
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
                } else if management {
                    Command::RefreshManagementBank { bank }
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
