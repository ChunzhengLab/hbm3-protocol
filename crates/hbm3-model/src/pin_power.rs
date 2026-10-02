//! Physical buffer/clock obligations for §6.3.4.1/2. Bank and recovery
//! eligibility remain exclusively in the shared command core.
use crate::{
    Result,
    config::Config,
    device::Command,
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
#[derive(Clone, Copy, Serialize, Deserialize)]
pub(crate) enum Kind {
    PowerDown,
    SelfRefresh,
}
#[derive(Clone, Serialize, Deserialize)]
pub(crate) struct Episode {
    pub kind: Kind,
    pub start: SimTime,
    pub parity_off: SimTime,
    pub buffers_off: SimTime,
    pub exit: Option<SimTime>,
    parity_suspended: bool,
    outputs_disabled: bool,
}
#[derive(Clone, Copy)]
pub(crate) enum Transition {
    SuspendParity(SimTime),
    DisableOutputs(SimTime),
    Resume(SimTime),
}
impl Episode {
    pub fn new(command: &Command, start: SimTime, config: &Config) -> Result<Self> {
        let (kind, disable) = match command {
            Command::PowerDownEnter => (
                Kind::PowerDown,
                config
                    .power_down
                    .as_ref()
                    .ok_or("missing PDE config")?
                    .command_disable
                    .value,
            ),
            Command::SelfRefreshEnter => (
                Kind::SelfRefresh,
                config
                    .self_refresh
                    .as_ref()
                    .ok_or("missing SRE config")?
                    .command_disable
                    .value,
            ),
            _ => return Err("not a low-power entry".into()),
        };
        let cycles = disable
            .div_ceil(config.ck_period_fs)
            .checked_add(1)
            .ok_or("tCKPDE/tCKSRE overflow")?;
        let clock_stable = cycles
            .checked_mul(config.ck_period_fs)
            .ok_or("tCKPDE/tCKSRE overflow")?;
        Ok(Self {
            kind,
            start,
            parity_off: start.checked_add(SimDuration(disable))?,
            buffers_off: start.checked_add(SimDuration(clock_stable))?,
            exit: None,
            parity_suspended: false,
            outputs_disabled: false,
        })
    }
    pub fn exit_command(&self) -> Command {
        match self.kind {
            Kind::PowerDown => Command::PowerDownExit,
            Kind::SelfRefresh => Command::SelfRefreshExit,
        }
    }
    pub fn disabled_at(&self, at: SimTime, ck: u64) -> bool {
        at >= self.buffers_off
            && self
                .exit
                .is_none_or(|exit| at.0 < exit.0.saturating_add(ck))
    }
    pub fn exit_cycle(&self, at: SimTime, ck: u64) -> bool {
        self.exit
            .is_some_and(|exit| at >= exit && at.0 < exit.0.saturating_add(ck))
    }
    pub fn next_transition(&self, ck: u64) -> Option<SimTime> {
        (!self.parity_suspended)
            .then_some(self.parity_off)
            .into_iter()
            .chain((!self.outputs_disabled).then_some(self.buffers_off))
            .chain(
                self.exit
                    .and_then(|exit| exit.checked_add(SimDuration(ck)).ok()),
            )
            .min()
    }
    pub fn transitions(&mut self, through: SimTime, ck: u64) -> Result<Vec<Transition>> {
        let mut out = vec![];
        if !self.parity_suspended && self.parity_off <= through {
            self.parity_suspended = true;
            out.push(Transition::SuspendParity(self.parity_off));
        }
        if !self.outputs_disabled && self.buffers_off <= through {
            self.outputs_disabled = true;
            out.push(Transition::DisableOutputs(self.buffers_off));
        }
        if let Some(exit) = self.exit {
            let resume = exit.checked_add(SimDuration(ck))?;
            if resume <= through {
                out.push(Transition::Resume(resume));
            }
        }
        Ok(out)
    }
}
