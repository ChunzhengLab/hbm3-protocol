//! Physical buffer/clock obligations for §6.3.4.1/2. Bank and recovery
//! eligibility remain exclusively in the shared command core.
use crate::{
    Result,
    config::Config,
    device::Command,
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub(crate) enum Kind {
    PowerDown,
    SelfRefresh,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct Episode {
    pub kind: Kind,
    pub start: SimTime,
    pub parity_off: SimTime,
    pub buffers_off: SimTime,
    pub exit: Option<SimTime>,
    parity_suspended: bool,
    outputs_disabled: bool,
    /// DWORD loopback was enabled before entry (section 6.8.2 c, REF:5998):
    /// the AWORD and DWORD buffers stay on and parity stays active.
    #[serde(default)]
    pub loopback: bool,
}
#[derive(Clone, Copy)]
pub(crate) enum Transition {
    SuspendParity(SimTime),
    DisableOutputs(SimTime),
    Resume(SimTime),
}
impl Episode {
    /// `buffers_off` is the core's clock-stop permission (tCKPDE/tCKSRE); the
    /// buffer realization follows it instead of recomputing the protocol time.
    pub fn new(
        command: &Command,
        start: SimTime,
        config: &Config,
        buffers_off: SimTime,
    ) -> Result<Self> {
        let (kind, disable) = match command {
            Command::PowerDownEnter => (
                Kind::PowerDown,
                config
                    .power_down
                    .as_ref()
                    .ok_or("missing PDE config")?
                    .cpded(config.ck_period_fs)?,
            ),
            Command::SelfRefreshEnter => (
                Kind::SelfRefresh,
                config
                    .self_refresh
                    .as_ref()
                    .ok_or("missing SRE config")?
                    .cpded(config.ck_period_fs)?,
            ),
            _ => return Err("not a low-power entry".into()),
        };
        if buffers_off < start {
            return Err("internal: clock-stop permission precedes low-power entry".into());
        }
        Ok(Self {
            kind,
            start,
            parity_off: start.checked_add(SimDuration(disable))?,
            buffers_off,
            exit: None,
            parity_suspended: false,
            outputs_disabled: false,
            loopback: false,
        })
    }
    pub fn exit_command(&self) -> Command {
        match self.kind {
            Kind::PowerDown => Command::PowerDownExit,
            Kind::SelfRefresh => Command::SelfRefreshExit,
        }
    }
    pub fn disabled_at(&self, at: SimTime, ck: u64) -> bool {
        !self.loopback
            && at >= self.buffers_off
            && self
                .exit
                .is_none_or(|exit| at.0 < exit.0.saturating_add(ck))
    }
    pub fn exit_cycle(&self, at: SimTime, ck: u64) -> bool {
        self.exit
            .is_some_and(|exit| at >= exit && at.0 < exit.0.saturating_add(ck))
    }
    pub fn next_transition(&self, ck: u64) -> Option<SimTime> {
        (!self.parity_suspended && !self.loopback)
            .then_some(self.parity_off)
            .into_iter()
            .chain((!self.outputs_disabled && !self.loopback).then_some(self.buffers_off))
            .chain(
                self.exit
                    .and_then(|exit| exit.checked_add(SimDuration(ck)).ok()),
            )
            .min()
    }
    pub fn transitions(&mut self, through: SimTime, ck: u64) -> Result<Vec<Transition>> {
        let mut out = vec![];
        if !self.parity_suspended && !self.loopback && self.parity_off <= through {
            self.parity_suspended = true;
            out.push(Transition::SuspendParity(self.parity_off));
        }
        if !self.outputs_disabled && !self.loopback && self.buffers_off <= through {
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
