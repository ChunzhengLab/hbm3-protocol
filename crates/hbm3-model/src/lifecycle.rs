//! Digital initialization contract, JESD238B.01 §4.1/4.3, Table 7.
//! PowerStable is an external assertion that analog supply sequencing already satisfied Table 8.
use crate::Result;
use serde::{Deserialize, Serialize};
#[path = "initialization_contract.rs"]
mod contract;
use crate::contracts::{FactKey, FactRef, ParameterBinding, ParameterOrigin};
use contract::Origin;
use std::collections::BTreeMap;
/// Table10: MR10/12 require vendor semantics and MR13 is RFU.
pub(crate) const SUPPORTED_MRS_MASK: u16 = 0xcbff;
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub(crate) enum ResetSource {
    PowerUp,
    ResetN,
    HbmReset,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum InitAction {
    PowerStable {
        reset_low: bool,
        wrst_low: bool,
    },
    FunctionalReset {
        wrst_low: bool,
    },
    ClockStatic,
    ReleaseReset,
    DrivePdeCnop,
    StartClock,
    ExitPowerDown {
        wdqs_static: bool,
    },
    Complete,
    ClockUnstable,
    /// CK_t and CK_c both High-Z while reset is held (Figure 7 note 1).
    ClockFloating,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum InitState {
    Unpowered,
    ResetHeld,
    PrechargedPowerDown,
    AwaitMrs,
    Ready,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum CommandReadiness {
    Ready,
    NeedsInitialization(InitState),
    WaitUntil(u64),
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Lifecycle {
    state: InitState,
    reset_at: u64,
    reset_min: u64,
    static_at: Option<u64>,
    /// CK floating since this time while reset is held (Figure 7).
    #[serde(default)]
    floating_at: Option<u64>,
    /// Reset was released with CK floating instead of static: only the
    /// Figure 7 channel-disable sequence may follow.
    #[serde(default)]
    floating_release: bool,
    released: Option<u64>,
    pde_at: Option<u64>,
    clock_at: Option<u64>,
    mrs_after: u64,
    programmed: u16,
    last_mrs: Option<u64>,
    wrapper_mode_delay: Option<u64>,
    last_time: u64,
    cattrip: bool,
    reset_n_at: Option<u64>,
    test_reset_at: Option<u64>,
    origins: BTreeMap<Origin, FactRef>,
}
impl Lifecycle {
    pub fn new(preinitialized: bool) -> Self {
        Self {
            state: if preinitialized {
                InitState::Ready
            } else {
                InitState::Unpowered
            },
            reset_at: 0,
            reset_min: 0,
            static_at: None,
            floating_at: None,
            floating_release: false,
            released: None,
            pde_at: None,
            clock_at: None,
            mrs_after: 0,
            programmed: 0,
            last_mrs: None,
            wrapper_mode_delay: None,
            last_time: 0,
            cattrip: false,
            reset_n_at: None,
            test_reset_at: None,
            origins: BTreeMap::new(),
        }
    }
    pub fn state(&self) -> InitState {
        self.state.clone()
    }
    pub fn cattrip(&self) -> bool {
        self.cattrip
    }
    pub fn latch_cattrip(&mut self) {
        self.cattrip = true;
    }
    fn elapsed(at: u64, start: u64, minimum: u64, name: &str) -> Result<()> {
        if at
            .checked_sub(start)
            .ok_or("nonmonotonic initialization time")?
            < minimum
        {
            return Err(format!("{name} initialization timing not met"));
        }
        Ok(())
    }
    /// §4.1 step 5 / Table 7: tINIT4 ends at the actual R[3:0]
    /// drive, before the later setup/hold-confirmed PDX sample.
    /// External RESET_n is currently asserted.
    pub(crate) fn reset_n_asserted(&self) -> bool {
        self.reset_n_at.is_some()
    }
    /// Whether CK has started since the last reset (section 4.1 step 4).
    pub(crate) fn clock_started(&self) -> bool {
        self.clock_at.is_some()
    }
    pub(crate) fn validate_exit_drive(&self, at: u64, ck: u64) -> Result<()> {
        if self.state != InitState::PrechargedPowerDown {
            return Err("initial PDX drive requires precharged power-down".into());
        }
        Self::elapsed(
            at,
            self.clock_at
                .ok_or("CK not started before initial PDX drive")?,
            ck.checked_mul(10).ok_or("tINIT4 overflow")?,
            "tINIT4 before R[3:0] HIGH; section 4.1 step 5 / Table 7",
        )
    }
    pub fn apply(&mut self, at: u64, action: &InitAction, ck: u64, mode_delay: u64) -> Result<()> {
        self.apply_with_test_reset(at, action, ck, mode_delay, false)
    }
    pub(crate) fn apply_with_test_reset(
        &mut self,
        at: u64,
        action: &InitAction,
        ck: u64,
        mode_delay: u64,
        test_reset: bool,
    ) -> Result<()> {
        let prepared = self.prepare_action(
            at,
            action,
            crate::config::CkGrid { origin: 0, ck },
            ParameterBinding {
                name: if self.mode_delay_is_wrapper() {
                    "tUPDMRS"
                } else {
                    "tMOD"
                }
                .into(),
                value: mode_delay,
                unit: crate::config::Unit::Fs,
                origin: ParameterOrigin::Profile {
                    field: "standalone.mode_delay".into(),
                    evidence: None,
                },
            },
            test_reset,
            FactRef {
                operation: format!("$lifecycle:{at}"),
                fact: FactKey::InitializationAction,
            },
        );
        *self = prepared
            .successor
            .ok_or_else(|| crate::response::Failure::decision(prepared.decision).message)?;
        Ok(())
    }
    pub(crate) fn initialization_complete_at(
        &self,
        mode_delay: u64,
        required: u16,
    ) -> Result<Option<u64>> {
        if self.state != InitState::AwaitMrs || self.programmed & required != required {
            return Ok(None);
        }
        let ready = self
            .last_mrs
            .ok_or("no mode programming")?
            .checked_add(self.wrapper_mode_delay.unwrap_or(mode_delay))
            .ok_or("initialization ready overflow")?;
        Ok(Some(ready.max(self.mrs_after)))
    }
    pub fn allow_command(&self, start: u64, mrs: bool, nop: bool) -> Result<()> {
        if self.command_readiness(start, mrs, nop) == CommandReadiness::Ready {
            Ok(())
        } else {
            Err("command before initialization ready / tINIT5".into())
        }
    }
    pub fn command_readiness(&self, start: u64, mrs: bool, nop: bool) -> CommandReadiness {
        if self.state == InitState::Ready {
            return CommandReadiness::Ready;
        }
        if self.state == InitState::AwaitMrs && (nop || (mrs && start >= self.mrs_after)) {
            return CommandReadiness::Ready;
        }
        if self.state == InitState::AwaitMrs && mrs {
            CommandReadiness::WaitUntil(self.mrs_after)
        } else {
            CommandReadiness::NeedsInitialization(self.state.clone())
        }
    }
    pub fn record_mrs(&mut self, address: u8, start: u64) {
        self.record_mrs_origin(
            address,
            start,
            FactRef {
                operation: format!("$mrs:{start}"),
                fact: FactKey::ModeProgramming,
            },
        );
    }
}
