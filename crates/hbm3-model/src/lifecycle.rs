//! Digital initialization contract, JESD238B.01 §4.1/4.3, Table 7.
//! PowerStable is an external assertion that analog supply sequencing already satisfied Table 8.
use crate::Result;
use serde::{Deserialize, Serialize};
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum InitAction {
    PowerStable { reset_low: bool, wrst_low: bool },
    FunctionalReset { wrst_low: bool },
    ClockStatic,
    ReleaseReset,
    DrivePdeCnop,
    StartClock,
    ExitPowerDown { wdqs_static: bool },
    Complete,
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
    released: Option<u64>,
    pde_at: Option<u64>,
    clock_at: Option<u64>,
    mrs_after: u64,
    programmed: u8,
    last_mrs: Option<u64>,
    last_time: u64,
    cattrip: bool,
    reset_n_at: Option<u64>,
    test_reset_at: Option<u64>,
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
            released: None,
            pde_at: None,
            clock_at: None,
            mrs_after: 0,
            programmed: 0,
            last_mrs: None,
            last_time: 0,
            cattrip: false,
            reset_n_at: None,
            test_reset_at: None,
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
        if at < self.last_time {
            return Err("nonmonotonic lifecycle event".into());
        }
        let mut next = self.clone();
        match action {
            InitAction::PowerStable {
                reset_low,
                wrst_low,
            } => {
                if self.state != InitState::Unpowered || !reset_low || !wrst_low {
                    return Err("power stabilization requires asserted RESET_n and WRST_n".into());
                }
                next.state = InitState::ResetHeld;
                next.reset_at = at;
                next.reset_min = 200_000_000_000;
                next.cattrip = false;
                next.reset_n_at.get_or_insert(at);
            }
            InitAction::FunctionalReset { wrst_low } => {
                if self.state == InitState::Unpowered || !wrst_low {
                    return Err("functional reset requires stable power and IEEE port reset".into());
                }
                next.begin_functional_reset(at)?;
                next.reset_n_at.get_or_insert(at);
                // This control action also asserts WRST_n and clears its WDR.
                next.test_reset_at = None;
            }
            InitAction::ClockStatic => {
                if self.state != InitState::ResetHeld {
                    return Err("static CK required during reset".into());
                }
                next.static_at = Some(at);
            }
            InitAction::ReleaseReset => {
                if self.state != InitState::ResetHeld {
                    return Err("RESET_n not asserted".into());
                }
                if let Some(asserted) = self.reset_n_at {
                    Self::elapsed(at, asserted, self.reset_min, "tINIT1/tPW_RESET")?;
                }
                next.reset_n_at = None;
                if !test_reset {
                    next.release_combined_reset(at)?;
                }
            }
            InitAction::DrivePdeCnop => {
                if self.state != InitState::PrechargedPowerDown || self.clock_at.is_some() {
                    return Err("initial PDE/CNOP must precede clock start".into());
                }
                next.pde_at = Some(at);
            }
            InitAction::StartClock => {
                if self.state != InitState::PrechargedPowerDown || self.clock_at.is_some() {
                    return Err("invalid initialization clock start".into());
                }
                Self::elapsed(
                    at,
                    self.pde_at.ok_or("PDE/CNOP not established")?,
                    ck.checked_mul(2).ok_or("tINIT7 overflow")?,
                    "tINIT7",
                )?;
                next.clock_at = Some(at);
            }
            InitAction::ExitPowerDown { wdqs_static } => {
                if self.state != InitState::PrechargedPowerDown || !wdqs_static {
                    return Err("initial exit needs power-down and static WDQS".into());
                }
                if !at.is_multiple_of(ck) {
                    return Err("initial power-down exit must sample CK rising edge".into());
                }
                Self::elapsed(
                    at,
                    self.released.ok_or("reset not released")?,
                    4_000_000_000_000,
                    "tINIT3",
                )?;
                Self::elapsed(
                    at,
                    self.clock_at.ok_or("CK not started")?,
                    ck.checked_mul(10).ok_or("tINIT4 overflow")?,
                    "tINIT4",
                )?;
                next.mrs_after = at.checked_add(200_000_000).ok_or("tINIT5 overflow")?;
                next.state = InitState::AwaitMrs;
            }
            InitAction::Complete => {
                if self.state != InitState::AwaitMrs || self.programmed != 0x7f {
                    return Err(
                        "initialization requires explicit supported MR0..MR6 programming".into(),
                    );
                }
                Self::elapsed(at, self.last_mrs.ok_or("no MRS")?, mode_delay, "tMOD")?;
                next.state = InitState::Ready;
            }
        }
        next.last_time = at;
        *self = next;
        Ok(())
    }
    fn begin_functional_reset(&mut self, at: u64) -> Result<()> {
        if at < self.last_time || self.state == InitState::Unpowered {
            return Err("functional reset requires stable power and monotonic time".into());
        }
        if self.state != InitState::ResetHeld {
            let cattrip = self.cattrip;
            let external = self.reset_n_at;
            *self = Self::new(false);
            self.state = InitState::ResetHeld;
            self.reset_at = at;
            self.reset_min = 1_000_000_000;
            self.cattrip = cattrip;
            self.reset_n_at = external;
        }
        self.last_time = at;
        Ok(())
    }
    fn release_combined_reset(&mut self, at: u64) -> Result<()> {
        Self::elapsed(at, self.reset_at, self.reset_min, "tINIT1/tPW_RESET/tRES")?;
        Self::elapsed(
            at,
            self.static_at.ok_or("CK static interval missing")?,
            10_000_000,
            "tINIT2",
        )?;
        self.released = Some(at);
        self.state = InitState::PrechargedPowerDown;
        Ok(())
    }
    /// Called only on a known WDR update-stage transition. OR with RESET_n;
    /// clearing either source alone cannot release the other (Table 112).
    pub(crate) fn test_reset(&mut self, at: u64, asserted: bool) -> Result<bool> {
        if at < self.last_time {
            return Err("nonmonotonic lifecycle event".into());
        }
        let mut next = self.clone();
        let newly_asserted = asserted && self.state != InitState::ResetHeld;
        if asserted {
            next.begin_functional_reset(at)?;
            next.test_reset_at = Some(at);
        } else {
            // Section 13.5.3 requires the WDR bit itself to hold for tRES,
            // even when external RESET_n keeps the combined reset asserted.
            Self::elapsed(
                at,
                self.test_reset_at.ok_or("HBM_RESET assertion missing")?,
                1_000_000_000,
                "tRES",
            )?;
            next.test_reset_at = None;
            if self.reset_n_at.is_none() {
                next.release_combined_reset(at)?;
            }
        }
        next.last_time = at;
        *self = next;
        Ok(newly_asserted)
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
        if self.state == InitState::AwaitMrs && address < 7 {
            self.programmed |= 1 << address;
            self.last_mrs = Some(start);
        }
    }
}
