//! Digital initialization contract, JESD238B.01 §4.1/4.3, Table 7.
//! PowerStable is an external assertion that analog supply sequencing already satisfied Table 8.
use crate::Result;
use serde::{Deserialize, Serialize};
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
    PowerStable { reset_low: bool, wrst_low: bool },
    FunctionalReset { wrst_low: bool },
    ClockStatic,
    ReleaseReset,
    DrivePdeCnop,
    StartClock,
    ExitPowerDown { wdqs_static: bool },
    Complete,
    ClockUnstable,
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
    programmed: u16,
    last_mrs: Option<u64>,
    wrapper_mode_delay: Option<u64>,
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
            wrapper_mode_delay: None,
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
    /// §4.1 step 5 / Table 7: tINIT4 ends at the actual R[3:0]
    /// drive, before the later setup/hold-confirmed PDX sample.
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
            InitAction::FunctionalReset { .. } => {
                // R.1-6: Figure 5 and section 13.5.3 keep the wrapper
                // independent. Section 4's blanket port-reset prerequisite
                // does not override the stable-power reset sequence.
                if self.state == InitState::Unpowered {
                    return Err("functional reset requires stable power".into());
                }
                next.begin_functional_reset(at)?;
                next.reset_n_at.get_or_insert(at);
            }
            InitAction::ClockStatic => {
                if self.state != InitState::ResetHeld {
                    return Err("static CK required during reset".into());
                }
                next.static_at = Some(at);
            }
            InitAction::ClockUnstable => {
                if self.state != InitState::ResetHeld {
                    return Err("unstable CK evidence requires reset".into());
                }
                next.static_at = None;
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
                if at < self.mrs_after {
                    return Err("tINIT5 initialization timing not met".into());
                }
                if self.state != InitState::AwaitMrs || self.programmed & 0x7f != 0x7f {
                    return Err(
                        "initialization requires explicit supported MR0..MR6 programming".into(),
                    );
                }
                Self::elapsed(
                    at,
                    self.last_mrs.ok_or("no mode programming")?,
                    self.wrapper_mode_delay.unwrap_or(mode_delay),
                    if self.wrapper_mode_delay.is_some() {
                        "tUPDMRS"
                    } else {
                        "tMOD"
                    },
                )?;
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
    pub(crate) fn allow_wrapper_instruction(&self, at: u64) -> Result<()> {
        // HBM_RESET leaves the live WSP intact, including the path that
        // clears its own WDR bit. External reset still gates mission work.
        if self.state == InitState::Ready || self.test_reset_at.is_some() {
            return Ok(());
        }
        if let Some(released) = self.released {
            return Self::elapsed(at, released, 4_000_000_000_000, "IEEE1500 tINIT3")
                .map_err(|_| "IEEE1500 instruction before documented tINIT3 window is unsupported; sections 4.1/4.4 do not enumerate an earlier subset".into());
        }
        Err("IEEE1500 instruction before reset release / tINIT3; section 4.4".into())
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
    pub(crate) fn record_wrapper_modes(&mut self, at: u64, delay: u64) {
        if matches!(
            self.state,
            InitState::PrechargedPowerDown | InitState::AwaitMrs
        ) {
            self.programmed = SUPPORTED_MRS_MASK;
            self.last_mrs = Some(at);
            self.wrapper_mode_delay = Some(delay);
        }
    }
    pub fn record_mrs(&mut self, address: u8, start: u64) {
        if self.state == InitState::AwaitMrs {
            if address < 16 {
                self.programmed |= 1 << address;
            }
            self.last_mrs = Some(start);
            self.wrapper_mode_delay = None;
        }
    }
}
