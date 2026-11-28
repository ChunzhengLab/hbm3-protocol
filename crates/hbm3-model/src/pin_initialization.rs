//! Physical evidence for §4.1/4.3; Lifecycle remains the timing authority.
use crate::{
    Result,
    clocked::SampleFrame,
    lifecycle::{InitAction, InitState},
    pins::{Edge, Logic},
    types::SimTime,
};

/// The CK pair as the initialization contract sees it while reset is held.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum CkLevel {
    /// CK_t LOW, CK_c HIGH (tINIT2).
    StaticLow,
    /// Both High-Z (Figure 7 note 1).
    Floating,
    Other,
}
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct PinInitialization {
    pub state: InitState,
    reset_level: Option<bool>,
    pub hbm_reset: bool,
    static_low: bool,
    /// CK_t and CK_c both High-Z (Figure 7 note 1).
    #[serde(default)]
    floating: bool,
    pde: bool,
    clock_started: bool,
    exit_at: Option<SimTime>,
    pub ready_at: Option<SimTime>,
    pub completion_pending: bool,
}
impl PinInitialization {
    pub fn new(preinitialized: bool) -> Self {
        Self {
            state: if preinitialized {
                InitState::Ready
            } else {
                InitState::Unpowered
            },
            reset_level: preinitialized.then_some(true),
            hbm_reset: false,
            static_low: false,
            floating: false,
            pde: false,
            clock_started: false,
            exit_at: None,
            ready_at: None,
            completion_pending: false,
        }
    }
    pub fn mission(&self) -> bool {
        self.state == InitState::Ready
    }
    pub fn clock_required(&self) -> bool {
        self.clock_started
            && matches!(
                self.state,
                InitState::PrechargedPowerDown | InitState::AwaitMrs
            )
    }
    pub fn reset(&mut self) {
        self.state = InitState::ResetHeld;
        self.static_low = false;
        self.floating = false;
        self.pde = false;
        self.clock_started = false;
        self.exit_at = None;
        self.ready_at = None;
        self.completion_pending = false;
    }
    pub fn synchronize(&mut self, state: InitState) {
        self.state = state;
    }
    pub fn observe_inputs(
        &mut self,
        reset: Option<Logic>,
        wrst: Logic,
        ck: CkLevel,
        pde: bool,
        edge: Option<Edge>,
        power_stable: bool,
    ) -> Result<Vec<InitAction>> {
        let mut actions = vec![];
        let ck_low = ck == CkLevel::StaticLow;
        let ck_floating = ck == CkLevel::Floating;
        let explicit_reset = reset.is_some();
        let reset = reset.unwrap_or(Logic::Z);
        if self.state == InitState::Unpowered && !power_stable {
            return Ok(actions);
        }
        if explicit_reset && reset.known().is_none() && self.state != InitState::Unpowered {
            return Err("RESET_n must be known after stable power".into());
        }
        if power_stable {
            if self.state != InitState::Unpowered || reset != Logic::Zero || wrst != Logic::Zero {
                return Err(
                    "power_stable requires Reset startup and asserted RESET_n/WRST_n; section 4.1"
                        .into(),
                );
            }
            actions.push(InitAction::PowerStable {
                reset_low: true,
                wrst_low: true,
            });
            self.reset();
            self.reset_level = Some(false);
        } else if let Some(level) = reset.known() {
            if Some(level) != self.reset_level {
                if !level {
                    if self.state == InitState::Unpowered {
                        return Err("physical functional reset requires stable power; section 4.3 / Figure 5".into());
                    }
                    actions.push(InitAction::FunctionalReset {
                        wrst_low: wrst == Logic::Zero,
                    });
                    if self.state != InitState::ResetHeld {
                        self.reset();
                    }
                } else if self.state == InitState::ResetHeld {
                    // Figure 7 note 1 also lets CK float; the core decides
                    // what may follow such a release.
                    if !ck_low && !ck_floating {
                        return Err(
                            "CK must be static LOW/HIGH (or High-Z, Figure 7) when RESET_n is released; tINIT2".into(),
                        );
                    }
                    actions.push(InitAction::ReleaseReset);
                    if !self.hbm_reset {
                        self.state = InitState::PrechargedPowerDown;
                    }
                } else if self.state == InitState::Unpowered {
                    return Err("RESET_n release before power_stable".into());
                }
                self.reset_level = Some(level);
            }
        } else if self.reset_level == Some(false)
            || !self.mission() && self.state != InitState::Unpowered
        {
            return Err("RESET_n must remain a valid digital level during initialization".into());
        }
        if self.state == InitState::ResetHeld
            && (ck_low != self.static_low || ck_floating != self.floating)
        {
            actions.push(if ck_low {
                InitAction::ClockStatic
            } else if ck_floating {
                InitAction::ClockFloating
            } else {
                InitAction::ClockUnstable
            });
            self.static_low = ck_low;
            self.floating = ck_floating;
        }
        if self.state == InitState::PrechargedPowerDown && !self.clock_started {
            if pde && !self.pde {
                actions.push(InitAction::DrivePdeCnop);
            }
            self.pde = pde;
            if edge == Some(Edge::Rising) {
                if !pde {
                    return Err(
                        "first initialization CK edge requires PDE/CNOP; section 4.1 step 5".into(),
                    );
                }
                actions.push(InitAction::StartClock);
                self.clock_started = true;
            }
        }
        Ok(actions)
    }
    /// Only the documented low lanes are meaningful before the initial exit;
    /// upper R/C bits may be undefined. Exit is a sampled RNOP/CNOP, not a
    /// raw R0 transition, so later hold changes cannot certify it.
    pub fn exit_frame(&self, at: SimTime, ck: u64) -> bool {
        self.exit_at
            .is_some_and(|exit| at == exit || at.0.checked_sub(exit.0) == Some(ck / 2))
    }
    pub fn sample(
        &mut self,
        frame: &SampleFrame,
        wdqs_static: bool,
        ck: u64,
    ) -> Result<Option<InitAction>> {
        if self.state != InitState::PrechargedPowerDown {
            if self.exit_frame(frame.at, ck)
                && frame.lanes.iter().enumerate().any(|(i, l)| {
                    (i < 4 || (10..13).contains(&i))
                        && (l.value != Some(true) || !l.faults.is_empty())
                })
            {
                return Err(
                    "initial PDX cycle must retain sampled RNOP/CNOP; section 4.1 step 5".into(),
                );
            }
            return Ok(None);
        }
        let known = |i: usize, b: bool| {
            frame
                .lanes
                .get(i)
                .is_some_and(|l| l.value == Some(b) && l.faults.is_empty())
        };
        if !(10..13).all(|i| known(i, true)) {
            return Err("initialization requires sampled CNOP; section 4.1 step 5".into());
        }
        if (0..4).all(|i| known(i, true)) {
            if frame.edge != Edge::Rising {
                return Err("initial PDX must start on a CK rising edge".into());
            }
            self.state = InitState::AwaitMrs;
            self.exit_at = Some(frame.at);
            return Ok(Some(InitAction::ExitPowerDown { wdqs_static }));
        }
        if ![false, true, false, true]
            .into_iter()
            .enumerate()
            .all(|(i, b)| known(i, b))
        {
            return Err(
                "PDE must be maintained until initial sampled PDX; section 4.1 step 5".into(),
            );
        }
        Ok(None)
    }
}
