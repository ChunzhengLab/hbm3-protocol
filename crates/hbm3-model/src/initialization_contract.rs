//! Initialization constraints consume accepted producer references. Preparing a
//! successor is read-only; the same decision gates queries and actual commits.
use super::*;
use crate::{
    contracts::{FactKey, FactRef, ParameterBinding, ParameterOrigin, RuleRef, Scope},
    decision::{Blocker, CommandDecision, DecisionStatus as S, Domain, Evidence},
    response::Cause,
    types::SimTime,
};

const SOURCE: &str = "JESD238B.01 sections 4.1/4.3; Table 7";
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub(super) enum Origin {
    State,
    Reset,
    ResetN,
    ResetWdr,
    Static,
    Released,
    Pde,
    Clock,
    Exit,
    Mrs,
}
#[derive(Debug)]
pub(crate) struct Preparation {
    pub decision: CommandDecision,
    pub successor: Option<Lifecycle>,
    pub dependencies: Vec<FactRef>,
    pub rules: Vec<RuleRef>,
}
struct Checks {
    decision: CommandDecision,
    dependencies: Vec<FactRef>,
    rules: Vec<RuleRef>,
}
impl Checks {
    fn new(at: u64) -> Self {
        let mut decision = CommandDecision::new(at);
        decision
            .coverage
            .evaluated_domains
            .push(Domain::Initialization);
        Self {
            decision,
            dependencies: vec![],
            rules: vec![],
        }
    }
    fn reference(&mut self, reference: FactRef) -> Vec<Cause> {
        if !self.dependencies.contains(&reference) {
            self.dependencies.push(reference.clone());
        }
        vec![Cause::Fact(reference)]
    }
    fn check(
        &mut self,
        satisfied: bool,
        status: S,
        (rule, detail): (&str, &str),
        reference: FactRef,
        parameters: Vec<ParameterBinding>,
        earliest: Option<u64>,
    ) {
        let evidence = Evidence::References(self.reference(reference));
        let source = parameters
            .iter()
            .find_map(|p| match &p.origin {
                ParameterOrigin::Standard { source } => Some(source.clone()),
                _ => None,
            })
            .unwrap_or_else(|| SOURCE.into());
        let rule = RuleRef::new(rule, &source).with_parameters(parameters);
        if !self.rules.contains(&rule) {
            self.rules.push(rule.clone());
        }
        if !satisfied {
            self.decision.blockers.push(Blocker {
                facts: vec![],
                status,
                scope: Scope::Channel,
                rule,
                at: self.decision.candidate_start,
                conditional_earliest_start: earliest.map(SimTime),
                evidence,
                detail: detail.into(),
            });
        }
    }
    fn needs(&mut self, satisfied: bool, rule: &str, detail: &str, reference: FactRef) {
        self.check(
            satisfied,
            S::NeedsAction,
            (rule, detail),
            reference,
            vec![],
            None,
        );
    }
    fn elapsed(
        &mut self,
        start: Option<u64>,
        minimum: Option<u64>,
        reference: FactRef,
        parameter: ParameterBinding,
        detail: &str,
    ) {
        let at = self.decision.candidate_start.0;
        let rule = parameter.name.clone();
        let Some(start) = start else {
            self.check(
                false,
                S::NeedsAction,
                (&rule, detail),
                reference,
                vec![parameter],
                None,
            );
            return;
        };
        let ready = minimum.and_then(|minimum| start.checked_add(minimum));
        self.check(
            ready.is_some_and(|ready| at >= ready),
            if ready.is_some() {
                S::BlockedUntil
            } else {
                S::Unsupported
            },
            (&rule, detail),
            reference,
            vec![parameter],
            ready,
        );
    }
    fn finish(mut self, mut successor: Lifecycle, at: u64) -> Preparation {
        self.decision.finish();
        successor.last_time = at;
        let successor = (self.decision.status == S::Allowed).then_some(successor);
        Preparation {
            decision: self.decision,
            successor,
            dependencies: self.dependencies,
            rules: self.rules,
        }
    }
}
fn standard(name: &str, value: u64, unit: crate::config::Unit) -> ParameterBinding {
    ParameterBinding {
        name: name.into(),
        value,
        unit,
        origin: ParameterOrigin::Standard {
            source: SOURCE.into(),
        },
    }
}
fn cycles(name: &str, value: u64) -> ParameterBinding {
    standard(name, value, crate::config::Unit::CkCycles)
}
fn fs(name: &str, value: u64) -> ParameterBinding {
    standard(name, value, crate::config::Unit::Fs)
}
impl Lifecycle {
    fn origin(&self, field: Origin) -> FactRef {
        self.origins
            .get(&field)
            .or_else(|| self.origins.get(&Origin::State))
            .cloned()
            .unwrap_or_else(|| FactRef {
                operation: "$configuration".into(),
                fact: FactKey::Configuration,
            })
    }
    fn bind(&mut self, field: Origin, origin: &FactRef) {
        self.origins.insert(field, origin.clone());
    }
    pub(crate) fn prepare_action(
        &self,
        at: u64,
        action: &InitAction,
        grid: crate::config::CkGrid,
        mut mode_delay: ParameterBinding,
        test_reset: bool,
        origin: FactRef,
    ) -> Preparation {
        let ck = grid.ck;
        let mut checks = Checks::new(at);
        let mut next = self.clone();
        checks.needs(
            at >= self.last_time,
            "initialization time order",
            "nonmonotonic lifecycle event",
            self.origin(Origin::State),
        );
        match action {
            InitAction::PowerStable {
                reset_low,
                wrst_low,
            } => {
                checks.needs(
                    self.state == InitState::Unpowered && *reset_low && *wrst_low,
                    "power stabilization reset inputs",
                    "power stabilization requires asserted RESET_n and WRST_n",
                    self.origin(Origin::State),
                );
                next.state = InitState::ResetHeld;
                next.reset_at = at;
                next.reset_min = 200_000_000_000;
                next.cattrip = false;
                next.reset_n_at.get_or_insert(at);
                next.bind(Origin::Reset, &origin);
                next.bind(Origin::ResetN, &origin);
            }
            InitAction::FunctionalReset { .. } => {
                checks.needs(
                    self.state != InitState::Unpowered,
                    "functional reset power",
                    "functional reset requires stable power",
                    self.origin(Origin::State),
                );
                next.begin_reset_successor(at, &origin);
                if next.reset_n_at.is_none() {
                    next.bind(Origin::ResetN, &origin);
                }
                next.reset_n_at.get_or_insert(at);
            }
            InitAction::ClockStatic | InitAction::ClockUnstable | InitAction::ClockFloating => {
                checks.needs(
                    self.state == InitState::ResetHeld,
                    "initialization CK evidence",
                    "static or unstable CK evidence requires reset",
                    self.origin(Origin::State),
                );
                next.static_at = matches!(action, InitAction::ClockStatic).then_some(at);
                next.floating_at = matches!(action, InitAction::ClockFloating).then_some(at);
                next.bind(Origin::Static, &origin);
            }
            InitAction::ReleaseReset => {
                checks.needs(
                    self.state == InitState::ResetHeld,
                    "external reset release",
                    "RESET_n not asserted",
                    self.origin(Origin::State),
                );
                if let Some(asserted) = self.reset_n_at {
                    checks.elapsed(
                        Some(asserted),
                        Some(self.reset_min),
                        self.origin(Origin::ResetN),
                        fs("tINIT1/tPW_RESET", self.reset_min),
                        "tINIT1/tPW_RESET initialization timing not met",
                    );
                }
                next.reset_n_at = None;
                next.bind(Origin::ResetN, &origin);
                if !test_reset {
                    self.prepare_release(&mut checks, &mut next, at, &origin);
                }
            }
            InitAction::DrivePdeCnop | InitAction::StartClock => {
                checks.needs(
                    self.state == InitState::PrechargedPowerDown && self.clock_at.is_none(),
                    "initial PDE/CNOP and clock state",
                    "initial PDE/CNOP must precede clock start",
                    self.origin(Origin::State),
                );
                // Figure 7 note 1: CK may float only through the channel
                // disable sequence; mission initialization needs a reset
                // released with static CK (tINIT2).
                checks.needs(
                    !self.floating_release,
                    "Figure 7 floating-CK release",
                    "reset was released with CK High-Z (Figure 7): reinitialize with static CK before PDE/CNOP or CK start",
                    self.origin(Origin::Released),
                );
                if matches!(action, InitAction::DrivePdeCnop) {
                    next.pde_at = Some(at);
                    next.bind(Origin::Pde, &origin);
                } else {
                    checks.elapsed(
                        self.pde_at,
                        ck.checked_mul(2),
                        self.origin(Origin::Pde),
                        cycles("tINIT7", 2),
                        "PDE/CNOP not established or tINIT7 initialization timing not met",
                    );
                    next.clock_at = Some(at);
                    next.bind(Origin::Clock, &origin);
                }
            }
            InitAction::ExitPowerDown { wdqs_static } => {
                checks.needs(
                    self.state == InitState::PrechargedPowerDown && *wdqs_static,
                    "initial exit state / WDQS evidence",
                    "initial exit needs power-down and static WDQS",
                    self.origin(Origin::State),
                );
                checks.check(
                    ck != 0 && grid.rising(at),
                    if ck == 0 {
                        S::Unsupported
                    } else {
                        S::NeedsAction
                    },
                    (
                        "initial PDX CK rising sample",
                        "initial power-down exit must sample CK rising edge",
                    ),
                    self.origin(Origin::Clock),
                    vec![ParameterBinding {
                        name: "CK".into(),
                        value: ck,
                        unit: crate::config::Unit::Fs,
                        origin: ParameterOrigin::Profile {
                            field: "ck_period_fs".into(),
                            evidence: None,
                        },
                    }],
                    None,
                );
                checks.elapsed(
                    self.released,
                    Some(4_000_000_000_000),
                    self.origin(Origin::Released),
                    fs("tINIT3", 4_000_000_000_000),
                    "reset not released or tINIT3 initialization timing not met",
                );
                checks.elapsed(
                    self.clock_at,
                    ck.checked_mul(10),
                    self.origin(Origin::Clock),
                    cycles("tINIT4", 10),
                    "CK not started or tINIT4 initialization timing not met",
                );
                let ready = at.checked_add(200_000_000);
                checks.check(
                    ready.is_some(),
                    S::Unsupported,
                    ("tINIT5 deadline", "tINIT5 overflow"),
                    self.origin(Origin::State),
                    vec![fs("tINIT5", 200_000_000)],
                    None,
                );
                if let Some(ready) = ready {
                    next.mrs_after = ready;
                }
                next.state = InitState::AwaitMrs;
                next.bind(Origin::Exit, &origin);
            }
            InitAction::Complete => {
                checks.elapsed(
                    self.mrs_after.checked_sub(200_000_000),
                    Some(200_000_000),
                    self.origin(Origin::Exit),
                    fs("tINIT5", 200_000_000),
                    "tINIT5 initialization timing not met",
                );
                checks.needs(
                    self.state == InitState::AwaitMrs && self.programmed & 0x7f == 0x7f,
                    "initialization mode programming",
                    "initialization requires explicit supported MR0..MR6 programming",
                    self.origin(Origin::Mrs),
                );
                if let Some(delay) = self.wrapper_mode_delay {
                    mode_delay.value = delay;
                }
                checks.elapsed(
                    self.last_mrs,
                    Some(mode_delay.value),
                    self.origin(Origin::Mrs),
                    mode_delay,
                    "no mode programming or tMOD/tUPDMRS initialization timing not met",
                );
                next.state = InitState::Ready;
            }
        }
        // Cycle minima retain their native values AND the clock used to convert
        // them; reporting nCK alone would hide the actual deadline derivation.
        for rule in checks
            .rules
            .iter_mut()
            .chain(checks.decision.blockers.iter_mut().map(|b| &mut b.rule))
        {
            if rule
                .parameters
                .iter()
                .any(|p| p.unit == crate::config::Unit::CkCycles)
            {
                rule.parameters.push(ParameterBinding {
                    name: "CK".into(),
                    value: ck,
                    unit: crate::config::Unit::Fs,
                    origin: ParameterOrigin::Profile {
                        field: "ck_period_fs".into(),
                        evidence: None,
                    },
                });
            }
        }
        next.bind(Origin::State, &origin);
        checks.finish(next, at)
    }
    fn prepare_release(&self, checks: &mut Checks, next: &mut Self, at: u64, origin: &FactRef) {
        checks.elapsed(
            Some(self.reset_at),
            Some(self.reset_min),
            self.origin(Origin::Reset),
            fs("tINIT1/tPW_RESET/tRES", self.reset_min),
            "tINIT1/tPW_RESET/tRES initialization timing not met",
        );
        // Figure 7 note 1: a floating CK replaces the tINIT2 static CK, at
        // the price of the mission path (checked at PDE/CK start).
        if self.static_at.is_none() && self.floating_at.is_some() {
            next.floating_release = true;
        } else {
            checks.elapsed(
                self.static_at,
                Some(10_000_000),
                self.origin(Origin::Static),
                fs("tINIT2", 10_000_000),
                "CK static interval missing or tINIT2 initialization timing not met",
            );
        }
        next.released = Some(at);
        next.state = InitState::PrechargedPowerDown;
        next.bind(Origin::Released, origin);
    }
    fn begin_reset_successor(&mut self, at: u64, origin: &FactRef) {
        if self.state != InitState::ResetHeld {
            let cattrip = self.cattrip;
            let external = self.reset_n_at;
            let external_origin = self.origin(Origin::ResetN);
            *self = Self::new(false);
            self.state = InitState::ResetHeld;
            self.reset_at = at;
            self.reset_min = 1_000_000_000;
            self.cattrip = cattrip;
            self.reset_n_at = external;
            self.bind(Origin::Reset, origin);
            if external.is_some() {
                self.bind(Origin::ResetN, &external_origin);
            }
        }
    }
    pub(crate) fn prepare_test_reset(
        &self,
        at: u64,
        asserted: bool,
        origin: FactRef,
    ) -> Preparation {
        let mut checks = Checks::new(at);
        let mut next = self.clone();
        checks.needs(
            at >= self.last_time,
            "initialization time order",
            "nonmonotonic lifecycle event",
            self.origin(Origin::State),
        );
        if asserted {
            checks.needs(
                self.state != InitState::Unpowered,
                "HBM_RESET power",
                "functional reset requires stable power and monotonic time",
                self.origin(Origin::State),
            );
            next.begin_reset_successor(at, &origin);
            next.test_reset_at = Some(at);
        } else {
            checks.elapsed(
                self.test_reset_at,
                Some(1_000_000_000),
                self.origin(Origin::ResetWdr),
                ParameterBinding {
                    origin: ParameterOrigin::Standard {
                        source: "JESD238B.01 section 13.5.3; Table 112 tRES".into(),
                    },
                    ..fs("tRES", 1_000_000_000)
                },
                "HBM_RESET assertion missing or tRES initialization timing not met",
            );
            checks.decision.blockers.iter_mut().for_each(|b| {
                if b.rule.rule == "tRES" {
                    b.rule.source = "JESD238B.01 section 13.5.3; Table 112".into();
                }
            });
            next.test_reset_at = None;
            if self.reset_n_at.is_none() {
                self.prepare_release(&mut checks, &mut next, at, &origin);
            }
        }
        next.bind(Origin::ResetWdr, &origin);
        next.bind(Origin::State, &origin);
        checks.finish(next, at)
    }
    pub(crate) fn record_mrs_origin(&mut self, address: u8, start: u64, origin: FactRef) {
        if self.state == InitState::AwaitMrs {
            if address < 16 {
                self.programmed |= 1 << address;
            }
            self.last_mrs = Some(start);
            self.wrapper_mode_delay = None;
            self.bind(Origin::Mrs, &origin);
        }
    }
    pub(crate) fn record_wrapper_origin(&mut self, at: u64, delay: u64, origin: FactRef) {
        if matches!(
            self.state,
            InitState::PrechargedPowerDown | InitState::AwaitMrs
        ) {
            self.programmed = SUPPORTED_MRS_MASK;
            self.last_mrs = Some(at);
            self.wrapper_mode_delay = Some(delay);
            self.bind(Origin::Mrs, &origin);
        }
    }
    /// Before Ready, a non-BYPASS instruction needs tINIT3 after the last
    /// reset release. Section 4.1 step 4 admits "a subset" during tINIT3 but
    /// defers its members to section 4.4 and clause 13; section 4.4 only
    /// allows all instructions after tINIT3, section 13.2 points back to it,
    /// and Table 133's "at any time" is about mission-mode interaction. No
    /// member is enumerated, so earlier use is unsupported, not forbidden.
    /// While HBM_RESET holds the device in reset, only the HBM_RESET
    /// instruction itself (to clear it, section 13.5.3) is exempt, the same
    /// as an external RESET_n hold for every other instruction.
    pub(crate) fn assess_wrapper_instruction(&self, at: u64, hbm_reset: bool) -> CommandDecision {
        let mut checks = Checks::new(at);
        if self.state != InitState::Ready && !(self.test_reset_at.is_some() && hbm_reset) {
            let before_window = self
                .released
                .and_then(|start| start.checked_add(4_000_000_000_000));
            checks.check(before_window.is_some_and(|ready| at >= ready), S::Unsupported,
                ("IEEE1500 documented initialization window",
                "IEEE1500 instruction before reset release / documented tINIT3 window is unsupported; section 4.1 admits a subset but sections 4.4/13.2 enumerate none before tINIT3"),
                self.origin(Origin::Released), vec![fs("tINIT3", 4_000_000_000_000)], None);
        }
        checks.decision.finish();
        checks.decision
    }
    pub(crate) fn configuration_origin(&self) -> FactRef {
        FactRef {
            operation: "$configuration".into(),
            fact: FactKey::Configuration,
        }
    }
    pub(crate) fn mode_programming_origin(&self) -> FactRef {
        self.origin(Origin::Mrs)
    }
    pub(crate) fn mode_delay_is_wrapper(&self) -> bool {
        self.wrapper_mode_delay.is_some()
    }
}
