//! §6.9.4 initial ECS mode programming and tMOD after the final supported MRS.
use hbm3_model::{
    config::{Config, Startup},
    decision::DecisionStatus,
    device::{Command, CommandInput, InputBatch, Simulator},
    lifecycle::{InitAction, InitState},
    types::SimTime,
};
const CK: u64 = 1_000_000;
const RELEASE: u64 = 200_000_000_000;
const EXIT: u64 = RELEASE + 4_000_000_000_000;
const FIRST: u64 = EXIT + 200_000_000;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap()
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })
    .unwrap();
}
fn awaiting() -> Simulator {
    let mut c = config();
    c.startup = Startup::Reset;
    let mut s = Simulator::new(c.validate().unwrap());
    for (at, action) in [
        (
            0,
            InitAction::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
        ),
        (CK, InitAction::ClockStatic),
        (RELEASE, InitAction::ReleaseReset),
        (RELEASE + CK, InitAction::DrivePdeCnop),
        (RELEASE + 3 * CK, InitAction::StartClock),
        (EXIT, InitAction::ExitPowerDown { wdqs_static: true }),
    ] {
        issue(
            &mut s,
            at,
            &format!("init{at}"),
            Command::Initialize { action },
        );
    }
    for (address, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
        issue(
            &mut s,
            FIRST + address as u64 * 4 * CK,
            &format!("mrs{address}"),
            Command::ModeRegisterSet {
                address: address as u8,
                value,
            },
        );
    }
    s.run_until(SimTime(FIRST + 26 * CK)).unwrap();
    s
}
#[test]
fn preinitialized_mode_is_explicit_and_before_first_ecs_changes_remain_legal() {
    let mut s = Simulator::new(config().validate().unwrap());
    assert_eq!(s.mode_register(9).unwrap(), Some(0x70));
    let cmd = CommandInput {
        id: "change".into(),
        command: Command::ModeRegisterSet {
            address: 9,
            value: 0x30,
        },
    };
    let old = s.state_version().unwrap();
    let query = s.evaluate(SimTime(0), &cmd).unwrap();
    assert_eq!(query.decision.status, DecisionStatus::Allowed);
    assert_eq!(s.state_version().unwrap(), old);
    issue(
        &mut s,
        0,
        "reset",
        Command::ModeRegisterSet {
            address: 9,
            value: 0x30,
        },
    );
    s.run_until(SimTime(2 * CK)).unwrap();
    assert_eq!(s.mode_register(9).unwrap(), Some(0x30));
}
#[test]
fn initialization_cannot_complete_without_explicit_mr9() {
    let mut s = awaiting();
    // R.1-26: Table 55 gives the ECS bits a disabled reset default (the
    // wrapper dump reads it), but section 6.9.4 still requires MR9 OP[6:4]
    // to be programmed during initialization: the register stays unprogrammed.
    assert_eq!(s.mode_register(9).unwrap(), None);
    issue(
        &mut s,
        FIRST + 40 * CK,
        "complete",
        Command::Initialize {
            action: InitAction::Complete,
        },
    );
    assert!(
        s.run_until(SimTime(FIRST + 40 * CK))
            .unwrap_err()
            .contains("MR9")
    );
    assert_eq!(s.initialization_state(), InitState::AwaitMrs);
    assert!(s.inspect().ecs.scan.is_none());
}
#[test]
fn mr9_programming_is_allowed_during_initialization_and_final_tmod_is_enforced() {
    let mut s = awaiting();
    issue(
        &mut s,
        FIRST + 28 * CK,
        "mr9",
        Command::ModeRegisterSet {
            address: 9,
            value: 0x73,
        },
    );
    s.run_until(SimTime(FIRST + 30 * CK)).unwrap();
    assert!(s.inspect().ecs.scan.is_none());
    let mut early = s.snapshot();
    issue(
        &mut early,
        FIRST + 38 * CK - 1,
        "early",
        Command::Initialize {
            action: InitAction::Complete,
        },
    );
    assert!(
        early
            .run_until(SimTime(FIRST + 38 * CK - 1))
            .unwrap_err()
            .contains("tMOD")
    );
    issue(
        &mut s,
        FIRST + 38 * CK,
        "ready",
        Command::Initialize {
            action: InitAction::Complete,
        },
    );
    s.run_until(SimTime(FIRST + 38 * CK)).unwrap();
    assert_eq!(s.initialization_state(), InitState::Ready);
    assert_eq!(
        s.inspect().ecs.scan.unwrap().start,
        SimTime(FIRST + 38 * CK)
    );
}
#[test]
fn initial_mode_and_interval_parameters_do_not_accept_rfu_or_wrong_units() {
    let mut c = config();
    c.ecs.as_mut().unwrap().initial_modes.value = 0x80;
    assert!(c.validate().is_err());
    let mut c = config();
    let mut p = c.ecs.as_ref().unwrap().period.clone();
    p.value = 2000 * CK;
    c.ecs.as_mut().unwrap().refresh_interval = Some(p);
    assert!(c.validate().is_err());
    let mut c = config();
    c.ecs.as_mut().unwrap().initial_modes.value = 0;
    assert!(c.validate().is_ok());
}
