use hbm3_model::{
    config::{Config, Startup},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    lifecycle::{InitAction, InitState, Lifecycle},
    types::SimTime,
};
const CK: u64 = 1_000_000;
const RELEASE: u64 = 200_000_000_000;
const EXIT: u64 = RELEASE + 4_000_000_000_000;
const FIRST_MRS: u64 = EXIT + 200_000_000;
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.startup = Startup::Reset;
    c
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
    })
    .unwrap();
}
fn control(s: &mut Simulator, at: u64, id: &str, action: InitAction) {
    issue(s, at, id, Command::Initialize { action });
}
fn initialization(s: &mut Simulator) {
    control(
        s,
        0,
        "power",
        InitAction::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
    );
    control(s, CK, "static", InitAction::ClockStatic);
    control(s, RELEASE, "release", InitAction::ReleaseReset);
    control(s, RELEASE + CK, "pde", InitAction::DrivePdeCnop);
    control(s, RELEASE + 3 * CK, "clock", InitAction::StartClock);
    control(
        s,
        EXIT,
        "exit",
        InitAction::ExitPowerDown { wdqs_static: true },
    );
    for (address, value) in [4, 4, 6, 10, 20, 4, 0x12].into_iter().enumerate() {
        issue(
            s,
            FIRST_MRS + address as u64 * 4 * CK,
            &format!("mr{address}"),
            Command::ModeRegisterSet {
                address: address as u8,
                value,
            },
        );
    }
    control(s, FIRST_MRS + 34 * CK, "ready", InitAction::Complete);
}
#[test]
fn reset_to_ready_and_normal_read() {
    let mut s = Simulator::new(config().validate().unwrap());
    initialization(&mut s);
    let t = FIRST_MRS + 35 * CK;
    issue(
        &mut s,
        t,
        "act",
        Command::Activate {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            },
            row: 0,
        },
    );
    issue(
        &mut s,
        t + 12 * CK,
        "read",
        Command::Read {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            },
            column: 0,
        },
    );
    s.run_until(SimTime(t + 20 * CK)).unwrap();
    assert_eq!(s.initialization_state(), InitState::Ready);
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .count(),
        8
    );
}
#[test]
fn read_before_ready_rejected() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            },
            row: 0,
        },
    );
    assert!(
        s.run_until(SimTime(CK))
            .unwrap_err()
            .contains("before initialization")
    );
}
#[test]
fn init_boundaries_and_sticky_cattrip() {
    let mut l = Lifecycle::new(false);
    l.apply(
        0,
        &InitAction::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
        CK,
        10 * CK,
    )
    .unwrap();
    l.apply(CK, &InitAction::ClockStatic, CK, 10 * CK).unwrap();
    assert!(
        l.apply(RELEASE - 1, &InitAction::ReleaseReset, CK, 10 * CK)
            .is_err()
    );
    assert_eq!(l.state(), InitState::ResetHeld);
    l.apply(RELEASE, &InitAction::ReleaseReset, CK, 10 * CK)
        .unwrap();
    l.apply(RELEASE + CK, &InitAction::DrivePdeCnop, CK, 10 * CK)
        .unwrap();
    assert!(
        l.apply(RELEASE + 3 * CK - 1, &InitAction::StartClock, CK, 10 * CK)
            .is_err()
    );
    l.apply(RELEASE + 3 * CK, &InitAction::StartClock, CK, 10 * CK)
        .unwrap();
    assert!(
        l.apply(
            EXIT - CK,
            &InitAction::ExitPowerDown { wdqs_static: true },
            CK,
            10 * CK
        )
        .is_err()
    );
    l.apply(
        EXIT,
        &InitAction::ExitPowerDown { wdqs_static: true },
        CK,
        10 * CK,
    )
    .unwrap();
    assert!(l.allow_command(FIRST_MRS - 1, true, false).is_err());
    l.allow_command(FIRST_MRS, true, false).unwrap();
    l.latch_cattrip();
    l.apply(
        FIRST_MRS,
        &InitAction::FunctionalReset { wrst_low: true },
        CK,
        10 * CK,
    )
    .unwrap();
    assert!(l.cattrip());
    assert_eq!(l.state(), InitState::ResetHeld);
}
#[test]
fn functional_reset_cancels_pending_read_beats() {
    let mut c = config();
    c.startup = Startup::Preinitialized;
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            },
            row: 0,
        },
    );
    issue(
        &mut s,
        12 * CK,
        "r",
        Command::Read {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            },
            column: 0,
        },
    );
    control(
        &mut s,
        16 * CK,
        "reset",
        InitAction::FunctionalReset { wrst_low: true },
    );
    s.run_until(SimTime(25 * CK)).unwrap();
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "ReadBeatProduced")
    );
    assert_eq!(s.mode_register(2).unwrap(), None);
}
#[test]
fn complete_requires_all_supported_registers() {
    let mut l = Lifecycle::new(false);
    l.apply(
        0,
        &InitAction::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
        CK,
        10 * CK,
    )
    .unwrap();
    l.apply(CK, &InitAction::ClockStatic, CK, 10 * CK).unwrap();
    l.apply(RELEASE, &InitAction::ReleaseReset, CK, 10 * CK)
        .unwrap();
    l.apply(RELEASE + CK, &InitAction::DrivePdeCnop, CK, 10 * CK)
        .unwrap();
    l.apply(RELEASE + 3 * CK, &InitAction::StartClock, CK, 10 * CK)
        .unwrap();
    l.apply(
        EXIT,
        &InitAction::ExitPowerDown { wdqs_static: true },
        CK,
        10 * CK,
    )
    .unwrap();
    l.record_mrs(0, FIRST_MRS);
    assert!(
        l.apply(FIRST_MRS + 100 * CK, &InitAction::Complete, CK, 10 * CK)
            .unwrap_err()
            .contains("MR0..MR6")
    );
}
#[test]
fn refresh_accounting_starts_at_ready_not_power_stabilization() {
    let mut c = config();
    let refresh: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    c.features.push("refresh".into());
    c.refresh = refresh.refresh;
    c.refresh_accounting = refresh.refresh_accounting;
    let mut s = Simulator::new(c.validate().unwrap());
    initialization(&mut s);
    let ready = FIRST_MRS + 34 * CK;
    s.run_until(SimTime(ready + 900 * CK - 1)).unwrap();
    assert!(
        s.run_until(SimTime(ready + 900 * CK))
            .unwrap_err()
            .contains("refresh obligation")
    );
}

#[test]
fn functional_reset_retains_cattrip_with_either_wrst_level_but_powerup_clears_it() {
    // R.1-7: section 4.3 / Figure 5 and section 6.6.2 override the
    // power-up-only CATTRIP LOW language in Table 7 and section 4.1.
    for wrst_low in [false, true] {
        let mut l = Lifecycle::new(true);
        l.latch_cattrip();
        l.apply(0, &InitAction::FunctionalReset { wrst_low }, CK, 10 * CK)
            .unwrap();
        l.apply(CK, &InitAction::ClockStatic, CK, 10 * CK).unwrap();
        l.apply(1000 * CK, &InitAction::ReleaseReset, CK, 10 * CK)
            .unwrap();
        assert!(l.cattrip());
        assert_eq!(l.state(), InitState::PrechargedPowerDown);
    }
    let mut cold = Lifecycle::new(false);
    cold.latch_cattrip();
    assert!(
        cold.apply(
            0,
            &InitAction::FunctionalReset { wrst_low: false },
            CK,
            10 * CK
        )
        .is_err()
    );
    assert!(cold.cattrip());
    cold.apply(
        0,
        &InitAction::PowerStable {
            reset_low: true,
            wrst_low: true,
        },
        CK,
        10 * CK,
    )
    .unwrap();
    assert!(!cold.cattrip());
}
