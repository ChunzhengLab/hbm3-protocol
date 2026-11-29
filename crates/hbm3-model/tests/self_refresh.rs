use hbm3_model::{
    config::{Config, Evidence, EvidenceKind, Parameter, SelfRefreshConfig, Unit},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    refresh::RefreshAccounting,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn param(value: u64) -> Parameter {
    Parameter {
        value,
        unit: Unit::Fs,
        evidence: Evidence {
            kind: EvidenceKind::Synthetic,
            document: "mechanism-test".into(),
            locator: "self refresh fixture".into(),
        },
    }
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    c.features.push("self_refresh".into());
    c.self_refresh = Some(SelfRefreshConfig {
        minimum_stay: param(16 * CK),
        exit_delay: param(50 * CK),
        exit_mrs_delay: param(15 * CK),
        read_to_entry: param(10 * CK),
        command_disable: param(10 * CK),
        exit_mrs_delay_after_frequency_change: None,
    });
    c
}
/// Enqueues `command` at `at` CK cycles (not fs, unlike `issue` elsewhere).
fn issue_at_ck(s: &mut Simulator, t: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(t * CK),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
    })
    .unwrap();
}
#[test]
fn debt_is_frozen_not_cleared_and_new_deadline_shifted() {
    let mut l = RefreshAccounting::new(0, 100, vec![bank()]).unwrap();
    l.pause(800).unwrap();
    assert_eq!(l.postponed(bank(), 10000).unwrap(), 8);
    assert_eq!(l.next_deadline(), None);
    l.check(10000).unwrap();
    assert!(l.service(10000, &[bank()]).is_err());
    l.resume(10000).unwrap();
    assert_eq!(l.postponed(bank(), 10000).unwrap(), 8);
    assert_eq!(l.next_deadline(), Some(10100));
    l.check(10099).unwrap();
    assert!(l.check(10100).is_err());
}
#[test]
fn self_refresh_across_old_deadline_then_overdue_after_exit() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 800, "sre", Command::SelfRefreshEnter);
    issue_at_ck(&mut s, 2000, "srx", Command::SelfRefreshExit);
    s.run_until(SimTime(2099 * CK)).unwrap();
    assert!(
        s.run_until(SimTime(2100 * CK))
            .unwrap_err()
            .contains("refresh obligation")
    );
}
#[test]
fn exit_delay_applies_to_act_first_edge() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 0, "sre", Command::SelfRefreshEnter);
    issue_at_ck(&mut s, 20, "srx", Command::SelfRefreshExit);
    issue_at_ck(
        &mut s,
        29,
        "act",
        Command::Activate {
            bank: bank(),
            row: 0,
        },
    );
    assert!(
        s.run_until(SimTime(31 * CK))
            .unwrap_err()
            .contains("FIRST edge")
    );
}
#[test]
fn legal_exit_then_refresh_pays_prior_debt() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 800, "sre", Command::SelfRefreshEnter);
    issue_at_ck(&mut s, 2000, "srx", Command::SelfRefreshExit);
    issue_at_ck(&mut s, 2050, "r0", Command::RefreshAll { pc: 0 });
    issue_at_ck(&mut s, 2051, "r1", Command::RefreshAll { pc: 1 });
    s.run_until(SimTime(2199 * CK)).unwrap();
    assert!(s.run_until(SimTime(2200 * CK)).is_err());
}
#[test]
fn entry_requires_both_pcs_precharged_and_exit_min_stay() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: BankKey { pc: 1, ..bank() },
            row: 0,
        },
    );
    issue_at_ck(&mut s, 30, "sre", Command::SelfRefreshEnter);
    assert!(
        s.run_until(SimTime(31 * CK))
            .unwrap_err()
            .contains("both PCs")
    );
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 0, "sre", Command::SelfRefreshEnter);
    issue_at_ck(&mut s, 9, "srx", Command::SelfRefreshExit);
    assert!(
        s.run_until(SimTime(10 * CK))
            .unwrap_err()
            .contains("minimum self refresh")
    );
}

#[test]
fn sre_requires_tmod_even_when_idle_and_read_conditions_are_already_satisfied() {
    // R.1-18: the requirements in Figure 56 are conjunctive. The
    // "or" in section 6.3.4.2 is not permission to skip tMOD.
    let mut c = config();
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.features.push("mrs".into());
    c.mrs = mrs.mrs;
    for (at, allowed) in [(9, false), (10, true)] {
        let mut s = Simulator::new(c.clone().validate().unwrap());
        issue_at_ck(
            &mut s,
            0,
            "mrs",
            Command::ModeRegisterSet {
                address: 6,
                value: 0x12,
            },
        );
        issue_at_ck(&mut s, at, "sre", Command::SelfRefreshEnter);
        // Decoded on the falling edge of the R/F command (Table 30).
        let result = s.run_until(SimTime(at * CK + CK / 2));
        assert_eq!(result.is_ok(), allowed, "{result:?}");
        assert_eq!(s.inspect().self_refresh, allowed);
    }
}
