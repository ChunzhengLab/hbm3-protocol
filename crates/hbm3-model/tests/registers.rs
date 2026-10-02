use hbm3_model::{
    config::{Config, Evidence, EvidenceKind, MrsConfig, Parameter, Unit},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    registers::ModeRegisters,
    types::SimTime,
};
const CK: u64 = 1_000_000;
#[test]
fn mrs_requires_banks_idle_at_first_edge_not_only_at_decode() {
    for (pre, mrs, allowed) in [
        (21 * CK + CK / 2, 31 * CK, false),
        (21 * CK + CK / 2, 32 * CK, true),
        (21 * CK, 31 * CK, true),
    ] {
        let mut s = Simulator::new(config().validate().unwrap());
        issue(&mut s, 0, "act", Command::Activate { bank: b(0), row: 7 });
        issue(&mut s, pre, "pre", Command::Precharge { bank: b(0) });
        issue(
            &mut s,
            mrs,
            "mrs",
            Command::ModeRegisterSet {
                address: 2,
                value: 8,
            },
        );
        let result = s.run_until(SimTime(mrs + CK));
        assert_eq!(result.is_ok(), allowed, "{result:?}");
        assert_eq!(
            s.mode_register(2).unwrap(),
            Some(if allowed { 8 } else { 6 })
        );
    }
}
fn parameter(value: u64) -> Parameter {
    Parameter {
        value,
        unit: Unit::Fs,
        evidence: Evidence {
            kind: EvidenceKind::Synthetic,
            document: "mechanism-test".into(),
            locator: "MRS fixture".into(),
        },
    }
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    c.features = vec!["mrs".into()];
    c.mrs = Some(MrsConfig {
        mrd: parameter(4 * CK),
        mode_delay: parameter(10 * CK),
        read_to_mrs: parameter(12 * CK),
        write_to_mrs: parameter(20 * CK),
    });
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
fn b(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: 0,
    }
}
#[test]
fn mr5_is_rtp_mr6_is_driver_and_reserved_codes_reject() {
    let c = config().validate().unwrap();
    let mut m = ModeRegisters::preinitialized(&c);
    m.write(5, 4, &c).unwrap();
    m.write(6, 0x12, &c).unwrap();
    // Disabled loopback and zero DCA are ordinary CA MRS values, even
    // without MODE_REGISTER_DUMP_SET or a duty-cycle engine.
    for address in [7, 11] {
        m.write(address, 0, &c).unwrap();
        assert_eq!(m.read(address).unwrap(), Some(0));
    }
    assert_eq!(m.read(5).unwrap(), Some(4));
    assert_eq!(m.read(6).unwrap(), Some(0x12));
    for (address, value) in [
        (0, 1),
        (1, 3),
        (1, 20),
        (2, 91),
        (3, 64),
        (4, 64),
        (5, 16),
        (6, 0xff),
        (7, 1),
    ] {
        assert!(m.write(address, value, &c).is_err());
    }
    assert_eq!(m.read(5).unwrap(), Some(4));
}
#[test]
fn dynamic_read_latency_and_act_tmod_second_edge() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        0,
        "mrs",
        Command::ModeRegisterSet {
            address: 2,
            value: 8,
        },
    );
    issue(
        &mut s,
        9 * CK,
        "act",
        Command::Activate { bank: b(0), row: 0 },
    );
    issue(
        &mut s,
        20 * CK,
        "read",
        Command::Read {
            bank: b(0),
            column: 0,
        },
    );
    s.run_until(SimTime(31 * CK)).unwrap();
    assert_eq!(s.mode_register(2).unwrap(), Some(8));
    let reads: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 8);
    assert_eq!(reads[0].at, SimTime(28 * CK));
}
#[test]
fn mrd_and_unsupported_register_writes_are_atomic() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        0,
        "mr0",
        Command::ModeRegisterSet {
            address: 2,
            value: 8,
        },
    );
    issue(
        &mut s,
        2 * CK,
        "mr1",
        Command::ModeRegisterSet {
            address: 2,
            value: 9,
        },
    );
    assert!(
        s.run_until(SimTime(5 * CK))
            .unwrap_err()
            .contains("MRS timing")
    );
    assert_eq!(s.mode_register(2).unwrap(), Some(8));
}
#[test]
fn mrs_checks_other_pc_active_bank() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(&mut s, 0, "a", Command::Activate { bank: b(1), row: 0 });
    issue(
        &mut s,
        30 * CK,
        "mrs",
        Command::ModeRegisterSet {
            address: 2,
            value: 8,
        },
    );
    assert!(
        s.run_until(SimTime(31 * CK))
            .unwrap_err()
            .contains("idle banks")
    );
    assert_eq!(s.mode_register(2).unwrap(), Some(6));
}
#[test]
fn row_command_on_mrs_falling_edge_is_rejected() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        0,
        "mrs",
        Command::ModeRegisterSet {
            address: 2,
            value: 8,
        },
    );
    issue(&mut s, CK / 2, "pre", Command::Precharge { bank: b(1) });
    assert!(
        s.run_until(SimTime(CK))
            .unwrap_err()
            .contains("full row command cycle")
    );
}
