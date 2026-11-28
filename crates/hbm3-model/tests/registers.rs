use hbm3_model::{
    config::{Config, Evidence, EvidenceKind, MrsConfig, Parameter, Unit},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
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

#[test]
fn mrs_uses_tmrd_while_nops_are_exempt_from_tmod() {
    // R.1-1: section 6.3.3.4 and Annex A's tWRMRS/MRS update take
    // precedence over section 5's broad ban on subsequent operations.
    for (next, allowed) in [(3, false), (4, true)] {
        let mut s = Simulator::new(config().validate().unwrap());
        issue(
            &mut s,
            0,
            "first",
            Command::ModeRegisterSet {
                address: 2,
                value: 8,
            },
        );
        issue(&mut s, CK, "rnop", Command::RowNop);
        issue(&mut s, 2 * CK, "cnop", Command::ColumnNop);
        issue(
            &mut s,
            next * CK,
            "next",
            Command::ModeRegisterSet {
                address: 2,
                value: 9,
            },
        );
        let result = s.run_until(SimTime((next + 1) * CK));
        assert_eq!(result.is_ok(), allowed, "{result:?}");
        assert_eq!(
            s.mode_register(2).unwrap(),
            Some(if allowed { 9 } else { 8 })
        );
        if !allowed {
            assert!(result.unwrap_err().contains("MRS timing"));
        }
    }
}

#[test]
fn tppd_restricts_table32_permission_only_within_the_same_pc() {
    // Table 32 is encoding permission, not an exemption from the 2 nCK
    // same-PC tPPD in Table 93 and section 6.3.2.3.
    for (pc, delay, allowed) in [
        (0, CK / 2, false),
        (0, CK, false),
        (0, 2 * CK, true),
        (1, CK / 2, true),
    ] {
        let mut s = Simulator::new(config().validate().unwrap());
        issue(&mut s, 0, "pre0", Command::Precharge { bank: b(0) });
        s.run_until(SimTime(0)).unwrap();
        let candidate = CommandInput {
            id: "pre1".into(),
            command: Command::Precharge {
                bank: BankKey {
                    pc,
                    bank: 1,
                    ..b(0)
                },
            },
        };
        let q = s.evaluate(SimTime(delay), &candidate).unwrap();
        assert_eq!(
            q.decision.status == hbm3_model::decision::DecisionStatus::Allowed,
            allowed
        );
        if !allowed {
            assert!(
                q.decision
                    .timing
                    .violations
                    .iter()
                    .any(|v| v.rule == "Ppd" && v.reference_ids.iter().any(|id| id == "pre0"))
            );
            assert_eq!(q.decision.conditional_earliest_start, Some(SimTime(2 * CK)));
        }
        issue(&mut s, delay, &candidate.id, candidate.command);
        let result = s.run_until(SimTime(delay + CK));
        assert_eq!(result.is_ok(), allowed, "{result:?}");
    }
}

#[test]
fn mrs_needs_both_read_and_write_recovery_even_after_banks_become_idle() {
    // R.1-1: section 6.3.3.4 adds the WRITE condition missing from section 5.
    for write in [false, true] {
        for (at, allowed) in [(111, false), (112, true)] {
            let mut c = config();
            let mrs = c.mrs.as_mut().unwrap();
            mrs.read_to_mrs.value = 100 * CK;
            mrs.write_to_mrs.value = 100 * CK;
            let mut s = Simulator::new(c.validate().unwrap());
            issue(&mut s, 0, "act", Command::Activate { bank: b(1), row: 7 });
            issue(
                &mut s,
                12 * CK,
                "data",
                if write {
                    Command::Write {
                        bank: b(1),
                        column: 0,
                    }
                } else {
                    Command::Read {
                        bank: b(1),
                        column: 0,
                    }
                },
            );
            if write {
                for index in 0..8 {
                    s.enqueue_batch(InputBatch {
                        at: SimTime(16 * CK + u64::from(index) * CK / 4),
                        commands: vec![],
                        writes: vec![WriteInput {
                            transfer: "data".into(),
                            index,
                            beat: Beat {
                                value: u32::from(index),
                                known_mask: u32::MAX,
                                ..Default::default()
                            },
                            raw: None,
                        }],
                        ecc_reads: vec![],
                        ecs_cycles: vec![],
                        parities: vec![],
                    })
                    .unwrap();
                }
            }
            issue(&mut s, 30 * CK, "pre", Command::Precharge { bank: b(1) });
            issue(
                &mut s,
                at * CK,
                "mrs",
                Command::ModeRegisterSet {
                    address: 2,
                    value: 8,
                },
            );
            let result = s.run_until(SimTime((at + 1) * CK));
            assert_eq!(result.is_ok(), allowed, "write={write}: {result:?}");
            assert_eq!(
                s.mode_register(2).unwrap(),
                Some(if allowed { 8 } else { 6 })
            );
        }
    }
}

#[test]
fn bank_groups_are_always_effective_without_a_mode_register_enable() {
    // R.1-16: section 3.2.1 / Tables 5/6 define the groups unconditionally;
    // the disabled branch in Figures 37/41/42/43 has no selectable MR bit.
    for (bank, at, allowed) in [(1, 2, false), (1, 4, true), (4, 2, true)] {
        let mut s = Simulator::new(config().validate().unwrap());
        issue(&mut s, 0, "a0", Command::Activate { bank: b(0), row: 7 });
        issue(
            &mut s,
            at * CK,
            "a1",
            Command::Activate {
                bank: BankKey { bank, ..b(0) },
                row: 7,
            },
        );
        let result = s.run_until(SimTime((at + 1) * CK));
        assert_eq!(result.is_ok(), allowed, "bank={bank}: {result:?}");
    }
}
#[test]
fn ma4_and_test_mode_are_unsupported_without_committing_registers() {
    // Table 10 note 1 REF:1149 (MA4 must be 0) and REF:1171 (TM is a vendor
    // test mode with no functional definition): neither is executed as a
    // normal register write (project contract, JEDEC-REVIEW R.1).
    let decide = |s: &Simulator, address: u8, value: u8| {
        s.evaluate(
            SimTime(10 * CK),
            &CommandInput {
                id: "mrs".into(),
                command: Command::ModeRegisterSet { address, value },
            },
        )
        .unwrap()
        .decision
        .status
    };
    let s = Simulator::new(config().validate().unwrap());
    use hbm3_model::decision::DecisionStatus;
    assert_eq!(decide(&s, 2, 8), DecisionStatus::Allowed);
    assert_eq!(decide(&s, 16, 0), DecisionStatus::Unsupported);
    assert_eq!(decide(&s, 0, 0x80), DecisionStatus::Unsupported);
    let mut run = s.clone();
    issue(
        &mut run,
        10 * CK,
        "ma4",
        Command::ModeRegisterSet {
            address: 16,
            value: 0,
        },
    );
    assert!(run.run_until(SimTime(11 * CK)).is_err());
    assert_eq!(run.mode_register(0).unwrap(), s.mode_register(0).unwrap());
}
#[test]
fn mr13_is_rfu_zero_programs_and_any_one_is_reserved() {
    // Table 25 (REF:1697-1708): MR13 OP[7:0] RFU. A zero MRS is accepted
    // with no effect; a one in any RFU bit is refused atomically. MR14/15
    // (Tables 26/27): every VREF code is legal, only OP7/OP0 must be zero.
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        0,
        "mr13-0",
        Command::ModeRegisterSet {
            address: 13,
            value: 0,
        },
    );
    s.run_until(SimTime(CK)).unwrap();
    assert_eq!(s.mode_register(13).unwrap(), Some(0));
    for (address, value) in [(14, 0x7e), (15, 0x00), (15, 0x02)] {
        let mut s = Simulator::new(config().validate().unwrap());
        issue(
            &mut s,
            0,
            "vref",
            Command::ModeRegisterSet { address, value },
        );
        s.run_until(SimTime(CK)).unwrap();
        assert_eq!(s.mode_register(address).unwrap(), Some(value));
    }
    for (address, value) in [(13, 0x01), (13, 0x80), (14, 0x01), (15, 0x80)] {
        let mut s = Simulator::new(config().validate().unwrap());
        let before = s.mode_register(address).unwrap();
        issue(
            &mut s,
            0,
            "rfu",
            Command::ModeRegisterSet { address, value },
        );
        let error = s.run_until(SimTime(CK)).unwrap_err();
        assert!(error.contains("RFU"), "MR{address}={value:#x}: {error}");
        assert_eq!(s.mode_register(address).unwrap(), before);
    }
}
