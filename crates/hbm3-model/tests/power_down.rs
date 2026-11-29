use hbm3_model::{
    config::{
        AutoPrechargeConfig, Config, Evidence, EvidenceKind, Parameter, PowerDownConfig, Unit,
    },
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn p(value: u64) -> Parameter {
    Parameter {
        value,
        unit: Unit::Fs,
        evidence: Evidence {
            kind: EvidenceKind::Synthetic,
            document: "mechanism-test".into(),
            locator: "power-down fixture".into(),
        },
    }
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    c.features.push("power_down".into());
    let mut tail = p(2);
    tail.unit = Unit::CkCycles;
    c.power_down = Some(PowerDownConfig {
        command_disable: p(10 * CK),
        minimum_stay: p(16 * CK),
        exit_delay: p(10 * CK),
        read_tail_cycles: tail,
    });
    c
}
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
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
fn pde_allows_active_bank_and_pdx_preserves_row() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(
        &mut s,
        0,
        "a",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    issue_at_ck(&mut s, 2, "pde", Command::PowerDownEnter);
    issue_at_ck(&mut s, 3, "hold", Command::PowerDownEnter);
    issue_at_ck(&mut s, 18, "pdx", Command::PowerDownExit);
    issue_at_ck(
        &mut s,
        28,
        "r",
        Command::Read {
            bank: bank(),
            column: 0,
        },
    );
    s.run_until(SimTime(36 * CK)).unwrap();
    assert_eq!(s.bank(bank()), BankState::Active { row: 7 });
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .count(),
        8
    );
}
#[test]
fn pde_does_not_cancel_refresh_recovery() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 0, "ref", Command::RefreshAll { pc: 0 });
    issue_at_ck(&mut s, 1, "pde", Command::PowerDownEnter);
    s.run_until(SimTime(40 * CK)).unwrap();
    assert_eq!(s.bank(bank()), BankState::Idle);
}
#[test]
fn pde_does_not_pause_refresh_debt() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 800, "pde", Command::PowerDownEnter);
    assert!(
        s.run_until(SimTime(900 * CK))
            .unwrap_err()
            .contains("refresh obligation")
    );
}
#[test]
fn pdx_minimum_and_txp_first_edge() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 0, "pde", Command::PowerDownEnter);
    issue_at_ck(&mut s, 15, "pdx", Command::PowerDownExit);
    assert!(s.run_until(SimTime(16 * CK)).unwrap_err().contains("tPD"));
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 0, "pde", Command::PowerDownEnter);
    issue_at_ck(&mut s, 16, "pdx", Command::PowerDownExit);
    issue_at_ck(
        &mut s,
        25,
        "a",
        Command::Activate {
            bank: bank(),
            row: 0,
        },
    );
    assert!(s.run_until(SimTime(27 * CK)).unwrap_err().contains("tXP"));
}
#[test]
fn read_tail_on_other_pc_delays_powerdown() {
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
    issue_at_ck(
        &mut s,
        12,
        "r",
        Command::Read {
            bank: BankKey { pc: 1, ..bank() },
            column: 0,
        },
    );
    issue_at_ck(&mut s, 20, "pde", Command::PowerDownEnter);
    assert!(
        s.run_until(SimTime(23 * CK))
            .unwrap_err()
            .contains("PDE entry timing")
    );
}

#[test]
fn write_recovery_and_ap_mr_recovery_gate_pde_at_exact_boundary() {
    for auto in [false, true] {
        let deadline = if auto { 39 } else { 29 };
        for time in [deadline - 1, deadline] {
            let mut c = config();
            if auto {
                c.features.push("auto_precharge".into());
                c.auto_precharge = Some(AutoPrechargeConfig {
                    ras_cycles: 20,
                    rtp_cycles: 4,
                    wr_cycles: 20,
                });
            }
            let mut s = Simulator::new(c.validate().unwrap());
            issue_at_ck(
                &mut s,
                0,
                "a",
                Command::Activate {
                    bank: bank(),
                    row: 0,
                },
            );
            let write = if auto {
                Command::WriteAuto {
                    bank: bank(),
                    column: 0,
                }
            } else {
                Command::Write {
                    bank: bank(),
                    column: 0,
                }
            };
            issue_at_ck(&mut s, 12, "w", write);
            for index in 0..8 {
                s.enqueue_batch(InputBatch {
                    ecc_reads: vec![],
                    ecs_cycles: vec![],
                    parities: vec![],
                    at: SimTime(16 * CK + u64::from(index) * CK / 4),
                    commands: vec![],
                    writes: vec![WriteInput {
                        transfer: "w".into(),
                        index,
                        beat: Beat {
                            value: 100 + u32::from(index),
                            known_mask: u32::MAX,
                            ..Default::default()
                        },
                        raw: None,
                    }],
                })
                .unwrap();
            }
            issue_at_ck(&mut s, time, "pde", Command::PowerDownEnter);
            // Decoded on the falling edge of the R/F command (Table 30).
            let result = s.run_until(SimTime(time * CK + CK / 2));
            if time < deadline {
                assert!(result.unwrap_err().contains("PDE entry timing"));
            } else {
                result.unwrap();
            }
        }
    }
}
/// Profile values are the Table 93 time terms (checked at validation); the
/// 10 tCK / 6 tCK cycle terms belong to the clock epoch and are applied at
/// run time, so a value between the time term and 10 tCK still yields 10 tCK.
#[test]
fn low_power_configuration_enforces_known_standard_minima() {
    for field in 0..3 {
        let mut c = config();
        let pd = c.power_down.as_mut().unwrap();
        match field {
            0 => pd.command_disable.value = 7_500_000 - 1,
            1 => pd.minimum_stay.value = 10 * CK - 1,
            _ => pd.exit_delay.value = 7_500_000 - 1,
        }
        assert!(c.validate().unwrap_err().contains("Table 93"));
    }
    let mut c = config();
    let pd = c.power_down.as_mut().unwrap();
    pd.command_disable.value = 7_500_000;
    pd.minimum_stay.value = 7_500_000;
    pd.exit_delay.value = 7_500_000;
    let c = c.validate().unwrap();
    let mut s = Simulator::new(c.clone());
    issue_at_ck(&mut s, 0, "pde", Command::PowerDownEnter);
    // tPD = MAX(10 tCK, 7.5 ns) + 6 tCK = 16 tCK, not 7.5 ns.
    issue_at_ck(&mut s, 15, "pdx", Command::PowerDownExit);
    assert!(s.run_until(SimTime(16 * CK)).unwrap_err().contains("tPD"));
    let mut s = Simulator::new(c);
    issue_at_ck(&mut s, 0, "pde", Command::PowerDownEnter);
    issue_at_ck(&mut s, 16, "pdx", Command::PowerDownExit);
    // tXP = MAX(10 tCK, 7.5 ns) = 10 tCK.
    issue_at_ck(
        &mut s,
        25,
        "a",
        Command::Activate {
            bank: bank(),
            row: 1,
        },
    );
    assert!(s.run_until(SimTime(26 * CK)).unwrap_err().contains("tXP"));
    for field in 0..4 {
        let mut c: Config = serde_json::from_str(include_str!(
            "../../../profiles/synthetic-self-refresh.json"
        ))
        .unwrap();
        let sr = c.self_refresh.as_mut().unwrap();
        // tRDSRE is RL + PL + 3 nCK only; its cycle floor applies at run time.
        match field {
            0 => sr.command_disable.value = 7_500_000 - 1,
            1 => sr.minimum_stay.value = 10 * CK - 1,
            2 => sr.exit_delay.value = 50 * CK - 1,
            _ => sr.exit_mrs_delay.value = 15 * CK - 1,
        }
        assert!(c.validate().unwrap_err().contains("Table 93"));
    }
}
