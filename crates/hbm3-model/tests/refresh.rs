use hbm3_model::{
    config::{Config, Evidence, EvidenceKind, Parameter, RefreshConfig, Unit},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator},
    refresh::RefreshRounds,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank(pc: u8, sid: u8, bank: u8) -> BankKey {
    BankKey { pc, sid, bank }
}
fn param(value: u64) -> Parameter {
    Parameter {
        value,
        unit: Unit::Fs,
        evidence: Evidence {
            kind: EvidenceKind::Synthetic,
            document: "mechanism-test".into(),
            locator: "refresh fixture".into(),
        },
    }
}
fn sim() -> Simulator {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    c.features = vec!["refresh".into()];
    c.refresh = Some(RefreshConfig {
        rfc_ab: param(40 * CK),
        rfc_pb: param(10 * CK),
        rrefd: param(8 * CK),
    });
    Simulator::new(c.validate().unwrap())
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
fn per_sid_round_order_barrier_and_resynchronization() {
    let mut rounds = RefreshRounds::default();
    let b = bank(0, 0, 7);
    rounds.accept(b, 0, 10).unwrap();
    assert!(rounds.accept(b, 20, 10).is_err());
    rounds.accept(bank(0, 1, 7), 1, 10).unwrap();
    rounds.accept(bank(1, 0, 7), 1, 10).unwrap();
    for n in 0..16 {
        if n != 7 {
            rounds.accept(bank(0, 0, n), 20 + u64::from(n), 10).unwrap();
        }
    }
    assert_eq!(rounds.mask(0, 0), u16::MAX);
    assert!(rounds.accept(b, 44, 10).is_err());
    rounds.accept(b, 45, 10).unwrap();
    rounds.refresh_all(0, &[0, 1]);
    assert_eq!(rounds.mask(0, 0), 0);
    assert_ne!(rounds.mask(1, 0), 0);
}
/// The retention view reports background facts, so a retention check can see
/// them. They are not compacted yet (guide 07, open item F): each REFab stays,
/// long after it completed.
#[test]
fn retention_view_reports_background_facts() {
    let mut s = sim();
    for n in 0..6u64 {
        issue_at_ck(
            &mut s,
            n * 50,
            &format!("ref{n}"),
            Command::RefreshAll { pc: 0 },
        );
    }
    s.run_until(SimTime(1_000 * CK)).unwrap();
    let view = s.retention();
    assert_eq!(view.background_facts, 6, "{view:?}");
    assert_eq!((view.ecs_scans, view.ecs_effects), (0, 0));
}
#[test]
fn refab_blocks_target_pc_and_releases_at_exact_boundary() {
    let mut s = sim();
    issue_at_ck(&mut s, 0, "ref", Command::RefreshAll { pc: 0 });
    issue_at_ck(
        &mut s,
        2,
        "other",
        Command::Activate {
            bank: bank(1, 0, 0),
            row: 1,
        },
    );
    // ACT starts before tRFC but actual activation reaches the exact boundary (Figure 18).
    issue_at_ck(
        &mut s,
        39,
        "act",
        Command::Activate {
            bank: bank(0, 0, 0),
            row: 1,
        },
    );
    s.run_until(SimTime(40 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0, 0)), BankState::Active { row: 1 });
    assert_eq!(s.bank(bank(1, 0, 0)), BankState::Active { row: 1 });
}
#[test]
fn refpb_allows_other_bank_column_access() {
    let mut s = sim();
    issue_at_ck(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0, 1),
            row: 0,
        },
    );
    issue_at_ck(
        &mut s,
        12,
        "refresh",
        Command::RefreshBank {
            bank: bank(0, 0, 0),
        },
    );
    issue_at_ck(
        &mut s,
        13,
        "read",
        Command::Read {
            bank: bank(0, 0, 1),
            column: 0,
        },
    );
    s.run_until(SimTime(22 * CK)).unwrap();
    assert_eq!(
        s.drain_observations()
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .count(),
        8
    );
}
#[test]
fn refpb_repeat_rejected_after_recovery_until_full_round() {
    let mut s = sim();
    issue_at_ck(
        &mut s,
        0,
        "r0",
        Command::RefreshBank {
            bank: bank(0, 0, 0),
        },
    );
    issue_at_ck(
        &mut s,
        12,
        "r1",
        Command::RefreshBank {
            bank: bank(0, 0, 0),
        },
    );
    assert!(
        s.run_until(SimTime(20 * CK))
            .unwrap_err()
            .contains("repeats bank")
    );
}
#[test]
fn refab_resets_partial_bank_round() {
    let mut s = sim();
    issue_at_ck(
        &mut s,
        0,
        "r0",
        Command::RefreshBank {
            bank: bank(0, 0, 0),
        },
    );
    issue_at_ck(&mut s, 12, "all", Command::RefreshAll { pc: 0 });
    issue_at_ck(
        &mut s,
        52,
        "r1",
        Command::RefreshBank {
            bank: bank(0, 0, 0),
        },
    );
    s.run_until(SimTime(62 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0, 0)), BankState::Idle);
}
#[test]
fn refpb_to_other_bank_act_checks_rrefd() {
    let mut s = sim();
    issue_at_ck(
        &mut s,
        0,
        "r",
        Command::RefreshBank {
            bank: bank(0, 0, 0),
        },
    );
    issue_at_ck(
        &mut s,
        2,
        "a",
        Command::Activate {
            bank: bank(0, 0, 4),
            row: 0,
        },
    );
    assert!(s.run_until(SimTime(4 * CK)).unwrap_err().contains("tRREFD"));
}
#[test]
fn refpb_cannot_issue_on_falling_edge() {
    let mut s = sim();
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(CK / 2),
        commands: vec![CommandInput {
            id: "bad".into(),
            command: Command::RefreshBank {
                bank: bank(0, 0, 0),
            },
        }],
        writes: vec![],
    })
    .unwrap();
    assert!(s.run_until(SimTime(CK)).unwrap_err().contains("CK edge"));
}
#[test]
fn refab_padding_forbids_precharge_in_same_pc() {
    let mut s = sim();
    issue_at_ck(&mut s, 0, "ref", Command::RefreshAll { pc: 0 });
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(CK / 2),
        commands: vec![CommandInput {
            id: "bad".into(),
            command: Command::PrechargeAll { pc: 0 },
        }],
        writes: vec![],
    })
    .unwrap();
    assert!(s.run_until(SimTime(CK)).unwrap_err().contains("Table 32"));
}
#[test]
fn accounting_deadline_requires_refresh_even_without_inputs() {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json")).unwrap();
    c.refresh_accounting = Some(hbm3_model::config::RefreshAccountingConfig {
        interval: param(100 * CK),
        epoch_fs: 0,
        temperature: None,
    });
    let mut s = Simulator::new(c.validate().unwrap());
    s.run_until(SimTime(900 * CK - 1)).unwrap();
    assert!(
        s.run_until(SimTime(900 * CK))
            .unwrap_err()
            .contains("refresh obligation")
    );
    assert!(s.stopped());
}
#[test]
fn accounting_services_at_deadline_before_audit_and_keeps_other_pc_debt() {
    let b0 = bank(0, 0, 0);
    let b1 = bank(1, 0, 0);
    let mut l = hbm3_model::refresh::RefreshAccounting::new(0, 100, vec![b0, b1]).unwrap();
    assert_eq!(l.next_deadline(), Some(900));
    assert_eq!(l.postponed(b0, 899).unwrap(), 8);
    l.service(900, &[b0]).unwrap();
    assert!(l.check(900).is_err());
    l.service(900, &[b1]).unwrap();
    l.check(900).unwrap();
    assert_eq!(l.next_deadline(), Some(1000));
    assert_eq!(l.postponed(b0, 900).unwrap(), 8);
}
#[test]
fn accounting_gap_and_average_are_independent_and_rate_window_rolls() {
    let b = bank(0, 0, 0);
    let mut l = hbm3_model::refresh::RefreshAccounting::new(0, 100, vec![b]).unwrap();
    for t in 0..9 {
        l.service(t, &[b]).unwrap();
    }
    assert!(l.service(9, &[b]).unwrap_err().contains("more than 9"));
    l.service(100, &[b]).unwrap(); // oldest service has left (t-interval,t].
    l.check(1000).unwrap();
    assert!(l.check(1001).is_err()); // max gap, despite accumulated credit.
    let mut sparse = hbm3_model::refresh::RefreshAccounting::new(0, 100, vec![b]).unwrap();
    sparse.service(899, &[b]).unwrap();
    sparse.check(999).unwrap();
    assert!(sparse.check(1000).is_err()); // average debt reaches 9, gap is only 101.
}

#[test]
fn late_service_cannot_erase_gap_or_past_debt_violation() {
    let b = bank(0, 0, 0);
    let mut credit = hbm3_model::refresh::RefreshAccounting::new(0, 100, vec![b]).unwrap();
    for at in 0..9 {
        credit.service(at, &[b]).unwrap();
    }
    credit.service(100, &[b]).unwrap();
    let mut exact = credit.clone();
    exact.service(1000, &[b]).unwrap();
    exact.check(1000).unwrap();
    assert!(credit.service(1001, &[b]).unwrap_err().contains("gap"));
    assert!(credit.check(1001).is_err());
    let mut debt = hbm3_model::refresh::RefreshAccounting::new(0, 100, vec![b]).unwrap();
    debt.service(899, &[b]).unwrap();
    assert!(
        debt.service(1001, &[b])
            .unwrap_err()
            .contains("earlier overdue")
    );
    assert_eq!(debt.postponed(b, 1001).unwrap(), 9);
}
#[test]
fn accounting_service_rejection_does_not_credit_other_targets() {
    let b = bank(0, 0, 0);
    let other = bank(0, 0, 1);
    let mut l = hbm3_model::refresh::RefreshAccounting::new(0, 100, vec![b, other]).unwrap();
    for t in 0..9 {
        l.service(t, &[b]).unwrap();
    }
    assert!(l.service(9, &[other, b]).is_err());
    assert_eq!(l.postponed(other, 900).unwrap(), 9);
}
#[test]
fn monitored_refresh_scenario_catches_later_average_deficit() {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json")).unwrap();
    c.refresh_accounting = Some(hbm3_model::config::RefreshAccountingConfig {
        interval: param(100 * CK),
        epoch_fs: 0,
        temperature: None,
    });
    let mut s = Simulator::new(c.validate().unwrap());
    issue_at_ck(&mut s, 899, "pc0", Command::RefreshAll { pc: 0 });
    issue_at_ck(&mut s, 900, "pc1", Command::RefreshAll { pc: 1 });
    s.run_until(SimTime(999 * CK)).unwrap();
    assert!(
        s.run_until(SimTime(1000 * CK))
            .unwrap_err()
            .contains("refresh obligation")
    );
}
#[test]
fn table34_refresh_counter_steps_with_refpb_rounds_and_refab() {
    // Table 34 (REF:2962–3140), reproduced step by step on one SID of 16
    // banks: each completed set of 16 REFpb advances the refresh counter;
    // REFab interrupts the third set, refreshes every bank at the current
    // counter (n + 2, banks 2, 9 and 0 included again), resets the bank
    // count and advances the counter to n + 3. Counters are relative to
    // the reset (n = 0); the absolute row is the vendor's.
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json")).unwrap();
    let mut s = Simulator::new(c.validate().unwrap());
    let round = |s: &Simulator| {
        let r = s
            .inspect()
            .refresh_rounds
            .into_iter()
            .find(|r| (r.pc, r.sid) == (0, 0));
        r.map_or((0, Some(0)), |r| (r.mask, r.generation))
    };
    let mut at = 10;
    let step = |s: &mut Simulator, at: u64, b: u8| {
        issue_at_ck(
            s,
            at,
            &format!("refpb-{at}"),
            Command::RefreshBank {
                bank: bank(0, 0, b),
            },
        );
        s.run_until(SimTime(at * CK)).unwrap();
    };
    // Counts 1–16: banks 0000..1111 at n.
    for b in 0..16 {
        assert_eq!(round(&s).1, Some(0));
        step(&mut s, at, b);
        at += 10; // tRREFD 8 ns between banks
    }
    assert_eq!(round(&s), (0, Some(1)));
    // Counts 17–32 at n + 1: 0100, 0111, 1011, 0110, …, 1100, 0001.
    at += 10;
    for b in [4, 7, 11, 6, 0, 2, 3, 5, 8, 9, 10, 13, 14, 15, 12, 1] {
        assert_eq!(round(&s).1, Some(1));
        step(&mut s, at, b);
        at += 10; // tRREFD 8 ns between banks
    }
    assert_eq!(round(&s), (0, Some(2)));
    // Counts 33–35 at n + 2: 0010, 1001, 0000; the set is incomplete.
    at += 10;
    for b in [2, 9, 0] {
        step(&mut s, at, b);
        at += 10; // tRREFD 8 ns between banks
    }
    assert_eq!(round(&s), ((1 << 2) | (1 << 9) | 1, Some(2)));
    // Count 36: REFab at n + 2, bank count to 0, counter then n + 3.
    at += 10;
    issue_at_ck(&mut s, at, "refab", Command::RefreshAll { pc: 0 });
    s.run_until(SimTime(at * CK)).unwrap();
    assert_eq!(round(&s), (0, Some(3)));
    // Counts 37–38 at n + 3: 1010, 0101; a fresh set may start with any bank,
    // including 2, 9 and 0 refreshed before the REFab.
    at += 45;
    for b in [10, 5, 2] {
        step(&mut s, at, b);
        at += 10; // tRREFD 8 ns between banks
    }
    assert_eq!(round(&s), ((1 << 10) | (1 << 5) | (1 << 2), Some(3)));
    // Declared accounting policy: every accepted REF serves each target bank
    // once, so bank 2 was served by counts 3, 18, 33, 36 and the latest REFpb.
    let served = s
        .inspect()
        .refresh_obligations
        .into_iter()
        .find(|o| o.bank == bank(0, 0, 2))
        .unwrap()
        .serviced;
    assert_eq!(served, 5);
}
#[test]
fn refab_advances_only_its_pc_and_self_refresh_makes_the_counter_unknown() {
    let c: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-self-refresh.json"
    ))
    .unwrap();
    let mut s = Simulator::new(c.validate().unwrap());
    issue_at_ck(&mut s, 10, "refab", Command::RefreshAll { pc: 0 });
    s.run_until(SimTime(10 * CK)).unwrap();
    let r = s.inspect().refresh_rounds;
    assert!(
        r.iter()
            .any(|r| (r.pc, r.sid, r.generation) == (0, 0, Some(1)))
    );
    // PC1 is untouched by a REFab to PC0.
    assert!(r.iter().all(|r| r.pc != 1));
    issue_at_ck(&mut s, 100, "sre", Command::SelfRefreshEnter);
    s.run_until(SimTime(101 * CK)).unwrap();
    let r = s.inspect().refresh_rounds;
    assert!(!r.is_empty() && r.iter().all(|r| r.generation.is_none() && r.mask == 0));
}

/// Table 93 tRREFD = MAX(3 x tCK, 8 ns) (REF:11663): the profile's time
/// term is at least 8 ns; the 3 nCK term binds above tCK = 8/3 ns. At a
/// 4 ns CK an ACT to another bank activating (its second rising edge) 8 ns
/// after REFpb meets 8 ns but not 3 tCK = 12 ns.
#[test]
fn trrefd_takes_the_later_of_three_ck_and_eight_ns() {
    let config = |rrefd: u64, ck: u64| {
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
        c.features = vec!["refresh".into()];
        c.ck_period_fs = ck;
        c.refresh = Some(RefreshConfig {
            rfc_ab: param(40 * CK),
            rfc_pb: param(10 * CK),
            rrefd: param(rrefd),
        });
        c
    };
    assert!(config(8 * CK - 1, CK).validate().is_err());
    let run = |act: u64| {
        let mut s = Simulator::new(config(8 * CK, 4 * CK).validate().unwrap());
        issue_at_ck(
            &mut s,
            0,
            "r",
            Command::RefreshBank {
                bank: bank(0, 0, 0),
            },
        );
        issue_at_ck(
            &mut s,
            act,
            "a",
            Command::Activate {
                bank: bank(0, 0, 4),
                row: 0,
            },
        );
        s.run_until(SimTime((act + 4) * CK))
    };
    let err = run(4).unwrap_err();
    assert!(err.contains("tRREFD.nCK"), "{err}");
    run(8).unwrap();
}
