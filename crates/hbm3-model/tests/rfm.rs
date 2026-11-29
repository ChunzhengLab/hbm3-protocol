//! Default-level RFM, anchored to §6.3.2.7, Tables 35/37/120.
use hbm3_model::{
    config::{Config, Parameter, SelfRefreshConfig, Unit},
    decision::{DecisionStatus, Evidence},
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator},
    response::Cause,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-rfm.json")).unwrap()
}
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
/// Enqueues `command` at `at` CK cycles (not fs, unlike `issue` elsewhere).
fn issue_at_ck(s: &mut Simulator, ns: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(ns * CK),
        commands: vec![input(id, command)],
        writes: vec![],
    })
    .unwrap();
}
fn count(s: &Simulator, b: BankKey) -> u64 {
    s.inspect()
        .raa
        .unwrap()
        .counts
        .iter()
        .find(|(k, _)| *k == b)
        .map_or(0, |(_, n)| *n)
}
fn activate_cycles(s: &mut Simulator, b: BankKey, start: u64, number: u64) -> u64 {
    for n in 0..number {
        issue_at_ck(
            s,
            start + 100 * n,
            &format!("a-{}-{}-{n}", b.pc, b.bank),
            Command::Activate { bank: b, row: 7 },
        );
        issue_at_ck(
            s,
            start + 100 * n + 60,
            &format!("p-{}-{}-{n}", b.pc, b.bank),
            Command::Precharge { bank: b },
        );
    }
    start + 100 * number
}
#[test]
fn maximum_count_blocks_only_its_bank_and_query_matches_actual_rejection() {
    let mut s = Simulator::new(config().validate().unwrap());
    let end = activate_cycles(&mut s, bank(0, 0), 0, 96);
    s.run_until(SimTime(end * CK - 1)).unwrap();
    assert_eq!(count(&s, bank(0, 0)), 96);
    let bytes = s.snapshot_bytes("rfm").unwrap();
    let q = s
        .evaluate(
            SimTime(end * CK),
            &input(
                "limit",
                Command::Activate {
                    bank: bank(0, 0),
                    row: 7,
                },
            ),
        )
        .unwrap();
    assert_eq!(q.decision.status, DecisionStatus::NeedsAction);
    let bound = q
        .decision
        .blockers
        .iter()
        .find_map(|b| {
            if let Evidence::RefreshManagement(v) = &b.evidence {
                Some(v.clone())
            } else {
                None
            }
        })
        .unwrap();
    assert_eq!(
        (
            bound.count,
            bound.initial_threshold,
            bound.maximum_threshold,
            bound.refresh_decrement
        ),
        (96, 32, 96, 16)
    );
    assert_eq!(s.snapshot_bytes("rfm").unwrap(), bytes);
    for b in [bank(0, 1), bank(1, 0)] {
        assert_eq!(
            s.evaluate(
                SimTime(end * CK),
                &input("other", Command::Activate { bank: b, row: 7 })
            )
            .unwrap()
            .decision
            .status,
            DecisionStatus::Allowed
        );
    }
    issue_at_ck(
        &mut s,
        end,
        "limit",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    assert!(s.run_until(SimTime((end + 1) * CK)).is_err());
    assert_eq!(count(&s, bank(0, 0)), 96);
    let d = s.inspect().diagnostics.pop().unwrap();
    assert!(
        d.causes
            .iter()
            .any(|c| matches!(c,Cause::RefreshManagement(v) if *v==bound))
    );
    assert!(d.rules.iter().any(|r| r.source.contains("Table 120")));
}
#[test]
fn repeated_rfm_decrements_without_negative_credit_or_periodic_refresh_service() {
    let mut s = Simulator::new(config().validate().unwrap());
    let end = activate_cycles(&mut s, bank(0, 0), 0, 96);
    for (i, expected) in [64, 32, 0, 0].into_iter().enumerate() {
        let ns = end + 10 * i as u64;
        issue_at_ck(
            &mut s,
            ns,
            &format!("rfm{i}"),
            Command::RefreshManagementBank { bank: bank(0, 0) },
        );
        s.run_until(SimTime(ns * CK)).unwrap();
        assert_eq!(count(&s, bank(0, 0)), expected);
        assert_eq!(
            s.inspect()
                .banks
                .iter()
                .find(|(b, _)| *b == bank(0, 0))
                .unwrap()
                .1,
            BankState::Refreshing {
                until: (ns + 10) * CK
            }
        );
        assert!(
            s.inspect()
                .refresh_obligations
                .iter()
                .all(|o| o.serviced == 0)
        );
    }
    issue_at_ck(
        &mut s,
        end + 40,
        "new-act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    s.run_until(SimTime((end + 41) * CK)).unwrap();
    assert_eq!(count(&s, bank(0, 0)), 1);
}
#[test]
fn refresh_and_management_use_distinct_decrements_and_target_scopes() {
    let mut s = Simulator::new(config().validate().unwrap());
    let end = activate_cycles(&mut s, bank(0, 0), 0, 40);
    let end = activate_cycles(&mut s, bank(0, 1), end, 2);
    let end = activate_cycles(&mut s, bank(1, 0), end, 3);
    issue_at_ck(
        &mut s,
        end,
        "ref",
        Command::RefreshBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime(end * CK)).unwrap();
    assert_eq!(count(&s, bank(0, 0)), 24);
    assert_eq!(count(&s, bank(0, 1)), 2);
    assert_eq!(count(&s, bank(1, 0)), 3);
    issue_at_ck(
        &mut s,
        end + 10,
        "rfm-all",
        Command::RefreshManagementAll { pc: 0 },
    );
    s.run_until(SimTime((end + 10) * CK)).unwrap();
    assert_eq!(count(&s, bank(0, 0)), 0);
    assert_eq!(count(&s, bank(0, 1)), 0);
    assert_eq!(count(&s, bank(1, 0)), 3);
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.serviced == u64::from(o.bank == bank(0, 0)))
    );
    let q = s
        .evaluate(
            SimTime((end + 50) * CK),
            &input("repeat-ref", Command::RefreshBank { bank: bank(0, 0) }),
        )
        .unwrap();
    assert!(
        q.decision
            .blockers
            .iter()
            .any(|b| matches!(&b.evidence,Evidence::RefreshRound(v) if !v.waiting_for_completion))
    );
}
#[test]
fn rfm_not_required_executes_nop_and_preserves_the_received_command() {
    let mut c = config();
    c.device_identity.as_mut().unwrap().rfm = Some(false);
    c.device_identity.as_mut().unwrap().rfm_levels[0] = None;
    let mut s = Simulator::new(c.validate().unwrap());
    issue_at_ck(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    issue_at_ck(
        &mut s,
        2,
        "ignored",
        Command::RefreshManagementAll { pc: 0 },
    );
    s.run_until(SimTime(3 * CK)).unwrap();
    assert_eq!(count(&s, bank(0, 0)), 0);
    assert_eq!(s.inspect().banks[0].1, BankState::Active { row: 7 });
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.serviced == 0)
    );
    assert!(s.drain_observations().iter().any(|o| {
        o.id == "ignored"
            && o.command
                .as_ref()
                .is_some_and(|r| r.command == Command::RefreshManagementAll { pc: 0 })
    }));
}
#[test]
fn rfm_obeys_last_refpb_round_barrier_and_other_pc_remains_available() {
    let mut s = Simulator::new(config().validate().unwrap());
    for b in 0..16 {
        issue_at_ck(
            &mut s,
            20 * u64::from(b),
            &format!("ref{b}"),
            Command::RefreshBank { bank: bank(0, b) },
        );
    }
    s.run_until(SimTime(300 * CK)).unwrap();
    let q = s
        .evaluate(
            SimTime(304 * CK),
            &input("early", Command::RefreshManagementBank { bank: bank(0, 0) }),
        )
        .unwrap();
    assert!(q.decision.blockers.iter().any(|b|matches!(&b.evidence,Evidence::RefreshRound(v) if v.waiting_for_completion && v.barrier==310*CK)));
    assert_eq!(
        s.evaluate(
            SimTime(304 * CK),
            &input("other", Command::RefreshManagementBank { bank: bank(1, 0) })
        )
        .unwrap()
        .decision
        .status,
        DecisionStatus::Allowed
    );
    issue_at_ck(
        &mut s,
        310,
        "rfm",
        Command::RefreshManagementBank { bank: bank(0, 0) },
    );
    issue_at_ck(
        &mut s,
        320,
        "next-round",
        Command::RefreshBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime(330 * CK)).unwrap();
}

#[test]
fn completed_refpb_round_barrier_is_per_sid_for_refpb_and_rfm() {
    // R.1-12: explicitly choose Table 35 notes 3/4 over the unqualified
    // sentence in sections 6.3.2.6/7. A fresh SID retains tRREFD, not the
    // completed SID's tRFCpb barrier. Exercise the actual execution path.
    let mut c = config();
    c.density_code = "0010".into();
    let mut ccdr = c.timings[&hbm3_model::config::Timing::CcdShort].clone();
    ccdr.value = 3;
    c.timings
        .insert(hbm3_model::config::Timing::CcdReadSid, ccdr);
    for management in [false, true] {
        // tRREFD 8 ns from the last REFpb (300) for the fresh SID, still
        // before the completed SID's tRFCpb barrier (310).
        for (sid, at, allowed) in [(0, 304, false), (0, 310, true), (1, 308, true)] {
            let mut s = Simulator::new(c.clone().validate().unwrap());
            for n in 0..16 {
                issue_at_ck(
                    &mut s,
                    n * 20,
                    &format!("ref{n}"),
                    Command::RefreshBank {
                        bank: bank(0, n as u8),
                    },
                );
            }
            s.run_until(SimTime(300 * CK)).unwrap();
            let target = BankKey { sid, ..bank(0, 0) };
            let command = if management {
                Command::RefreshManagementBank { bank: target }
            } else {
                Command::RefreshBank { bank: target }
            };
            let q = s
                .evaluate(SimTime(at * CK), &input("next", command.clone()))
                .unwrap();
            assert_eq!(q.decision.status == DecisionStatus::Allowed, allowed);
            if !allowed {
                assert!(q.decision.blockers.iter().any(|b| matches!(&b.evidence, Evidence::RefreshRound(v) if v.waiting_for_completion && v.barrier == 310 * CK)));
            }
            issue_at_ck(&mut s, at, "next", command);
            let result = s.run_until(SimTime((at + 1) * CK));
            assert_eq!(
                result.is_ok(),
                allowed,
                "sid={sid} management={management}: {result:?}"
            );
        }
    }
}
#[test]
fn self_refresh_reset_requires_the_declared_duration_and_snapshot_is_stable() {
    for (stay, expected) in [(199, 5), (200, 0)] {
        let mut c = config();
        let mut p: Parameter = c.refresh.as_ref().unwrap().rfc_pb.clone();
        p.value = 200 * CK;
        p.unit = Unit::Fs;
        c.rfm.as_mut().unwrap().self_refresh_reset = Some(p.clone());
        let timing = |n| {
            let mut p = p.clone();
            p.value = n * CK;
            p
        };
        c.features.push("self_refresh".into());
        c.self_refresh = Some(SelfRefreshConfig {
            minimum_stay: timing(16),
            exit_delay: timing(50),
            exit_mrs_delay: timing(15),
            read_to_entry: timing(10),
            command_disable: timing(10),
            exit_mrs_delay_after_frequency_change: None,
        });
        let mut s = Simulator::new(c.validate().unwrap());
        activate_cycles(&mut s, bank(0, 0), 0, 5);
        issue_at_ck(&mut s, 500, "sre", Command::SelfRefreshEnter);
        s.run_until(SimTime(600 * CK)).unwrap();
        assert_eq!(count(&s, bank(0, 0)), 5);
        let bytes = s.snapshot_bytes("rfm").unwrap();
        let mut restored = Simulator::from_snapshot_bytes(&bytes, "rfm").unwrap();
        for core in [&mut s, &mut restored] {
            issue_at_ck(core, 500 + stay, "srx", Command::SelfRefreshExit);
            core.run_until(SimTime((550 + stay) * CK)).unwrap();
            assert_eq!(count(core, bank(0, 0)), expected);
        }
        assert_eq!(
            s.snapshot_bytes("rfm").unwrap(),
            restored.snapshot_bytes("rfm").unwrap()
        );
    }
}
#[test]
fn missing_capability_or_vendor_parameters_cannot_enable_rfm() {
    let mut c = config();
    c.device_identity.as_mut().unwrap().rfm = None;
    assert!(c.validate().is_err());
    let mut c = config();
    c.device_identity.as_mut().unwrap().rfm_levels[0] = None;
    assert!(c.validate().is_err());
    let mut c = config();
    c.device_identity.as_mut().unwrap().rfm_levels[0]
        .as_mut()
        .unwrap()
        .maximum_multiplier = 2;
    assert!(c.validate().is_err());
    let mut c = config();
    c.rfm = None;
    assert!(c.validate().is_err());
}
#[test]
fn rfm_periods_use_activation_reference_and_preserve_cross_bank_permission() {
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(
        &mut s,
        0,
        "rfm",
        Command::RefreshManagementBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime(CK)).unwrap();
    for (ns, expected) in [
        (8, DecisionStatus::BlockedUntil),
        (9, DecisionStatus::Allowed),
        (10, DecisionStatus::Allowed),
    ] {
        let q = s
            .evaluate(
                SimTime(ns * CK),
                &input(
                    "act",
                    Command::Activate {
                        bank: bank(0, 0),
                        row: 7,
                    },
                ),
            )
            .unwrap();
        assert_eq!(q.decision.status, expected, "ns={ns}");
    }
    // Another bank: tRREFD 8 ns to the ACT's activation (second rising)
    // edge, so issued at 6 ns it waits, at 7 ns it may go.
    assert_eq!(
        s.evaluate(
            SimTime(6 * CK),
            &input(
                "act",
                Command::Activate {
                    bank: bank(0, 1),
                    row: 7
                }
            )
        )
        .unwrap()
        .decision
        .status,
        DecisionStatus::BlockedUntil
    );
    assert_eq!(
        s.evaluate(
            SimTime(7 * CK),
            &input(
                "act",
                Command::Activate {
                    bank: bank(0, 1),
                    row: 7
                }
            )
        )
        .unwrap()
        .decision
        .status,
        DecisionStatus::Allowed
    );
    issue_at_ck(
        &mut s,
        9,
        "boundary-act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    s.run_until(SimTime(10 * CK)).unwrap();
    assert_eq!(count(&s, bank(0, 0)), 1);
}
#[test]
fn rfm_cannot_erase_refresh_debt_or_prevent_its_autonomous_failure() {
    let mut c = config();
    c.refresh_accounting.as_mut().unwrap().interval.value = 100 * CK;
    let mut s = Simulator::new(c.validate().unwrap());
    issue_at_ck(&mut s, 0, "rfm", Command::RefreshManagementAll { pc: 0 });
    s.run_until(SimTime(900 * CK - 1)).unwrap();
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .all(|o| o.serviced == 0)
    );
    assert!(s.run_until(SimTime(900 * CK)).is_err());
    let d = s.inspect().diagnostics.pop().unwrap();
    assert_eq!(
        d.causes
            .iter()
            .filter(|c| matches!(c, Cause::RefreshAccounting(_)))
            .count(),
        32
    );
}
#[test]
fn ignored_rfm_satisfies_the_same_row_nop_contract_as_explicit_nop() {
    let mut c = config();
    c.device_identity.as_mut().unwrap().rfm = Some(false);
    let mut s = Simulator::new(c.validate().unwrap());
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(0),
        commands: vec![
            input(
                "mrs",
                Command::ModeRegisterSet {
                    address: 8,
                    value: 0,
                },
            ),
            input("ignored", Command::RefreshManagementAll { pc: 0 }),
        ],
        writes: vec![],
    })
    .unwrap();
    s.run_until(SimTime(CK)).unwrap();
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
    assert!(!s.stopped());
}
#[test]
fn ignored_rfm_keeps_the_received_opcodes_rising_edge_requirement() {
    let mut c = config();
    c.device_identity.as_mut().unwrap().rfm = Some(false);
    let mut s = Simulator::new(c.validate().unwrap());
    let cmd = input(
        "falling",
        Command::RefreshManagementBank { bank: bank(0, 0) },
    );
    let q = s.evaluate(SimTime(CK / 2), &cmd).unwrap();
    assert_eq!(q.decision.status, DecisionStatus::BlockedUntil);
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(CK / 2),
        commands: vec![cmd],
        writes: vec![],
    })
    .unwrap();
    assert!(s.run_until(SimTime(CK / 2)).is_err());
    assert_eq!(count(&s, bank(0, 0)), 0);
}

fn adaptive_config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-arfm.json")).unwrap()
}
#[test]
fn arfm_selected_level_controls_native_thresholds_decrements_and_maximum() {
    for (level, imt, multiplier, decrement) in [
        (0, 80, 6, 40),
        (1, 64, 5, 64),
        (2, 48, 4, 24),
        (3, 32, 3, 32),
    ] {
        let mut s = Simulator::new(adaptive_config().validate().unwrap());
        issue_at_ck(
            &mut s,
            0,
            "level",
            Command::ModeRegisterSet {
                address: 8,
                value: level << 4,
            },
        );
        s.run_until(SimTime(20 * CK)).unwrap();
        let view = s.inspect().raa.unwrap();
        assert_eq!(
            (
                view.level,
                view.initial_threshold,
                view.maximum_threshold,
                view.refresh_decrement
            ),
            (level, Some(imt), Some(imt * multiplier), Some(decrement))
        );
        let end = activate_cycles(&mut s, bank(0, 0), 30, imt * multiplier);
        s.run_until(SimTime(end * CK - 1)).unwrap();
        let q = s
            .evaluate(
                SimTime(end * CK),
                &input(
                    "limit",
                    Command::Activate {
                        bank: bank(0, 0),
                        row: 7,
                    },
                ),
            )
            .unwrap();
        assert!(q.decision.blockers.iter().any(|b| matches!(&b.evidence, Evidence::RefreshManagement(v) if v.maximum_threshold == imt*multiplier && v.refresh_decrement==decrement)));
        issue_at_ck(
            &mut s,
            end,
            "refresh",
            Command::RefreshBank { bank: bank(0, 0) },
        );
        s.run_until(SimTime((end + 10) * CK)).unwrap();
        assert_eq!(count(&s, bank(0, 0)), imt * multiplier - decrement);
        issue_at_ck(
            &mut s,
            end + 20,
            "management",
            Command::RefreshManagementBank { bank: bank(0, 0) },
        );
        s.run_until(SimTime((end + 30) * CK)).unwrap();
        assert_eq!(count(&s, bank(0, 0)), imt * multiplier - decrement - imt);
        let bytes = s.snapshot_bytes("arfm").unwrap();
        let restored = Simulator::from_snapshot_bytes(&bytes, "arfm").unwrap();
        assert_eq!(restored.inspect().raa, s.inspect().raa);
        assert_eq!(restored.mode_register(8).unwrap(), Some(level << 4));
    }
}

#[test]
fn arfm_change_requires_all_banks_zero_and_rejection_is_atomic() {
    let mut c = adaptive_config();
    c.violation_policy = hbm3_model::config::ViolationPolicy::RejectAndContinue;
    let mut s = Simulator::new(c.validate().unwrap());
    activate_cycles(&mut s, bank(0, 0), 0, 1);
    activate_cycles(&mut s, bank(1, 1), 100, 1);
    s.run_until(SimTime(200 * CK - 1)).unwrap();
    let change = input(
        "change",
        Command::ModeRegisterSet {
            address: 8,
            value: 0x30,
        },
    );
    let bytes = s.snapshot_bytes("arfm").unwrap();
    let q = s.evaluate(SimTime(200 * CK), &change).unwrap();
    let blocked: Vec<_> = q
        .decision
        .blockers
        .iter()
        .filter_map(|b| {
            if let Evidence::RefreshManagementLevelChange(v) = &b.evidence {
                Some(v.clone())
            } else {
                None
            }
        })
        .collect();
    assert_eq!(blocked.len(), 2);
    assert!(
        blocked
            .iter()
            .all(|v| v.count == 1 && v.previous_level == 0 && v.requested_level == 3)
    );
    assert_eq!(bytes, s.snapshot_bytes("arfm").unwrap());
    issue_at_ck(&mut s, 200, "change", change.command);
    s.run_until(SimTime(220 * CK)).unwrap();
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
    assert_eq!(s.inspect().raa.unwrap().counts.len(), 2);
    assert_eq!(
        s.inspect()
            .diagnostics
            .last()
            .unwrap()
            .causes
            .iter()
            .filter(|c| matches!(c, Cause::RefreshManagementLevelChange(_)))
            .count(),
        2
    );
    // Reprogramming the same level does not change the level or erase counts.
    issue_at_ck(
        &mut s,
        230,
        "same",
        Command::ModeRegisterSet {
            address: 8,
            value: 0,
        },
    );
    issue_at_ck(
        &mut s,
        250,
        "clear0",
        Command::RefreshManagementBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime(270 * CK)).unwrap();
    let q = s
        .evaluate(
            SimTime(280 * CK),
            &input(
                "still-blocked",
                Command::ModeRegisterSet {
                    address: 8,
                    value: 0x10,
                },
            ),
        )
        .unwrap();
    assert_eq!(
        q.decision
            .blockers
            .iter()
            .filter(|b| matches!(b.evidence, Evidence::RefreshManagementLevelChange(_)))
            .count(),
        1
    );
    issue_at_ck(
        &mut s,
        290,
        "clear1",
        Command::RefreshManagementBank { bank: bank(1, 1) },
    );
    issue_at_ck(
        &mut s,
        310,
        "allowed",
        Command::ModeRegisterSet {
            address: 8,
            value: 0x30,
        },
    );
    s.run_until(SimTime(330 * CK)).unwrap();
    assert_eq!(s.inspect().raa.unwrap().level, 3);
    assert!(s.inspect().raa.unwrap().counts.is_empty());
}

#[test]
fn nondefault_arfm_overrides_rfm_not_required_and_default_restores_nop() {
    let mut c = adaptive_config();
    c.device_identity.as_mut().unwrap().rfm = Some(false);
    c.device_identity.as_mut().unwrap().rfm_levels[0] = None;
    let mut s = Simulator::new(c.validate().unwrap());
    issue_at_ck(
        &mut s,
        0,
        "ignored",
        Command::RefreshManagementBank { bank: bank(0, 0) },
    );
    issue_at_ck(
        &mut s,
        10,
        "enable",
        Command::ModeRegisterSet {
            address: 8,
            value: 0x30,
        },
    );
    let end = activate_cycles(&mut s, bank(0, 0), 30, 1);
    issue_at_ck(
        &mut s,
        end,
        "rfm",
        Command::RefreshManagementBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime(end * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Refreshing {
            until: (end + 10) * CK
        }
    );
    assert!(s.inspect().raa.unwrap().required);
    assert_eq!(count(&s, bank(0, 0)), 0);
    issue_at_ck(
        &mut s,
        end + 20,
        "disable",
        Command::ModeRegisterSet {
            address: 8,
            value: 0,
        },
    );
    issue_at_ck(
        &mut s,
        end + 40,
        "ignored-again",
        Command::RefreshManagementBank { bank: bank(0, 0) },
    );
    s.run_until(SimTime((end + 40) * CK)).unwrap();
    assert!(!s.inspect().raa.unwrap().required);
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
}

#[test]
fn arfm_cannot_start_without_alternate_parameters_or_select_unknown_capability() {
    for missing in 1..=3 {
        let mut c = adaptive_config();
        c.device_identity.as_mut().unwrap().rfm_levels[missing] = None;
        assert!(c.validate().unwrap_err().contains("levels A/B/C"));
    }
    let mut c = config();
    c.device_identity.as_mut().unwrap().arfm = None;
    let s = Simulator::new(c.validate().unwrap());
    let q = s
        .evaluate(
            SimTime(0),
            &input(
                "unknown",
                Command::ModeRegisterSet {
                    address: 8,
                    value: 0x10,
                },
            ),
        )
        .unwrap();
    assert_eq!(q.decision.status, DecisionStatus::Unsupported);
}
#[test]
fn rfmpb_counts_in_tfaw_and_rfmab_needs_only_its_own_pc_idle() {
    // Table 35 note 1 REF:3321 and REF:3355: RFMpb is scheduled like REFpb,
    // which counts toward tFAW; RFMab like REFab, which needs every bank of
    // its PC idle. Project contract (JEDEC-REVIEW R.1). tFAW 32 ns here:
    // with tRREFD 8 ns (Table 93) an ACT cannot follow the REFpb/RFMpb to
    // another bank closely enough for three ACTs and it to share 16 ns.
    let status = |s: &Simulator, ns: u64, command: Command| {
        s.evaluate(SimTime(ns * CK), &input("probe", command))
            .unwrap()
            .decision
            .status
    };
    let act = |pc: u8, b: u8| Command::Activate {
        bank: bank(pc, b),
        row: 7,
    };
    // Table 35 note 1 (REF:3321) names ACT and REFpb; RFMpb follows REFpb.
    for third in [
        Some(Command::RefreshManagementBank { bank: bank(0, 8) }),
        Some(Command::RefreshBank { bank: bank(0, 8) }),
        None,
    ] {
        let rfm = third.is_some();
        let mut c = config();
        c.timings
            .get_mut(&hbm3_model::config::Timing::Faw)
            .unwrap()
            .value = 32 * CK;
        let mut s = Simulator::new(c.validate().unwrap());
        issue_at_ck(&mut s, 100, "a1", act(0, 0));
        issue_at_ck(&mut s, 104, "a2", act(0, 4));
        if let Some(command) = third {
            issue_at_ck(&mut s, 108, "third", command);
        }
        issue_at_ck(&mut s, 115, "a3", act(0, 12));
        s.run_until(SimTime(116 * CK)).unwrap();
        // With RFMpb/REFpb, four events from 101 (a1's activation edge): the
        // next ACT may activate only once 101 leaves the 32 ns window.
        let fifth = status(&s, 131, act(0, 1));
        if rfm {
            assert_eq!(fifth, DecisionStatus::BlockedUntil);
            assert_eq!(status(&s, 132, act(0, 1)), DecisionStatus::Allowed);
        } else {
            assert_eq!(fifth, DecisionStatus::Allowed);
        }
        // tFAW is per PC.
        assert_eq!(status(&s, 131, act(1, 1)), DecisionStatus::Allowed);
    }
    // RFMab: any active bank of the target PC blocks; the other PC does not.
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(&mut s, 100, "a", act(1, 3));
    s.run_until(SimTime(101 * CK)).unwrap();
    let all = |pc| Command::RefreshManagementAll { pc };
    assert_eq!(status(&s, 140, all(0)), DecisionStatus::Allowed);
    assert_ne!(status(&s, 140, all(1)), DecisionStatus::Allowed);
    issue_at_ck(&mut s, 140, "p", Command::Precharge { bank: bank(1, 3) });
    s.run_until(SimTime(141 * CK)).unwrap();
    assert_ne!(status(&s, 149, all(1)), DecisionStatus::Allowed);
    assert_eq!(status(&s, 150, all(1)), DecisionStatus::Allowed);
}
#[test]
fn table32_matrix_separates_encoding_permission_from_timing() {
    // Table 32 (REF:2433–2498), transcribed by hand: which PRE may sit on
    // the falling edge after a rising-edge row command. Only the "Table 32
    // PRE edge" rule is asserted here; tPPD, recovery and state rules are
    // separate blockers and may also apply (R.1-10).
    #[derive(Clone, Copy, PartialEq)]
    enum Row {
        Rnop,
        Bank,
        All,
        LowPower,
        Exit,
    }
    let mut c = config();
    let power: hbm3_model::config::Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    c.power_down = power.power_down;
    c.self_refresh = power.self_refresh;
    c.features
        .extend(["power_down".into(), "self_refresh".into()]);
    let mut reset: Parameter = c.refresh.as_ref().unwrap().rfc_pb.clone();
    reset.value = 20 * CK;
    reset.unit = Unit::Fs;
    c.rfm.as_mut().unwrap().self_refresh_reset = Some(reset);
    let prior_bank = bank(0, 0);
    // (name, setup commands at ns offsets before the prior, prior, row kind,
    // reference edge offset in ns: ACT pairs with its second rising edge).
    type Case = (&'static str, Vec<(u64, Command)>, Option<Command>, Row, u64);
    let rows: Vec<Case> = vec![
        ("RNOP", vec![], None, Row::Rnop, 0),
        (
            "ACT",
            vec![],
            Some(Command::Activate {
                bank: prior_bank,
                row: 7,
            }),
            Row::Bank,
            1,
        ),
        (
            "PREab",
            vec![],
            Some(Command::PrechargeAll { pc: 0 }),
            Row::All,
            0,
        ),
        (
            "PREpb",
            vec![],
            Some(Command::Precharge { bank: prior_bank }),
            Row::Bank,
            0,
        ),
        (
            "REFab",
            vec![],
            Some(Command::RefreshAll { pc: 0 }),
            Row::All,
            0,
        ),
        (
            "REFpb",
            vec![],
            Some(Command::RefreshBank { bank: prior_bank }),
            Row::Bank,
            0,
        ),
        (
            "RFMab",
            vec![],
            Some(Command::RefreshManagementAll { pc: 0 }),
            Row::All,
            0,
        ),
        (
            "RFMpb",
            vec![],
            Some(Command::RefreshManagementBank { bank: prior_bank }),
            Row::Bank,
            0,
        ),
        (
            "PDE",
            vec![],
            Some(Command::PowerDownEnter),
            Row::LowPower,
            0,
        ),
        (
            "SRE",
            vec![],
            Some(Command::SelfRefreshEnter),
            Row::LowPower,
            0,
        ),
        (
            "PDX",
            vec![(0, Command::PowerDownEnter)],
            Some(Command::PowerDownExit),
            Row::Exit,
            0,
        ),
        (
            "SRX",
            vec![(0, Command::SelfRefreshEnter)],
            Some(Command::SelfRefreshExit),
            Row::Exit,
            0,
        ),
    ];
    // Candidates: (command, same PC as the prior, all-bank PRE, same bank).
    let candidates = [
        (Command::Precharge { bank: prior_bank }, true, false, true),
        (Command::Precharge { bank: bank(0, 5) }, true, false, false),
        (Command::PrechargeAll { pc: 0 }, true, true, true),
        (Command::Precharge { bank: bank(1, 0) }, false, false, false),
        (Command::PrechargeAll { pc: 1 }, false, true, false),
    ];
    for (name, setup, prior, row, reference) in rows {
        let mut s = Simulator::new(c.clone().validate().unwrap());
        // Low-power exits follow their entry after the minimum stay.
        let at = if setup.is_empty() { 100 } else { 200 };
        for (offset, command) in setup {
            issue_at_ck(&mut s, 100 + offset, &format!("setup-{name}"), command);
        }
        if let Some(command) = prior {
            issue_at_ck(&mut s, at, name, command);
        }
        s.run_until(SimTime((at + reference) * CK)).unwrap();
        for (candidate, same_pc, all, same_bank) in candidates.iter().cloned() {
            let forbidden = match row {
                Row::Rnop => false,
                Row::Bank => same_pc && (all || same_bank),
                Row::All => same_pc,
                Row::LowPower | Row::Exit => true,
            };
            let d = s
                .evaluate(
                    SimTime((at + reference) * CK + CK / 2),
                    &input("pre", candidate.clone()),
                )
                .unwrap()
                .decision;
            if row == Row::LowPower {
                // PDE/SRE/PDX/SRX occupy both edges of their cycle (Table
                // 30): the falling edge is taken, whatever the PC.
                assert!(
                    d.blockers
                        .iter()
                        .any(|b| b.rule.rule == "shared R/C command slot conflict"),
                    "{name} then {candidate:?}: {:?}",
                    d.blockers
                );
                continue;
            }
            let table32 = d
                .blockers
                .iter()
                .any(|b| b.rule.rule == "Table 32 PRE edge");
            assert_eq!(
                table32, forbidden,
                "{name} then {candidate:?}: {:?}",
                d.blockers
            );
        }
    }
}
#[test]
fn refpb_needs_its_bank_idle_and_trp_satisfied() {
    // Table 35 note 2 (REF:3321): REFpb to a bank requires the bank idle
    // with tRP met. tRP 10 ns (synthetic).
    let status = |s: &Simulator, ns: u64| {
        s.evaluate(
            SimTime(ns * CK),
            &input("ref", Command::RefreshBank { bank: bank(0, 3) }),
        )
        .unwrap()
        .decision
        .status
    };
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(
        &mut s,
        100,
        "a",
        Command::Activate {
            bank: bank(0, 3),
            row: 7,
        },
    );
    s.run_until(SimTime(101 * CK)).unwrap();
    assert_ne!(status(&s, 130), DecisionStatus::Allowed);
    issue_at_ck(&mut s, 130, "p", Command::Precharge { bank: bank(0, 3) });
    s.run_until(SimTime(131 * CK)).unwrap();
    assert_ne!(status(&s, 139), DecisionStatus::Allowed);
    assert_eq!(status(&s, 140), DecisionStatus::Allowed);
    issue_at_ck(
        &mut s,
        140,
        "ref",
        Command::RefreshBank { bank: bank(0, 3) },
    );
    s.run_until(SimTime(141 * CK)).unwrap();
    assert!(matches!(s.bank(bank(0, 3)), BankState::Refreshing { .. }));
}
#[test]
fn rfm_neither_advances_the_refresh_counter_nor_counts_banks() {
    // REF:3363: RFM does not replace periodic refresh nor advance the
    // internal refresh counter; REFpb/REFab do (Table 34).
    let mut s = Simulator::new(config().validate().unwrap());
    issue_at_ck(
        &mut s,
        100,
        "rfmab",
        Command::RefreshManagementAll { pc: 0 },
    );
    issue_at_ck(
        &mut s,
        200,
        "rfmpb",
        Command::RefreshManagementBank { bank: bank(0, 3) },
    );
    s.run_until(SimTime(201 * CK)).unwrap();
    assert!(s.inspect().refresh_rounds.is_empty());
    issue_at_ck(
        &mut s,
        300,
        "refpb",
        Command::RefreshBank { bank: bank(0, 3) },
    );
    s.run_until(SimTime(301 * CK)).unwrap();
    let rounds = s.inspect().refresh_rounds;
    assert_eq!((rounds[0].mask, rounds[0].generation), (1 << 3, Some(0)));
}
