//! Source-anchored vertical acceptance tests. Expected times below are computed
//! from Table 33 / Table 93, independently of the plan compiler and checker.
use hbm3_model::{
    config::{Config, Timing, ViolationPolicy},
    contracts::{EvaluationStatus, FactKey, OperationPlan, Status},
    decision::DecisionStatus,
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    lifecycle::InitAction,
    memory::{Beat, BurstAddress},
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn bank(pc: u8, bank: u8) -> BankKey {
    BankKey { pc, sid: 0, bank }
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    c.timings.get_mut(&Timing::Wr).unwrap().value = 20 * CK;
    c.auto_precharge.as_mut().unwrap().wr_cycles = 20;
    c.timings.get_mut(&Timing::WtrLong).unwrap().value = 4;
    c.timings.get_mut(&Timing::WtrShort).unwrap().value = 4;
    let pd: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap();
    c.power_down = pd.power_down;
    c.features.push("power_down".into());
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
fn beats(s: &mut Simulator, id: &str, first: u64, omit: Option<u8>) {
    for index in 0..8 {
        if omit == Some(index) {
            continue;
        }
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(first + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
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
}
fn setup(c: Config, auto: bool, omit: Option<u8>) -> Simulator {
    let wl = c.write_latency.value;
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "write",
        if auto {
            Command::WriteAuto {
                bank: bank(0, 0),
                column: 0,
            }
        } else {
            Command::Write {
                bank: bank(0, 0),
                column: 0,
            }
        },
    );
    beats(&mut s, "write", (100 + wl) * CK, omit);
    s
}
fn plan(s: &Simulator, id: &str) -> OperationPlan {
    s.inspect()
        .operations
        .into_iter()
        .find(|p| p.id == id)
        .unwrap()
}
fn rda(b: BankKey) -> Command {
    Command::ReadAuto { bank: b, column: 0 }
}

#[test]
fn historical_review_case_rejects_early_rda_and_preserves_exact_ap_boundary() {
    let case: serde_json::Value = serde_json::from_str(include_str!(
        "../../../docs/review-cases/write-rda-recovery.json"
    ))
    .unwrap();
    for variant in case["variants"].as_array().unwrap() {
        let mut s = Simulator::new(config().validate().unwrap());
        for batch in case["base_batches"].as_array().unwrap() {
            s.enqueue_batch(serde_json::from_value(batch.clone()).unwrap())
                .unwrap();
        }
        let at = variant["rda_start_fs"].as_u64().unwrap();
        issue(&mut s, at, "rda", rda(bank(0, 0)));
        let result = s.run_until(SimTime(150 * CK));
        if variant["expected"] == "reject" {
            let error = result.unwrap_err();
            assert!(
                error.contains("Table33.WRITE_RDA") && error.contains("write:RowCloseReady"),
                "{error}"
            );
            assert_eq!(s.inspect().operations.len(), 1);
            assert!(
                !s.drain_observations()
                    .iter()
                    .any(|o| o.kind == "AutoPrechargeStarted")
            );
            assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 7 });
        } else {
            result.unwrap();
            let p = plan(&s, "rda");
            assert!(
                p.scheduled_close
                    .as_ref()
                    .unwrap()
                    .dependencies
                    .iter()
                    .any(|f| f.operation == "write" && f.fact == FactKey::RowCloseReady)
            );
            let trace = s.drain_observations();
            let ap = trace
                .iter()
                .find(|o| o.kind == "AutoPrechargeStarted")
                .unwrap();
            assert_eq!(ap.at.0, variant["ap_start_fs"].as_u64().unwrap());
        }
    }
}

#[test]
fn shared_query_is_read_only_and_exposes_conditional_fact_bound() {
    let mut s = setup(config(), false, None);
    s.run_until(SimTime(107 * CK)).unwrap();
    let before = s.snapshot_bytes("query").unwrap();
    for (time, expected) in [
        (110, EvaluationStatus::BlockedUntil),
        (121, EvaluationStatus::BlockedUntil),
        (122, EvaluationStatus::Allowed),
        (123, EvaluationStatus::Allowed),
    ] {
        let evaluation = s
            .evaluate_data_constraints(
                SimTime(time * CK),
                &CommandInput {
                    id: "rda".into(),
                    command: rda(bank(0, 0)),
                },
            )
            .unwrap();
        assert_eq!(evaluation.status, expected);
        if expected != EvaluationStatus::Allowed {
            assert_eq!(evaluation.conditional_earliest, Some(SimTime(122 * CK)));
            assert!(
                evaluation
                    .blockers
                    .iter()
                    .all(|b| b.producer.operation == "write"
                        && b.producer_rule.source.contains("Table 33"))
            );
        }
    }
    assert_eq!(before, s.snapshot_bytes("query").unwrap());
    issue(&mut s, 122 * CK, "rda", rda(bank(0, 0)));
    s.run_until(SimTime(126 * CK - 1)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Active { row: 7 });
    s.run_until(SimTime(126 * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Precharging { until: 136 * CK }
    );
}

#[test]
fn table33_bound_is_independent_of_mr_rtp_and_ras_delayed_actual_ap() {
    // A later MR-based AP cannot repair an illegal Table 33 command interval.
    for (rtp, ras) in [(8, 20), (4, 63)] {
        let mut c = config();
        c.auto_precharge.as_mut().unwrap().rtp_cycles = rtp;
        c.auto_precharge.as_mut().unwrap().ras_cycles = ras;
        let mut s = setup(c, false, None);
        issue(&mut s, 120 * CK, "rda", rda(bank(0, 0)));
        let error = s.run_until(SimTime(150 * CK)).unwrap_err();
        assert!(error.contains("Table33.WRITE_RDA"), "{error}");
        assert!(
            !error.contains("AP.future_close"),
            "actual AP was already safe: {error}"
        );
    }
}

#[test]
fn parameterized_nonintegral_recovery_and_wl_follow_independent_table_formula() {
    for wl in [4, 7, 13] {
        for wr in [10 * CK, 20 * CK + CK / 4, 24 * CK - 1] {
            for rtp in [2, 4, 8] {
                let mut c = config();
                c.write_latency.value = wl;
                c.timings.get_mut(&Timing::Wr).unwrap().value = wr;
                c.timings.get_mut(&Timing::Rtp).unwrap().value = rtp;
                c.auto_precharge.as_mut().unwrap().wr_cycles = wr.div_ceil(CK);
                c.auto_precharge.as_mut().unwrap().rtp_cycles = rtp;
                // Table 33: WL+2+max(RU(tWR/tCK)-tRTP,tWTR).
                let earliest = 100 + wl + 2 + wr.div_ceil(CK).saturating_sub(rtp).max(4);
                for at in [earliest - 1, earliest, earliest + 1] {
                    let mut s = setup(c.clone(), false, None);
                    issue(&mut s, at * CK, "rda", rda(bank(0, 0)));
                    let result = s.run_until(SimTime(180 * CK));
                    assert_eq!(
                        result.is_ok(),
                        at >= earliest,
                        "WL={wl},WR={wr},RTP={rtp},at={at}: {result:?}"
                    );
                    if result.is_ok() {
                        assert_eq!(
                            plan(&s, "rda").fact(FactKey::AutoPrechargeStart).at,
                            SimTime((at + rtp) * CK)
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn write_data_reference_is_not_the_last_sample_and_never_confirms_early() {
    let mut s = setup(config(), false, None);
    s.run_until(SimTime(100 * CK + CK / 2)).unwrap();
    let p = plan(&s, "write");
    assert_eq!(p.fact(FactKey::DataStart).at, SimTime(104 * CK));
    assert_eq!(p.fact(FactKey::DataEnd).at, SimTime(106 * CK));
    assert!(p.facts.values().all(|f| f.status == Status::Planned));
    for (at, command) in [
        (122 * CK, rda(bank(0, 0))),
        (127 * CK, Command::PowerDownEnter),
    ] {
        let result = s
            .evaluate_data_constraints(
                SimTime(at),
                &CommandInput {
                    id: "future".into(),
                    command,
                },
            )
            .unwrap();
        assert_eq!(result.status, EvaluationStatus::Indeterminate);
    }
    s.run_until(SimTime(106 * CK - CK / 4)).unwrap();
    let p = plan(&s, "write");
    assert!(p.obligations.iter().all(|o| o.status == Status::Confirmed));
    assert_eq!(p.fact(FactKey::DataEnd).status, Status::Planned);
    s.run_until(SimTime(106 * CK)).unwrap();
    assert_eq!(
        plan(&s, "write").fact(FactKey::DataEnd).status,
        Status::Confirmed
    );
    assert_eq!(
        plan(&s, "write").fact(FactKey::RowCloseReady).status,
        Status::Planned
    );
    s.run_until(SimTime(126 * CK)).unwrap();
    assert_eq!(
        plan(&s, "write").fact(FactKey::RowCloseReady).status,
        Status::Confirmed
    );
}

#[test]
fn future_close_can_commit_with_pending_prior_data_and_retains_the_dependency() {
    for missing_last in [false, true] {
        let mut s = Simulator::new(config().validate().unwrap());
        issue(
            &mut s,
            70 * CK,
            "act",
            Command::Activate {
                bank: bank(0, 0),
                row: 7,
            },
        );
        issue(
            &mut s,
            100 * CK,
            "write",
            Command::Write {
                bank: bank(0, 0),
                column: 0,
            },
        );
        for index in 0..8 {
            if missing_last && index == 7 {
                continue;
            }
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(104 * CK + u64::from(index) * CK / 4),
                commands: if index == 0 {
                    vec![CommandInput {
                        id: "wra".into(),
                        command: Command::WriteAuto {
                            bank: bank(0, 0),
                            column: 1,
                        },
                    }]
                } else {
                    vec![]
                },
                writes: vec![WriteInput {
                    transfer: "write".into(),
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
        beats(&mut s, "wra", 108 * CK, None);
        s.run_until(SimTime(104 * CK + CK / 2)).unwrap();
        assert_eq!(
            plan(&s, "write").fact(FactKey::DataEnd).status,
            Status::Planned
        );
        assert!(
            plan(&s, "wra")
                .scheduled_close
                .unwrap()
                .dependencies
                .iter()
                .any(|f| f.operation == "write")
        );
        if missing_last {
            assert!(s.run_until(SimTime(140 * CK)).is_err());
            assert!(matches!(
                plan(&s, "wra").fact(FactKey::AutoPrechargeStart).status,
                Status::Failed { .. }
            ));
            assert!(matches!(
                plan(&s, "wra").fact(FactKey::AutoPrechargeDone).status,
                Status::Failed { .. }
            ));
            assert_eq!(
                plan(&s, "wra").fact(FactKey::DataEnd).status,
                Status::Planned
            );
        } else {
            s.run_until(SimTime(140 * CK)).unwrap();
            assert_eq!(
                plan(&s, "wra").fact(FactKey::AutoPrechargeStart).at,
                SimTime(130 * CK)
            );
            assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
        }
    }
}

#[test]
fn every_missing_beat_fails_autonomously_and_cannot_be_rejected_retroactively() {
    for policy in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        for missing in 0..8 {
            let mut c = config();
            c.violation_policy = policy;
            let mut s = setup(c, false, Some(missing));
            let at = 104 * CK + u64::from(missing) * CK / 4;
            s.run_until(SimTime(at - 1)).unwrap();
            assert_eq!(
                plan(&s, "write").obligations[missing as usize].status,
                Status::Planned
            );
            let bytes = s.snapshot_bytes("pending").unwrap();
            let mut restored = Simulator::from_snapshot_bytes(&bytes, "pending").unwrap();
            assert_eq!(s.run_until(SimTime(at)), restored.run_until(SimTime(at)));
            assert!(s.stopped());
            let p = plan(&s, "write");
            assert!(matches!(
                p.obligations[missing as usize].status,
                Status::Failed { .. }
            ));
            assert!(matches!(
                p.fact(FactKey::RowCloseReady).status,
                Status::Failed { .. }
            ));
            assert!(
                p.obligations[..missing as usize]
                    .iter()
                    .all(|o| o.status == Status::Confirmed)
            );
            assert!(s.run_until(SimTime(200 * CK)).is_err());
            assert_eq!(
                s.snapshot_bytes("failed").unwrap(),
                restored.snapshot_bytes("failed").unwrap()
            );
        }
    }
}

#[test]
fn pre_and_pde_use_distinct_boundaries_and_falling_pre_rounding() {
    for wr in [20 * CK, 20 * CK + CK / 4] {
        for falling in [false, true] {
            let rounded = wr.div_ceil(CK);
            // Section 6.3.2.4: 0.5 x RU(2 x tWR/tCK), the first edge of the
            // PRE's kind at or after the analog bound (20.25 CK -> 20.5 on a
            // falling edge, not note 32's RU + 0.5 = 21.5; design decision #7).
            let falling_offset = (wr + CK / 2).div_ceil(CK) * CK - CK / 2;
            let boundary = 106 * CK
                + if falling {
                    falling_offset
                } else {
                    rounded * CK
                };
            for at in [boundary - CK, boundary, boundary + CK] {
                let mut c = config();
                c.timings.get_mut(&Timing::Wr).unwrap().value = wr;
                c.auto_precharge.as_mut().unwrap().wr_cycles = rounded;
                let mut s = setup(c, false, None);
                issue(&mut s, at, "pre", Command::Precharge { bank: bank(0, 0) });
                assert_eq!(s.run_until(SimTime(at)).is_ok(), at >= boundary);
            }
        }
        for automatic in [false, true] {
            let mut c = config();
            c.timings.get_mut(&Timing::Wr).unwrap().value = wr;
            c.auto_precharge.as_mut().unwrap().wr_cycles = 30;
            let boundary = 107 + if automatic { 30 } else { wr.div_ceil(CK) };
            for at in [boundary - 1, boundary, boundary + 1] {
                let mut s = setup(c.clone(), automatic, None);
                issue(&mut s, at * CK, "pde", Command::PowerDownEnter);
                // Decoded on the falling edge of the R/F command (Table 30).
                let result = s.run_until(SimTime(at * CK + CK / 2));
                assert_eq!(result.is_ok(), at >= boundary, "{result:?}");
            }
        }
    }
}

#[test]
fn ordinary_read_other_bank_and_other_pc_remain_legal_during_write_recovery() {
    for target in [bank(0, 0), bank(0, 4), bank(1, 0)] {
        let mut s = setup(config(), false, None);
        if target != bank(0, 0) {
            issue(
                &mut s,
                74 * CK,
                "other_act",
                Command::Activate {
                    bank: target,
                    row: 7,
                },
            );
        }
        issue(
            &mut s,
            110 * CK,
            "read",
            if target == bank(0, 0) {
                Command::Read {
                    bank: target,
                    column: 0,
                }
            } else {
                rda(target)
            },
        );
        s.run_until(SimTime(140 * CK)).unwrap();
        assert_eq!(
            s.drain_observations()
                .iter()
                .filter(|o| o.kind == "ReadBeatProduced")
                .count(),
            8
        );
    }
    for target in [bank(0, 4), bank(1, 0)] {
        let mut s = setup(config(), false, None);
        issue(
            &mut s,
            103 * CK + CK / 2,
            "pre",
            Command::Precharge { bank: target },
        );
        assert!(s.run_until(SimTime(130 * CK)).is_ok());
    }
}

#[test]
fn explicit_pre_never_erases_ap_recovery_or_shortens_a_later_explicit_pre() {
    let mut c = config();
    c.auto_precharge.as_mut().unwrap().wr_cycles = 30;
    let mut s = setup(c, true, None);
    issue(&mut s, 126 * CK, "preab", Command::PrechargeAll { pc: 0 });
    issue(
        &mut s,
        140 * CK,
        "pre",
        Command::Precharge { bank: bank(0, 0) },
    );
    s.run_until(SimTime(136 * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Precharging { until: 146 * CK }
    );
    s.run_until(SimTime(146 * CK)).unwrap();
    assert_eq!(
        s.bank(bank(0, 0)),
        BankState::Precharging { until: 150 * CK }
    );
    s.run_until(SimTime(150 * CK)).unwrap();
    assert_eq!(s.bank(bank(0, 0)), BankState::Idle);
}

#[test]
fn reset_cancels_pending_data_and_ap_without_fabricating_evidence() {
    let mut s = setup(config_with_mrs(), true, Some(0));
    // Reset before data starts, with no later controller data submissions.
    let mut s2 = Simulator::new(config_with_mrs().validate().unwrap());
    issue(
        &mut s2,
        70 * CK,
        "act",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    issue(
        &mut s2,
        100 * CK,
        "write",
        Command::WriteAuto {
            bank: bank(0, 0),
            column: 0,
        },
    );
    issue(
        &mut s2,
        103 * CK,
        "reset",
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: true },
        },
    );
    s2.run_until(SimTime(200 * CK)).unwrap();
    let p = plan(&s2, "write");
    assert!(
        p.obligations
            .iter()
            .all(|o| matches!(o.status, Status::Cancelled { .. }))
    );
    assert!(
        p.facts
            .values()
            .all(|f| matches!(f.status, Status::Cancelled { .. }))
    );
    assert!(
        !s2.drain_observations()
            .iter()
            .any(|o| o.kind == "ObligationFailed" || o.kind == "AutoPrechargeStarted")
    );
    // The unreset control fails, proving time alone did not satisfy the input.
    assert!(s.run_until(SimTime(200 * CK)).is_err());
}
fn config_with_mrs() -> Config {
    let mut c = config();
    let mrs: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.mrs = mrs.mrs;
    c.features.push("mrs".into());
    c
}

#[test]
fn mode_updates_bind_new_plans_and_checkpoint_preserves_old_facts() {
    let mut s = setup(config_with_mrs(), true, None);
    issue(
        &mut s,
        150 * CK,
        "mr3",
        Command::ModeRegisterSet {
            address: 3,
            value: 30,
        },
    );
    issue(
        &mut s,
        154 * CK,
        "mr1",
        Command::ModeRegisterSet {
            address: 1,
            value: 8,
        },
    );
    issue(
        &mut s,
        170 * CK,
        "act2",
        Command::Activate {
            bank: bank(0, 0),
            row: 8,
        },
    );
    issue(
        &mut s,
        190 * CK,
        "write2",
        Command::WriteAuto {
            bank: bank(0, 0),
            column: 0,
        },
    );
    beats(&mut s, "write2", 198 * CK, None);
    let mut restored = s.snapshot();
    for at in [
        100 * CK + CK / 2,
        105 * CK,
        126 * CK,
        150 * CK + CK / 2,
        190 * CK + CK / 2,
        199 * CK,
        240 * CK,
    ] {
        restored.run_until(SimTime(at)).unwrap();
        restored =
            Simulator::from_snapshot_bytes(&restored.snapshot_bytes("modes").unwrap(), "modes")
                .unwrap();
    }
    s.run_until(SimTime(240 * CK)).unwrap();
    assert_eq!(
        s.snapshot_bytes("modes").unwrap(),
        restored.snapshot_bytes("modes").unwrap()
    );
    let (old, new) = (plan(&s, "write"), plan(&s, "write2"));
    assert_eq!((old.mode.wl_cycles, old.mode.wr_cycles), (4, 20));
    assert_eq!((new.mode.wl_cycles, new.mode.wr_cycles), (8, 30));
    assert_eq!(old.fact(FactKey::AutoPrechargeStart).at, SimTime(126 * CK));
    assert_eq!(new.fact(FactKey::AutoPrechargeStart).at, SimTime(230 * CK));
    assert_eq!(new.fact(FactKey::RowCloseReady).at, SimTime(220 * CK));
    assert_eq!(new.fact(FactKey::PowerDownReady).at, SimTime(231 * CK));
}

#[test]
fn rejected_future_effect_leaves_no_resources_obligations_or_ghost_ap() {
    let mut c = config();
    c.violation_policy = ViolationPolicy::RejectAndContinue;
    let mut s = setup(c, false, None);
    issue(&mut s, 110 * CK, "bad", rda(bank(0, 0)));
    issue(&mut s, 122 * CK, "good", rda(bank(0, 0)));
    s.run_until(SimTime(150 * CK)).unwrap();
    assert_eq!(s.inspect().operations.len(), 2);
    let trace = s.drain_observations();
    assert_eq!(
        trace
            .iter()
            .filter(|o| o.kind == "AutoPrechargeStarted")
            .count(),
        1
    );
    assert!(
        !trace
            .iter()
            .any(|o| o.id == "bad" && o.kind == "OperationPlanned")
    );
    let address = BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 7,
        column: 0,
    };
    assert!(
        s.read_memory(address)
            .iter()
            .all(|b| b.known_mask == u32::MAX)
    );
}

#[test]
fn overlapping_dq_claim_rejects_atomically_but_adjacent_claims_remain_legal() {
    let mut c = config();
    c.violation_policy = ViolationPolicy::RejectAndContinue;
    c.read_latency.value = 8;
    c.timings.get_mut(&Timing::Rtw).unwrap().value = 4 * CK;
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        70 * CK,
        "a",
        Command::Activate {
            bank: bank(0, 0),
            row: 7,
        },
    );
    issue(
        &mut s,
        74 * CK,
        "b",
        Command::Activate {
            bank: bank(0, 4),
            row: 7,
        },
    );
    issue(
        &mut s,
        100 * CK,
        "read",
        Command::Read {
            bank: bank(0, 0),
            column: 0,
        },
    );
    // Both bursts claim [108,110). The permissive synthetic tRTW deliberately
    // leaves this interaction for the resource mechanism to catch.
    issue(
        &mut s,
        104 * CK,
        "overlap",
        Command::Write {
            bank: bank(0, 4),
            column: 0,
        },
    );
    issue(
        &mut s,
        106 * CK,
        "adjacent",
        Command::Write {
            bank: bank(0, 4),
            column: 0,
        },
    );
    beats(&mut s, "adjacent", 110 * CK, None);
    s.run_until(SimTime(140 * CK)).unwrap();
    assert_eq!(
        s.inspect()
            .operations
            .iter()
            .map(|p| p.id.as_str())
            .collect::<Vec<_>>(),
        ["adjacent", "read"]
    );
    let trace = s.drain_observations();
    assert!(
        trace
            .iter()
            .any(|o| o.kind == "Violation" && o.detail.contains("DWORD data window conflict"))
    );
    assert!(
        !trace
            .iter()
            .any(|o| o.id == "overlap" && o.kind == "OperationPlanned")
    );
    assert_eq!(
        trace
            .iter()
            .filter(|o| o.kind == "WriteBeatCommitted")
            .count(),
        8
    );
}

#[test]
fn independent_same_time_row_and_column_operations_commute_and_keep_scope() {
    for target in [bank(0, 4), bank(1, 0)] {
        let mut projections = vec![];
        for reverse in [false, true] {
            let mut s = Simulator::new(config().validate().unwrap());
            issue(
                &mut s,
                70 * CK,
                "act",
                Command::Activate {
                    bank: bank(0, 0),
                    row: 7,
                },
            );
            // Swap lexical IDs as well as input order so enqueue's canonical
            // ordering is also varied. These independent commands share T=100.
            let mut commands = vec![
                CommandInput {
                    id: if reverse { "z" } else { "a" }.into(),
                    command: Command::Write {
                        bank: bank(0, 0),
                        column: 0,
                    },
                },
                CommandInput {
                    id: if reverse { "a" } else { "z" }.into(),
                    command: Command::Precharge { bank: target },
                },
            ];
            if reverse {
                commands.reverse();
            }
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(100 * CK),
                commands,
                writes: vec![],
            })
            .unwrap();
            beats(&mut s, if reverse { "z" } else { "a" }, 104 * CK, None);
            // Snapshot during data reception as part of the same permutation.
            let at = 105 * CK + CK / 2;
            s.run_until(SimTime(at)).unwrap();
            let bytes = s.snapshot_bytes("commute").unwrap();
            s = Simulator::from_snapshot_bytes(&bytes, "commute").unwrap();
            s.run_until(SimTime(140 * CK)).unwrap();
            let mut p = s.inspect().operations.remove(0);
            p.id.clear();
            projections.push((
                s.bank(bank(0, 0)),
                s.bank(target),
                s.read_memory(p.address),
                p,
            ));
        }
        assert_eq!(projections[0], projections[1]);
    }
}

#[test]
fn explicit_prepb_after_rda_or_wra_needs_no_extra_interval_and_keeps_the_ap_barrier() {
    // Section 6.3.2.3 REF:2634: AP may run beside an explicit PRE; Table 33
    // note 8 REF:2831: an explicit precharge's tRP never replaces the AP's
    // own. Project contract: PREpb to the same bank after RDA/WRA needs only
    // the ordinary READ/WRITE-to-PRE recovery, no extra interval, and the
    // bank is idle only at max(PRE + tRP, AP done). AP cycles are set past
    // the ordinary recovery so the two times differ.
    // Probes run at a time after the closed frontier.
    let tick = |s: &Simulator, at: u64| {
        s.evaluate(
            SimTime(at),
            &CommandInput {
                id: "probe".into(),
                command: Command::Precharge { bank: bank(0, 0) },
            },
        )
        .unwrap()
        .decision
    };
    for read in [false, true] {
        let mut c = config();
        if read {
            c.auto_precharge.as_mut().unwrap().rtp_cycles = 8;
        } else {
            c.auto_precharge.as_mut().unwrap().wr_cycles = 30;
        }
        let mut s = setup(c, !read, None);
        // WRA at 100: WL 4 + BL/4 2 + tWR 20 -> 126; AP at 100+4+2+30 = 136.
        // RDA at 122: tRTP 4 -> 126; AP at 122 + 8 = 130.
        let ap_done = if read {
            issue(&mut s, 122 * CK, "rda", rda(bank(0, 0)));
            140 * CK
        } else {
            146 * CK
        };
        s.run_until(SimTime(125 * CK - 1)).unwrap();
        let early = tick(&s, 125 * CK);
        assert_eq!(early.status, DecisionStatus::BlockedUntil, "{early:?}");
        assert!(
            early
                .blockers
                .iter()
                .all(|b| b.conditional_earliest_start == Some(SimTime(126 * CK)))
        );
        let exact = tick(&s, 126 * CK);
        assert_eq!(exact.status, DecisionStatus::Allowed, "{exact:?}");
        issue(
            &mut s,
            126 * CK,
            "pre",
            Command::Precharge { bank: bank(0, 0) },
        );
        s.run_until(SimTime(127 * CK)).unwrap();
        // The explicit tRP (126 + 10) ends before the AP's: the AP holds.
        assert_eq!(
            s.bank(bank(0, 0)),
            BankState::Precharging { until: ap_done }
        );
        let act = |s: &Simulator, at: u64| {
            s.evaluate(
                SimTime(at),
                &CommandInput {
                    id: "act2".into(),
                    command: Command::Activate {
                        bank: bank(0, 0),
                        row: 9,
                    },
                },
            )
            .unwrap()
            .decision
            .status
        };
        // ACT activates on its second rising edge (tRP ends there): the
        // explicit tRP alone would admit an ACT from 135; the AP holds it to
        // one cycle before the AP completes.
        s.run_until(SimTime(136 * CK - 1)).unwrap();
        assert_ne!(act(&s, 136 * CK), DecisionStatus::Allowed);
        assert_ne!(act(&s, ap_done - 2 * CK), DecisionStatus::Allowed);
        assert_eq!(act(&s, ap_done - CK), DecisionStatus::Allowed);
    }
}
