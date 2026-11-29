//! Confirmed capability bounds supersede older completed bounds; pending input
//! and future effects do not become confirmed merely by advancing a frontier.
//! Stage-5 retention: superseded terminal plans beyond the rule horizon leave
//! the live ledger as bounded summaries; the binding (dominant) bound stays.
use hbm3_model::{
    config::Config,
    contracts::{EvaluationStatus, FactKey},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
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
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![input(id, command)],
        writes: vec![],
    })
    .unwrap();
}
fn stream(count: usize) -> Simulator {
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let mut s = Simulator::new(c.validate().unwrap());
    issue(
        &mut s,
        0,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    for n in 0..count {
        let at = (20 + 40 * n as u64) * CK;
        let id = format!("w{n:03}");
        issue(
            &mut s,
            at,
            &id,
            Command::Write {
                bank: bank(),
                column: 0,
            },
        );
        for index in 0..8 {
            s.enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(at + 4 * CK + u64::from(index) * CK / 4),
                commands: vec![],
                writes: vec![WriteInput {
                    transfer: id.clone(),
                    index,
                    beat: Beat {
                        value: 100 * n as u32 + u32::from(index),
                        known_mask: u32::MAX,
                        ..Default::default()
                    },
                    raw: None,
                }],
            })
            .unwrap();
        }
    }
    s
}
#[test]
fn long_write_stream_keeps_latest_bound_and_preserves_causal_history() {
    let mut s = stream(64);
    let last = 2540 * CK;
    s.run_until(SimTime(last + 20 * CK)).unwrap();
    // Live plans are bounded by the rule horizon, not by stream length; every
    // superseded plan is accounted for in the retired summary.
    let retention = s.retention();
    assert!(retention.operations < 16, "{retention:?}");
    assert_eq!(
        retention.operations as u64 + retention.retired_operations,
        64
    );
    assert!(s.inspect().operations.iter().any(|p| p.id == "w063"));
    assert!(
        retention
            .recent_retired
            .iter()
            .all(|r| r.outcome == "confirmed")
    );
    let query = input(
        "rda",
        Command::ReadAuto {
            bank: bank(),
            column: 0,
        },
    );
    let future = s
        .evaluate_data_constraints(SimTime(last + 40 * CK), &query)
        .unwrap();
    assert_eq!(future.status, EvaluationStatus::Allowed);
    // Only live superseded plans are still scanned; the binding bound is w063.
    assert_eq!(future.archived_plan_count, retention.operations - 1);
    assert!(!future.checked_facts.is_empty());
    assert!(future.checked_facts.iter().all(|r| r.operation == "w063"));
    // Public candidate queries retain their existing current-frontier guard.
    assert!(
        s.evaluate_data_constraints(SimTime(31 * CK), &query)
            .is_err()
    );
    issue(&mut s, last + 40 * CK, "rda", query.command);
    s.run_until(SimTime(last + 41 * CK)).unwrap();
    let plan = s
        .inspect()
        .operations
        .into_iter()
        .find(|p| p.id == "rda")
        .unwrap();
    assert!(
        plan.scheduled_close
            .as_ref()
            .unwrap()
            .dependencies
            .iter()
            .any(|r| r.operation == "w063" && r.fact == FactKey::RowCloseReady)
    );
    s.run_until(SimTime(last + 60 * CK)).unwrap();
    let reads: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 8);
    for (i, r) in reads.iter().enumerate() {
        assert_eq!(
            r.beat,
            Some(Beat {
                value: 6300 + i as u32,
                known_mask: u32::MAX,
                ..Default::default()
            })
        );
    }
}
#[test]
fn partitioned_execution_and_snapshot_preserve_retired_history_and_future_effects() {
    let mut once = stream(16);
    let mut split = stream(16);
    let end = 640 * CK;
    for at in [17 * CK, 38 * CK, 207 * CK, 333 * CK, end] {
        split.run_until(SimTime(at)).unwrap();
    }
    once.run_until(SimTime(end)).unwrap();
    assert_eq!(
        once.snapshot_bytes("retirement").unwrap(),
        split.snapshot_bytes("retirement").unwrap()
    );
    let bytes = split.snapshot_bytes("retirement").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "retirement").unwrap();
    for core in [&mut split, &mut restored] {
        issue(
            core,
            650 * CK,
            "rda",
            Command::ReadAuto {
                bank: bank(),
                column: 0,
            },
        );
        core.run_until(SimTime(670 * CK)).unwrap();
        // w000 is long superseded: retired into the summary, not consulted.
        assert!(!core.inspect().operations.iter().any(|p| p.id == "w000"));
        assert!(core.retention().retired_operations >= 1);
        assert!(core.inspect().operations.iter().any(|p| p.id == "w015"));
        assert!(
            core.drain_observations()
                .iter()
                .any(|o| o.kind == "AutoPrechargeStarted")
        );
    }
    assert_eq!(
        split.snapshot_bytes("retirement").unwrap(),
        restored.snapshot_bytes("retirement").unwrap()
    );
}
// Stage 5: for a steady workload the live retained state (command history,
// plans, control facts, physical declarations) is bounded by the timing-rule
// horizon; a ten times longer stream only grows the retired counters.
#[test]
fn live_retained_state_is_bounded_by_the_rule_horizon_not_stream_length() {
    let measure = |count: usize| {
        let mut s = stream(count);
        let end = (20 + 40 * count as u64 + 20) * CK;
        let mut at = 0;
        while at < end {
            at = (at + 100 * CK).min(end);
            s.run_until(SimTime(at)).unwrap();
            // Observations are host-owned output; a host drains them.
            s.drain_observations();
        }
        let beats = s.read_memory(hbm3_model::memory::BurstAddress {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            row: 7,
            column: 0,
        });
        (
            s.retention(),
            beats.iter().map(|b| b.value).collect::<Vec<u32>>(),
        )
    };
    let (short, short_data) = measure(40);
    let (long, long_data) = measure(400);
    assert_eq!(long.retired_operations, short.retired_operations + 360);
    for (name, a, b) in [
        ("history", short.history, long.history),
        ("operations", short.operations, long.operations),
        ("active", short.active, long.active),
        ("control_facts", short.control_facts, long.control_facts),
        ("physical_edges", short.physical_edges, long.physical_edges),
        (
            "physical_samples",
            short.physical_samples,
            long.physical_samples,
        ),
        ("batches", short.batches, long.batches),
        ("slots", short.slots, long.slots),
    ] {
        assert_eq!(
            a, b,
            "{name} grows with stream length: {short:?} vs {long:?}"
        );
    }
    assert_eq!(long.recent_retired.len(), 32);
    // The deliberate linear residual: run-wide unique command IDs.
    assert_eq!(long.input_ids, short.input_ids + 360);
    // Retention never touches stored data: the last WRITE is still readable.
    assert_eq!(short_data, (39 * 100..39 * 100 + 8).collect::<Vec<u32>>());
    assert_eq!(long_data, (399 * 100..399 * 100 + 8).collect::<Vec<u32>>());
}
/// One WRITE with its eight beats.
fn write(s: &mut Simulator, at: u64, id: &str) {
    issue(
        s,
        at,
        id,
        Command::Write {
            bank: bank(),
            column: 0,
        },
    );
    for index in 0..8u8 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(at + 4 * CK + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
                index,
                beat: Beat {
                    value: u32::from(index),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
}
// Review finding: an RDA's AP cites every plan whose bound it checked,
// including an old, otherwise retired WRITE. Compaction must keep that plan
// until the AP no longer needs it; it used to drop it, and the AP then failed
// with "missing operation plan w1" on a legal trace.
#[test]
fn compaction_keeps_plans_a_pending_auto_precharge_still_cites() {
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    for gap in [40, 2000] {
        let mut s = Simulator::new(c.clone().validate().unwrap());
        issue(
            &mut s,
            0,
            "act",
            Command::Activate {
                bank: bank(),
                row: 7,
            },
        );
        write(&mut s, 20 * CK, "w1");
        let w2 = (20 + gap) * CK;
        write(&mut s, w2, "w2");
        // The earliest legal RDA after w2 (Table 33 WRITE -> RDA).
        let rda = w2 + 14 * CK;
        issue(
            &mut s,
            rda,
            "rda",
            Command::ReadAuto {
                bank: bank(),
                column: 0,
            },
        );
        s.run_until(SimTime(rda + 80 * CK))
            .unwrap_or_else(|e| panic!("gap {gap} CK: {e}"));
        assert!(
            s.diagnostics().is_empty(),
            "gap {gap} CK: {:?}",
            s.diagnostics()
        );
        assert!(
            s.drain_observations()
                .iter()
                .any(|o| o.kind == "AutoPrechargeStarted"),
            "gap {gap} CK"
        );
        // Once the AP is done nothing cites w1 and it may be retired again.
        s.run_until(SimTime(rda + 2000 * CK)).unwrap();
        if gap == 2000 {
            assert!(!s.inspect().operations.iter().any(|p| p.id == "w1"));
        }
    }
}
