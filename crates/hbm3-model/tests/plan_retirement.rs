//! Confirmed capability bounds supersede older completed bounds; pending input
//! and future effects do not become confirmed merely by advancing a frontier.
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
    assert_eq!(s.inspect().operations.len(), 64);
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
    assert_eq!(future.archived_plan_count, 63);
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
        assert!(core.inspect().operations.iter().any(|p| p.id == "w000"));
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
