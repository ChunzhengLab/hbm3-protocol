use hbm3_model::{
    config::Config,
    device::{InputBatch, Simulator},
    memory::BurstAddress,
    types::SimTime,
};
fn simulator(profile: &str, input: &str) -> Simulator {
    let mut model = Simulator::new(
        serde_json::from_str::<Config>(profile)
            .unwrap()
            .validate()
            .unwrap(),
    );
    for line in input.lines() {
        model
            .enqueue_batch(serde_json::from_str::<InputBatch>(line).unwrap())
            .unwrap();
    }
    model
}
#[test]
fn step_and_read_only_inspection_preserve_continuous_execution() {
    let mut continuous = simulator(
        include_str!("../../../profiles/synthetic.json"),
        include_str!("../../../scenarios/basic-rw.jsonl"),
    );
    let mut stepped = continuous.snapshot();
    continuous.run_until(SimTime(60_000_000)).unwrap();
    let mut previous = None;
    while let Some(next) = stepped.next_event_at() {
        assert!(previous.is_none_or(|p| next > p));
        let state = stepped.inspect();
        assert_eq!(state, stepped.inspect());
        assert_eq!(stepped.step().unwrap(), Some(next));
        assert_eq!(stepped.inspect().closed_through, Some(next));
        assert!(stepped.next_event_at().is_none_or(|t| t > next));
        previous = Some(next);
    }
    let final_state = stepped.inspect();
    assert_eq!(stepped.step().unwrap(), None);
    assert_eq!(final_state, stepped.inspect());
    stepped.run_until(SimTime(60_000_000)).unwrap();
    assert_eq!(continuous.inspect(), stepped.inspect());
    assert_eq!(
        continuous.drain_observations(),
        stepped.drain_observations()
    );
    let address = BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    };
    assert_eq!(
        continuous.read_memory(address),
        stepped.read_memory(address)
    );
    assert!(
        stepped
            .enqueue_batch(InputBatch {
                ecc_reads: vec![],
                ecs_cycles: vec![],
                parities: vec![],
                at: SimTime(60_000_000),
                commands: vec![],
                writes: vec![]
            })
            .is_err()
    );
}

#[test]
fn strict_failure_retains_inspection_after_observation_drain() {
    let input = r#"{"at":0,"commands":[{"id":"bad","command":{"Read":{"bank":{"pc":0,"sid":0,"bank":0},"column":0}}}],"writes":[]}"#;
    let mut s = simulator(include_str!("../../../profiles/synthetic.json"), input);
    assert_eq!(s.step().unwrap(), Some(SimTime(0)));
    assert!(s.step().is_err());
    let before = s.inspect();
    assert!(before.stopped);
    assert_eq!(before.now, SimTime(500_000));
    assert_eq!(before.closed_through, Some(SimTime(0)));
    let events = s.drain_observations();
    assert_eq!(
        before.last_violation,
        events.iter().rev().find(|e| e.kind == "Violation").cloned()
    );
    assert_eq!(s.inspect(), before);
    let bytes = s.snapshot_bytes("stopped-test").unwrap();
    s = Simulator::from_snapshot_bytes(&bytes, "stopped-test").unwrap();
    assert_eq!(s.inspect(), before);
    assert!(s.step().is_err());
    assert_eq!(s.inspect(), before);
}

#[test]
fn step_matches_continuous_for_ap_refresh_mrs_initialization_and_low_power() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    for (profile, scenario) in [
        ("synthetic-ap", "read-ap"),
        ("synthetic-refresh", "refresh-round"),
        ("synthetic-accounting", "refresh-debt"),
        ("synthetic-mrs", "mrs-latency"),
        ("synthetic-init", "initialize-read"),
        ("synthetic-self-refresh", "self-refresh-debt"),
        ("synthetic-power-down", "power-down-read"),
    ] {
        let profile =
            std::fs::read_to_string(root.join(format!("profiles/{profile}.json"))).unwrap();
        let input =
            std::fs::read_to_string(root.join(format!("scenarios/{scenario}.jsonl"))).unwrap();
        let horizon = SimTime(
            input
                .lines()
                .map(|line| serde_json::from_str::<InputBatch>(line).unwrap().at.0)
                .max()
                .unwrap()
                + 100_000_000,
        );
        let mut continuous = simulator(&profile, &input);
        let mut stepped = continuous.snapshot();
        let expected = continuous.run_until(horizon);
        let mut actual = Ok(());
        while stepped.next_event_at().is_some_and(|at| at <= horizon) {
            if let Err(error) = stepped.step() {
                actual = Err(error);
                break;
            }
            let bytes = stepped.snapshot_bytes("step-test-build").unwrap();
            let restored = Simulator::from_snapshot_bytes(&bytes, "step-test-build").unwrap();
            assert_eq!(restored.inspect(), stepped.inspect());
            assert_eq!(bytes, restored.snapshot_bytes("step-test-build").unwrap());
            stepped = restored;
        }
        if actual.is_ok() {
            actual = stepped.run_until(horizon);
        }
        assert_eq!(expected, actual, "{scenario}");
        // On failure, the last completed boundary can differ because step closes
        // each prior timestamp while a single run_until only closes on success.
        let mut a = continuous.inspect();
        let mut b = stepped.inspect();
        if expected.is_err() {
            a.closed_through = None;
            b.closed_through = None;
        }
        assert_eq!(a, b, "{scenario}");
        assert_eq!(
            continuous.drain_observations(),
            stepped.drain_observations(),
            "{scenario}"
        );
    }
}

#[test]
fn snapshots_preserve_partial_write_and_reject_corruption_or_wrong_build() {
    let mut model = simulator(
        include_str!("../../../profiles/synthetic.json"),
        include_str!("../../../scenarios/basic-rw.jsonl"),
    );
    model.run_until(SimTime(16_250_000)).unwrap();
    let bytes = model.snapshot_bytes("test-build").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "test-build").unwrap();
    assert_eq!(restored.inspect(), model.inspect());
    assert!(Simulator::from_snapshot_bytes(&bytes, "other-build").is_err());
    for magic in [b"HBM3-SNAPSHOT-01\0", b"HBM3-SNAPSHOT-02\0"] {
        let mut previous_layout = bytes.clone();
        previous_layout[..magic.len()].copy_from_slice(magic);
        assert!(Simulator::from_snapshot_bytes(&previous_layout, "test-build").is_err());
    }
    for cut in [0, 12, bytes.len() - 1] {
        assert!(Simulator::from_snapshot_bytes(&bytes[..cut], "test-build").is_err());
    }
    let mut damaged = bytes.clone();
    *damaged.last_mut().unwrap() ^= 1;
    assert!(Simulator::from_snapshot_bytes(&damaged, "test-build").is_err());
    let mut extra = bytes.clone();
    extra.push(0);
    assert!(Simulator::from_snapshot_bytes(&extra, "test-build").is_err());
    model.run_until(SimTime(60_000_000)).unwrap();
    restored.run_until(SimTime(60_000_000)).unwrap();
    assert_eq!(
        model.snapshot_bytes("test-build").unwrap(),
        restored.snapshot_bytes("test-build").unwrap()
    );
    assert_eq!(model.drain_observations(), restored.drain_observations());
}
