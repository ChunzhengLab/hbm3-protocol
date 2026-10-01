use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use serde::Deserialize;
#[derive(Deserialize)]
struct Batch {
    at: SimTime,
    drives: Vec<PinDrive>,
}
fn session() -> ActPinSession {
    let config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    ActPinSession::with_data_strobes(
        config.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "pin snapshot test".into(),
    )
    .unwrap()
}
fn batches() -> Vec<Batch> {
    include_str!("../../../scenarios/pin-rw.jsonl")
        .lines()
        .skip(1)
        .map(|line| serde_json::from_str(line).unwrap())
        .collect()
}
fn roundtrip(model: &ActPinSession) -> ActPinSession {
    let bytes = model.snapshot_bytes("pin-test-build").unwrap();
    let restored = ActPinSession::from_snapshot_bytes(&bytes, "pin-test-build").unwrap();
    assert_eq!(bytes, restored.snapshot_bytes("pin-test-build").unwrap());
    restored
}
fn advance_pair(a: &mut ActPinSession, b: &mut ActPinSession, at: SimTime, drives: &[PinDrive]) {
    assert_eq!(a.advance(at, drives), b.advance(at, drives));
    *b = roundtrip(b);
    assert_eq!(a.drain_observations(), b.drain_observations());
    assert_eq!(
        serde_json::to_value(a.drain_read_pins()).unwrap(),
        serde_json::to_value(b.drain_read_pins()).unwrap()
    );
    assert_eq!(
        a.snapshot_bytes("pin-test-build").unwrap(),
        b.snapshot_bytes("pin-test-build").unwrap()
    );
}
#[test]
fn restore_at_every_drive_and_completion_preserves_partial_commands_and_strobes() {
    let mut a = session();
    let mut b = roundtrip(&a);
    let mut checkpoints = 0;
    for batch in batches() {
        while let Some(at) = a.next_completion().filter(|at| *at < batch.at) {
            advance_pair(&mut a, &mut b, at, &[]);
            assert!(!a.stopped(), "legal snapshot trajectory stopped at {at:?}");
            checkpoints += 1;
        }
        advance_pair(&mut a, &mut b, batch.at, &batch.drives);
        assert!(!a.stopped(), "legal snapshot input unexpectedly stopped");
        checkpoints += 1;
    }
    while let Some(at) = a.next_completion().filter(|at| at.0 <= 41_010_000) {
        advance_pair(&mut a, &mut b, at, &[]);
        assert!(!a.stopped(), "legal snapshot completion stopped at {at:?}");
        checkpoints += 1;
    }
    assert!(!a.stopped());
    assert!(!b.stopped());
    assert!(checkpoints > 200);
    for pc in 0..2 {
        let address = hbm3_model::memory::BurstAddress {
            channel: 0,
            pc,
            sid: 0,
            bank: 0,
            row: 7,
            column: 3,
        };
        let beats = b.read_memory(address);
        assert_eq!(beats, a.read_memory(address));
        for (i, beat) in beats.iter().enumerate() {
            assert_eq!(beat.value, 100 * (u32::from(pc) + 1) + i as u32);
            assert_eq!(beat.known_mask, u32::MAX);
        }
    }
}
#[test]
fn tentative_hold_fault_survives_snapshot_and_stopped_state_stays_stopped() {
    let mut original = session();
    for batch in batches().into_iter().take_while(|b| b.at.0 <= 1_000_000) {
        original.advance(batch.at, &batch.drives).unwrap();
    }
    let mut restored = roundtrip(&original);
    let fault = [PinDrive {
        pin: "R0".into(),
        driver: Driver::Controller,
        value: Logic::X,
    }];
    advance_pair(&mut original, &mut restored, SimTime(1_005_000), &fault);
    assert!(!restored.stopped());
    advance_pair(&mut original, &mut restored, SimTime(1_010_000), &[]);
    assert!(restored.stopped());
    assert!(
        roundtrip(&restored)
            .advance(SimTime(1_020_000), &[])
            .is_err()
    );
}
#[test]
fn format_build_and_checksum_mismatches_are_rejected() {
    let bytes = session().snapshot_bytes("pin-test-build").unwrap();
    assert!(ActPinSession::from_snapshot_bytes(&bytes, "other-build").is_err());
    assert!(hbm3_model::device::Simulator::from_snapshot_bytes(&bytes, "pin-test-build").is_err());
    for cut in [0, 20, bytes.len() - 1] {
        assert!(ActPinSession::from_snapshot_bytes(&bytes[..cut], "pin-test-build").is_err());
    }
    let mut damaged = bytes;
    *damaged.last_mut().unwrap() ^= 1;
    assert!(ActPinSession::from_snapshot_bytes(&damaged, "pin-test-build").is_err());
}
