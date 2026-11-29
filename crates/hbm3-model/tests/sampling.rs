use hbm3_model::{
    pins::*,
    sampling::*,
    types::{SimDuration, SimTime},
};
fn drive(value: Logic) -> PinDrive {
    PinDrive {
        pin: "dq".into(),
        driver: Driver::Controller,
        value,
    }
}
fn request(id: &str) -> SampleRequest {
    SampleRequest {
        id: id.into(),
        pin: "dq".into(),
        setup: SimDuration(5),
        hold: SimDuration(3),
        pulse_width: SimDuration(0),
        rule: "synthetic-window".into(),
        source: "docs/architecture.md; mechanism fixture".into(),
    }
}
fn bus() -> SamplingBus {
    SamplingBus::new(PinBus::new([("dq".into(), Direction::Bidirectional)]).unwrap())
}
#[test]
fn exact_setup_and_hold_boundaries_and_delayed_finalization() {
    let mut s = bus();
    s.advance(SimTime(10), &[drive(Logic::One)], &[]).unwrap();
    assert!(
        s.advance(SimTime(15), &[], &[request("a")])
            .unwrap()
            .is_empty()
    );
    assert_eq!(s.next_completion(), Some(SimTime(18)));
    let reports = s.advance(SimTime(18), &[drive(Logic::Zero)], &[]).unwrap();
    assert_eq!(reports.len(), 1);
    assert_eq!(reports[0].value, Some(true));
    assert!(reports[0].faults.is_empty());
    assert_eq!(s.pending_samples(), 0);
}
#[test]
fn same_batch_change_is_zero_setup_and_early_change_poisoning_is_retained() {
    let mut s = bus();
    s.advance(SimTime(10), &[drive(Logic::One)], &[request("a")])
        .unwrap();
    s.advance(SimTime(11), &[drive(Logic::Zero)], &[]).unwrap();
    s.advance(SimTime(12), &[drive(Logic::One)], &[]).unwrap();
    let reports = s.advance(SimTime(20), &[], &[]).unwrap();
    assert_eq!(reports[0].finalized_at, SimTime(13));
    assert_eq!(reports[0].value, None);
    assert_eq!(reports[0].faults.len(), 3);
    assert_eq!(
        reports[0].faults[0],
        SampleFault::Setup {
            actual_fs: 0,
            required_fs: 5
        }
    );
}
#[test]
fn one_fs_short_setup_and_hold_are_violations() {
    for early_setup in [true, false] {
        let mut s = bus();
        s.advance(SimTime(0), &[drive(Logic::One)], &[]).unwrap();
        let at = if early_setup { 4 } else { 5 };
        s.advance(SimTime(at), &[], &[request("a")]).unwrap();
        if !early_setup {
            s.advance(SimTime(at + 2), &[drive(Logic::Z)], &[]).unwrap();
        }
        let r = s.advance(SimTime(at + 3), &[], &[]).unwrap();
        assert!(r[0].value.is_none());
        assert_eq!(r[0].faults.len(), 1);
    }
}
#[test]
fn overlapping_windows_are_independent_and_rejected_input_is_atomic() {
    let mut s = bus();
    s.advance(SimTime(0), &[drive(Logic::One)], &[]).unwrap();
    s.advance(SimTime(5), &[], &[request("a")]).unwrap();
    s.advance(SimTime(6), &[], &[request("b")]).unwrap();
    assert!(
        s.advance(SimTime(7), &[drive(Logic::Zero)], &[request("b")])
            .is_err()
    );
    assert_eq!(s.bus().inspect("dq").unwrap().value, Logic::One);
    let first = s.advance(SimTime(8), &[drive(Logic::Zero)], &[]).unwrap();
    assert_eq!(first[0].id, "a");
    assert_eq!(first[0].value, Some(true));
    let second = s.advance(SimTime(9), &[], &[]).unwrap();
    assert_eq!(second[0].id, "b");
    assert_eq!(second[0].value, None);
    assert_eq!(second[0].faults.len(), 1);
}
#[test]
fn unknown_contention_and_overflow_cannot_create_valid_sample() {
    let mut s = bus();
    s.advance(SimTime(1), &[], &[request("z")]).unwrap();
    assert_eq!(s.advance(SimTime(4), &[], &[]).unwrap()[0].value, None);
    s.advance(
        SimTime(5),
        &[
            drive(Logic::One),
            PinDrive {
                driver: Driver::Device,
                ..drive(Logic::One)
            },
        ],
        &[],
    )
    .unwrap();
    s.advance(SimTime(10), &[], &[request("conflict")]).unwrap();
    let r = s.advance(SimTime(13), &[], &[]).unwrap();
    assert_eq!(r[0].faults, vec![SampleFault::UnknownOrContended]);
    assert_eq!(r[0].value, None);
    assert!(
        s.advance(SimTime(u64::MAX), &[], &[request("overflow")])
            .is_err()
    );
    assert!(s.advance(SimTime(14), &[], &[]).is_ok());
}

#[test]
fn explicit_zero_windows_confirm_resolved_batch_without_hiding_unknowns() {
    let mut s = bus();
    let zero = |id: &str| SampleRequest {
        setup: SimDuration(0),
        hold: SimDuration(0),
        pulse_width: SimDuration(0),
        ..request(id)
    };
    let r = s
        .advance(SimTime(0), &[drive(Logic::One)], &[zero("a")])
        .unwrap();
    assert_eq!(r[0].value, Some(true));
    assert!(r[0].faults.is_empty());
    assert_eq!(r[0].finalized_at, SimTime(0));
    assert_eq!(s.next_completion(), None);
    let r = s
        .advance(SimTime(1), &[drive(Logic::X)], &[zero("b")])
        .unwrap();
    assert_eq!(r[0].value, None);
    assert_eq!(r[0].faults, vec![SampleFault::UnknownOrContended]);
}
