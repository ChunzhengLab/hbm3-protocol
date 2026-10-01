use hbm3_model::{
    clock_monitor::FixedClockMonitor,
    pins::Edge,
    types::{SimDuration, SimTime},
};
#[test]
fn exact_edges_no_early_timeout_and_missing_edge_at_deadline() {
    let mut clock = FixedClockMonitor::new(SimDuration(5)).unwrap();
    clock.advance(SimTime(0), None).unwrap();
    assert_eq!(clock.next_deadline(), None);
    clock.advance(SimTime(10), Some(Edge::Rising)).unwrap();
    assert_eq!(clock.next_deadline(), Some(SimTime(15)));
    clock.advance(SimTime(14), None).unwrap();
    assert!(
        clock
            .advance(SimTime(15), None)
            .unwrap_err()
            .contains("missing CK edge")
    );
    // Rejected monitor input leaves its state unchanged.
    clock.advance(SimTime(15), Some(Edge::Falling)).unwrap();
    assert_eq!(clock.next_deadline(), Some(SimTime(20)));
    assert!(clock.advance(SimTime(21), Some(Edge::Rising)).is_err());
}
#[test]
fn phase_polarity_overflow_and_duplicate_timestamp_are_rejected() {
    let mut clock = FixedClockMonitor::new(SimDuration(5)).unwrap();
    assert!(clock.advance(SimTime(9), Some(Edge::Rising)).is_err());
    clock.advance(SimTime(10), Some(Edge::Rising)).unwrap();
    assert!(clock.advance(SimTime(10), None).is_err());
    assert!(clock.advance(SimTime(14), Some(Edge::Falling)).is_err());
    assert!(clock.advance(SimTime(15), Some(Edge::Rising)).is_err());
    clock.advance(SimTime(15), Some(Edge::Falling)).unwrap();
    assert!(FixedClockMonitor::new(SimDuration(u64::MAX)).is_err());
    let mut clock = FixedClockMonitor::new(SimDuration(1)).unwrap();
    assert!(
        clock
            .advance(SimTime(u64::MAX), Some(Edge::Falling))
            .unwrap_err()
            .contains("overflow")
    );
    assert_eq!(clock.next_deadline(), None);
}
