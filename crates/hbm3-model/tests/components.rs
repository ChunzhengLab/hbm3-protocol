use hbm3_model::{
    act::Catalog,
    clock::RationalClock,
    config::{Config, ProfileKind, Timing, Unit},
    memory::{Beat, BurstAddress, SparseMemory},
    timing::{EventKind, Operator, Relation, Rule, Scope, TimingEvent, TimingHistory},
    types::{SimDuration, SimTime},
};
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap()
}
#[test]
fn config_rejects_missing_units_source_and_unsupported_features() {
    let c = config().validate().unwrap();
    assert_eq!(c.timing(Timing::CcdLong).unwrap(), SimDuration(4_000_000));
    let mut c = config();
    c.timings.remove(&Timing::RcdRead);
    assert!(c.validate().unwrap_err().contains("missing"));
    // R.1-15: this profile contract requires an explicitly quantified tRTP;
    // neither an absent value nor an unreviewed analog-unit interpretation
    // silently acquires the Table 93 blank minimum or a tRTPL default.
    let mut c = config();
    c.timings.remove(&Timing::Rtp);
    assert!(
        c.validate()
            .unwrap_err()
            .contains("missing required timing Rtp")
    );
    let mut c = config();
    c.timings.get_mut(&Timing::Rtp).unwrap().unit = Unit::Fs;
    assert!(c.validate().unwrap_err().contains("incorrect unit for Rtp"));
    let mut c = config();
    c.timings.get_mut(&Timing::Rp).unwrap().unit = Unit::CkCycles;
    assert!(c.validate().unwrap_err().contains("unit"));
    let mut c = config();
    c.features.push("parity".into());
    assert!(c.validate().is_err());
    let mut c = config();
    c.kind = ProfileKind::Device;
    assert!(c.validate().is_err());
    let mut c = config();
    c.timings.get_mut(&Timing::CcdLong).unwrap().value = 3;
    assert!(c.validate().unwrap_err().contains("minimum"));
    let mut c = config();
    c.timings
        .get_mut(&Timing::Rp)
        .unwrap()
        .evidence
        .locator
        .clear();
    assert!(c.validate().is_err());
    let mut c = config();
    c.ck_period_fs = u64::MAX - 3;
    assert!(c.validate().is_err());
}
#[test]
fn rational_clock_no_drift_and_failed_edge_is_atomic() {
    let mut clock = RationalClock::new(SimTime(0), 1_000_000, 3).unwrap();
    for n in 1..=3000u64 {
        assert_eq!(clock.next_edge().unwrap().0, n * 1_000_000 / 3);
    }
    assert_eq!(clock.remainder(), 0);
    let mut near = RationalClock::new(SimTime(u64::MAX), 4, 3).unwrap();
    assert!(near.next_edge().is_err());
    assert_eq!(near.remainder(), 0);
    assert!(RationalClock::new(SimTime(0), 1, 0).is_err());
}
#[test]
fn sparse_bl8_isolation_masks_and_addressing() {
    let mut mem = SparseMemory::default();
    let a = BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 0,
        column: 31,
    };
    a.validate(&Catalog::embedded().unwrap(), "0000").unwrap();
    assert_eq!(mem.read(a), [Beat::default(); 8]);
    assert_eq!(mem.allocated_bursts(), 0);
    for i in 0..8 {
        mem.write_beat(
            a,
            i,
            Beat {
                value: u32::MAX,
                known_mask: 0xff << i,
                ..Default::default()
            },
        )
        .unwrap();
    }
    assert_eq!(
        mem.read(a)[7],
        Beat {
            value: 0x7f80,
            known_mask: 0x7f80,
            ..Default::default()
        }
    );
    assert_eq!(mem.read(BurstAddress { pc: 1, ..a }), [Beat::default(); 8]);
    assert_eq!(mem.allocated_bursts(), 1);
    assert!(mem.write_beat(a, 8, Beat::default()).is_err());
    assert_eq!(mem.allocated_bursts(), 1);
    assert!(
        BurstAddress { column: 32, ..a }
            .validate(&Catalog::embedded().unwrap(), "0000")
            .is_err()
    );
}
fn event(id: &str, t: u64, kind: EventKind, pc: u8) -> TimingEvent {
    TimingEvent {
        id: id.into(),
        at: SimTime(t),
        kind,
        scope: Scope {
            channel: 0,
            pc,
            sid: 0,
            bank: 0,
            dword_loopback: false,
        },
    }
}
fn history() -> TimingHistory {
    TimingHistory::new(vec![
        Rule {
            parameters: vec![],
            id: "tRCDRD".into(),
            source: "JESD238B.01 Figure 18; synthetic 10 fs".into(),
            operator: Operator::MinimumInterval {
                from: EventKind::Activate,
                to: EventKind::ReadStart,
                relation: Relation::SameBank,
                minimum: SimDuration(10),
            },
        },
        Rule {
            parameters: vec![],
            id: "tFAW".into(),
            source: "JESD238B.01 Table 93 note 10; synthetic 20 fs".into(),
            operator: Operator::RollingCount {
                counted: vec![EventKind::Activate, EventKind::RefreshBank],
                relation: Relation::SamePc,
                window: SimDuration(20),
                limit: 4,
            },
        },
    ])
    .unwrap()
}
#[test]
fn timing_boundaries_scope_and_rejection_atomicity() {
    let mut h = history();
    assert!(
        h.accept_batch(&[event("act", 0, EventKind::Activate, 0)])
            .unwrap()
            .is_empty()
    );
    assert!(
        h.check(&event("read1", 9, EventKind::ReadStart, 1))
            .unwrap()
            .is_empty()
    );
    let v = h
        .accept_batch(&[event("early", 9, EventKind::ReadStart, 0)])
        .unwrap();
    assert_eq!(v[0].earliest, SimTime(10));
    assert_eq!(h.retained_events(), 1);
    assert!(
        h.accept_batch(&[event("boundary", 10, EventKind::ReadStart, 0)])
            .unwrap()
            .is_empty()
    );
}
#[test]
fn rolling_window_includes_refpb_and_expires_exact_boundary() {
    let mut h = history();
    for n in 0..4 {
        assert!(
            h.accept_batch(&[event(
                &n.to_string(),
                n,
                if n == 2 {
                    EventKind::RefreshBank
                } else {
                    EventKind::Activate
                },
                0
            )])
            .unwrap()
            .is_empty()
        );
    }
    assert_eq!(
        h.check(&event("fifth", 19, EventKind::Activate, 0))
            .unwrap()[0]
            .earliest,
        SimTime(20)
    );
    assert!(
        h.accept_batch(&[event("boundary", 20, EventKind::Activate, 0)])
            .unwrap()
            .is_empty()
    );
}
#[test]
fn simultaneous_batch_cannot_hide_dependencies_by_order() {
    let events = [
        event("read", 10, EventKind::ReadStart, 0),
        event("act", 10, EventKind::Activate, 0),
    ];
    for order in [events.to_vec(), events.into_iter().rev().collect()] {
        let mut h = history();
        assert!(!h.accept_batch(&order).unwrap().is_empty());
        assert_eq!(h.retained_events(), 0);
    }
}
#[test]
fn auto_precharge_requires_explicit_valid_mr_cycles() {
    let mut c = config();
    c.features = vec!["auto_precharge".into()];
    assert!(c.clone().validate().is_err());
    c.auto_precharge = Some(hbm3_model::config::AutoPrechargeConfig {
        ras_cycles: 20,
        rtp_cycles: 4,
        wr_cycles: 10,
    });
    assert!(c.clone().validate().is_ok());
    c.auto_precharge.as_mut().unwrap().ras_cycles = 19;
    assert!(c.validate().is_err());
}
