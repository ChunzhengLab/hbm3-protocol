use hbm3_model::{
    act::Catalog,
    sim::{EventKey, Input, Kernel, Region, Scheduler},
    types::{Address, SimDuration, SimTime},
};
fn input(id: &str, region: Region) -> Input {
    Input {
        id: id.into(),
        region,
        label: id.into(),
    }
}
#[test]
fn source_mapping_and_all_profiles_roundtrip() {
    let c = Catalog::embedded().unwrap();
    assert_eq!(c.lookup("0100", "fall1", "R7").unwrap(), "RA13");
    assert_eq!(c.lookup("0001", "fall1", "R7").unwrap(), "V");
    assert_eq!(c.lookup("0000", "rise2", "R5").unwrap(), "RA3");
    let mut slots = 0;
    for p in &c.profiles {
        for phase in ["rise1", "fall1", "rise2"] {
            for pin in 0..10 {
                c.lookup(&p.density_code, phase, &format!("R{pin}"))
                    .unwrap();
                slots += 1;
            }
        }
        for pc in 0..2 {
            for sid in 0..(1 << p.sid_bits) {
                for bank in [0, 15] {
                    for row in [0, 1, 0x1555, (1 << p.row_bits) - 1] {
                        let a = Address {
                            channel: 0,
                            pc,
                            sid,
                            bank,
                            row,
                        };
                        if c.validate_address(&p.density_code, a).is_ok() {
                            assert_eq!(
                                c.decode(&p.density_code, c.encode(&p.density_code, a).unwrap())
                                    .unwrap(),
                                a
                            );
                        }
                    }
                }
            }
        }
    }
    assert_eq!(slots, 480);
}
#[test]
fn golden_act_pins_and_invalid_inputs() {
    let c = Catalog::embedded().unwrap();
    let a = Address {
        channel: 0,
        pc: 1,
        sid: 0,
        bank: 9,
        row: 0x1009,
    };
    let pins = c.encode("0000", a).unwrap();
    assert_eq!(
        pins[0],
        [
            false, true, true, true, false, false, true, false, false, true
        ]
    );
    assert_eq!(
        pins[1],
        [
            true, true, false, false, false, false, true, false, false, false
        ]
    );
    assert_eq!(
        pins[2],
        [
            true, true, true, false, false, true, false, false, false, false
        ]
    );
    let mut alternate = pins;
    alternate[0][4] = true;
    assert_eq!(c.decode("0000", alternate).unwrap(), a);
    let mut bad = pins;
    bad[0][0] = true;
    assert!(c.decode("0000", bad).is_err());
    assert!(c.encode("1000", Address { row: 0x6000, ..a }).is_err());
    assert!(c.encode("0010", Address { sid: 3, ..a }).is_err());
    assert!(c.encode("0000", Address { pc: 2, ..a }).is_err());
    assert!(c.encode("0000", Address { channel: 1, ..a }).is_err());
    assert!(c.profile("nope").is_err());
}
#[test]
fn canonical_batch_and_closed_frontier() {
    let mut a = Scheduler::default();
    let mut b = Scheduler::default();
    let events = vec![
        input("z", Region::Sample),
        input("b", Region::Drive),
        input("a", Region::Drive),
    ];
    a.enqueue_batch(SimTime(10), events.clone()).unwrap();
    b.enqueue_batch(SimTime(10), events.into_iter().rev().collect())
        .unwrap();
    let result = a.run_until(SimTime(10)).unwrap();
    assert_eq!(result, b.run_until(SimTime(10)).unwrap());
    assert_eq!(
        result
            .iter()
            .map(|o| o.input.id.as_str())
            .collect::<Vec<_>>(),
        vec!["a", "b", "z"]
    );
    assert!(a.enqueue_batch(SimTime(10), vec![]).is_err());
    assert!(a.run_until(SimTime(9)).is_err());
    assert_eq!(a.pending(), 0);
}
#[test]
fn atomic_rejection_snapshot_and_internal_delta() {
    let mut s = Scheduler::default();
    assert!(
        s.enqueue_batch(
            SimTime(0),
            vec![input("a", Region::Drive), input("a", Region::Sample)]
        )
        .is_err()
    );
    assert_eq!(s.pending(), 0);
    s.enqueue_batch(SimTime(0), vec![input("a", Region::Evaluate)])
        .unwrap();
    s.step().unwrap();
    s.schedule_internal(SimTime(0), input("b", Region::Drive))
        .unwrap();
    let mut restored = s.snapshot();
    let events = s.run_until(SimTime(0)).unwrap();
    assert_eq!(events[0].key.delta, 1);
    assert_eq!(events, restored.run_until(SimTime(0)).unwrap());
    assert!(
        s.schedule_internal(SimTime(0), input("c", Region::Commit))
            .is_err()
    );
}
#[test]
fn delta_loop_guard_and_time_overflow() {
    let mut s = Scheduler::default();
    s.enqueue_batch(SimTime(1), vec![input("0", Region::Drive)])
        .unwrap();
    s.step();
    for n in 1..=1024 {
        s.schedule_internal(SimTime(1), input(&n.to_string(), Region::Drive))
            .unwrap();
        s.step();
    }
    assert!(
        s.schedule_internal(SimTime(1), input("overflow", Region::Drive))
            .is_err()
    );
    assert!(SimTime(u64::MAX).checked_add(SimDuration(1)).is_err());
    assert_eq!(SimTime(2).checked_add(SimDuration(3)).unwrap(), SimTime(5));
}
/// Kernel order under fixed-seed interleavings of scheduling and execution:
/// events run in (time, delta, region, sequence) order; a same-time event in a
/// later region stays in the executing delta, one in the same or an earlier
/// region moves to the next delta; nothing runs before the executing event.
#[test]
fn kernel_orders_by_time_delta_region_under_random_interleaving() {
    const REGIONS: [Region; 10] = [
        Region::AsyncReset,
        Region::Completion,
        Region::Drive,
        Region::Resolve,
        Region::Sample,
        Region::Evaluate,
        Region::Commit,
        Region::Audit,
        Region::Wrapper,
        Region::Release,
    ];
    for seed in 1..=64u64 {
        let mut state = seed;
        let mut next = |n: u64| {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 33) % n
        };
        let mut k = Kernel::<u32>::default();
        for i in 0..8 {
            k.schedule(SimTime(next(4)), REGIONS[next(10) as usize], i)
                .unwrap();
        }
        let mut last: Option<EventKey> = None;
        let mut executed = 0;
        while let Some((key, _)) = k.pop() {
            if let Some(previous) = &last {
                assert!(*previous < key, "seed {seed}: {previous:?} then {key:?}");
            }
            if executed < 200 && next(2) == 0 {
                let region = REGIONS[next(10) as usize];
                let at = SimTime(key.at.0 + next(2));
                let scheduled = k.schedule(at, region, 0).unwrap();
                let expected = if at == key.at {
                    key.delta + u32::from(region <= key.region)
                } else {
                    0
                };
                assert_eq!(scheduled.delta, expected, "seed {seed}");
            }
            if key.at.0 > 0 {
                assert!(
                    k.schedule(SimTime(key.at.0 - 1), Region::Wrapper, 0)
                        .is_err()
                );
            }
            executed += 1;
            last = Some(key);
        }
        if let Some(last) = last {
            k.seal(last.at);
            assert!(k.schedule(last.at, Region::Wrapper, 0).is_err());
            k.schedule(SimTime(last.at.0 + 1), Region::AsyncReset, 0)
                .unwrap();
        }
    }
}
