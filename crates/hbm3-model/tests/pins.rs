use hbm3_model::{
    act::Catalog,
    pins::*,
    types::{Address, SimTime},
};
fn drive(pin: &str, driver: Driver, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver,
        value,
    }
}
fn bus() -> PinBus {
    PinBus::new([
        ("dq".into(), Direction::Bidirectional),
        ("ck_t".into(), Direction::Input),
        ("ck_c".into(), Direction::Input),
    ])
    .unwrap()
}
#[test]
fn exhaustive_resolution_is_order_independent_and_reports_same_value_contention() {
    for a in [Logic::Zero, Logic::One, Logic::X, Logic::Z] {
        for b in [Logic::Zero, Logic::One, Logic::X, Logic::Z] {
            let inputs = [
                drive("dq", Driver::Controller, a),
                drive("dq", Driver::Device, b),
            ];
            let mut left = bus();
            let mut right = bus();
            let l = left.resolve(SimTime(10), &inputs).unwrap();
            let r = right
                .resolve(SimTime(10), &[inputs[1].clone(), inputs[0].clone()])
                .unwrap();
            assert_eq!(l, r);
            assert_eq!(l["dq"].contention, a != Logic::Z && b != Logic::Z);
            let expected = if a == Logic::Z {
                b
            } else if b == Logic::Z || a == b {
                a
            } else {
                Logic::X
            };
            assert_eq!(l["dq"].value, expected);
            left.resolve(SimTime(11), &[drive("dq", Driver::Device, Logic::Z)])
                .unwrap();
            assert_eq!(left.inspect("dq").unwrap().value, a);
            assert!(!left.inspect("dq").unwrap().contention);
        }
    }
}
#[test]
fn invalid_batches_are_atomic_and_frontier_is_closed() {
    let mut bus = bus();
    let baseline = bus.resolve(SimTime(1), &[]).unwrap();
    for invalid in [
        vec![
            drive("dq", Driver::Controller, Logic::One),
            drive("absent", Driver::Device, Logic::One),
        ],
        vec![
            drive("dq", Driver::Controller, Logic::One),
            drive("ck_t", Driver::Device, Logic::Zero),
        ],
        vec![
            drive("dq", Driver::Controller, Logic::One),
            drive("dq", Driver::Controller, Logic::Zero),
        ],
    ] {
        assert!(bus.resolve(SimTime(2), &invalid).is_err());
        assert_eq!(bus.inspect("dq").unwrap(), &baseline["dq"]);
    }
    bus.resolve(SimTime(2), &[drive("dq", Driver::Controller, Logic::One)])
        .unwrap();
    assert!(bus.resolve(SimTime(2), &[]).is_err());
    assert!(bus.resolve(SimTime(0), &[]).is_err());
    assert_eq!(bus.inspect("dq").unwrap().changed_at, Some(SimTime(2)));
}
#[test]
fn differential_edges_require_valid_crossing_and_recover_without_spurious_edge() {
    let mut bus = bus();
    let mut receiver = DifferentialReceiver::default();
    let states = [
        (Logic::Zero, Logic::One, None, false),
        (Logic::One, Logic::Zero, Some(Edge::Rising), false),
        (Logic::One, Logic::One, None, true),
        (Logic::Zero, Logic::One, None, false),
        (Logic::X, Logic::Zero, None, true),
        (Logic::One, Logic::Zero, None, false),
        (Logic::Zero, Logic::One, Some(Edge::Falling), false),
        (Logic::Z, Logic::Z, None, true),
    ];
    for (t, (p, n, edge, invalid)) in states.into_iter().enumerate() {
        let snapshot = bus
            .resolve(
                SimTime(t as u64),
                &[
                    drive("ck_t", Driver::Controller, p),
                    drive("ck_c", Driver::Controller, n),
                ],
            )
            .unwrap();
        assert_eq!(
            receiver.sample(&snapshot["ck_t"], &snapshot["ck_c"]),
            DifferentialSample { edge, invalid }
        );
    }
}
#[test]
fn act_four_state_input_rejects_unknowns_in_every_slot_including_v() {
    let catalog = Catalog::embedded().unwrap();
    for profile in &catalog.profiles {
        let address = Address {
            channel: 0,
            pc: 1,
            sid: 0,
            bank: 5,
            row: 123,
        };
        let pins = catalog
            .encode(&profile.density_code, address)
            .unwrap()
            .map(|row| row.map(|bit| if bit { Logic::One } else { Logic::Zero }));
        assert_eq!(
            catalog.decode_logic(&profile.density_code, pins).unwrap(),
            address
        );
        for phase in 0..3 {
            for pin in 0..10 {
                for invalid in [Logic::X, Logic::Z] {
                    let mut corrupted = pins;
                    corrupted[phase][pin] = invalid;
                    assert!(
                        catalog
                            .decode_logic(&profile.density_code, corrupted)
                            .unwrap_err()
                            .contains("unknown electrical level")
                    );
                }
            }
        }
    }
}

#[test]
fn dword_unknown_and_contention_masks_propagate_to_storage() {
    use hbm3_model::memory::{Beat, BurstAddress, SparseMemory};
    let mut bus =
        PinBus::new((0..32).map(|i| (format!("dq{i}"), Direction::Bidirectional))).unwrap();
    let input = Beat {
        value: 0x12345678,
        known_mask: 0xfffffffe,
        ..Default::default()
    };
    let drives: Vec<_> = drive_dword(input)
        .into_iter()
        .enumerate()
        .map(|(i, v)| drive(&format!("dq{i}"), Driver::Controller, v))
        .collect();
    let snapshot = bus.resolve(SimTime(1), &drives).unwrap();
    let sampled = sample_dword(std::array::from_fn(|i| &snapshot[&format!("dq{i}")]));
    assert_eq!(sampled, input);
    // Bit 3 was known one; matching device drive still poisons the sampled bit.
    let snapshot = bus
        .resolve(
            SimTime(2),
            &[
                drive("dq3", Driver::Device, Logic::One),
                drive("dq4", Driver::Controller, Logic::Z),
            ],
        )
        .unwrap();
    let sampled = sample_dword(std::array::from_fn(|i| &snapshot[&format!("dq{i}")]));
    assert_eq!(sampled.known_mask, input.known_mask & !0x18);
    assert_eq!(sampled.value, input.value & sampled.known_mask);
    let addr = BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 0,
        column: 0,
    };
    let mut memory = SparseMemory::default();
    memory.write_beat(addr, 0, sampled).unwrap();
    let output = drive_dword(memory.read(addr)[0]);
    for lane in [0, 3, 4] {
        assert_eq!(output[lane], Logic::X);
    }
    assert_eq!(output[5], Logic::One);
}
