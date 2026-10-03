use hbm3_model::{memory::Beat, pins::*, read_pins::*, types::SimTime};
#[test]
fn first_read_byte_stagger_unknown_bits_and_release() {
    let mut b = ReadPinBus::new().unwrap();
    b.advance(SimTime(0), &[], &[]).unwrap();
    let s = b
        .advance(
            SimTime(10),
            &[],
            &[
                ReadPinAction::Rdqs(Edge::Rising),
                ReadPinAction::PreconditionOdd,
            ],
        )
        .unwrap();
    assert_eq!(s.pins["DQ8"].value, Logic::Zero);
    assert_eq!(s.pins["DQ0"].value, Logic::Z);
    assert_eq!(s.pins["RDQS_t"].value, Logic::One);
    let s = b
        .advance(SimTime(20), &[], &[ReadPinAction::PreconditionEven])
        .unwrap();
    assert_eq!(s.pins["DQ0"].value, Logic::Zero);
    let s = b
        .advance(
            SimTime(30),
            &[],
            &[ReadPinAction::Data(Beat {
                value: u32::MAX,
                known_mask: !1,
                ..Default::default()
            })],
        )
        .unwrap();
    assert_eq!(s.pins["DQ0"].value, Logic::X);
    assert_eq!(s.pins["DQ1"].value, Logic::One);
    let s = b
        .advance(SimTime(40), &[], &[ReadPinAction::Release])
        .unwrap();
    assert!((0..32).all(|i| s.pins[&format!("DQ{i}")].value == Logic::Z));
}
#[test]
fn later_read_holds_last_data_until_history_reset() {
    let mut b = ReadPinBus::new().unwrap();
    b.advance(
        SimTime(1),
        &[],
        &[ReadPinAction::Data(Beat {
            value: u32::MAX,
            known_mask: u32::MAX,
            ..Default::default()
        })],
    )
    .unwrap();
    b.advance(SimTime(2), &[], &[ReadPinAction::Release])
        .unwrap();
    let s = b
        .advance(
            SimTime(3),
            &[],
            &[
                ReadPinAction::PreconditionOdd,
                ReadPinAction::PreconditionEven,
            ],
        )
        .unwrap();
    assert!((0..32).all(|i| s.pins[&format!("DQ{i}")].value == Logic::One));
    b.advance(
        SimTime(4),
        &[],
        &[ReadPinAction::Release, ReadPinAction::ResetHistory],
    )
    .unwrap();
    let s = b
        .advance(SimTime(5), &[], &[ReadPinAction::PreconditionOdd])
        .unwrap();
    assert_eq!(s.pins["DQ8"].value, Logic::Zero);
    assert_eq!(s.pins["DQ0"].value, Logic::Z);
}
#[test]
fn matching_drivers_still_contend_and_release_preserves_controller_drive() {
    let mut b = ReadPinBus::new().unwrap();
    let controller = PinDrive {
        pin: "DQ8".into(),
        driver: Driver::Controller,
        value: Logic::Zero,
    };
    let s = b
        .advance(SimTime(0), &[controller], &[ReadPinAction::PreconditionOdd])
        .unwrap();
    assert!(s.pins["DQ8"].contention);
    assert_eq!(s.pins["DQ8"].value, Logic::Zero);
    let s = b
        .advance(SimTime(1), &[], &[ReadPinAction::Release])
        .unwrap();
    assert!(!s.pins["DQ8"].contention);
    assert_eq!(s.pins["DQ8"].value, Logic::Zero);
    assert!(
        b.advance(
            SimTime(2),
            &[PinDrive {
                pin: "RDQS_t".into(),
                driver: Driver::Controller,
                value: Logic::One
            }],
            &[]
        )
        .is_err()
    );
    b.advance(SimTime(2), &[], &[]).unwrap();
}

#[test]
fn channel_identification_affects_bidirectional_dword_pins_and_keeps_outputs_default() {
    // R.1-31: section 13.5.9 / Table 118, rather than Table 108's
    // unqualified "All TX" description. No full port/channel claim.
    let mut bus = ReadPinBus::new().unwrap();
    for (at, high) in [(0, true), (1, false)] {
        let snapshot = bus
            .advance(
                SimTime(at),
                &[],
                &[ReadPinAction::ChannelIdentification(high)],
            )
            .unwrap();
        // Section 13.5.9 lists RD with the DWORD lanes: this PC's RD0/RD1
        // (RD[3:0] per channel, section 6.7.2) are driven HIGH as well.
        for (prefix, count) in [
            ("DQ", 32),
            ("DBI", 4),
            ("ECC", 2),
            ("SEV", 2),
            ("DPAR", 1),
            ("RD", 2),
        ] {
            assert_eq!(
                snapshot
                    .pins
                    .keys()
                    .filter(|name| name.starts_with(prefix) && !name.starts_with("RDQS"))
                    .count(),
                count
            );
            for (name, pin) in &snapshot.pins {
                if name.starts_with(prefix) && !name.starts_with("RDQS") {
                    assert_eq!(
                        pin.value,
                        if high { Logic::One } else { Logic::Z },
                        "{name}"
                    );
                }
            }
        }
        assert_eq!(snapshot.pins["RDQS_t"].value, Logic::Zero);
        assert_eq!(snapshot.pins["RDQS_c"].value, Logic::One);
        assert_eq!(snapshot.pins["DERR"].value, Logic::Zero);
    }
}
