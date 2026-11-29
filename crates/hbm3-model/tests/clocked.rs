use hbm3_model::{
    act::Catalog,
    act_assembler::ActAssembler,
    clocked::*,
    pins::*,
    types::{Address, SimDuration, SimTime},
};
fn drive(pin: &str, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn ck(high: bool) -> Vec<PinDrive> {
    vec![
        drive("CK_t", if high { Logic::One } else { Logic::Zero }),
        drive("CK_c", if high { Logic::Zero } else { Logic::One }),
    ]
}
fn sampler() -> ClockedSampler {
    let mut definitions = vec![
        ("CK_t".into(), Direction::Input),
        ("CK_c".into(), Direction::Input),
    ];
    definitions.extend((0..10).map(|i| (format!("R{i}"), Direction::Input)));
    ClockedSampler::new(
        PinBus::new(definitions).unwrap(),
        ClockedConfig {
            positive: "CK_t".into(),
            negative: "CK_c".into(),
            lanes: (0..10).map(|i| format!("R{i}")).collect(),
            setup: SimDuration(2),
            hold: SimDuration(2),
            pulse_width: SimDuration(0),
            latch: vec![],
            rule: "synthetic-input-window".into(),
            source: "docs/architecture.md, synthetic fixture".into(),
        },
    )
    .unwrap()
}
fn lanes(bits: [bool; 10]) -> Vec<PinDrive> {
    bits.into_iter()
        .enumerate()
        .map(|(i, b)| drive(&format!("R{i}"), if b { Logic::One } else { Logic::Zero }))
        .collect()
}
fn frames(code: &str, address: Address) -> Vec<SampleFrame> {
    let pins = Catalog::embedded().unwrap().encode(code, address).unwrap();
    let mut sampler = sampler();
    assert!(
        sampler
            .advance(SimTime(0), &ck(false))
            .unwrap()
            .frames
            .is_empty()
    );
    let mut frames = vec![];
    for (i, bits) in pins.into_iter().enumerate() {
        let at = 10 + i as u64 * 10;
        sampler.advance(SimTime(at - 3), &lanes(bits)).unwrap();
        assert!(
            sampler
                .advance(SimTime(at), &ck(i != 1))
                .unwrap()
                .frames
                .is_empty()
        );
        assert_eq!(sampler.next_completion(), Some(SimTime(at + 2)));
        frames.extend(sampler.advance(SimTime(at + 2), &[]).unwrap().frames);
    }
    frames
}
fn address() -> Address {
    Address {
        channel: 0,
        pc: 1,
        sid: 0,
        bank: 9,
        row: 0x1009,
    }
}
#[test]
fn all_density_profiles_sample_three_edges_before_act_is_confirmed() {
    for profile in Catalog::embedded().unwrap().profiles {
        let mut assembler = ActAssembler::new(&profile.density_code, SimDuration(10)).unwrap();
        let frames = frames(&profile.density_code, address());
        assert_eq!(frames.len(), 3);
        for (i, frame) in frames.into_iter().enumerate() {
            let result = assembler.push(frame).unwrap();
            if i != 2 {
                assert!(result.is_none());
            } else {
                let result = result.unwrap();
                assert_eq!(result.address, address());
                assert_eq!(result.start_rise, SimTime(10));
                assert_eq!(result.actual_activation, SimTime(30));
                assert_eq!(result.decode_complete, SimTime(30));
                assert_eq!(result.confirmed_at, SimTime(32));
            }
        }
    }
}
#[test]
fn same_batch_data_and_ck_and_hold_violation_cannot_form_valid_act() {
    let pins = Catalog::embedded()
        .unwrap()
        .encode("0000", address())
        .unwrap();
    for hold_failure in [false, true] {
        let mut s = sampler();
        let mut a = ActAssembler::new("0000", SimDuration(10)).unwrap();
        s.advance(SimTime(0), &ck(false)).unwrap();
        let mut drives = ck(true);
        if hold_failure {
            s.advance(SimTime(7), &lanes(pins[0])).unwrap();
        } else {
            drives.extend(lanes(pins[0]));
        }
        s.advance(SimTime(10), &drives).unwrap();
        if hold_failure {
            s.advance(SimTime(11), &[drive("R0", Logic::X)]).unwrap();
        }
        let frame = s.advance(SimTime(12), &[]).unwrap().frames.remove(0);
        assert!(a.push(frame).unwrap_err().contains("sampling violation"));
    }
}
#[test]
fn invalid_clock_has_no_recovery_edge_and_missing_edge_rejects_act() {
    let mut s = sampler();
    s.advance(SimTime(0), &ck(false)).unwrap();
    assert!(
        s.advance(SimTime(2), &[drive("CK_t", Logic::X)])
            .unwrap()
            .invalid_clock
    );
    assert!(s.advance(SimTime(4), &ck(true)).unwrap().frames.is_empty());
    assert_eq!(s.next_completion(), None);
    let mut fs = frames("0000", address());
    let mut a = ActAssembler::new("0000", SimDuration(10)).unwrap();
    a.push(fs.remove(0)).unwrap();
    assert!(a.push(fs.remove(1)).unwrap_err().contains("missing"));
    let mut a = ActAssembler::new("0000", SimDuration(10)).unwrap();
    let mut fs = frames("0000", address());
    a.push(fs.remove(0)).unwrap();
    a.invalidate_clock();
    assert!(a.push(fs.remove(0)).unwrap().is_none());
}
#[test]
fn invalid_drive_is_atomic_and_lane_order_is_preserved() {
    let mut s = sampler();
    s.advance(SimTime(0), &ck(false)).unwrap();
    s.advance(SimTime(7), &lanes([true; 10])).unwrap();
    let mut invalid = ck(true);
    invalid.push(drive("missing", Logic::One));
    assert!(s.advance(SimTime(10), &invalid).is_err());
    s.advance(SimTime(10), &ck(true)).unwrap();
    let frame = s.advance(SimTime(12), &[]).unwrap().frames.remove(0);
    for (i, lane) in frame.lanes.iter().enumerate() {
        assert_eq!(lane.pin, format!("R{i}"));
        assert_eq!(lane.value, Some(true));
    }
}
