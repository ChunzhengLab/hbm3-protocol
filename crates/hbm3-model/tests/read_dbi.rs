use hbm3_model::{
    memory::Beat,
    pins::Logic,
    read_pins::{ReadPinAction, ReadPinBus},
    types::SimTime,
};
fn byte(bus: &ReadPinBus, byte: usize) -> u8 {
    (0..8).fold(0, |value, bit| {
        value
            | (u8::from(
                bus.inspect(&format!("DQ{}", byte * 8 + bit))
                    .unwrap()
                    .value
                    .known()
                    .unwrap(),
            ) << bit)
    })
}
fn data(value: u32) -> ReadPinAction {
    ReadPinAction::Data(Beat {
        value,
        known_mask: u32::MAX,
        ..Default::default()
    })
}

#[test]
fn table29_all_transition_counts_and_both_previous_dbi_states() {
    for previous_high in [false, true] {
        for count in 0..=8 {
            let mut bus = ReadPinBus::new().unwrap();
            bus.advance(SimTime(0), &[], &[ReadPinAction::ReadDbi(true)])
                .unwrap();
            if previous_high {
                // Eight transitions from zero: FF encodes as 00 with DBI HIGH.
                bus.advance(SimTime(1), &[], &[data(0xff)]).unwrap();
            }
            let logical = ((1u16 << count) - 1) as u8;
            bus.advance(SimTime(2), &[], &[data(u32::from(logical))])
                .unwrap();
            let invert = count > 4 || (count == 4 && previous_high);
            assert_eq!(
                bus.inspect("DBI0").unwrap().value,
                if invert { Logic::One } else { Logic::Zero }
            );
            assert_eq!(byte(&bus, 0), if invert { !logical } else { logical });
            assert_eq!(byte(&bus, 1), 0);
            assert_eq!(bus.inspect("DBI1").unwrap().value, Logic::Zero);
        }
    }
}

#[test]
fn release_preserves_encoded_seed_and_reset_clears_dq_and_dbi_history() {
    let mut bus = ReadPinBus::new().unwrap();
    bus.advance(SimTime(0), &[], &[ReadPinAction::ReadDbi(true), data(0xff)])
        .unwrap();
    bus.advance(SimTime(1), &[], &[ReadPinAction::Release])
        .unwrap();
    assert_eq!(bus.inspect("DBI0").unwrap().value, Logic::Z);
    bus.advance(SimTime(2), &[], &[ReadPinAction::PreconditionOdd])
        .unwrap();
    assert_eq!(bus.inspect("DBI0").unwrap().value, Logic::Z);
    bus.advance(SimTime(3), &[], &[ReadPinAction::PreconditionEven])
        .unwrap();
    assert_eq!(bus.inspect("DBI0").unwrap().value, Logic::One);
    assert_eq!(byte(&bus, 0), 0);
    bus.advance(SimTime(4), &[], &[data(0x0f)]).unwrap();
    assert_eq!(byte(&bus, 0), 0xf0); // Four transitions, previous DBI HIGH.
    bus.advance(
        SimTime(5),
        &[],
        &[ReadPinAction::Release, ReadPinAction::ResetHistory],
    )
    .unwrap();
    bus.advance(
        SimTime(6),
        &[],
        &[ReadPinAction::PreconditionEven, data(0x0f)],
    )
    .unwrap();
    assert_eq!(byte(&bus, 0), 0x0f);
    assert_eq!(bus.inspect("DBI0").unwrap().value, Logic::Zero);
}

#[test]
fn unknown_byte_never_invents_a_dbi_choice_and_disabled_outputs_are_high_z() {
    let mut bus = ReadPinBus::new().unwrap();
    bus.advance(
        SimTime(0),
        &[],
        &[
            ReadPinAction::ReadDbi(true),
            ReadPinAction::Data(Beat {
                value: 0,
                known_mask: !0xff,
                ..Default::default()
            }),
        ],
    )
    .unwrap();
    assert_eq!(bus.inspect("DBI0").unwrap().value, Logic::X);
    assert!((0..8).all(|i| bus.inspect(&format!("DQ{i}")).unwrap().value == Logic::X));
    assert_eq!(bus.inspect("DBI1").unwrap().value, Logic::Zero);
    bus.advance(
        SimTime(1),
        &[],
        &[ReadPinAction::ReadDbi(false), data(u32::MAX)],
    )
    .unwrap();
    assert!((0..4).all(|i| bus.inspect(&format!("DBI{i}")).unwrap().value == Logic::Z));
    assert_eq!(byte(&bus, 0), 0xff);
}

#[test]
fn pin_write_dbi_to_read_dbi_reconstructs_stored_data_and_restores_active_windows() {
    use hbm3_model::{
        act_pin_session::ActPinSession, config::Config, pins::PinDrive, types::SimDuration,
    };
    use serde::Deserialize;
    #[derive(Deserialize)]
    struct Batch {
        at: SimTime,
        drives: Vec<PinDrive>,
    }
    let config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-dbi.json")).unwrap();
    let mut session = ActPinSession::with_data_strobes(
        config.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "JESD238B.01 6.2.1; synthetic DBI windows".into(),
    )
    .unwrap();
    assert_eq!(session.mode_register(0).unwrap(), Some(7));
    let mut encoded_beats = 0;
    let mut logical_beats = 0;
    let mut restored_window = false;
    for line in include_str!("../../../scenarios/pin-dbi-rw.jsonl")
        .lines()
        .skip(1)
    {
        let batch: Batch = serde_json::from_str(line).unwrap();
        while let Some(at) = session.next_completion().filter(|at| *at < batch.at) {
            session.advance(at, &[]).unwrap();
        }
        session.advance(batch.at, &batch.drives).unwrap();
        if !restored_window
            && session
                .inspect_core()
                .physical_samples
                .iter()
                .any(|s| s.state == hbm3_model::contracts::PhysicalSampleState::Holding)
        {
            let bytes = session.snapshot_bytes("dbi-active").unwrap();
            session = ActPinSession::from_snapshot_bytes(&bytes, "dbi-active").unwrap();
            restored_window = true;
        }
        for observation in session.drain_observations() {
            if observation.kind == "ReadBeatProduced" {
                assert_eq!(observation.beat.unwrap().value, u32::MAX);
                logical_beats += 1;
            }
        }
        for (_, pins) in session.drain_read_pins() {
            if (0..4).all(|i| pins.pins[&format!("DBI{i}")].value == Logic::One) {
                assert!((0..32).all(|i| pins.pins[&format!("DQ{i}")].value == Logic::Zero));
                assert!((0..4).all(|i| !pins.pins[&format!("DBI{i}")].contention));
                encoded_beats += 1;
            }
        }
    }
    assert!(restored_window);
    assert_eq!(logical_beats, 16);
    assert!(encoded_beats >= 16);
}
