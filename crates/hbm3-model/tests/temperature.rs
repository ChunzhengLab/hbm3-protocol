//! JESD238B.01 §§13.5.12/13.5.17; Tables 4,108,121,126,133.
use hbm3_model::{
    config::Config,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::{Instruction, PortEvent, PortState, SensorReadings, TemperatureReading},
    memory::{Beat, BurstAddress},
    pins::Logic,
    types::SimTime,
};
fn rising(select_wir: bool, capture: bool, shift: bool, input: Logic) -> PortEvent {
    PortEvent::Rising {
        select_wir,
        capture,
        shift,
        input,
    }
}
fn events(wir: u16, unknown_channel: bool) -> Vec<PortEvent> {
    let mut out = vec![rising(true, false, false, Logic::Zero)];
    for bit in 0..13 {
        out.push(rising(
            true,
            false,
            true,
            if unknown_channel && bit >= 8 {
                Logic::X
            } else if wir & (1 << bit) == 0 {
                Logic::Zero
            } else {
                Logic::One
            },
        ));
    }
    out.push(PortEvent::Falling {
        select_wir: true,
        update: true,
    });
    out.push(rising(false, false, false, Logic::Zero));
    out
}
fn apply(port: &mut PortState, event: &PortEvent) {
    let report = port.apply(SimTime(0), "temperature", event).unwrap();
    assert!(!report.destructive);
    assert_eq!(report.functional_reset, None);
    assert!(!report.ac_timing_checked);
}
fn load(port: &mut PortState, wir: u16) {
    for event in events(wir, false) {
        apply(port, &event);
    }
}
fn capture(port: &mut PortState) {
    apply(port, &rising(false, true, false, Logic::X));
}
fn shift(port: &mut PortState, width: usize) -> Vec<Logic> {
    (0..width)
        .map(|_| {
            apply(port, &rising(false, false, true, Logic::One));
            port.serial_out
        })
        .collect()
}
fn bits(code: u64, width: usize) -> Vec<Logic> {
    (0..width)
        .map(|bit| {
            if code & (1 << bit) == 0 {
                Logic::Zero
            } else {
                Logic::One
            }
        })
        .collect()
}
fn reading(celsius: i16) -> Option<TemperatureReading> {
    Some(TemperatureReading {
        celsius,
        valid: true,
    })
}
fn sensors(
    global: Option<TemperatureReading>,
    by_sid: [Option<TemperatureReading>; 4],
) -> PortEvent {
    PortEvent::Sensors {
        readings: SensorReadings { global, by_sid },
    }
}
#[test]
fn global_capture_encoding_update_and_shift_input() {
    // Published Table 121 examples plus both 8-bit encoding endpoints.
    for (celsius, code) in [(-40, 0), (0, 40), (25, 65), (127, 167), (215, 255)] {
        for valid in [false, true] {
            let mut port = PortState::default();
            apply(
                &mut port,
                &sensors(Some(TemperatureReading { celsius, valid }), [None; 4]),
            );
            load(&mut port, 0x1f0f);
            assert_eq!(port.instruction, Instruction::Temperature);
            capture(&mut port);
            // Updating the environmental input after capture cannot change
            // the sample already in the shift stage. UpdateWR is read-only.
            apply(&mut port, &sensors(reading(42), [None; 4]));
            apply(
                &mut port,
                &PortEvent::Falling {
                    select_wir: false,
                    update: true,
                },
            );
            assert_eq!(shift(&mut port, 9), bits((code << 1) | u64::from(valid), 9));
            // Read-only WSI is ignored (§13.3.1); exhausted bits are unknown.
            assert_eq!(shift(&mut port, 9), vec![Logic::X; 9]);
            capture(&mut port);
            assert_eq!(shift(&mut port, 9), bits(165, 9));
            assert_eq!(port.sensors.global, reading(42));
        }
    }
}
#[test]
fn unknown_sensor_and_channel_selection_are_not_fabricated() {
    let mut port = PortState::default();
    for event in events(0x0f, true) {
        apply(&mut port, &event);
    }
    capture(&mut port);
    assert_eq!(shift(&mut port, 9), vec![Logic::X; 9]);
    for channel in [0, 31] {
        load(&mut port, (channel << 8) | 0x15);
        capture(&mut port);
        let out = shift(&mut port, 36);
        assert_eq!(&out[..9], &[Logic::X; 9]);
        assert_eq!(&out[9..], &[Logic::Zero; 27]);
    }
    apply(
        &mut port,
        &sensors(reading(25), [reading(0), None, None, None]),
    );
    load(&mut port, 0x0015);
    capture(&mut port);
    for channel in [1, 15] {
        load(&mut port, (channel << 8) | 0x15);
        let before = port.serial_out;
        capture(&mut port);
        assert_eq!(shift(&mut port, 36), vec![before; 36]);
    }
    // A reserved/unknown selection rejects the WIR update atomically.
    for (wir, unknown) in [(0x1015, false), (0x15, true)] {
        let mut sequence = events(wir, unknown);
        sequence.pop();
        let update = sequence.pop().unwrap();
        for event in sequence {
            apply(&mut port, &event);
        }
        let before = port.clone();
        assert!(port.apply(SimTime(1), "bad", &update).is_err());
        assert_eq!(port, before);
    }
}
#[test]
fn global_and_channel_registers_keep_independent_captured_samples() {
    let mut port = PortState::default();
    apply(
        &mut port,
        &sensors(reading(25), [reading(50), None, None, None]),
    );
    load(&mut port, 0x0f);
    capture(&mut port);
    load(&mut port, 0x15);
    capture(&mut port);
    apply(&mut port, &sensors(None, [None; 4]));
    load(&mut port, 0x0f);
    assert_eq!(shift(&mut port, 9), bits(131, 9));
    // Further shifts cannot make an exhausted read-only register known.
    for _ in 0..9 {
        apply(&mut port, &rising(false, false, true, Logic::X));
    }
    assert_eq!(shift(&mut port, 9), vec![Logic::X; 9]);
    load(&mut port, 0x15);
    let mut expected = bits(181, 9);
    expected.extend([Logic::Zero; 27]);
    assert_eq!(shift(&mut port, 36), expected);
}
#[test]
fn sensor_validation_is_atomic_and_wrapper_reset_preserves_environment() {
    let mut port = PortState::default();
    apply(
        &mut port,
        &sensors(reading(25), [reading(50), None, None, None]),
    );
    for bad in [
        sensors(reading(-41), [None; 4]),
        sensors(reading(216), [None; 4]),
        sensors(reading(i16::MAX), [None; 4]),
        sensors(None, [None, reading(25), None, None]),
    ] {
        let before = port.clone();
        assert!(port.apply(SimTime(0), "bad", &bad).is_err());
        assert_eq!(port, before);
    }
    load(&mut port, 0x15);
    capture(&mut port);
    apply(&mut port, &PortEvent::Reset);
    assert_eq!(port.instruction, Instruction::Bypass);
    apply(&mut port, &PortEvent::ReleaseReset);
    load(&mut port, 0x15);
    capture(&mut port);
    let mut expected = bits(181, 9);
    expected.extend([Logic::Zero; 27]);
    assert_eq!(shift(&mut port, 36), expected);
}
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-mbist.json")).unwrap()
}
fn issue(s: &mut Simulator, at: u64, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("event-{at}"),
            command,
        }],
        writes: vec![],
    })
    .unwrap();
}
fn port_event(s: &mut Simulator, at: u64, event: PortEvent) {
    issue(s, at, Command::TestPort { event });
    s.run_until(SimTime(at)).unwrap();
}
#[test]
fn channel_capture_obeys_all_sixteen_density_geometries() {
    // Table 4: 4/8-high -> SID0/1; 12-high -> SID0/1/2;
    // 16-high -> SID0/1/2/3, across each row-density group.
    for density in 0..16 {
        let mut c = config();
        c.density_code = format!("{density:04b}");
        c.timings.insert(
            hbm3_model::config::Timing::CcdReadSid,
            {
                // Table 93 note 17: tCCDS + 1 nCK.
                let mut p = c.timings[&hbm3_model::config::Timing::CcdShort].clone();
                p.value += 1;
                p
            },
        );
        let mut s = Simulator::new(c.validate().unwrap());
        let count = match density % 4 {
            0 => 1,
            1 => 2,
            2 => 3,
            _ => 4,
        };
        assert_eq!(s.inspect().test_port.supported_sids, (1 << count) - 1);
        let readings = std::array::from_fn(|sid| {
            if sid < count {
                reading((sid as i16) * 25)
            } else {
                None
            }
        });
        port_event(&mut s, 1, sensors(reading(75), readings));
        let mut at = 2;
        for event in events(0x1f15, false) {
            port_event(&mut s, at, event);
            at += 1;
        }
        port_event(&mut s, at, rising(false, true, false, Logic::X));
        at += 1;
        for bit in 0..36 {
            port_event(&mut s, at, rising(false, false, true, Logic::Zero));
            at += 1;
            let sid = bit / 9;
            let code = if sid < count {
                ((40 + sid * 25) << 1) | 1
            } else {
                0
            };
            assert_eq!(
                s.inspect().test_port.serial_out,
                bits(code as u64, 9)[bit % 9],
                "density {density}, bit {bit}"
            );
        }
        assert!(s.inspect().test_port.reset_required.is_none());
    }
}
#[test]
fn mid_write_temperature_capture_and_snapshot_preserve_future_read() {
    let mut s = Simulator::new(config().validate().unwrap());
    let bank = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    issue(&mut s, 0, Command::Activate { bank, row: 7 });
    issue(&mut s, 12_000_000, Command::Write { bank, column: 3 });
    for index in 0..8 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(16_000_000 + u64::from(index) * 250_000),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: "event-12000000".into(),
                index,
                beat: Beat {
                    value: 100 + u32::from(index),
                    known_mask: u32::MAX,
                    ..Default::default()
                }, raw: None,
            }],
        })
        .unwrap();
    }
    issue(&mut s, 30_000_000, Command::Read { bank, column: 3 });
    s.run_until(SimTime(16_000_000)).unwrap();
    let mut at = 16_000_001;
    port_event(
        &mut s,
        at,
        sensors(reading(25), [reading(50), None, None, None]),
    );
    at += 1;
    for event in events(0x0f, false) {
        port_event(&mut s, at, event);
        at += 1;
    }
    port_event(&mut s, at, rising(false, true, false, Logic::X));
    at += 1;
    let mut output = vec![];
    for _ in 0..4 {
        port_event(&mut s, at, rising(false, false, true, Logic::Zero));
        at += 1;
        output.push(s.inspect().test_port.serial_out);
    }
    let snapshot = s.snapshot_bytes("temperature").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&snapshot, "temperature").unwrap();
    for bit in 4..9 {
        for core in [&mut s, &mut restored] {
            port_event(core, at, rising(false, false, true, Logic::Zero));
            assert_eq!(core.inspect().test_port.serial_out, bits(131, 9)[bit]);
        }
        output.push(s.inspect().test_port.serial_out);
        at += 1;
    }
    assert_eq!(output, bits(131, 9));
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(40_000_000)).unwrap();
        let address = BurstAddress {
            channel: 0,
            pc: 0,
            sid: 0,
            bank: 0,
            row: 7,
            column: 3,
        };
        assert_eq!(
            core.read_memory(address),
            std::array::from_fn(|i| Beat {
                value: 100 + i as u32,
                known_mask: u32::MAX,
                ..Default::default()
            })
        );
        let observations = core.drain_observations();
        let reads: Vec<_> = observations
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(reads.len(), 8);
        for (index, read) in reads.iter().enumerate() {
            assert_eq!(
                read.beat,
                Some(Beat {
                    value: 100 + index as u32,
                    known_mask: u32::MAX,
                    ..Default::default()
                })
            );
        }
        assert!(core.inspect().test_port.reset_required.is_none());
    }
    assert_eq!(
        s.snapshot_bytes("temperature").unwrap(),
        restored.snapshot_bytes("temperature").unwrap()
    );
}
