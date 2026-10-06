use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    memory::BurstAddress,
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use serde::Deserialize;

#[derive(Deserialize)]
struct Batch {
    at: SimTime,
    drives: Vec<PinDrive>,
}

fn input(patterns: [u8; 2], invert: bool) -> Vec<Batch> {
    let mut batches: Vec<Batch> = include_str!("../../../scenarios/pin-rw.jsonl")
        .lines()
        .skip(1)
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    for batch in &mut batches {
        for drive in &mut batch.drives {
            if let Some(lane) = drive
                .pin
                .strip_prefix("DQ")
                .and_then(|n| n.parse::<usize>().ok())
                && invert
                && patterns[lane / 32] & (1 << (lane % 32 / 8)) != 0
            {
                drive.value = match drive.value {
                    Logic::Zero => Logic::One,
                    Logic::One => Logic::Zero,
                    other => other,
                };
            }
        }
    }
    batches[0].drives.extend((0..8).map(|byte| PinDrive {
        pin: format!("DBI{byte}"),
        driver: Driver::Controller,
        value: if patterns[byte / 4] & (1 << (byte % 4)) != 0 {
            Logic::One
        } else {
            Logic::Zero
        },
    }));
    batches
}
fn config(enabled: bool) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-write-dbi.json")).unwrap();
    if !enabled {
        c.features.retain(|f| f != "write_dbi");
    }
    c
}
fn session(enabled: bool) -> ActPinSession {
    ActPinSession::with_data_strobes(
        config(enabled).validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "JESD238B.01 6.2.1/Table 12; synthetic DBI windows".into(),
    )
    .unwrap()
}
fn run(s: &mut ActPinSession, batches: Vec<Batch>) -> Result<(), String> {
    for batch in batches {
        while let Some(at) = s.next_completion().filter(|at| *at < batch.at) {
            s.advance(at, &[])?;
        }
        s.advance(batch.at, &batch.drives)?;
    }
    Ok(())
}
fn address(pc: u8) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    }
}

#[test]
fn all_byte_inversion_patterns_write_and_read_back_on_both_pcs() {
    for pattern in 0..16 {
        let mut s = session(true);
        assert_eq!(s.mode_register(0).unwrap(), Some(6));
        run(&mut s, input([pattern, pattern ^ 15], true)).unwrap();
        for pc in 0..2 {
            for (index, beat) in s.read_memory(address(pc)).iter().enumerate() {
                assert_eq!(beat.value, 100 * (u32::from(pc) + 1) + index as u32);
                assert_eq!(beat.known_mask, u32::MAX);
            }
        }
        let plans = s.inspect_core().operations;
        let reads: Vec<_> = s
            .drain_observations()
            .into_iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(reads.len(), 16);
        for read in reads {
            let pc = plans.iter().find(|p| p.id == read.id).unwrap().address.pc;
            assert_eq!(
                read.beat.unwrap().value,
                100 * (u32::from(pc) + 1) + u32::from(read.index.unwrap())
            );
        }
    }
}

#[test]
fn disabled_write_dbi_ignores_unknown_and_switching_dbi_inputs() {
    let mut s = session(false);
    let mut batches = input([15, 15], false);
    for batch in &mut batches {
        if batch.at.0 == 0 {
            for d in &mut batch.drives {
                if d.pin.starts_with("DBI") {
                    d.value = Logic::X;
                }
            }
        }
    }
    run(&mut s, batches).unwrap();
    for pc in 0..2 {
        assert!(
            s.read_memory(address(pc))
                .iter()
                .all(|b| b.known_mask == u32::MAX)
        );
    }
}

#[test]
fn unknown_dbi_affects_only_its_byte_and_preserves_sampling_cause() {
    let mut s = session(true);
    let mut batches = input([0, 0], false);
    for drive in &mut batches[0].drives {
        if drive.pin == "DBI2" {
            drive.value = Logic::X;
        }
    }
    run(&mut s, batches).unwrap();
    for (beat, evidence) in s
        .read_memory(address(0))
        .iter()
        .zip(s.read_memory_evidence(address(0)))
    {
        assert_eq!(beat.known_mask, !0x00ff0000);
        assert!(evidence.unknown.iter().any(|u| u.mask == 0x00ff0000 && matches!(&u.cause, hbm3_model::data_trust::UnknownCause::Sampling(r) if r.pin == "DBI2")));
    }
    assert!(
        s.read_memory(address(1))
            .iter()
            .all(|b| b.known_mask == u32::MAX)
    );
}

#[test]
fn write_dbi_mode_register_can_toggle_independently_of_read_dbi() {
    use hbm3_model::registers::ModeRegisters;
    let c = config(true).validate().unwrap();
    let mut registers = ModeRegisters::preinitialized(&c);
    registers.write(0, 4, &c).unwrap();
    assert_eq!(registers.read(0).unwrap(), Some(4));
    registers.write(0, 6, &c).unwrap();
    assert_eq!(registers.read(0).unwrap(), Some(6));
    assert!(registers.write(0, 7, &c).is_err());
    assert!(
        registers
            .write(0, 6, &config(false).validate().unwrap())
            .is_err()
    );
}

#[test]
fn pin_mrs_switches_write_dbi_before_the_transfer() {
    use std::collections::BTreeMap;
    for enabled in [false, true] {
        let mut s = session(true);
        let mut batches = input([15, 15], enabled);
        let mut events: BTreeMap<u64, Vec<PinDrive>> = BTreeMap::new();
        let mut initial = batches.remove(0).drives;
        initial.extend((0..10).map(|i| PinDrive {
            pin: format!("R{i}"),
            driver: Driver::Controller,
            value: Logic::One,
        }));
        initial.extend((0..8).map(|i| PinDrive {
            pin: format!("C{i}"),
            driver: Driver::Controller,
            value: Logic::One,
        }));
        events.insert(0, initial);
        // Table 37 MRS encoding: MR0 value 4/6 controls OP1 independently.
        let value = if enabled { 6u8 } else { 4u8 };
        let first = [false; 8];
        let second = [
            false,
            false,
            false,
            value & 1 != 0,
            value & 2 != 0,
            value & 4 != 0,
            false,
            false,
        ];
        for half in 1..=21u64 {
            let at = half * 500_000;
            let bits = match half {
                2 => first,
                3 => second,
                _ => [true; 8],
            };
            events
                .entry(at - 20_000)
                .or_default()
                .extend(bits.into_iter().enumerate().map(|(i, value)| PinDrive {
                    pin: format!("C{i}"),
                    driver: Driver::Controller,
                    value: if value { Logic::One } else { Logic::Zero },
                }));
            events.entry(at).or_default().extend([
                PinDrive {
                    pin: "CK_t".into(),
                    driver: Driver::Controller,
                    value: if half % 2 == 0 {
                        Logic::One
                    } else {
                        Logic::Zero
                    },
                },
                PinDrive {
                    pin: "CK_c".into(),
                    driver: Driver::Controller,
                    value: if half % 2 == 0 {
                        Logic::Zero
                    } else {
                        Logic::One
                    },
                },
            ]);
            events.entry(at + 10_000).or_default();
        }
        for batch in batches {
            events
                .entry(batch.at.0 + 10_000_000)
                .or_default()
                .extend(batch.drives);
        }
        run(
            &mut s,
            events
                .into_iter()
                .map(|(at, drives)| Batch {
                    at: SimTime(at),
                    drives,
                })
                .collect(),
        )
        .unwrap();
        assert_eq!(s.mode_register(0).unwrap(), Some(value));
        for pc in 0..2 {
            assert_eq!(
                s.read_memory(address(pc))[0].value,
                100 * (u32::from(pc) + 1)
            );
        }
    }
}

#[test]
fn dbi_setup_and_hold_faults_preserve_the_other_three_bytes() {
    use std::collections::BTreeMap;
    for delta in [-5_000i64, 5_000] {
        let mut s = session(true);
        let batches = input([0, 0], false);
        let sample = batches
            .iter()
            .find(|b| {
                b.drives
                    .iter()
                    .any(|d| d.pin == "DQ0" && matches!(d.value, Logic::Zero | Logic::One))
            })
            .unwrap()
            .at
            .0
            + 20_000
            // The beat latches tWDQS2DQ_I (synthetic 150 ps) after its WDQS
            // edge; tDIVW is centred on the latch (Table 92).
            + 150_000;
        let mut events: BTreeMap<u64, Vec<PinDrive>> =
            batches.into_iter().map(|b| (b.at.0, b.drives)).collect();
        events
            .entry(sample.checked_add_signed(delta).unwrap())
            .or_default()
            .push(PinDrive {
                pin: "DBI1".into(),
                driver: Driver::Controller,
                value: Logic::One,
            });
        assert!(
            run(
                &mut s,
                events
                    .into_iter()
                    .map(|(at, drives)| Batch {
                        at: SimTime(at),
                        drives
                    })
                    .collect()
            )
            .is_err()
        );
        let beat = s.read_memory(address(0))[0];
        assert_eq!(beat.known_mask, !0x0000ff00);
        assert_eq!(beat.value & beat.known_mask, 100 & beat.known_mask);
        let evidence = &s.read_memory_evidence(address(0))[0];
        assert!(
            evidence
                .protocol_failures
                .iter()
                .any(|f| f.sampling.iter().any(|r| r.pin == "DBI1"))
        );
    }
}
