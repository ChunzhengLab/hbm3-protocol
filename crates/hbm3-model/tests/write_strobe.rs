use hbm3_model::{
    config::Config,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    memory::BurstAddress,
    pins::*,
    types::{SimDuration, SimTime},
    write_strobe::*,
};
const CK: u64 = 1_000_000;
fn config() -> WriteStrobeConfig {
    WriteStrobeConfig {
        ck: SimDuration(CK),
        wl: 4,
        dqss_fs: 0,
        setup: SimDuration(10_000),
        hold: SimDuration(10_000),
        source: "JESD238B.01 Figure 40; synthetic window".into(),
        pulse_width: Default::default(),
        latch: Default::default(),
        lane_offsets: Default::default(),
    }
}
fn dq(value: u32) -> Vec<PinDrive> {
    (0..32)
        .map(|i| PinDrive {
            pin: format!("DQ{i}"),
            driver: Driver::Controller,
            value: if value & (1 << i) != 0 {
                Logic::One
            } else {
                Logic::Zero
            },
        })
        .collect()
}
fn strobe(high: bool) -> Vec<PinDrive> {
    vec![
        PinDrive {
            pin: "WDQS_t".into(),
            driver: Driver::Controller,
            value: if high { Logic::One } else { Logic::Zero },
        },
        PinDrive {
            pin: "WDQS_c".into(),
            driver: Driver::Controller,
            value: if high { Logic::Zero } else { Logic::One },
        },
    ]
}
fn receive(poison: bool) -> Vec<ReceivedWriteBeat> {
    let mut r = WriteStrobeReceiver::new("w".into(), SimTime(12 * CK), config()).unwrap();
    r.advance(SimTime(0), &strobe(false)).unwrap();
    let mut beats = vec![];
    for edge in 0..16u64 {
        let at = 15 * CK + edge * CK / 4;
        if (4..12).contains(&edge) {
            let mut data = dq(100 + (edge - 4) as u32);
            if poison && edge == 4 {
                data[3].value = Logic::X;
            }
            assert!(
                r.advance(SimTime(at - 20_000), &data)
                    .unwrap()
                    .beats
                    .is_empty()
            );
        }
        assert!(
            r.advance(SimTime(at), &strobe(edge % 2 == 0))
                .unwrap()
                .beats
                .is_empty()
        );
        let output = r.advance(SimTime(at + 10_000), &[]).unwrap();
        assert_eq!(output.completed, edge == 15);
        beats.extend(output.beats);
    }
    assert_eq!(r.next_completion(), None);
    beats
}
#[test]
fn two_pulse_preamble_eight_beats_postamble_and_core_write() {
    let beats = receive(false);
    assert_eq!(beats.len(), 8);
    let c: Config = serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    let mut core = Simulator::new(c.validate().unwrap());
    let bank = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    for (at, id, command) in [
        (0, "a", Command::Activate { bank, row: 7 }),
        (12 * CK, "w", Command::Write { bank, column: 3 }),
    ] {
        core.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(at),
            commands: vec![CommandInput {
                id: id.into(),
                command,
            }],
            writes: vec![],
        })
        .unwrap();
    }
    for (i, b) in beats.into_iter().enumerate() {
        assert_eq!(b.at, SimTime(16 * CK + i as u64 * CK / 4));
        assert_eq!(b.input.index, i as u8);
        assert_eq!(b.input.beat.value, 100 + i as u32);
        assert_eq!(b.input.beat.known_mask, u32::MAX);
        core.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: b.at,
            commands: vec![],
            writes: vec![b.input],
        })
        .unwrap();
    }
    core.run_until(SimTime(19 * CK)).unwrap();
    let stored = core.read_memory(BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    });
    for (i, b) in stored.into_iter().enumerate() {
        assert_eq!(b.value, 100 + i as u32);
        assert_eq!(b.known_mask, u32::MAX);
    }
}
#[test]
fn unknown_data_poisons_only_affected_lane_and_keeps_diagnostic() {
    let beats = receive(true);
    assert_eq!(beats[0].input.beat.known_mask, !(1u32 << 3));
    assert!(!beats[0].lane_reports[3].faults.is_empty());
    assert_eq!(beats[1].input.beat.known_mask, u32::MAX);
}
#[test]
fn missing_preamble_or_postamble_is_not_a_successful_short_burst() {
    let mut r = WriteStrobeReceiver::new("w".into(), SimTime(12 * CK), config()).unwrap();
    r.advance(SimTime(0), &strobe(false)).unwrap();
    assert_eq!(r.next_completion(), Some(SimTime(15 * CK)));
    assert!(
        r.advance(SimTime(15 * CK), &[])
            .unwrap_err()
            .contains("missing WDQS")
    );
    assert!(r.stopped());
    let mut r = WriteStrobeReceiver::new("w".into(), SimTime(12 * CK), config()).unwrap();
    r.advance(SimTime(0), &strobe(false)).unwrap();
    for edge in 0..12 {
        let at = 15 * CK + edge * CK / 4;
        r.advance(SimTime(at), &strobe(edge % 2 == 0)).unwrap();
        assert!(!r.advance(SimTime(at + 10_000), &[]).unwrap().completed);
    }
    assert!(
        r.advance(SimTime(18 * CK), &[])
            .unwrap_err()
            .contains("missing WDQS")
    );
}
#[test]
fn dqss_offsets_shift_first_strobe_without_changing_pulse_count() {
    for offset in [-50_000, 50_000] {
        let mut c = config();
        c.dqss_fs = offset;
        let r = WriteStrobeReceiver::new("w".into(), SimTime(12 * CK), c).unwrap();
        assert_eq!(
            r.next_completion(),
            Some(SimTime((15 * CK as i64 + offset) as u64))
        );
    }
    let mut c = config();
    c.dqss_fs = i64::MIN;
    assert!(WriteStrobeReceiver::new("w".into(), SimTime(0), c).is_err());
}

#[test]
fn overlapping_data_and_late_train_append_are_atomic() {
    let mut r = WriteStrobeReceiver::new("a".into(), SimTime(12 * CK), config()).unwrap();
    assert!(
        r.append("b".into(), SimTime(13 * CK))
            .unwrap_err()
            .contains("overlapping WRITE data")
    );
    r.append("b".into(), SimTime(14 * CK)).unwrap();
    assert!(r.append("b".into(), SimTime(16 * CK)).is_err());
    assert_eq!(r.next_completion(), Some(SimTime(15 * CK)));
    r.advance(SimTime(0), &strobe(false)).unwrap();
    r.advance(SimTime(15 * CK), &strobe(true)).unwrap();
    assert!(r.append("old".into(), SimTime(10 * CK)).is_err());
    assert!(!r.stopped());
}
