use hbm3_model::{
    pins::*,
    read_strobe::*,
    types::{SimDuration, SimTime},
};
fn config() -> ReadStrobeConfig {
    ReadStrobeConfig {
        ck: SimDuration(100),
        rl: 6,
        dqss_fs: 0,
        output_delay: SimDuration(300),
        data_skew: SimDuration(2),
        release_delay: SimDuration(5),
        classes: vec![],
        parity_window: None,
    }
}
fn wdqs(high: bool) -> Vec<PinDrive> {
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
#[test]
fn read_outputs_follow_wdqs_with_multicycle_delay_and_third_rdqs_rise() {
    let mut r = ReadStrobeReceiver::new(SimTime(0), config()).unwrap();
    r.advance(SimTime(0), &wdqs(false)).unwrap();
    let mut events = vec![];
    for i in 0..20 {
        let b = r.advance(SimTime(400 + i * 25), &wdqs(i % 2 == 0)).unwrap();
        assert!(!b.completed);
        events.extend(b.events);
    }
    let b = r.advance(SimTime(1175), &[]).unwrap();
    assert!(b.completed);
    events.extend(b.events);
    let rdqs: Vec<_> = events
        .iter()
        .filter(|e| matches!(e.output, ReadOutput::Rdqs(_)))
        .collect();
    assert_eq!(rdqs.len(), 16);
    assert_eq!(rdqs[0].at, SimTime(800));
    assert_eq!(rdqs[4].at, SimTime(900));
    let data: Vec<_> = events
        .iter()
        .filter(|e| matches!(e.output, ReadOutput::Data(_)))
        .collect();
    assert_eq!(data.len(), 8);
    for (i, e) in data.into_iter().enumerate() {
        assert_eq!(e.at, SimTime(902 + i as u64 * 25));
        assert_eq!(e.output, ReadOutput::Data(i as u8));
    }
    assert!(events.contains(&ReadOutputEvent {
        transfer: None,
        at: SimTime(800),
        output: ReadOutput::PreconditionOdd
    }));
    assert!(events.contains(&ReadOutputEvent {
        transfer: None,
        at: SimTime(850),
        output: ReadOutput::PreconditionEven
    }));
    assert!(events.contains(&ReadOutputEvent {
        transfer: None,
        at: SimTime(1105),
        output: ReadOutput::Release
    }));
    assert_eq!(r.next_completion(), None);
}
#[test]
fn no_wdqs_no_read_output_and_missing_postamble_rejects() {
    let mut r = ReadStrobeReceiver::new(SimTime(0), config()).unwrap();
    assert!(
        r.advance(SimTime(0), &wdqs(false))
            .unwrap()
            .events
            .is_empty()
    );
    assert_eq!(r.next_completion(), Some(SimTime(400)));
    assert!(
        r.advance(SimTime(400), &[])
            .unwrap_err()
            .contains("missing READ WDQS")
    );
    let mut r = ReadStrobeReceiver::new(SimTime(0), config()).unwrap();
    r.advance(SimTime(0), &wdqs(false)).unwrap();
    for i in 0..16 {
        r.advance(SimTime(400 + i * 25), &wdqs(i % 2 == 0)).unwrap();
    }
    assert!(r.advance(SimTime(800), &[]).is_err());
}
#[test]
fn read_contract_rejects_overflow_and_excessive_skew() {
    let mut c = config();
    c.data_skew = SimDuration(25);
    assert!(ReadStrobeReceiver::new(SimTime(0), c).is_err());
    assert!(ReadStrobeReceiver::new(SimTime(u64::MAX), config()).is_err());
}

#[test]
fn seamless_reads_share_edges_suppress_midburst_predrive_and_release() {
    let mut r = ReadStrobeReceiver::named("first".into(), SimTime(0), config()).unwrap();
    assert!(r.append("overlap".into(), SimTime(100)).is_err());
    r.append("second".into(), SimTime(200)).unwrap();
    assert!(r.append("second".into(), SimTime(400)).is_err());
    r.advance(SimTime(0), &wdqs(false)).unwrap();
    let mut events = Vec::new();
    for i in 0..28 {
        events.extend(
            r.advance(SimTime(400 + i * 25), &wdqs(i % 2 == 0))
                .unwrap()
                .events,
        );
    }
    let output = r.advance(SimTime(1375), &[]).unwrap();
    assert!(output.completed);
    events.extend(output.events);
    assert_eq!(
        events
            .iter()
            .filter(|e| matches!(e.output, ReadOutput::Rdqs(_)))
            .count(),
        24
    );
    assert_eq!(
        events
            .iter()
            .filter(|e| matches!(
                e.output,
                ReadOutput::PreconditionOdd | ReadOutput::PreconditionEven
            ))
            .count(),
        2
    );
    let releases: Vec<_> = events
        .iter()
        .filter(|e| e.output == ReadOutput::Release)
        .collect();
    assert_eq!(releases.len(), 1);
    assert_eq!(releases[0].at, SimTime(1305));
    let data: Vec<_> = events
        .iter()
        .filter(|e| matches!(e.output, ReadOutput::Data(_)))
        .collect();
    assert_eq!(data.len(), 16);
    for (i, event) in data.into_iter().enumerate() {
        assert_eq!(event.at, SimTime(902 + i as u64 * 25));
        assert_eq!(event.output, ReadOutput::Data((i % 8) as u8));
        assert_eq!(
            event.transfer.as_deref(),
            Some(if i < 8 { "first" } else { "second" })
        );
    }
}
