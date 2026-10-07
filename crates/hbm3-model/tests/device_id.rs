//! Original Table 120 field positions, Table 108 selection, Table 133 retention.
use hbm3_model::{
    config::{Config, Timing},
    device::{Command, CommandInput, InputBatch, Simulator},
    ieee1500::{Instruction, PortEvent},
    pins::Logic,
    types::SimTime,
};
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-device-id.json")).unwrap()
}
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
fn event(s: &mut Simulator, at: &mut u64, event: PortEvent) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(*at),
        commands: vec![CommandInput {
            id: format!("port-{at}"),
            command: Command::TestPort { event },
        }],
        writes: vec![],
    })
    .unwrap();
    s.run_until(SimTime(*at)).unwrap();
    *at += 1;
}
fn load(s: &mut Simulator, at: &mut u64, wir: u16) {
    for e in events(wir, false) {
        event(s, at, e);
    }
}
fn shift(s: &mut Simulator, at: &mut u64, n: usize, input: Logic) -> Vec<Logic> {
    (0..n)
        .map(|_| {
            event(s, at, rising(false, false, true, input));
            s.inspect().test_port.serial_out
        })
        .collect()
}
fn integer(bits: &[Logic]) -> u64 {
    bits.iter()
        .enumerate()
        .fold(0, |value, (bit, logic)| match logic {
            Logic::Zero => value,
            Logic::One => value | (1 << bit),
            _ => panic!("unknown bit {bit}"),
        })
}
#[test]
fn declared_identity_has_exact_table_120_layout_and_read_only_update() {
    let mut s = Simulator::new(config().validate().unwrap());
    let mut at = 1;
    load(&mut s, &mut at, 0x1f0e);
    assert_eq!(
        s.inspect().test_port.instruction,
        Instruction::DeviceId { channel_select: 31 }
    );
    event(&mut s, &mut at, rising(false, true, false, Logic::X));
    let out = shift(&mut s, &mut at, 160, Logic::One);
    assert_eq!(integer(&out[0..8]), 165);
    assert_eq!(integer(&out[8..24]), 1);
    assert_eq!(integer(&out[24..28]), 0);
    assert_eq!(integer(&out[28..32]), 6);
    assert_eq!(integer(&out[32..96]), 0x0123456789abcdef);
    assert_eq!(integer(&out[96..104]), 52);
    assert_eq!(integer(&out[104..112]), 4);
    assert_eq!(integer(&out[112..114]), 3);
    // Independently spelled Table 120 codes, default / A / B / C.
    for (range, imt, mmt, dec) in [
        (114..117, 0, 0, 0),
        (120..123, 1, 1, 1),
        (126..129, 2, 2, 0),
        (132..135, 3, 3, 1),
    ] {
        let start = range.start;
        assert_eq!(integer(&out[range]), imt);
        assert_eq!(integer(&out[start + 3..start + 5]), mmt);
        assert_eq!(integer(&out[start + 5..start + 6]), dec);
    }
    assert_eq!(integer(&out[138..153]), 5);
    assert_eq!(out[153], Logic::Zero);
    assert_eq!(out[154], Logic::One);
    assert_eq!(&out[155..160], &[Logic::Zero; 5]);
    event(
        &mut s,
        &mut at,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
    // §13.3.1: read-only WDR ignores WSI. Once exhausted, the
    // shift-stage contents are unknown; Update does not recapture them.
    assert_eq!(shift(&mut s, &mut at, 160, Logic::X), vec![Logic::X; 160]);
    event(&mut s, &mut at, rising(false, true, false, Logic::Zero));
    assert_eq!(shift(&mut s, &mut at, 160, Logic::Zero), out);
    event(&mut s, &mut at, PortEvent::Reset);
    event(&mut s, &mut at, PortEvent::ReleaseReset);
    load(&mut s, &mut at, 14);
    event(&mut s, &mut at, rising(false, true, false, Logic::Zero));
    assert_eq!(shift(&mut s, &mut at, 160, Logic::Zero), out);
    assert!(s.inspect().test_port.reset_required.is_none());
}
#[test]
fn geometry_and_reserved_defaults_are_known_without_inventing_vendor_fields() {
    for density in 0..16 {
        let mut c = config();
        c.device_identity = None;
        c.density_code = format!("{density:04b}");
        c.timings
            .insert(Timing::CcdReadSid, {
                // Table 93 note 17: tCCDS + 1 nCK.
                let mut p = c.timings[&Timing::CcdShort].clone();
                p.value += 1;
                p
            });
        let mut s = Simulator::new(c.validate().unwrap());
        let mut at = 1;
        load(&mut s, &mut at, 14);
        event(&mut s, &mut at, rising(false, true, false, Logic::Zero));
        let out = shift(&mut s, &mut at, 160, Logic::X);
        assert_eq!(integer(&out[8..24]), 1);
        assert_eq!(integer(&out[24..28]), density);
        assert_eq!(out[153], Logic::Zero);
        assert_eq!(&out[155..160], &[Logic::Zero; 5]);
        for bit in (0..8).chain(28..153).chain([154]) {
            assert_eq!(out[bit], Logic::X, "bit {bit}");
        }
    }
}
#[test]
fn channel_selection_isolated_and_indeterminate_updates_are_atomic() {
    for channel in [1, 15] {
        let mut s = Simulator::new(config().validate().unwrap());
        let mut at = 1;
        load(&mut s, &mut at, (channel << 8) | 14);
        let before = s.inspect().test_port.clone();
        event(&mut s, &mut at, rising(false, true, false, Logic::Zero));
        event(&mut s, &mut at, rising(false, false, true, Logic::Zero));
        event(
            &mut s,
            &mut at,
            PortEvent::Falling {
                select_wir: false,
                update: true,
            },
        );
        assert_eq!(s.inspect().test_port, before);
    }
    for (wir, unknown) in [(0x100e, false), (14, true)] {
        let mut port = hbm3_model::ieee1500::PortState::default();
        let mut e = events(wir, unknown);
        e.pop();
        let update = e.pop().unwrap();
        for event in e {
            port.apply(SimTime(0), "shift", &event).unwrap();
        }
        let before = port.clone();
        assert!(port.apply(SimTime(1), "update", &update).is_err());
        assert_eq!(port, before);
    }
}
#[test]
fn declared_fields_reject_reserved_encodings_and_missing_sources() {
    for manufacturer in [0, 2, 5, 7, 11, 13, 16, 255] {
        let mut c = config();
        c.device_identity.as_mut().unwrap().manufacturer_id = Some(manufacturer);
        assert!(c.validate().unwrap_err().contains("manufacturer"));
    }
    for year in [0, 2019, 2276, u16::MAX] {
        let mut c = config();
        c.device_identity.as_mut().unwrap().manufacturing_year = Some(year);
        assert!(c.validate().is_err());
    }
    for initial in [0, 31, 33, 79, 81, 88, 255] {
        let mut c = config();
        c.device_identity.as_mut().unwrap().rfm_levels[0]
            .as_mut()
            .unwrap()
            .initial_threshold = initial;
        assert!(c.validate().is_err());
    }
    for maximum in [0, 2, 7, 255] {
        let mut c = config();
        c.device_identity.as_mut().unwrap().rfm_levels[0]
            .as_mut()
            .unwrap()
            .maximum_multiplier = maximum;
        assert!(c.validate().is_err());
    }
    let mut c = config();
    c.device_identity.as_mut().unwrap().ppr_ignored_row_bits = Some(0x8000);
    assert!(c.validate().is_err());
    let mut c = config();
    c.device_identity.as_mut().unwrap().evidence.locator.clear();
    assert!(c.validate().unwrap_err().contains("evidence"));
    for initial in (32..=80).step_by(8) {
        for maximum in 3..=6 {
            for half in [false, true] {
                let mut c = config();
                let p = c.device_identity.as_mut().unwrap().rfm_levels[0]
                    .as_mut()
                    .unwrap();
                p.initial_threshold = initial;
                p.maximum_multiplier = maximum;
                p.decrement_half = half;
                let mut s = Simulator::new(c.validate().unwrap());
                let mut at = 1;
                load(&mut s, &mut at, 14);
                event(&mut s, &mut at, rising(false, true, false, Logic::Zero));
                let out = shift(&mut s, &mut at, 160, Logic::Zero);
                assert_eq!(integer(&out[114..117]), u64::from((initial - 32) / 8));
                assert_eq!(integer(&out[117..119]), u64::from(maximum - 3));
                assert_eq!(out[119], if half { Logic::One } else { Logic::Zero });
            }
        }
    }
}
#[test]
fn capture_during_write_and_mid_register_snapshot_preserve_mission_data() {
    let batches: Vec<InputBatch> = include_str!("../../../scenarios/device-id-rw.jsonl")
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let mut s = Simulator::new(config().validate().unwrap());
    for batch in batches {
        s.enqueue_batch(batch).unwrap();
    }
    let at = SimTime(16_000_100);
    s.run_until(at).unwrap();
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("device-id").unwrap(), "device-id")
            .unwrap();
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(40_000_000)).unwrap();
        let observations = core.drain_observations();
        let reads: Vec<_> = observations
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(reads.len(), 8);
        for (i, r) in reads.iter().enumerate() {
            assert_eq!(r.beat.unwrap().value, 100 + i as u32);
            assert_eq!(r.beat.unwrap().known_mask, u32::MAX);
        }
        assert!(core.inspect().test_port.reset_required.is_none());
    }
    assert_eq!(
        s.snapshot_bytes("device-id").unwrap(),
        restored.snapshot_bytes("device-id").unwrap()
    );
}
#[test]
fn a_lone_channel_reports_only_itself_available() {
    // Table 120 CHANNEL_AVAILABLE is topology: a single channel f (5)
    // outside a stack has only bit 8+5 set.
    let mut s = Simulator::with_channel(config().validate().unwrap(), 5);
    let mut at = 1;
    load(&mut s, &mut at, (5 << 8) | 14);
    event(&mut s, &mut at, rising(false, true, false, Logic::Zero));
    let out = shift(&mut s, &mut at, 24, Logic::X);
    assert_eq!(integer(&out[8..24]), 1 << 5);
}
