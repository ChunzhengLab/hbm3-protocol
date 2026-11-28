//! Table 92 command/address input timings (REF:10169–10201) as profile
//! parameters of the pin path: tIS/tIH bound each CA sample and tCIPW the
//! narrowest CA level. Values are synthetic. The pin file header or the
//! constructor may restate tIS/tIH but never override them.
use hbm3_model::{act_pin_session::ActPinSession, config::Config, types::SimDuration};
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap()
}
fn session(c: Config, setup: u64, hold: u64) -> Result<ActPinSession, String> {
    ActPinSession::with_columns(
        c.validate()?,
        SimDuration(setup),
        SimDuration(hold),
        "synthetic".into(),
    )
}

#[test]
fn the_profile_is_the_source_of_ca_input_timing() {
    assert!(session(config(), 10_000, 10_000).is_ok());
    // A restated window must agree with the profile.
    for (setup, hold) in [(10_001, 10_000), (10_000, 9_999)] {
        let err = session(config(), setup, hold).err().unwrap();
        assert!(err.contains("Table 92"), "{err}");
    }
    // Without ca_input no pin session certifies CA input.
    let mut c = config();
    c.ca_input = None;
    let err = session(c, 10_000, 10_000).err().unwrap();
    assert!(err.contains("ca_input"), "{err}");
}

#[test]
fn ca_input_values_are_validated_against_the_ck_grid() {
    // tIS + max(tIH, tCIPW - tIS) must leave the next edge's window free
    // (an implementation limit of the half-CK DDR sampler). 1 ns CK.
    for (setup, hold, width, ok) in [
        (10_000, 10_000, 20_000, true),
        (100_000, 399_999, 100_000, true),
        (100_000, 400_000, 100_000, false),
        (100_000, 10_000, 499_999, true),
        (100_000, 10_000, 500_000, false),
        (0, 10_000, 20_000, false),
    ] {
        let mut c = config();
        let ca = c.ca_input.as_mut().unwrap();
        ca.setup.value = setup;
        ca.hold.value = hold;
        ca.pulse_width.value = width;
        assert_eq!(c.validate().is_ok(), ok, "{setup}/{hold}/{width}");
    }
    // A per-period entry must name a declared clock epoch period.
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-clock-epoch.json")).unwrap();
    c.clone().validate().unwrap();
    c.ca_input.as_mut().unwrap().periods[0].period_fs = 3_000_000;
    assert!(c.validate().is_err());
}

mod window {
    //! tIS/tIH at ±1 fs on every kind of CA sample (REF:10169–10185): a
    //! level change exactly tIS before or tIH after the edge is in time, one
    //! fs closer is not. R5/C5 are don't-care bits of RNOP/CNOP (Tables
    //! 30/31), so only the timing of the change matters.
    use super::*;
    use hbm3_model::{
        pins::{Driver, Logic, PinDrive},
        types::SimTime,
    };
    use std::collections::BTreeMap;
    const NS: u64 = 1_000_000;
    const TIS: u64 = 10_000;
    const TIH: u64 = 10_000;
    type Events = BTreeMap<u64, Vec<PinDrive>>;
    fn level(pin: &str, high: bool) -> PinDrive {
        PinDrive {
            pin: pin.into(),
            driver: Driver::Controller,
            value: if high { Logic::One } else { Logic::Zero },
        }
    }
    /// 1 ns CK from 1 ns, `edges` half cycles; RNOP/CNOP throughout.
    fn base(edges: u64) -> Events {
        let mut e = Events::new();
        let mut first: Vec<_> = (0..10).map(|i| level(&format!("R{i}"), true)).collect();
        first.extend((0..8).map(|i| level(&format!("C{i}"), true)));
        first.extend([level("ARFU", false), level("APAR", false)]);
        first.extend(["CK"].iter().flat_map(|p| {
            [
                level(&format!("{p}_t"), false),
                level(&format!("{p}_c"), true),
            ]
        }));
        e.insert(0, first);
        for k in 0..edges {
            let at = NS + k * NS / 2;
            let rising = k % 2 == 0;
            e.entry(at)
                .or_default()
                .extend([level("CK_t", rising), level("CK_c", !rising)]);
        }
        e
    }
    fn run(events: Events) -> (Result<(), String>, ActPinSession) {
        let mut s = session(super::config_plain(), TIS, TIH).unwrap();
        let through = *events.keys().last().unwrap() + 20_000;
        let mut result = Ok(());
        for (at, drives) in events {
            if let Err(e) = s.advance(SimTime(at), &drives) {
                result = Err(e);
                break;
            }
        }
        while result.is_ok()
            && let Some(next) = s.next_completion().filter(|n| n.0 <= through)
        {
            result = s.advance(next, &[]);
        }
        (result, s)
    }
    /// Toggle `pin` (R/C start HIGH, APAR LOW) at `edge(k) + offset`.
    fn with_change(pin: &str, k: u64, offset: i64) -> Events {
        let mut e = base(16);
        let edge = NS + k * NS / 2;
        e.entry(edge.checked_add_signed(offset).unwrap())
            .or_default()
            .push(level(pin, pin == "APAR"));
        e
    }
    #[test]
    fn setup_and_hold_are_inclusive_on_row_and_column_edges() {
        // k = 4 is a rising edge, k = 5 a falling one.
        for (pin, what) in [("R5", "row"), ("C5", "column")] {
            for k in [4, 5] {
                let setup = -(TIS as i64);
                let hold = TIH as i64;
                for (offset, ok) in [
                    (setup, true),
                    (setup + 1, false),
                    (hold, true),
                    (hold - 1, false),
                ] {
                    let (result, _) = run(with_change(pin, k, offset));
                    match (ok, result) {
                        (true, Ok(())) => {}
                        (false, Err(e)) => assert!(e.contains(&format!("{what} sample")), "{e}"),
                        (ok, r) => {
                            panic!("{pin} edge {k} offset {offset}: expected ok={ok}, got {r:?}")
                        }
                    }
                }
            }
        }
    }
    /// PDE+CNOP on the first 22 edges (R0, R2 LOW; Table 30), then R0 LOW
    /// with the other inputs Don't Care (Tables 40/41), then PDX: R0 HIGH
    /// registered on rising edge `exit`, `lead` before it; RNOP/CNOP after.
    fn power_down(exit: u64, lead: u64) -> Events {
        let mut e = base(exit + 20);
        // Low power also holds both WDQS static LOW/HIGH (Tables 40/41).
        e.get_mut(&0)
            .unwrap()
            .extend(["WDQS0", "WDQS1"].iter().flat_map(|p| {
                [
                    level(&format!("{p}_t"), false),
                    level(&format!("{p}_c"), true),
                ]
            }));
        let edge = |k: u64| NS + k * NS / 2;
        let mut entry: Vec<_> = (0..10)
            .map(|i| level(&format!("R{i}"), !matches!(i, 0 | 2)))
            .collect();
        entry.push(level("APAR", false));
        e.entry(edge(0) - 100_000).or_default().extend(entry);
        let mut idle: Vec<_> = (1..10)
            .map(|i| PinDrive {
                pin: format!("R{i}"),
                driver: Driver::Controller,
                value: Logic::X,
            })
            .collect();
        idle.extend((0..8).map(|i| PinDrive {
            pin: format!("C{i}"),
            driver: Driver::Controller,
            value: Logic::X,
        }));
        e.entry(edge(22) - 100_000).or_default().extend(idle);
        let mut back: Vec<_> = (1..10).map(|i| level(&format!("R{i}"), true)).collect();
        back.extend((0..8).map(|i| level(&format!("C{i}"), true)));
        e.entry(edge(exit) - 100_000).or_default().extend(back);
        e.entry(edge(exit) - lead)
            .or_default()
            .push(level("R0", true));
        e
    }
    #[test]
    fn power_down_exit_registers_r0_with_tis() {
        for (lead, ok) in [(TIS, true), (TIS - 1, false)] {
            let mut s = ActPinSession::with_data_strobes(
                super::config_power_down().validate().unwrap(),
                SimDuration(TIS),
                SimDuration(TIH),
                "synthetic".into(),
            )
            .unwrap();
            let events = power_down(60, lead);
            let through = *events.keys().last().unwrap() + 20_000;
            let mut result = Ok(());
            for (at, drives) in events {
                result = s.advance(SimTime(at), &drives);
                if result.is_err() {
                    break;
                }
            }
            while result.is_ok()
                && let Some(next) = s.next_completion().filter(|n| n.0 <= through)
            {
                result = s.advance(next, &[]);
            }
            assert_eq!(result.is_ok(), ok, "lead {lead}: {result:?}");
            assert_eq!(!s.inspect_core().power_down, ok);
        }
    }
    #[test]
    fn narrow_pulses_on_buffered_off_lanes_are_ignored_in_low_power() {
        // R5 is Don't Care in power-down (Tables 40/41): a 1 ps pulse there
        // is no violation; the exit still registers.
        let mut c = super::wide_pulse(super::config_power_down());
        c.violation_policy = hbm3_model::config::ViolationPolicy::StrictStop;
        let mut s = ActPinSession::with_data_strobes(
            c.validate().unwrap(),
            SimDuration(TIS),
            SimDuration(TIH),
            "synthetic".into(),
        )
        .unwrap();
        let mut events = power_down(60, TIS);
        let t = NS + 40 * NS / 2 + 100_000;
        events.entry(t).or_default().push(level("R5", false));
        events.entry(t + 1_000).or_default().push(level("R5", true));
        drive(&mut s, events).unwrap();
        assert!(!s.inspect_core().power_down);
    }
    const TCIPW: u64 = 100_000;
    fn run_wide(events: Events) -> Result<(), String> {
        let mut s = session(super::wide_pulse(super::config_plain()), TIS, TIH).unwrap();
        drive(&mut s, events)
    }
    fn drive(s: &mut ActPinSession, events: Events) -> Result<(), String> {
        let through = *events.keys().last().unwrap() + 200_000;
        for (at, drives) in events {
            s.advance(SimTime(at), &drives)?;
        }
        while let Some(next) = s.next_completion().filter(|n| n.0 <= through) {
            s.advance(next, &[])?;
        }
        Ok(())
    }
    /// R5 LOW from `from` to `to` (fs from edge 4), HIGH otherwise.
    fn pulse(from: i64, to: i64) -> Events {
        let mut e = base(16);
        let edge = NS + 4 * NS / 2;
        e.entry(edge.checked_add_signed(from).unwrap())
            .or_default()
            .push(level("R5", false));
        e.entry(edge.checked_add_signed(to).unwrap())
            .or_default()
            .push(level("R5", true));
        e
    }
    #[test]
    fn a_sampled_level_must_last_tcipw() {
        // LOW from tIS before the edge: setup and hold met; the level must
        // last 100 ps, i.e. until 90 ps after the edge.
        let from = -(TIS as i64);
        let to = from + TCIPW as i64;
        run_wide(pulse(from, to)).unwrap();
        let err = run_wide(pulse(from, to - 1)).unwrap_err();
        assert!(err.contains("row sample"), "{err}");
        // Even past the hold, a narrow sampled level is not repaired by the
        // later level: the sample stays invalid.
        let err = run_wide(pulse(from, TIH as i64 + 1)).unwrap_err();
        assert!(err.contains("row sample"), "{err}");
    }
    #[test]
    fn an_unsampled_narrow_pulse_is_reported_in_mission_mode() {
        // Between edges (100 ps after edge 4, the next edge 500 ps later).
        run_wide(pulse(100_000, 100_000 + TCIPW as i64)).unwrap();
        let err = run_wide(pulse(100_000, 100_000 + TCIPW as i64 - 1)).unwrap_err();
        assert!(err.contains("tCIPW") && err.contains("R5"), "{err}");
    }
    #[test]
    fn a_pending_pulse_check_survives_a_snapshot() {
        let from = -(TIS as i64);
        let events = pulse(from, from + TCIPW as i64 - 1);
        let cut = NS + 2 * NS + 50_000;
        let (before, after): (Events, Events) = events.into_iter().partition(|(at, _)| *at <= cut);
        let mut s = session(super::wide_pulse(super::config_plain()), TIS, TIH).unwrap();
        drive(&mut s, before).unwrap();
        let mut restored =
            ActPinSession::from_snapshot_bytes(&s.snapshot_bytes("tcipw").unwrap(), "tcipw")
                .unwrap();
        let continuous = drive(&mut s, after.clone()).unwrap_err();
        assert_eq!(drive(&mut restored, after).unwrap_err(), continuous);
    }
    #[test]
    fn lanes_of_one_frame_confirm_together_whatever_their_level_starts() {
        // R5 settled long before edge 4, C5 exactly tIS before it: the frame
        // waits for C5's tCIPW and both decode as RNOP/CNOP on time.
        let mut e = base(16);
        let edge = NS + 4 * NS / 2;
        e.entry(edge - 300_000)
            .or_default()
            .push(level("R5", false));
        e.entry(edge - TIS).or_default().push(level("C5", false));
        e.entry(edge - TIS + TCIPW)
            .or_default()
            .push(level("C5", true));
        run_wide(e).unwrap();
    }
    #[test]
    fn a_reset_ends_a_pending_pulse_check_without_reviving_it() {
        // RESET_n LOW at 20 ps after edge 4 truncates the pending sample: the
        // later early end of R5's level is no violation (section 4.3, inputs
        // are don't care in reset).
        let mut c = super::wide_pulse(super::config_mrs());
        c.startup = hbm3_model::config::Startup::Preinitialized;
        c.wsp = None;
        c.features.retain(|f| f != "mbist");
        let edge = NS + 4 * NS / 2;
        let mut e = pulse(-(TIS as i64), 50_000);
        let mut start = e.remove(&0).unwrap();
        start.push(level("RESET_n", true));
        e.insert(0, start);
        e.entry(edge + 20_000)
            .or_default()
            .push(level("RESET_n", false));
        let mut s = session(c.clone(), TIS, TIH).unwrap();
        drive(&mut s, e.clone()).unwrap();
        // Without the reset the same waveform fails.
        e.get_mut(&(edge + 20_000))
            .unwrap()
            .retain(|d| d.pin != "RESET_n");
        let mut s = session(c, TIS, TIH).unwrap();
        assert!(drive(&mut s, e).is_err());
    }
    #[test]
    fn apar_window_faults_are_reported_not_decoded() {
        // Without CA parity support APAR is monitored for a valid level
        // (Tables 30/31 note 2): a window fault is reported, commands go on.
        for (offset, invalid) in [(-(TIS as i64), false), (1 - TIS as i64, true)] {
            let (result, mut s) = run(with_change("APAR", 4, offset));
            result.unwrap();
            let reports = s.drain_ca_reports();
            assert_eq!(
                reports
                    .iter()
                    .any(|r| r.invalid_apar && r.cycle == SimTime(NS + 2 * NS)),
                invalid,
                "{offset}: {reports:?}"
            );
        }
    }
}
/// Table 92 tCIPW: synthetic 100 ps with tIS = tIH = 10 ps, so the level
/// minimum outlasts the hold (confirmation 90 ps after the edge).
fn wide_pulse(mut c: Config) -> Config {
    c.ca_input.as_mut().unwrap().pulse_width.value = 100_000;
    c
}
fn config_mrs() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap()
}
fn config_power_down() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap()
}
fn config_plain() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap()
}
