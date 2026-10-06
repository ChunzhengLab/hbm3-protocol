//! Physical strobe offsets in the profile (`pin_timing`), checked against
//! JESD238B.01 Tables 92/93: tDQSS (Table 93) within MAX(-200 ps, -0.2 tCK) ..
//! MIN(200 ps, 0.2 tCK) at every declared CK period; tWDQS2DQ_O (Table 92) within
//! 0.5..2.5 ns with a range of at most 1.5 ns (notes 33/35); the tRDPDE and
//! tRDMRS output tail RU((tDQSS(max) + tWDQS2DQ_O(max)) / tCK); and the
//! note 18 READ-to-WRITE turnaround. Expected bounds are computed here from
//! those formulas. All values are synthetic.
use hbm3_model::config::{
    ClockEpochConfig, Config, Evidence, EvidenceKind, Parameter, PinTimingConfig, Timing, Unit,
};
const NS: u64 = 1_000_000;
const PS: u64 = 1_000;

fn evidence(locator: &str) -> Evidence {
    Evidence {
        kind: EvidenceKind::Synthetic,
        document: "mechanism-test".into(),
        locator: locator.into(),
    }
}
fn fs(value: u64) -> Parameter {
    Parameter {
        value,
        unit: Unit::Fs,
        evidence: evidence("pin offset fixture"),
    }
}
fn pin(dqss: i64, actual: u64, min: u64, max: u64) -> PinTimingConfig {
    PinTimingConfig {
        dqss_fs: dqss,
        dqss_evidence: evidence("controller tDQSS"),
        read_output: fs(actual),
        read_output_min: fs(min),
        read_output_max: fs(max),
        read_lane_offsets: Default::default(),
        read_offsets_evidence: None,
    }
}
fn base() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap()
}
fn with(p: PinTimingConfig) -> Result<(), String> {
    let mut c = base();
    c.pin_timing = Some(p);
    c.validate().map(|_| ())
}

#[test]
fn tdqss_limits_follow_tck_at_every_declared_period() {
    // tCK 1 ns: MIN(200 ps, 0.2 tCK) = 200 ps on both sides.
    for (dqss, ok) in [
        (200 * PS as i64, true),
        (-(200 * PS as i64), true),
        (200 * PS as i64 + 1, false),
        (-(200 * PS as i64) - 1, false),
    ] {
        let result = with(pin(dqss, 2 * NS, NS, 2 * NS));
        assert_eq!(result.is_ok(), ok, "{dqss}: {result:?}");
    }
    // A declared 0.8 ns epoch limits tDQSS to 0.2 x 0.8 ns = 160 ps.
    for (dqss, ok) in [(160 * PS as i64, true), (161 * PS as i64, false)] {
        let mut c = base();
        c.clock_epochs = Some(ClockEpochConfig {
            periods_fs: vec![NS, 800 * PS],
            evidence: evidence("declared periods"),
            latency_ranges: vec![],
        });
        c.pin_timing = Some(pin(dqss, 2 * NS, NS, 2 * NS));
        assert_eq!(c.validate().is_ok(), ok, "{dqss}");
    }
}

#[test]
fn read_output_offset_range_follows_table_93() {
    for (actual, min, max, ok) in [
        (500 * PS, 500 * PS, 2 * NS, true),
        (2_500 * PS, NS, 2_500 * PS, true),
        (499 * PS, 499 * PS, NS, false),          // below 0.5 ns
        (2 * NS, NS, 2_501 * PS, false),          // above 2.5 ns
        (NS, 500 * PS, 2_001 * PS, false),        // range > 1.5 ns (note 35)
        (900 * PS, NS, 2 * NS, false),            // actual below declared min
        (2_100 * PS, NS, 2 * NS, false),          // actual above declared max
    ] {
        let result = with(pin(0, actual, min, max));
        assert_eq!(result.is_ok(), ok, "{actual} {min} {max}: {result:?}");
    }
}

/// tRDPDE = RL + PL + 2 + RU((tDQSS(max) + tWDQS2DQ_O(max)) / tCK): with
/// tCK 1 ns, tDQSS(max) 200 ps and tWDQS2DQ_O(max) 2.4 ns the tail is
/// RU(2.6) = 3 cycles; 2 under-covers it, 4 over-restricts PDE.
#[test]
fn power_down_read_tail_must_equal_the_table_93_rounding() {
    let pd: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-power-down.json")).unwrap();
    let required = (200 * PS + 2_400 * PS).div_ceil(NS);
    assert_eq!(required, 3);
    for (tail, ok) in [(2, false), (3, true), (4, false)] {
        let mut c = pd.clone();
        c.power_down.as_mut().unwrap().read_tail_cycles.value = tail;
        c.pin_timing = Some(pin(0, 2 * NS, NS, 2_400 * PS));
        let result = c.validate();
        assert_eq!(result.is_ok(), ok, "{tail}: {:?}", result.err());
    }
}

/// Table 93 note 18: tRTW(min) = RU((RL + BL/4 - WL + 0.5) tCK +
/// tWDQS2DQ_O(max) - tWDQS2DQ_I(min)); the pin path samples write data on
/// the WDQS edges (tWDQS2DQ_I = 0). RL 6, WL 4, max 2.4 ns:
/// RU(4.5 + 2.4) = 7 tCK.
#[test]
fn read_to_write_turnaround_covers_the_read_output_offset() {
    let mut c = base();
    let (rl, wl) = (c.read_latency.value, c.write_latency.value);
    let required = ((rl + 2 - wl) * 2 * NS + NS + 2 * 2_400 * PS).div_ceil(2 * NS) * NS;
    assert_eq!(required, 7 * NS);
    for (rtw, ok) in [(required - NS, false), (required, true)] {
        c.timings.get_mut(&Timing::Rtw).unwrap().value = rtw;
        c.pin_timing = Some(pin(0, 2 * NS, NS, 2_400 * PS));
        assert_eq!(c.clone().validate().is_ok(), ok, "{rtw}");
    }
}

#[test]
fn shipped_offsets_profile_is_valid_and_carries_the_offsets() {
    let c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-offsets.json"))
            .unwrap();
    let p = c.pin_timing.clone().unwrap();
    assert_eq!(p.dqss_fs, 150_000);
    assert!(p.read_output.value > 2 * c.ck_period_fs);
    c.validate().unwrap();
}

mod read_lanes {
    //! Table 38 read de-skew groups with the Table 92 READ skews
    //! (tDQ2DQtra_O 10 ps within a group, tDQ2DQter_O 30 ps across the DWORD
    //! including RDQS, the zero reference inside T4) and the guaranteed
    //! window tQH(min) = 0.84 UI, tQW(min) = 0.77 UI under ideal WDQS.
    use super::*;
    fn lanes(offsets: &[(&str, i64)]) -> PinTimingConfig {
        let mut p = pin(0, NS, NS, NS);
        p.read_lane_offsets = offsets.iter().map(|(l, o)| (l.to_string(), *o)).collect();
        p.read_offsets_evidence = Some(evidence("synthetic read lane offsets"));
        p
    }
    fn group(names: &[&str], offset: i64) -> Vec<(&'static str, i64)> {
        hbm3_model::config::READ_DESKEW_GROUPS
            .iter()
            .flat_map(|g| g.iter())
            .filter(|l| names.contains(l) && **l != "RDQS")
            .map(|l| (*l, offset))
            .collect()
    }
    #[test]
    fn offsets_are_limited_per_table_38_group_and_across_the_dword_with_rdqs() {
        assert!(with(lanes(&[("DQ0", 10_000)])).is_ok());
        let err = with(lanes(&[("DQ0", 10_001)])).unwrap_err();
        assert!(err.contains("tDQ2DQtra_O"), "{err}");
        // T4 holds RDQS at zero: its data lanes stay within 10 ps of it.
        assert!(with(lanes(&[("DQ19", -10_000)])).is_ok());
        assert!(with(lanes(&[("RD1", 10_001)])).is_err());
        // Group T0 moved as a whole: 30 ps from RDQS is the DWORD limit.
        let t0 = hbm3_model::config::READ_DESKEW_GROUPS[0];
        assert!(with(lanes(&group(t0, 30_000))).is_ok());
        let err = with(lanes(&group(t0, 30_001))).unwrap_err();
        assert!(err.contains("tDQ2DQter_O"), "{err}");
        // Only Table 38 data pins; RDQS is the reference, not an entry.
        assert!(with(lanes(&[("RDQS", 0)])).is_err());
        assert!(with(lanes(&[("DQ32", 0)])).is_err());
        // Declared offsets need evidence.
        let mut p = lanes(&[("DQ0", 1)]);
        p.read_offsets_evidence = None;
        assert!(with(p).is_err());
    }
    #[test]
    fn a_lane_window_must_close_before_its_next_beat_at_every_period() {
        // At a declared 500 ps epoch (UI 125 ps) tQH(min) = 105 ps: a lane
        // transitioning 20 ps before RDQS would stay valid into its next
        // beat. The groups other than T4 move together, T4 stays within
        // 10 ps of RDQS, so the skew limits hold.
        let groups = hbm3_model::config::READ_DESKEW_GROUPS;
        let others: Vec<&str> = groups
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != 4)
            .flat_map(|(_, g)| g.iter().copied())
            .collect();
        let shifted = |offset: i64| {
            let mut v = group(&others, offset);
            v.extend(group(groups[4], -10_000));
            v
        };
        for (offset, ok) in [(-19_999, true), (-20_000, false)] {
            let mut c = base();
            c.clock_epochs = Some(ClockEpochConfig {
                periods_fs: vec![NS, 500 * PS],
                evidence: evidence("declared periods"),
                latency_ranges: vec![],
            });
            c.pin_timing = Some(lanes(&shifted(offset)));
            let result = c.validate();
            assert_eq!(result.is_ok(), ok, "{offset}: {:?}", result.err());
        }
        assert_eq!(hbm3_model::config::read_data_window(500 * PS), (105_000, 96_250));
        // At 1 ns the same offsets are inside the window.
        assert!(with(lanes(&shifted(-20_000))).is_ok());
    }
}
