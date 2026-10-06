//! Table 92 command/address input timings (REF:10169–10201) as profile
//! parameters of the pin path: tIS/tIH bound each CA sample and tCIPW the
//! narrowest CA level. Values are synthetic. The pin file header or the
//! constructor may restate tIS/tIH but never override them.
use hbm3_model::{
    act_pin_session::ActPinSession, config::Config, types::SimDuration,
};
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
