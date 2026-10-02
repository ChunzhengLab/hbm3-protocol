use hbm3_model::{
    act::Catalog,
    act_pin_session::ActPinSession,
    config::Config,
    pins::*,
    types::{Address, SimDuration, SimTime},
};
use std::collections::BTreeMap;
const CK: u64 = 1_000_000;
fn drive(pin: String, b: bool) -> PinDrive {
    PinDrive {
        pin,
        driver: Driver::Controller,
        value: if b { Logic::One } else { Logic::Zero },
    }
}
fn run(with_wdqs: bool) -> (ActPinSession, Option<(u64, String)>) {
    run_mode(with_wdqs, false)
}
fn run_mode(with_wdqs: bool, contention: bool) -> (ActPinSession, Option<(u64, String)>) {
    run_options(with_wdqs, contention, false)
}
fn run_options(
    with_wdqs: bool,
    contention: bool,
    auto: bool,
) -> (ActPinSession, Option<(u64, String)>) {
    run_columns(with_wdqs, contention, auto, &[])
}
fn run_columns(
    with_wdqs: bool,
    contention: bool,
    auto: bool,
    columns: &[(u64, [bool; 8])],
) -> (ActPinSession, Option<(u64, String)>) {
    let mut c: Config = serde_json::from_str(if auto {
        include_str!("../../../profiles/synthetic-ap.json")
    } else {
        include_str!("../../../profiles/synthetic.json")
    })
    .unwrap();
    if auto {
        let refresh: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json")).unwrap();
        c.features.push("refresh".into());
        c.refresh = refresh.refresh;
    }
    let mut s = ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic READ pin fixture".into(),
    )
    .unwrap();
    let mut events = BTreeMap::<u64, Vec<PinDrive>>::new();
    events.insert(
        0,
        vec![
            drive("CK_t".into(), false),
            drive("CK_c".into(), true),
            drive("WDQS1_t".into(), false),
            drive("WDQS1_c".into(), true),
        ],
    );
    let act = Catalog::embedded()
        .unwrap()
        .encode(
            "0000",
            Address {
                channel: 0,
                pc: 1,
                sid: 0,
                bank: 9,
                row: 123,
            },
        )
        .unwrap();
    for half in 2..=if auto { 148u64 } else { 42u64 } {
        let at = half * CK / 2;
        let r = if half <= 4 {
            act[(half - 2) as usize]
        } else if auto && half == 66 {
            [
                true, true, false, true, false, false, false, false, false, false,
            ]
        } else {
            [true; 10]
        };
        let c = match half {
            24 => [true, false, true, auto, true, false, false, true],
            25 => [false, false, true, true, true, true, true, true],
            _ => columns
                .iter()
                .find(|(h, _)| *h == half)
                .map_or([true; 8], |(_, bits)| *bits),
        };
        let drives = events.entry(at - 20_000).or_default();
        drives.extend(
            r.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("R{i}"), b)),
        );
        drives.extend(
            c.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("C{i}"), b)),
        );
        events.entry(at).or_default().extend([
            drive("CK_t".into(), half % 2 == 0),
            drive("CK_c".into(), half % 2 != 0),
        ]);
        events.entry(at + 10_000).or_default();
    }
    if with_wdqs {
        for i in 0..20 {
            events.entry(16 * CK + i * CK / 4).or_default().extend([
                drive("WDQS1_t".into(), i % 2 == 0),
                drive("WDQS1_c".into(), i % 2 != 0),
            ]);
        }
    }
    if contention {
        events.get_mut(&0).unwrap().push(drive("DQ32".into(), true));
    }
    for (at, drives) in events {
        if let Err(e) = s.advance(SimTime(at), &drives) {
            return (s, Some((at, e)));
        }
    }
    (s, None)
}
#[test]
fn read_requires_wdqs_and_emits_strobe_events_before_core_beats() {
    let (mut s, error) = run(true);
    assert!(error.is_none(), "{error:?}");
    let trace = s.drain_observations();
    let data: Vec<_> = trace
        .iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(data.len(), 8);
    assert_eq!(data[0].at, SimTime(18 * CK));
    let rdqs: Vec<_> = trace
        .iter()
        .filter(|o| o.kind == "ReadStrobeOutput" && o.detail.contains("Rdqs"))
        .collect();
    assert_eq!(rdqs.len(), 16);
    assert_eq!(rdqs[0].at, SimTime(17 * CK));
    assert_eq!(rdqs[4].at, SimTime(18 * CK));
}
#[test]
fn missing_read_wdqs_stops_before_any_logical_data_escapes() {
    let (mut s, error) = run(false);
    let (at, error) = error.unwrap();
    assert_eq!(at, 16 * CK);
    assert!(error.contains("missing READ WDQS"));
    assert!(s.stopped());
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "ReadBeatProduced")
    );
}

#[test]
fn resolved_read_waveform_has_byte_stagger_unknown_data_and_high_z_release() {
    let (mut session, error) = run(true);
    assert!(error.is_none());
    let snapshots = session.drain_read_pins();
    let at = |time| {
        &snapshots
            .iter()
            .find(|(pc, s)| *pc == 1 && s.at == SimTime(time))
            .unwrap()
            .1
            .pins
    };
    assert_eq!(at(17 * CK)["DQ8"].value, Logic::Zero);
    assert_eq!(at(17 * CK)["DQ0"].value, Logic::Z);
    assert_eq!(at(17 * CK + CK / 2)["DQ0"].value, Logic::Zero);
    assert_eq!(at(18 * CK)["DQ0"].value, Logic::X);
    assert_eq!(at(20 * CK)["DQ0"].value, Logic::Z);
    assert_eq!(at(17 * CK)["RDQS_t"].value, Logic::One);
    assert_eq!(at(17 * CK + CK / 4)["RDQS_t"].value, Logic::Zero);
}
#[test]
fn controller_not_releasing_dq_produces_contention_trace() {
    let (mut session, error) = run_mode(true, true);
    assert!(error.is_none());
    assert!(
        session
            .drain_observations()
            .iter()
            .any(|o| o.kind == "DataBusContention" && o.detail.contains("PC1 DQ0"))
    );
    let snapshots = session.drain_read_pins();
    let (_, snapshot) = snapshots
        .iter()
        .find(|(pc, s)| *pc == 1 && s.at == SimTime(17 * CK + CK / 2))
        .unwrap();
    assert!(snapshot.pins["DQ0"].contention);
    assert_eq!(snapshot.pins["DQ0"].value, Logic::X);
}

#[test]
fn read_ap_keeps_read_output_and_allows_refresh_after_ras_and_rp() {
    let (mut s, error) = run_options(true, false, true);
    assert!(error.is_none(), "{error:?}");
    assert_eq!(
        s.bank(hbm3_model::device::BankKey {
            pc: 1,
            sid: 0,
            bank: 9
        }),
        hbm3_model::device::BankState::Idle
    );
    let observations = s.drain_observations();
    assert!(observations.iter().any(|o| o.kind == "CommandAccepted"
        && o.at == SimTime(33 * CK)
        && o.detail.contains("RefreshAll")));
    assert_eq!(
        observations
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .count(),
        8
    );
    assert!(observations.iter().any(|o| o.kind == "AutoPrechargeStarted"
        && o.at == SimTime(22 * CK)
        && o.detail.contains("until_fs=32000000")));
}

// §6.3.3.2: READ WDQS edges are controller input obligations in the common
// ledger. A missing edge is a typed common fault that stops execution, fails
// the READ's undelivered outputs and never rewrites the stored array.
#[test]
fn missing_read_wdqs_is_a_typed_common_fault_without_touching_the_array() {
    let (s, error) = run(false);
    assert!(error.unwrap().1.contains("missing READ WDQS"));
    let core = s.inspect_core();
    let failed: Vec<_> = core
        .physical_edges
        .iter()
        .filter(|e| e.pc == 1 && matches!(e.status, hbm3_model::contracts::Status::Failed { .. }))
        .collect();
    assert_eq!(failed.len(), 20);
    assert!(failed[0].at == SimTime(16 * CK));
    let diagnostic = core
        .diagnostics
        .iter()
        .rev()
        .find(|d| {
            d.causes.iter().any(|c| {
                matches!(c, hbm3_model::response::Cause::PhysicalWrite(f)
                    if f.direction == hbm3_model::write_strobe::StrobeDirection::Read
                        && f.kind == hbm3_model::write_strobe::StrobeFaultKind::MissingEdge
                        && f.expected_at == Some(SimTime(16 * CK)))
            })
        })
        .expect("typed READ WDQS fault in the common response");
    assert!(diagnostic.rules.iter().any(|r| r.rule == "READ.WDQS"));
    // The READ's own output obligations fail; no stored data is invalidated.
    match &diagnostic.consequence {
        hbm3_model::response::DeviceConsequence::PhysicalWriteFailed {
            failed_obligations,
            invalidated_data,
            ..
        } => {
            assert!(!failed_obligations.is_empty());
            assert!(invalidated_data.is_empty());
        }
        other => panic!("unexpected consequence {other:?}"),
    }
}
// A WRITE on the same PC may not start while the READ still owes WDQS edges or
// drives its outputs; the decision reads the common READ activity fact.
#[test]
fn write_during_read_activity_is_rejected_from_common_facts() {
    let (_, error) = run_columns(
        true,
        false,
        false,
        &[
            (40, [true, false, false, false, true, false, false, true]),
            (41, [false, false, true, true, true, true, true, true]),
        ],
    );
    let (at, error) = error.unwrap();
    assert!(
        error.contains("WRITE overlaps READ strobe train"),
        "{error}"
    );
    assert!(at < 21 * CK);
}
