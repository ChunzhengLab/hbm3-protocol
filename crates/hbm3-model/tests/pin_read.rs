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
    let (mut s, events) = fixture(with_wdqs, contention, auto, columns, false);
    for (at, drives) in events {
        if let Err(e) = s.advance(SimTime(at), &drives) {
            return (s, Some((at, e)));
        }
    }
    (s, None)
}
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn fixture(
    with_wdqs: bool,
    contention: bool,
    auto: bool,
    columns: &[(u64, [bool; 8])],
    resettable: bool,
) -> (ActPinSession, Events) {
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
    if resettable {
        // Functional reset needs the MRS parameters of re-initialization.
        let init: Config = serde_json::from_str(include_str!(
            "../../../profiles/synthetic-pin-initialization.json"
        ))
        .unwrap();
        c.mrs = init.mrs;
        c.features.push("mrs".into());
    }
    let s = ActPinSession::with_data_strobes(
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
    if resettable {
        events
            .get_mut(&0)
            .unwrap()
            .push(drive("RESET_n".into(), true));
    }
    (s, events)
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
    // READ at 12 ns owes WDQS edges 16..20.75 ns. A WRITE at 17 ns would
    // start its own train at 17 + (WL - 1) = 20 ns, inside them.
    let write = |half: u64| {
        run_columns(
            true,
            false,
            false,
            &[
                (half, [true, false, false, false, true, false, false, true]),
                (half + 1, [false, false, true, true, true, true, true, true]),
            ],
        )
        .1
        .unwrap()
    };
    let (at, error) = write(34);
    assert!(
        error.contains("WRITE overlaps READ strobe train"),
        "{error}"
    );
    assert!(at < 18 * CK);
    // At 20 ns its train (from 23 ns) follows the READ's last owed edge; the
    // common System tRTW (10 tCK) still rejects it. Before Phase 4.4 the
    // pin path rejected it for any still-planned READ edge, whatever its time.
    let (_, error) = write(40);
    assert!(error.contains("Rtw"), "{error}");
}

/// A4 (project acceptance property): each of the 20 WDQS edges a READ owes the device
/// (§6.1/§6.3.3, Figure 40) is its own obligation. Deleting any one fails at
/// that edge's deadline with no later controller input (CK continues); before
/// it the edge is pending; the READ's outputs fail and the array is untouched.
#[test]
fn deleting_any_read_wdqs_edge_fails_at_its_own_deadline() {
    use hbm3_model::contracts::Status;
    use hbm3_model::response::DeviceConsequence;
    use hbm3_model::write_strobe::{StrobeDirection, StrobeFaultKind};
    for edge in 0..20u64 {
        let due = 16 * CK + edge * CK / 4;
        let (mut s, mut input) = fixture(true, false, false, &[], false);
        input
            .get_mut(&due)
            .unwrap()
            .retain(|d| !d.pin.starts_with("WDQS1_"));
        for (at, drives) in input.range(..due) {
            while let Some(t) = s.next_completion().filter(|t| t.0 < *at) {
                s.advance(t, &[]).unwrap();
            }
            s.advance(SimTime(*at), drives).unwrap();
        }
        // Earlier beats leave their Table 92 windows on their own first.
        while let Some(t) = s.next_completion().filter(|t| t.0 < due) {
            s.advance(t, &[]).unwrap();
        }
        let state = s.inspect_core();
        let read = state
            .operations
            .iter()
            .find(|p| !p.is_write())
            .unwrap()
            .clone();
        let array = s.read_memory(read.address);
        let pending = state
            .physical_edges
            .iter()
            .find(|e| e.pc == 1 && e.at == SimTime(due))
            .unwrap();
        assert_eq!(pending.status, Status::Planned, "edge {edge}");
        assert!(!s.stopped() && read.physical_failures.is_empty());
        assert_eq!(s.next_completion(), Some(SimTime(due)), "edge {edge}");
        assert!(
            s.advance(SimTime(due), &input[&due]).is_err(),
            "edge {edge}"
        );
        let state = s.inspect_core();
        let plan = state.operations.iter().find(|p| p.id == read.id).unwrap();
        assert_eq!(plan.physical_failures.len(), 1, "edge {edge}");
        let fault = &plan.physical_failures[0];
        assert_eq!(fault.direction, StrobeDirection::Read);
        assert_eq!(fault.kind, StrobeFaultKind::MissingEdge);
        assert_eq!(fault.expected_at, Some(SimTime(due)));
        assert_eq!(fault.detected_at, SimTime(due));
        assert!(state.physical_edges.iter().any(|e| e.pc == 1
            && e.at == SimTime(due)
            && matches!(e.status, Status::Failed { .. })));
        let failed = state
            .diagnostics
            .iter()
            .rev()
            .find_map(|d| match &d.consequence {
                DeviceConsequence::PhysicalWriteFailed {
                    failed_obligations,
                    invalidated_data,
                    ..
                } => Some((failed_obligations.len(), invalidated_data.len())),
                _ => None,
            });
        let (outputs, invalidated) = failed.expect("typed READ strobe failure");
        assert_eq!(invalidated, 0);
        // Outputs still owed at the deadline fail; outputs already driven
        // stay confirmed (a postamble edge may follow the last of them).
        let owed = read
            .obligations
            .iter()
            .filter(|o| o.status == Status::Planned)
            .count();
        assert_eq!(outputs, owed, "edge {edge}");
        for (old, new) in read.obligations.iter().zip(&plan.obligations) {
            match old.status {
                Status::Planned => assert!(matches!(new.status, Status::Failed { .. })),
                _ => assert_eq!(old.status, new.status, "edge {edge}"),
            }
        }
        assert_eq!(s.read_memory(read.address), array, "edge {edge}");
    }
}

/// A4 cancellation: RESET_n before a deleted READ WDQS edge cancels the READ
/// and its pending edges at the reset time; no ghost fault follows.
#[test]
fn reset_before_a_deleted_read_wdqs_edge_leaves_no_ghost_fault() {
    use hbm3_model::contracts::Status;
    let x = |pin: &str| PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value: Logic::X,
    };
    for edge in 0..20u64 {
        let due = 16 * CK + edge * CK / 4;
        let reset = due - CK / 8;
        let (mut s, mut input) = fixture(true, false, false, &[], true);
        input
            .get_mut(&due)
            .unwrap()
            .retain(|d| !d.pin.starts_with("WDQS1_"));
        for (at, drives) in input.range(..reset) {
            s.advance(SimTime(*at), drives).unwrap();
        }
        s.advance(
            SimTime(reset),
            &[drive("RESET_n".into(), false), x("CK_t"), x("CK_c")],
        )
        .unwrap();
        for (at, drives) in input.range(reset + 1..) {
            let strobes: Vec<_> = drives
                .iter()
                .filter(|d| d.pin.starts_with("WDQS"))
                .cloned()
                .collect();
            s.advance(SimTime(*at), &strobes)
                .unwrap_or_else(|e| panic!("edge {edge}: ghost failure {e}"));
        }
        let state = s.inspect_core();
        assert!(!s.stopped());
        for plan in &state.operations {
            assert!(plan.physical_failures.is_empty(), "edge {edge}");
            assert_eq!(
                plan.cancellation.as_ref().map(|c| c.0),
                Some(SimTime(reset))
            );
        }
        for e in &state.physical_edges {
            match &e.status {
                Status::Confirmed => assert!(e.at.0 < reset),
                Status::Cancelled { at, .. } => assert_eq!(*at, SimTime(reset)),
                other => panic!("edge {edge}: {other:?} at {}", e.at.0),
            }
        }
    }
}

/// After its last owed WDQS edge a READ still drives outputs tWDQS2DQ_O
/// (1 ns) later; a further WDQS edge in that tail, with no WRITE train to
/// own it, is an extra edge of the common ledger, not ignored.
#[test]
fn an_extra_wdqs_edge_during_the_read_output_tail_is_a_typed_fault() {
    use hbm3_model::write_strobe::StrobeFaultKind;
    let evidence = hbm3_model::config::Evidence {
        kind: hbm3_model::config::EvidenceKind::Synthetic,
        document: "mechanism-test".into(),
        locator: "READ output tail fixture".into(),
    };
    let fs = |value| hbm3_model::config::Parameter {
        value,
        unit: hbm3_model::config::Unit::Fs,
        evidence: evidence.clone(),
    };
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    c.pin_timing = Some(hbm3_model::config::PinTimingConfig {
        dqss_fs: 0,
        dqss_evidence: evidence.clone(),
        read_output: fs(CK),
        read_output_min: fs(CK),
        read_output_max: fs(CK),
        read_lane_offsets: Default::default(),
        read_offsets_evidence: None,
    });
    if let Some(pd) = c.power_down.as_mut() {
        pd.read_tail_cycles.value = 2;
    }
    let session = || {
        ActPinSession::with_data_strobes(
            c.clone().validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic READ tail fixture".into(),
        )
        .unwrap()
    };
    let (_, events) = fixture(true, false, false, &[], false);
    let mut s = session();
    for (at, drives) in events.clone() {
        s.advance(SimTime(at), &drives).unwrap();
    }
    // Edge 20 (rising) at 21 ns: the READ's RDQS runs until 20.75 + 1 ns.
    let mut extra = events;
    let at = 16 * CK + 20 * CK / 4;
    extra.entry(at).or_default().extend([
        drive("WDQS1_t".into(), true),
        drive("WDQS1_c".into(), false),
    ]);
    let mut s = session();
    let mut error = None;
    for (t, drives) in extra {
        if let Err(e) = s.advance(SimTime(t), &drives) {
            error = Some((t, e));
            break;
        }
    }
    assert_eq!(error.as_ref().map(|e| e.0), Some(at), "{error:?}");
    let state = s.inspect_core();
    let read = state.operations.iter().find(|p| !p.is_write()).unwrap();
    assert!(
        read.physical_failures
            .iter()
            .any(|f| f.kind == StrobeFaultKind::ExtraEdge)
    );
}
