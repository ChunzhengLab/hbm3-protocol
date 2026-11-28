//! Physical MD=0 parity: original §6.4.2/Figures 62–65 and Table 43.
use hbm3_model::{
    act::Catalog,
    act_pin_session::ActPinSession,
    config::{Config, Timing},
    contracts::{FactKey, Status},
    device::{BankKey, BankState},
    memory::BurstAddress,
    pins::{Driver, Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    response::{Cause, DiagnosticKind},
    types::{Address, SimDuration, SimTime},
};
use std::collections::BTreeMap;
const CK: u64 = 1_000_000;
const HOLD: u64 = 10_000;
/// Synthetic tWDQS2DQ_I (Table 92): DQ/ECC/DPAR latch 150 ps after their
/// WDQS edge; a latched sample is confirmed 100 ps later (tDIPW - setup).
const LATCH: u64 = 150_000;
/// One data UI after the PRE's edge: by then the WRITE frame of that edge
/// has latched and confirmed, so the frontier passes the PRE.
const CUT: u64 = 34 * CK + CK / 4 + HOLD;
#[derive(Clone, Copy)]
struct Burst {
    pc: u8,
    bank: u8,
    write: u64,
    read: u64,
    value: u32,
}
fn burst() -> Burst {
    Burst {
        pc: 0,
        bank: 0,
        write: 24,
        read: 44,
        value: 100,
    }
}
fn config(pl: u64, dbi: bool) -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json")).unwrap();
    c.features.retain(|f| f != "power_down");
    c.power_down = None;
    c.data_parity.as_mut().unwrap().latency.value = pl;
    if dbi {
        c.features.extend(["write_dbi".into(), "read_dbi".into()]);
    }
    c
}
fn session(c: Config) -> ActPinSession {
    ActPinSession::with_data_strobes(
        {
            let mut c = c;
            let ca = c.ca_input.as_mut().unwrap();
            ca.setup.value = HOLD;
            ca.hold.value = HOLD;
            ca.pulse_width.value = ca.setup.value + ca.hold.value;
            c
        }
        .validate()
        .unwrap(),
        SimDuration(HOLD),
        SimDuration(HOLD),
        "synthetic parity input margins; original Figures 62–65".into(),
    )
    .unwrap()
}
fn bit(v: bool) -> Logic {
    if v { Logic::One } else { Logic::Zero }
}
fn drive(pin: impl Into<String>, value: Logic) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value,
    }
}
fn mrs(address: u8, value: u8) -> [[bool; 8]; 2] {
    [
        [
            false,
            false,
            false,
            address & 16 != 0,
            value & 32 != 0,
            value & 64 != 0,
            value & 128 != 0,
            address & 1 != 0,
        ],
        [
            address & 2 != 0,
            address & 4 != 0,
            address & 8 != 0,
            value & 1 != 0,
            value & 2 != 0,
            value & 4 != 0,
            value & 8 != 0,
            value & 16 != 0,
        ],
    ]
}
fn column(b: Burst, read: bool) -> [[bool; 8]; 2] {
    [
        [
            true,
            false,
            read,
            read,
            b.pc != 0,
            false,
            false,
            b.bank & 1 != 0,
        ],
        [
            b.bank & 2 != 0,
            b.bank & 4 != 0,
            b.bank & 8 != 0,
            true,
            true,
            false,
            false,
            false,
        ],
    ]
}
fn address(b: Burst) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc: b.pc,
        sid: 0,
        bank: b.bank,
        row: 7,
        column: 3,
    }
}
fn events(pl: u64, dbi: bool, bursts: &[Burst], corrupt: bool) -> BTreeMap<u64, Vec<PinDrive>> {
    events_mode(
        pl,
        dbi,
        bursts,
        corrupt,
        false,
        if dbi { 0x37 } else { 0x34 },
    )
}
fn events_mode(
    pl: u64,
    dbi: bool,
    bursts: &[Burst],
    corrupt: bool,
    metadata: bool,
    mr0: u8,
) -> BTreeMap<u64, Vec<PinDrive>> {
    let mut events = BTreeMap::<u64, Vec<PinDrive>>::new();
    events.insert(
        0,
        vec![drive("CK_t", Logic::Zero), drive("CK_c", Logic::One)],
    );
    for pc in 0..2 {
        events.get_mut(&0).unwrap().extend([
            drive(format!("WDQS{pc}_t"), Logic::Zero),
            drive(format!("WDQS{pc}_c"), Logic::One),
        ]);
    }
    let catalog = Catalog::embedded().unwrap();
    let acts: Vec<_> = bursts
        .iter()
        .map(|b| {
            catalog
                .encode(
                    "0000",
                    Address {
                        channel: 0,
                        pc: b.pc,
                        sid: 0,
                        bank: b.bank,
                        row: 7,
                    },
                )
                .unwrap()
        })
        .collect();
    for half in 2..=164 {
        let at = half * CK / 2;
        let mut row = [true; 10];
        for (j, act) in acts.iter().enumerate() {
            let start = if metadata { 32 } else { 24 } + j as u64 * 4;
            if (start..start + 3).contains(&half) {
                row = act[(half - start) as usize];
            }
        }
        let mut col = [true; 8];
        if half == 2 || half == 3 {
            col = mrs(0, mr0)[(half - 2) as usize];
        }
        if metadata && (half == 10 || half == 11) {
            col = mrs(9, 1)[(half - 10) as usize];
        }
        for b in bursts {
            for (ck, read) in [(b.write, false), (b.read, true)] {
                if (2 * ck..2 * ck + 2).contains(&half) {
                    col = column(*b, read)[(half - 2 * ck) as usize];
                }
            }
        }
        let d = events.entry(at - 2 * HOLD).or_default();
        d.extend(
            row.into_iter()
                .enumerate()
                .map(|(i, v)| drive(format!("R{i}"), bit(v))),
        );
        d.extend(
            col.into_iter()
                .enumerate()
                .map(|(i, v)| drive(format!("C{i}"), bit(v))),
        );
        events.entry(at).or_default().extend([
            drive("CK_t", bit(half % 2 == 0)),
            drive("CK_c", bit(half % 2 != 0)),
        ]);
        events.entry(at + HOLD).or_default();
    }
    for (j, b) in bursts.iter().enumerate() {
        for (start, len) in [
            (b.write + 3, 16 + if mr0 & 0x20 != 0 { 4 * pl } else { 0 }),
            (b.read + 4, 20 + if mr0 & 0x10 != 0 { 4 * pl } else { 0 }),
        ] {
            for i in 0..len {
                let at = start * CK + i * CK / 4;
                let d = events.entry(at).or_default();
                // A seamless train has one physical transition at each shared edge.
                for (suffix, high) in [("t", i % 2 == 0), ("c", i % 2 != 0)] {
                    let pin = format!("WDQS{}_{}", b.pc, suffix);
                    if !d.iter().any(|d| d.pin == pin) {
                        d.push(drive(pin, bit(high)));
                    }
                }
                events.entry(at + HOLD).or_default();
            }
        }
        for i in 0..8u64 {
            let data_at = (b.write + 4) * CK + i * CK / 4;
            let data = b.value + i as u32;
            let dbi_bits = [dbi, false, dbi && i % 2 == 0, false];
            let wire = dbi_bits.iter().enumerate().fold(data, |v, (byte, inv)| {
                if *inv { v ^ (0xff << (byte * 8)) } else { v }
            });
            let d = events.entry(data_at - 2 * HOLD).or_default();
            d.extend((0..32).map(|lane| {
                drive(
                    format!("DQ{}", u64::from(b.pc) * 32 + lane),
                    bit(wire & (1 << lane) != 0),
                )
            }));
            if dbi {
                d.extend(dbi_bits.into_iter().enumerate().map(|(byte, v)| {
                    drive(format!("DBI{}", usize::from(b.pc) * 4 + byte), bit(v))
                }));
            }
            let md = if metadata { (i as u8 + b.pc) % 4 } else { 0 };
            if metadata {
                d.extend((0..2).map(|lane| {
                    drive(
                        format!("ECC{}", b.pc * 2 + lane),
                        bit(md & (1 << lane) != 0),
                    )
                }));
            }
            let parity = !(u32::from(md).count_ones()
                + wire.count_ones()
                + dbi_bits.iter().filter(|v| **v).count() as u32)
                .is_multiple_of(2);
            if mr0 & 0x20 != 0 {
                events
                    .entry(data_at + pl * CK - 2 * HOLD)
                    .or_default()
                    .push(drive(
                        format!("DPAR{}", b.pc),
                        bit(parity ^ (corrupt && j == 0 && (i == 1 || i == 6))),
                    ));
            }
        }
    }
    // Controller releases after the last write of each PC, before read predrive.
    for pc in 0..2u8 {
        if let Some(last) = bursts.iter().filter(|b| b.pc == pc).map(|b| b.write).max() {
            let d = events.entry((last + 6 + pl) * CK).or_default();
            d.extend((0..32).map(|i| drive(format!("DQ{}", u32::from(pc) * 32 + i), Logic::Z)));
            d.extend((0..4).map(|i| drive(format!("DBI{}", u32::from(pc) * 4 + i), Logic::Z)));
            d.push(drive(format!("DPAR{pc}"), Logic::Z));
            d.extend((0..2).map(|i| drive(format!("ECC{}", pc * 2 + i), Logic::Z)));
        }
    }
    events
}
fn run(s: &mut ActPinSession, events: BTreeMap<u64, Vec<PinDrive>>) -> Result<(), (u64, String)> {
    for (at, drives) in events {
        while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
            s.advance(t, &[]).map_err(|e| (t.0, e))?;
        }
        s.advance(SimTime(at), &drives).map_err(|e| (at, e))?;
    }
    Ok(())
}
fn pins_at(
    snapshots: &[(u8, ReadPinSnapshot)],
    pc: u8,
    at: u64,
) -> &BTreeMap<String, hbm3_model::pins::ResolvedPin> {
    &snapshots
        .iter()
        .rev()
        .find(|(p, s)| *p == pc && s.at.0 <= at)
        .unwrap()
        .1
        .pins
}
#[test]
fn physical_parity_all_pl_dbi_and_pc_paths_read_back_and_report_without_rejecting() {
    for pl in 0..=4 {
        for dbi in [false, true] {
            let bursts = [
                burst(),
                Burst {
                    pc: 1,
                    write: 25,
                    read: 45,
                    value: 200,
                    ..burst()
                },
            ];
            let mut s = session(config(pl, dbi));
            run(&mut s, events(pl, dbi, &bursts, true)).unwrap();
            let snapshots = s.drain_read_pins();
            for b in bursts {
                for (i, data) in s.read_memory(address(b)).iter().enumerate() {
                    assert_eq!(data.value, b.value + i as u32);
                    assert_eq!(data.known_mask, u32::MAX);
                }
                assert_eq!(
                    pins_at(&snapshots, b.pc, (b.read + 6 + pl) * CK - CK / 2)["DPAR"].value,
                    Logic::X
                );
                for i in 0..8 {
                    let data = pins_at(&snapshots, b.pc, (b.read + 6) * CK + i * CK / 4);
                    let par = pins_at(&snapshots, b.pc, (b.read + 6 + pl) * CK + i * CK / 4);
                    let mut wire = 0u32;
                    let mut count = 0;
                    for lane in 0..32 {
                        let high = data[&format!("DQ{lane}")].value.known().unwrap();
                        count += u32::from(high);
                        if high {
                            wire |= 1 << lane;
                        }
                    }
                    for byte in 0..4 {
                        if dbi {
                            let high = data[&format!("DBI{byte}")].value.known().unwrap();
                            count += u32::from(high);
                            if high {
                                wire ^= 0xff << (byte * 8);
                            }
                        }
                    }
                    assert_eq!(wire, b.value + i as u32);
                    assert_eq!(par["DPAR"].value, bit(count % 2 != 0));
                }
                if pl > 0 {
                    assert_eq!(
                        pins_at(&snapshots, b.pc, (b.read + 8) * CK)["DQ0"].value,
                        Logic::Z
                    );
                    assert_ne!(
                        pins_at(&snapshots, b.pc, (b.read + 8).max(b.read + 6 + pl) * CK)["DPAR"]
                            .value,
                        Logic::Z
                    );
                }
                assert_eq!(
                    pins_at(&snapshots, b.pc, (b.read + 8 + pl) * CK)["DPAR"].value,
                    Logic::Z
                );
                assert_eq!(
                    s.bank(BankKey {
                        pc: b.pc,
                        sid: 0,
                        bank: b.bank
                    }),
                    BankState::Idle
                );
            }
            let high = (30 + pl) * CK;
            assert_eq!(pins_at(&snapshots, 0, high)["DERR"].value, Logic::One);
            assert_eq!(
                pins_at(&snapshots, 0, high + 2 * CK)["DERR"].value,
                Logic::Zero
            );
            assert_eq!(pins_at(&snapshots, 1, high)["DERR"].value, Logic::Zero);
            let state = s.inspect_core();
            let count = |rule: &str| {
                state
                    .physical_edges
                    .iter()
                    .filter(|e| e.evidence.rule == rule)
                    .count()
            };
            // WRITE trains: 16+4PL edges per PC; READ trains (now common
            // controller obligations too): 20+4PL edges per PC.
            assert_eq!(count("WRITE-WDQS-train"), 2 * (16 + 4 * pl) as usize);
            assert_eq!(count("READ-WDQS-train"), 2 * (20 + 4 * pl) as usize);
            assert!(
                state
                    .physical_edges
                    .iter()
                    .all(|e| e.status == Status::Confirmed)
            );
            assert_eq!(
                state
                    .diagnostics
                    .iter()
                    .filter(|d| d.kind == DiagnosticKind::DataParity)
                    .count(),
                2
            );
        }
    }
}
#[test]
fn seamless_parity_bursts_share_strobes_and_keep_associated_dbi_history() {
    // REF:4558: PL adds strobe cycles to one continuous train; odd PL is
    // not split (project contract, SPEC data parity paragraph).
    for pl in 0..=4 {
        let bursts = [
            burst(),
            Burst {
                bank: 4,
                write: 26,
                read: 46,
                value: 300,
                ..burst()
            },
        ];
        let mut s = session(config(pl, true));
        run(&mut s, events(pl, true, &bursts, false)).unwrap();
        let observations = s.drain_observations();
        assert_eq!(
            observations
                .iter()
                .filter(|o| o.kind == "ReadParityProduced")
                .count(),
            16
        );
        assert_eq!(
            observations
                .iter()
                .filter(|o| o.kind == "ReadStrobeOutput" && o.detail.contains("Rdqs"))
                .count(),
            (24 + 4 * pl) as usize
        );
        assert_eq!(
            observations
                .iter()
                .filter(|o| o.kind == "ReadStrobeOutput" && o.detail.contains("ParityPrecondition"))
                .count(),
            1
        );
        assert_eq!(
            observations
                .iter()
                .filter(|o| o.kind == "ReadStrobeOutput" && o.detail.contains("ParityRelease"))
                .count(),
            1
        );
        assert_eq!(
            s.inspect_core()
                .physical_edges
                .iter()
                .filter(|e| e.evidence.rule == "WRITE-WDQS-train")
                .count(),
            (24 + 4 * pl) as usize
        );
        assert!(
            !s.inspect_core()
                .diagnostics
                .iter()
                .any(|d| d.kind == DiagnosticKind::DataParity)
        );
        for b in bursts {
            assert!(
                s.read_memory(address(b))
                    .iter()
                    .all(|d| d.known_mask == u32::MAX)
            );
        }
    }
}
#[test]
fn missing_extended_write_edge_preserves_received_data_and_does_not_index_parity_as_dq() {
    for edge in [27, 31] {
        // DPAR data and its extra postamble, PL=4.
        let mut e = events(4, false, &[burst()], false);
        let time = 27 * CK + edge * CK / 4;
        e.get_mut(&time)
            .unwrap()
            .retain(|d| !d.pin.starts_with("WDQS"));
        let mut s = session(config(4, false));
        let (at, error) = run(&mut s, e).unwrap_err();
        assert_eq!(at, time);
        assert!(error.contains("missing WDQS"), "{error}");
        assert!(
            s.read_memory(address(burst()))
                .iter()
                .all(|d| d.known_mask == u32::MAX)
        );
        assert!(
            s.inspect_core()
                .physical_edges
                .iter()
                .any(|e| matches!(e.status, Status::Failed { .. }))
        );
    }
}
#[test]
fn dpar_hold_fault_is_unknown_with_native_sampling_cause_and_known_array_data() {
    let mut e = events(4, false, &[burst()], false);
    e.entry(32 * CK + LATCH + HOLD / 2)
        .or_default()
        .push(drive("DPAR0", Logic::Zero));
    let mut s = session(config(4, false));
    run(&mut s, e).unwrap();
    let state = s.inspect_core();
    assert!(state.diagnostics.iter().any(|d| {
        d.kind == DiagnosticKind::DataParity
            && d.causes
                .iter()
                .any(|c| matches!(c,Cause::Sampling(r) if r.pin == "DPAR" && !r.faults.is_empty()))
    }));
    assert!(
        s.read_memory(address(burst()))
            .iter()
            .all(|d| d.known_mask == u32::MAX)
    );
    let snapshots = s.drain_read_pins();
    assert_eq!(pins_at(&snapshots, 0, 34 * CK)["DERR"].value, Logic::X);
    assert_eq!(pins_at(&snapshots, 0, 36 * CK)["DERR"].value, Logic::Zero);
}
#[test]
fn legal_pre_does_not_wait_for_parity_postamble_and_snapshot_keeps_pending_tail() {
    let mut c = config(4, false);
    c.timings.get_mut(&Timing::Wr).unwrap().value = 4 * CK;
    c.auto_precharge.as_mut().unwrap().wr_cycles = 4;
    let mut s = session(c);
    let mut e = events(4, false, &[burst()], false);
    for d in e.get_mut(&(34 * CK - 2 * HOLD)).unwrap() {
        if let Some(i) = d
            .pin
            .strip_prefix('R')
            .and_then(|i| i.parse::<usize>().ok())
        {
            d.value = bit([
                true, false, false, false, false, false, false, false, false, false,
            ][i]);
        }
    }
    for (at, drives) in e.iter().filter(|(at, _)| **at <= CUT) {
        let at = *at;
        while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
            s.advance(t, &[]).unwrap();
        }
        s.advance(SimTime(at), drives).unwrap();
    }
    assert!(matches!(
        s.bank(BankKey {
            pc: 0,
            sid: 0,
            bank: 0
        }),
        BankState::Precharging { .. }
    ));
    let state = s.inspect_core();
    assert_eq!(
        state.operations[0].fact(FactKey::RowCloseReady).at,
        SimTime(34 * CK)
    );
    assert_eq!(
        state.operations[0].fact(FactKey::RowCloseReady).status,
        Status::Confirmed
    );
    assert!(
        state
            .physical_edges
            .iter()
            .any(|e| e.at > SimTime(34 * CK) && e.status == Status::Planned)
    );
    let bytes = s.snapshot_bytes("physical-parity-tail").unwrap();
    let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "physical-parity-tail").unwrap();
    let tail: BTreeMap<_, _> = e
        .into_iter()
        .filter(|(at, _)| CUT < *at && *at <= 35 * CK + HOLD)
        .collect();
    run(&mut s, tail.clone()).unwrap();
    run(&mut restored, tail).unwrap();
    assert_eq!(
        s.snapshot_bytes("physical-parity-tail").unwrap(),
        restored.snapshot_bytes("physical-parity-tail").unwrap()
    );
}

#[test]
fn physical_metadata_roundtrip_dbi_and_delayed_parity_use_original_ecc_ui() {
    for pl in [0, 2, 4] {
        let bursts = [
            Burst {
                write: 28,
                read: 48,
                ..burst()
            },
            Burst {
                pc: 1,
                write: 29,
                read: 49,
                value: 200,
                ..burst()
            },
        ];
        let mut c = config(pl, true);
        c.features.push("metadata".into());
        let mut s = session(c);
        run(&mut s, events_mode(pl, true, &bursts, true, true, 0x37)).unwrap();
        let snapshots = s.drain_read_pins();
        for b in bursts {
            for (i, d) in s.read_memory(address(b)).iter().enumerate() {
                assert_eq!(d.value, b.value + i as u32);
                assert_eq!(
                    d.metadata,
                    Some(hbm3_model::memory::Metadata {
                        value: (i as u8 + b.pc) % 4,
                        known_mask: 3
                    })
                );
            }
            let first = (b.read + 6) * CK;
            assert_eq!(
                pins_at(&snapshots, b.pc, first - CK)["ECC1"].value,
                Logic::Zero
            );
            assert_eq!(
                pins_at(&snapshots, b.pc, first - CK)["ECC0"].value,
                Logic::Z
            );
            assert_eq!(
                pins_at(&snapshots, b.pc, first - CK / 2)["ECC0"].value,
                Logic::Zero
            );
            for i in 0..8 {
                let data = pins_at(&snapshots, b.pc, first + i * CK / 4);
                let meta: u8 = (0..2).fold(0, |v, lane| {
                    v | (u8::from(data[&format!("ECC{lane}")].value.known().unwrap()) << lane)
                });
                assert_eq!(meta, (i as u8 + b.pc) % 4);
                let count = (0..32)
                    .chain(32..38)
                    .map(|lane| {
                        let pin = if lane < 32 {
                            format!("DQ{lane}")
                        } else if lane < 36 {
                            format!("DBI{}", lane - 32)
                        } else {
                            format!("ECC{}", lane - 36)
                        };
                        u32::from(data[&pin].value.known().unwrap())
                    })
                    .sum::<u32>();
                assert_eq!(
                    pins_at(&snapshots, b.pc, first + pl * CK + i * CK / 4)["DPAR"].value,
                    bit(!count.is_multiple_of(2))
                );
            }
            assert_eq!(
                pins_at(&snapshots, b.pc, first + 2 * CK)["ECC0"].value,
                Logic::Z
            );
        }
        assert_eq!(
            s.inspect_core()
                .diagnostics
                .iter()
                .filter(|d| d.kind == DiagnosticKind::DataParity)
                .count(),
            2
        );
        assert!(
            s.inspect_core()
                .operations
                .iter()
                .filter(|p| p.is_write())
                .all(|p| p.mode.mr9 == Some(1))
        );
    }
}
#[test]
fn physical_ecc_hold_fault_retains_known_dq_and_native_metadata_cause() {
    let b = Burst {
        write: 28,
        read: 48,
        ..burst()
    };
    let mut c = config(4, true);
    c.features.push("metadata".into());
    let mut e = events_mode(4, true, &[b], false, true, 0x37);
    e.entry(32 * CK + LATCH + HOLD / 2)
        .or_default()
        .push(drive("ECC0", Logic::One));
    let mut s = session(c);
    let (_, error) = run(&mut s, e).unwrap_err();
    assert!(error.contains("setup/hold"), "{error}");
    let data = s.read_memory(address(b));
    assert_eq!(data[0].value, 100);
    assert_eq!(data[0].known_mask, u32::MAX);
    assert_eq!(data[0].metadata.unwrap().known_mask, 2);
    let evidence = s.read_memory_evidence(address(b));
    assert!(evidence[0].metadata_unknown.iter().any(
        |u| matches!(&u.cause,hbm3_model::data_trust::UnknownCause::Sampling(r) if r.pin=="ECC0")
    ));
}
#[test]
fn wpar_and_rpar_independent_mr0_bits_select_only_the_matching_physical_train() {
    for mr0 in [0x24, 0x14] {
        let mut s = session(config(4, false));
        run(&mut s, events_mode(4, false, &[burst()], false, false, mr0)).unwrap();
        let observations = s.drain_observations();
        assert_eq!(
            observations
                .iter()
                .filter(|o| o.kind == "WriteParityChecked")
                .count(),
            if mr0 & 0x20 != 0 { 8 } else { 0 }
        );
        assert_eq!(
            observations
                .iter()
                .filter(|o| o.kind == "ReadParityProduced")
                .count(),
            if mr0 & 0x10 != 0 { 8 } else { 0 }
        );
        assert_eq!(
            observations
                .iter()
                .filter(|o| o.kind == "ReadStrobeOutput" && o.detail.contains("Rdqs"))
                .count(),
            if mr0 & 0x10 != 0 { 32 } else { 16 }
        );
        assert!(
            s.read_memory(address(burst()))
                .iter()
                .all(|d| d.known_mask == u32::MAX)
        );
    }
}

#[test]
fn physical_ecc_correction_sev_and_parity_are_latched_independent_per_pc_and_snapshot() {
    use hbm3_model::{
        ecc::{ReadOutcome, Severity},
        memory::{Beat, Metadata},
    };
    let pl = 4;
    let bursts = [
        Burst {
            write: 28,
            read: 48,
            ..burst()
        },
        Burst {
            pc: 1,
            write: 29,
            read: 49,
            value: 200,
            ..burst()
        },
    ];
    let mut c = config(pl, true);
    c.features.extend(["metadata".into(), "on_die_ecc".into()]);
    let mut s = session(c);
    let mut e = events_mode(pl, true, &bursts, false, true, 0x37);
    let mr9_fall = 5 * CK + CK / 2 - 20_000;
    // The helper sets MD=1; SEVR is OP1 on falling C4 (Table 30).
    e.get_mut(&mr9_fall)
        .unwrap()
        .iter_mut()
        .find(|d| d.pin == "C4")
        .unwrap()
        .value = Logic::One;
    let mut restored = None;
    for (at, drives) in e {
        for core in std::iter::once(&mut s).chain(restored.iter_mut()) {
            while let Some(t) = core.next_completion().filter(|t| t.0 < at) {
                core.advance(t, &[]).unwrap();
            }
            if at == 53 * CK {
                let plans = core.inspect_core().operations;
                let outcomes: Vec<_> = plans
                    .iter()
                    .filter(|p| !p.is_write())
                    .map(|p| ReadOutcome {
                        transfer: p.id.clone(),
                        severity: if p.address.pc == 0 {
                            Severity::Ces
                        } else {
                            Severity::Ue
                        },
                        output: if p.address.pc == 0 {
                            Some(std::array::from_fn(|i| Beat {
                                value: 1000 + i as u32,
                                known_mask: u32::MAX,
                                metadata: Some(Metadata {
                                    value: (i as u8 + 1) % 4,
                                    known_mask: 3,
                                }),
                            }))
                        } else {
                            None
                        },
                        ces_above_threshold: if p.address.pc == 0 { Some(true) } else { None },
                        source: "synthetic external ECC result; original Tables 59/60".into(),
                    })
                    .collect();
                assert_eq!(outcomes.len(), 2);
                core.advance_with_ecc(SimTime(at), &drives, &outcomes)
                    .unwrap();
            } else {
                core.advance(SimTime(at), &drives).unwrap();
            }
        }
        if at == 53 * CK + CK / 2 {
            let bytes = s
                .snapshot_bytes("physical-ECC-latched-before-data")
                .unwrap();
            restored = Some(
                ActPinSession::from_snapshot_bytes(&bytes, "physical-ECC-latched-before-data")
                    .unwrap(),
            );
        }
    }
    let snapshots = s.drain_read_pins();
    let mut restored = restored.unwrap();
    assert_eq!(
        serde_json::to_value(&snapshots).unwrap(),
        serde_json::to_value(restored.drain_read_pins()).unwrap()
    );
    assert_eq!(s.drain_observations(), restored.drain_observations());
    for b in bursts {
        assert!(
            s.read_memory(address(b))
                .iter()
                .enumerate()
                .all(|(i, v)| v.value == b.value + i as u32 && v.known_mask == u32::MAX)
        );
        let first = (b.read + 6) * CK;
        assert_eq!(
            pins_at(&snapshots, b.pc, first - CK)["SEV1"].value,
            Logic::Zero
        );
        assert_eq!(
            pins_at(&snapshots, b.pc, first - CK / 2)["SEV0"].value,
            Logic::Zero
        );
        for i in 0..8 {
            let pins = pins_at(&snapshots, b.pc, first + i * CK / 4);
            let sev = if i < 4 {
                [Logic::Zero; 2]
            } else if b.pc == 0 {
                [Logic::One, Logic::Zero]
            } else {
                [Logic::Zero, Logic::One]
            };
            assert_eq!([pins["SEV0"].value, pins["SEV1"].value], sev);
            if b.pc == 0 {
                let mut logical = 0;
                let mut ones = 0;
                for lane in 0..32 {
                    let high = pins[&format!("DQ{lane}")].value.known().unwrap();
                    ones += u32::from(high);
                    if high {
                        logical |= 1 << lane;
                    }
                }
                for byte in 0..4 {
                    let high = pins[&format!("DBI{byte}")].value.known().unwrap();
                    ones += u32::from(high);
                    if high {
                        logical ^= 0xff << (byte * 8);
                    }
                }
                for lane in 0..2 {
                    ones += u32::from(pins[&format!("ECC{lane}")].value.known().unwrap());
                }
                assert_eq!(logical, 1000 + i as u32);
                // SEV is deliberately absent from parity, even when one SEV bit is HIGH.
                assert_eq!(
                    pins_at(&snapshots, b.pc, first + pl * CK + i * CK / 4)["DPAR"].value,
                    bit(!ones.is_multiple_of(2))
                );
            } else {
                assert!((0..32).all(|lane| pins[&format!("DQ{lane}")].value == Logic::X));
                assert_eq!(
                    pins_at(&snapshots, b.pc, first + pl * CK + i * CK / 4)["DPAR"].value,
                    Logic::X
                );
            }
        }
        assert_eq!(
            pins_at(&snapshots, b.pc, first + 2 * CK)["SEV0"].value,
            Logic::Z
        );
    }
}
#[test]
fn severity_predrive_history_release_disable_and_contention_are_resolved_without_dbi() {
    use hbm3_model::{
        memory::Beat,
        read_pins::{ReadPinAction, ReadPinBus},
    };
    let mut bus = ReadPinBus::new().unwrap();
    bus.advance(
        SimTime(0),
        &[],
        &[
            ReadPinAction::ReadSeverity(true),
            ReadPinAction::ReadDbi(true),
            ReadPinAction::PreconditionOdd,
            ReadPinAction::PreconditionEven,
        ],
    )
    .unwrap();
    assert_eq!(bus.inspect("SEV0").unwrap().value, Logic::Zero);
    let data = bus
        .advance(
            SimTime(1),
            &[],
            &[
                ReadPinAction::Data(Beat {
                    value: 0,
                    known_mask: u32::MAX,
                    ..Default::default()
                }),
                ReadPinAction::Severity([Logic::One, Logic::Zero]),
            ],
        )
        .unwrap();
    assert_eq!(data.pins["SEV0"].value, Logic::One);
    assert_eq!(data.pins["SEV1"].value, Logic::Zero);
    bus.advance(SimTime(2), &[], &[ReadPinAction::Release])
        .unwrap();
    assert_eq!(bus.inspect("SEV0").unwrap().value, Logic::Z);
    bus.advance(
        SimTime(3),
        &[],
        &[
            ReadPinAction::PreconditionOdd,
            ReadPinAction::PreconditionEven,
        ],
    )
    .unwrap();
    assert_eq!(bus.inspect("SEV0").unwrap().value, Logic::One);
    let contested = bus
        .advance(SimTime(4), &[drive("SEV0", Logic::Zero)], &[])
        .unwrap();
    assert!(contested.pins["SEV0"].contention);
    assert_eq!(contested.pins["SEV0"].value, Logic::X);
    bus.advance(
        SimTime(5),
        &[drive("SEV0", Logic::Z)],
        &[ReadPinAction::ReadSeverity(false)],
    )
    .unwrap();
    assert_eq!(bus.inspect("SEV0").unwrap().value, Logic::Z);
    bus.advance(
        SimTime(6),
        &[],
        &[
            ReadPinAction::ResetHistory,
            ReadPinAction::ReadSeverity(true),
            ReadPinAction::PreconditionEven,
        ],
    )
    .unwrap();
    assert_eq!(bus.inspect("SEV0").unwrap().value, Logic::Zero);
}

#[test]
fn physical_ecc_engine_test_uses_metadata_vectors_without_act_and_retains_dbi_parity() {
    for (cw1, dbi) in [(false, false), (true, true)] {
        let pl = 4;
        let b = Burst {
            write: 28,
            read: 48,
            ..burst()
        };
        let mut c = config(pl, dbi);
        c.features.extend([
            "metadata".into(),
            "on_die_ecc".into(),
            "ecc_engine_test".into(),
        ]);
        let mut e = events_mode(pl, dbi, &[b], false, true, if dbi { 0x37 } else { 0x34 });
        // Keep the row bus RNOP throughout: engine WR/RD require no ACT.
        for drives in e.values_mut() {
            for d in drives {
                if d.pin.starts_with('R') {
                    d.value = Logic::One;
                }
            }
        }
        let md_mode = mrs(9, 7 | if cw1 { 8 } else { 0 });
        for (half, bits) in md_mode.iter().enumerate() {
            let at = 5 * CK + half as u64 * CK / 2 - 2 * HOLD;
            for (lane, value) in bits.iter().enumerate() {
                e.get_mut(&at)
                    .unwrap()
                    .iter_mut()
                    .find(|d| d.pin == format!("C{lane}"))
                    .unwrap()
                    .value = bit(*value);
            }
        }
        // READ is plain RD; AP is forbidden in engine test mode.
        e.get_mut(&(b.read * CK - 2 * HOLD))
            .unwrap()
            .iter_mut()
            .find(|d| d.pin == "C3")
            .unwrap()
            .value = Logic::Zero;
        for i in 0..8 {
            let data_at = (b.write + 4) * CK + i * CK / 4;
            let inv = [dbi, false, dbi && i % 2 == 0, false];
            let logical = if cw1 { u32::MAX } else { 0 };
            let wire = inv.iter().enumerate().fold(logical, |v, (byte, inv)| {
                if *inv { v ^ (0xff << (byte * 8)) } else { v }
            });
            let md: u8 = (if cw1 { 3 } else { 0 }) ^ if i == 2 { 2 } else { 0 };
            let d = e.get_mut(&(data_at - 2 * HOLD)).unwrap();
            for lane in 0..32 {
                d.iter_mut()
                    .find(|d| d.pin == format!("DQ{lane}"))
                    .unwrap()
                    .value = bit(wire & (1 << lane) != 0);
            }
            for lane in 0..2 {
                d.iter_mut()
                    .find(|d| d.pin == format!("ECC{lane}"))
                    .unwrap()
                    .value = bit(md & (1 << lane) != 0);
            }
            let odd = !(wire.count_ones()
                + u32::from(md).count_ones()
                + inv.iter().filter(|b| **b).count() as u32)
                .is_multiple_of(2);
            e.get_mut(&(data_at + pl * CK - 2 * HOLD))
                .unwrap()
                .iter_mut()
                .find(|d| d.pin == "DPAR0")
                .unwrap()
                .value = bit(odd);
        }
        let mut s = session(c);
        run(&mut s, e).unwrap();
        assert!(s.inspect_core().banks.is_empty());
        assert!(
            s.read_memory(BurstAddress {
                row: 0,
                ..address(b)
            })
            .iter()
            .all(|b| b.known_mask == 0)
        );
        assert!(
            s.inspect_core()
                .diagnostics
                .iter()
                .all(|d| d.kind != DiagnosticKind::DataParity)
        );
        let snapshots = s.drain_read_pins();
        for i in 0..8 {
            let data = pins_at(&snapshots, 0, (b.read + 6) * CK + i * CK / 4);
            let mut value = 0;
            let mut ones = 0;
            for lane in 0..32 {
                let high = data[&format!("DQ{lane}")].value.known().unwrap();
                ones += u32::from(high);
                if high {
                    value |= 1 << lane;
                }
            }
            for byte in 0..4 {
                if dbi {
                    let high = data[&format!("DBI{byte}")].value.known().unwrap();
                    ones += u32::from(high);
                    if high {
                        value ^= 0xff << (byte * 8);
                    }
                }
            }
            assert_eq!(value, if cw1 { u32::MAX } else { 0 });
            for lane in 0..2 {
                assert_eq!(data[&format!("ECC{lane}")].value, bit(cw1));
                ones += u32::from(cw1);
            }
            assert_eq!(
                [data["SEV0"].value, data["SEV1"].value],
                if i < 4 {
                    [Logic::Zero; 2]
                } else {
                    [Logic::One, Logic::Zero]
                }
            );
            assert_eq!(
                pins_at(&snapshots, 0, (b.read + 6 + pl) * CK + i * CK / 4)["DPAR"].value,
                bit(!ones.is_multiple_of(2))
            );
        }
        let output: Vec<_> = s
            .drain_observations()
            .into_iter()
            .filter(|o| o.kind == "ReadSeverityProduced")
            .collect();
        assert_eq!(output.len(), 8);
        for o in output {
            let v: hbm3_model::ecc::SeverityOutput = serde_json::from_str(&o.detail).unwrap();
            assert_eq!(v.outcome.severity, hbm3_model::ecc::Severity::Ces);
            assert_eq!(
                v.outcome.returned_data,
                hbm3_model::ecc::DataOrigin::TestBaseline
            );
        }
    }
}

/// Phase 8.1: a PinStack takes the same per-channel ECC evidence as a lone
/// pin session. Two channels run the same pin waveform; channel e gets UE
/// for PC0 where channel a gets CEs. Each channel's observations and
/// memory equal a lone session fed that channel's outcomes; evidence for an
/// absent channel is refused.
#[test]
fn pin_stack_routes_ecc_evidence_to_its_channel_only() {
    use hbm3_model::{
        ecc::{ReadOutcome, Severity},
        memory::Beat,
        pin_stack::{PinStack, PinStackStep},
    };
    let pl = 4;
    let bursts = [Burst {
        write: 28,
        read: 48,
        ..burst()
    }];
    let mut c = config(pl, true);
    c.features.extend(["metadata".into(), "on_die_ecc".into()]);
    let e = events_mode(pl, true, &bursts, false, true, 0x37);
    let outcome = |plans: &[hbm3_model::contracts::OperationPlan], ue: bool| -> Vec<ReadOutcome> {
        plans
            .iter()
            .filter(|p| !p.is_write())
            .map(|p| ReadOutcome {
                transfer: p.id.clone(),
                severity: if ue { Severity::Ue } else { Severity::Ces },
                output: (!ue).then(|| {
                    std::array::from_fn(|i| Beat {
                        value: 7000 + i as u32,
                        known_mask: u32::MAX,
                        metadata: None,
                    })
                }),
                ces_above_threshold: (!ue).then_some(false),
                source: "synthetic external ECC result; original Tables 59/60".into(),
            })
            .collect()
    };
    let mut stack = PinStack::new(BTreeMap::from([
        (0, session(c.clone())),
        (4, session(c.clone())),
    ]))
    .unwrap();
    let mut lone: BTreeMap<u8, ActPinSession> = [
        (0, session(c.clone()).on_channel(0)),
        (4, session(c).on_channel(4)),
    ]
    .into();
    for (at, drives) in e {
        while let Some(t) = stack.next_completion().filter(|t| t.0 < at) {
            stack
                .advance(PinStackStep {
                    at: t,
                    ..Default::default()
                })
                .unwrap();
        }
        let mut step = PinStackStep {
            at: SimTime(at),
            channels: [(0, drives.clone()), (4, drives.clone())].into(),
            ..Default::default()
        };
        for (&channel, s) in &mut lone {
            while let Some(t) = s.next_completion().filter(|t| t.0 < at) {
                s.advance(t, &[]).unwrap();
            }
            if at == 53 * CK {
                let outcomes = outcome(&s.inspect_core().operations, channel == 4);
                assert_eq!(outcomes.len(), 1);
                s.advance_with_ecc(SimTime(at), &drives, &outcomes).unwrap();
                step.ecc_reads.insert(channel, outcomes);
            } else {
                s.advance(SimTime(at), &drives).unwrap();
            }
        }
        if at == 53 * CK {
            let mut bad = step.clone();
            bad.ecc_reads.insert(9, vec![]);
            assert!(
                stack
                    .clone()
                    .advance(bad)
                    .unwrap_err()
                    .contains("channel 9")
            );
        }
        stack.advance(step).unwrap();
    }
    let observations = stack.drain_observations();
    for (&channel, s) in &mut lone {
        let mine: Vec<_> = observations
            .iter()
            .filter(|(c, _)| *c == channel)
            .map(|(_, o)| o.clone())
            .collect();
        let mut theirs = s.drain_observations();
        let mut mine = mine;
        // Same-time observations may be drained in a different order.
        let key = |o: &hbm3_model::device::Observation| serde_json::to_string(o).unwrap();
        mine.sort_by_key(key);
        theirs.sort_by_key(key);
        if let Some(i) = (0..mine.len().max(theirs.len())).find(|&i| mine.get(i) != theirs.get(i)) {
            panic!(
                "channel {channel} differs at {i}: stack {:?} lone {:?}",
                mine.get(i),
                theirs.get(i)
            );
        }
        let memory = stack
            .channel(channel)
            .unwrap()
            .read_memory(address(bursts[0]));
        assert_eq!(memory, s.read_memory(address(bursts[0])));
    }
    // The evidence really differed per channel: e's UE is not a's CEs.
    let of = |c: u8| -> Vec<String> {
        observations
            .iter()
            .filter(|(x, _)| *x == c)
            .map(|(_, o)| format!("{}{}", o.kind, o.detail).replace("pin-", ""))
            .collect()
    };
    assert_ne!(of(0), of(4));
}
