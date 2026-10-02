use hbm3_model::{
    act::Catalog,
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, BankState},
    memory::BurstAddress,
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
fn run(write: bool, second_mrs: u64, bad_row: Option<u64>) -> (ActPinSession, Option<String>) {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let m: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.features.push("mrs".into());
    c.mrs = m.mrs;
    let mut s = ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic MRS pin fixture".into(),
    )
    .unwrap();
    let act = Catalog::embedded()
        .unwrap()
        .encode(
            "0000",
            Address {
                channel: 0,
                pc: 0,
                sid: 0,
                bank: 0,
                row: 7,
            },
        )
        .unwrap();
    let mut events = BTreeMap::<u64, Vec<PinDrive>>::new();
    events.insert(
        0,
        vec![
            drive("CK_t".into(), false),
            drive("CK_c".into(), true),
            drive("WDQS0_t".into(), false),
            drive("WDQS0_c".into(), true),
        ],
    );
    for half in 2..=if write { 106 } else { 72 } {
        let at = half * CK / 2;
        let mut row = if (28..=30).contains(&half) {
            act[(half - 28) as usize]
        } else {
            [true; 10]
        };
        if bad_row == Some(half) {
            row = [
                true, false, true, false, false, false, false, false, false, false,
            ];
        }
        let col = if half == 2 || half == 3 {
            mrs(1, 6)[(half - 2) as usize]
        } else if half == second_mrs * 2 || half == second_mrs * 2 + 1 {
            mrs(2, 8)[(half - second_mrs * 2) as usize]
        } else {
            match half {
                50 => [true, false, !write, write, false, false, false, false],
                51 => [false, false, false, true, true, false, false, false],
                _ => [true; 8],
            }
        };
        let updates = events.entry(at - 20_000).or_default();
        updates.extend(
            row.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("R{i}"), b)),
        );
        updates.extend(
            col.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("C{i}"), b)),
        );
        events.entry(at).or_default().extend([
            drive("CK_t".into(), half % 2 == 0),
            drive("CK_c".into(), half % 2 != 0),
        ]);
        events.entry(at + 10_000).or_default();
    }
    for edge in 0..if write { 16 } else { 20 } {
        let at = if write { 30 * CK } else { 31 * CK } + edge * CK / 4;
        events.entry(at).or_default().extend([
            drive("WDQS0_t".into(), edge % 2 == 0),
            drive("WDQS0_c".into(), edge % 2 != 0),
        ]);
        events.entry(at + 10_000).or_default();
        if write && (4..12).contains(&edge) {
            let value = 100 + (edge - 4) as u32;
            events
                .entry(at - 20_000)
                .or_default()
                .extend((0..32).map(|i| drive(format!("DQ{i}"), value & (1 << i) != 0)));
        }
    }
    for (at, drives) in events {
        if let Err(e) = s.advance(SimTime(at), &drives) {
            return (s, Some(e));
        }
    }
    (s, None)
}
#[test]
fn mrs_rl_and_wl_drive_subsequent_read_write_strobes_and_ap_reference() {
    for write in [false, true] {
        let (mut s, error) = run(write, 5, None);
        assert!(error.is_none(), "{error:?}");
        assert_eq!(s.mode_register(1).unwrap(), Some(6));
        assert_eq!(s.mode_register(2).unwrap(), Some(8));
        let trace = s.drain_observations();
        if write {
            assert!(trace.iter().any(|o| o.kind == "AutoPrechargeStarted"
                && o.at == SimTime(43 * CK)
                && o.detail.contains("until_fs=53000000")));
            assert_eq!(
                s.bank(BankKey {
                    pc: 0,
                    sid: 0,
                    bank: 0
                }),
                BankState::Idle
            );
            let data = s.read_memory(BurstAddress {
                channel: 0,
                pc: 0,
                sid: 0,
                bank: 0,
                row: 7,
                column: 3,
            });
            for (i, b) in data.into_iter().enumerate() {
                assert_eq!(b.value, 100 + i as u32);
                assert_eq!(b.known_mask, u32::MAX);
            }
        } else {
            let reads: Vec<_> = trace
                .iter()
                .filter(|o| o.kind == "ReadBeatProduced")
                .collect();
            assert_eq!(reads.len(), 8);
            assert_eq!(reads[0].at, SimTime(33 * CK));
            assert!(trace.iter().any(|o| o.kind == "ReadStrobeOutput"
                && o.at == SimTime(32 * CK)
                && o.detail.contains("Rdqs(Rising)")));
        }
    }
}
#[test]
fn mrs_rejects_non_rnop_on_either_row_edge_before_side_effects() {
    for half in [2, 3] {
        let (s, error) = run(false, 5, Some(half));
        assert!(error.unwrap().contains("MRS requires RNOP"));
        assert_eq!(s.mode_register(1).unwrap(), Some(4));
        assert_eq!(
            s.bank(BankKey {
                pc: 0,
                sid: 0,
                bank: 0
            }),
            BankState::Idle
        );
    }
}
#[test]
fn pin_mrs_uses_core_tmrd_and_does_not_latch_rejected_rl() {
    let (s, error) = run(false, 4, None);
    assert!(error.unwrap().contains("MRS timing violation"));
    assert_eq!(s.mode_register(1).unwrap(), Some(6));
    assert_eq!(s.mode_register(2).unwrap(), Some(6));
}

#[test]
fn pin_mr8_arfm_override_and_rfm_use_the_same_core_and_survive_partial_mrs_snapshot() {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-arfm.json")).unwrap();
    c.features.retain(|f| f != "mbist");
    c.device_identity.as_mut().unwrap().rfm = Some(false);
    c.device_identity.as_mut().unwrap().rfm_levels[0] = None;
    let mut s = ActPinSession::with_columns(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "ARFM Table 36/37 pin fixture".into(),
    )
    .unwrap();
    s.advance(
        SimTime(0),
        &[drive("CK_t".into(), false), drive("CK_c".into(), true)],
    )
    .unwrap();
    let b = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    let act = Catalog::embedded()
        .unwrap()
        .encode(
            "0000",
            Address {
                channel: 0,
                pc: 0,
                sid: 0,
                bank: 0,
                row: 7,
            },
        )
        .unwrap();
    for half in 2..=166 {
        let at = half * CK / 2;
        let mut row = [true; 10];
        match half {
            24..=26 => row = act[(half - 24) as usize],
            80 => {
                row = [false; 10];
                row[0] = true;
            }
            104 | 164 => {
                row = [false; 10];
                row[2] = true;
            }
            _ => {}
        }
        let col = match half {
            2..=3 => mrs(8, 0x30)[(half - 2) as usize],
            140..=141 => mrs(8, 0)[(half - 140) as usize],
            _ => [true; 8],
        };
        let mut updates: Vec<_> = row
            .into_iter()
            .enumerate()
            .map(|(i, b)| drive(format!("R{i}"), b))
            .collect();
        updates.extend(
            col.into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("C{i}"), b)),
        );
        s.advance(SimTime(at - 20_000), &updates).unwrap();
        s.advance(
            SimTime(at),
            &[
                drive("CK_t".into(), half % 2 == 0),
                drive("CK_c".into(), half % 2 != 0),
            ],
        )
        .unwrap();
        if half == 2 || half == 141 {
            let bytes = s.snapshot_bytes("arfm-pin").unwrap();
            s = ActPinSession::from_snapshot_bytes(&bytes, "arfm-pin").unwrap();
            assert_eq!(bytes, s.snapshot_bytes("arfm-pin").unwrap());
        }
        s.advance(SimTime(at + 10_000), &[]).unwrap();
        if half == 26 {
            assert_eq!(s.inspect_core().raa.unwrap().counts, vec![(b, 1)]);
        }
        if half == 105 {
            assert_eq!(s.bank(b), BankState::Refreshing { until: 62 * CK });
            assert_eq!(s.mode_register(8).unwrap(), Some(0x30));
            assert!(s.inspect_core().raa.unwrap().counts.is_empty());
        }
    }
    assert_eq!(s.mode_register(8).unwrap(), Some(0));
    assert!(!s.inspect_core().raa.unwrap().required);
    assert_eq!(s.bank(b), BankState::Idle);
}
