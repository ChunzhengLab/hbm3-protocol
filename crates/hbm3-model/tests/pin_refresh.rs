use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, BankState},
    pins::*,
    types::{SimDuration, SimTime},
};
const CK: u64 = 1_000_000;
fn drive(pin: String, bit: bool) -> PinDrive {
    PinDrive {
        pin,
        driver: Driver::Controller,
        value: if bit { Logic::One } else { Logic::Zero },
    }
}
#[test]
fn row_pins_refresh_bank_or_whole_pc_and_release_at_exact_rfc() {
    for (all, management, required) in [
        (false, false, true),
        (true, false, true),
        (false, true, true),
        (true, true, true),
        (false, true, false),
        (true, true, false),
    ] {
        let mut c: Config = serde_json::from_str(if management {
            include_str!("../../../profiles/synthetic-rfm.json")
        } else {
            include_str!("../../../profiles/synthetic-refresh.json")
        })
        .unwrap();
        c.features.retain(|feature| feature != "mbist");
        if !required {
            c.device_identity.as_mut().unwrap().rfm = Some(false);
        }
        let mut s = ActPinSession::new(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic REF fixture".into(),
        )
        .unwrap();
        s.advance(
            SimTime(0),
            &[drive("CK_t".into(), false), drive("CK_c".into(), true)],
        )
        .unwrap();
        let recovery = if all { 40 } else { 10 };
        for half in 2..=2 * (recovery + 1) {
            let at = half * CK / 2;
            let mut bits = [true; 10];
            if half == 2 {
                bits = if all {
                    [
                        true, true, false, false, false, false, false, false, false, false,
                    ]
                } else {
                    [false; 10]
                };
            }
            if half == 2 && management {
                bits[if all { 8 } else { 2 }] = true;
            }
            let drives: Vec<_> = bits
                .into_iter()
                .enumerate()
                .map(|(i, b)| drive(format!("R{i}"), b))
                .collect();
            s.advance(SimTime(at - 20_000), &drives).unwrap();
            s.advance(
                SimTime(at),
                &[
                    drive("CK_t".into(), half % 2 == 0),
                    drive("CK_c".into(), half % 2 != 0),
                ],
            )
            .unwrap();
            s.advance(SimTime(at + 10_000), &[]).unwrap();
            let bank = BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            };
            if half == 2 && (!management || required) {
                assert_eq!(
                    s.bank(bank),
                    BankState::Refreshing {
                        until: (1 + recovery) * CK
                    }
                );
                assert_eq!(s.bank(BankKey { pc: 1, ..bank }), BankState::Idle);
                assert_eq!(
                    s.bank(BankKey { bank: 1, ..bank }),
                    if all {
                        BankState::Refreshing {
                            until: (1 + recovery) * CK,
                        }
                    } else {
                        BankState::Idle
                    }
                );
            }
            if half == 2 && management && !required {
                assert_eq!(s.bank(bank), BankState::Idle);
            }
            if half == 2 * (recovery + 1) {
                assert_eq!(s.bank(bank), BankState::Idle);
            }
        }
    }
}

#[test]
fn rfm_pin_execution_preserves_written_data_and_activity_counts_across_snapshot() {
    let mut config: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-rfm.json")).unwrap();
    config.features.retain(|feature| feature != "mbist");
    let mut session = ActPinSession::with_data_strobes(
        config.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic RFM pin fixture; Table 30 and section 6.3.2.7".into(),
    )
    .unwrap();
    #[derive(serde::Deserialize)]
    struct Batch {
        at: SimTime,
        drives: Vec<PinDrive>,
    }
    for line in include_str!("../../../scenarios/pin-rw.jsonl")
        .lines()
        .skip(1)
    {
        let batch: Batch = serde_json::from_str(line).unwrap();
        session.advance(batch.at, &batch.drives).unwrap();
    }
    session.advance(SimTime(41_010_000), &[]).unwrap();
    let initial = session.inspect_core().raa.unwrap().counts;
    assert_eq!(
        initial,
        vec![
            (
                BankKey {
                    pc: 0,
                    sid: 0,
                    bank: 0
                },
                1
            ),
            (
                BankKey {
                    pc: 1,
                    sid: 0,
                    bank: 0
                },
                1
            )
        ]
    );
    for half in 83..=190 {
        let at = half * CK / 2;
        let mut bits = [true; 10];
        match half {
            84 | 86 => {
                // PREab, PC0 then PC1; recovery is 10 CK.
                bits[1] = false;
                bits[3] = half == 86;
            }
            108 => {
                // RFMpb, PC0 bank0.
                bits = [false; 10];
                bits[2] = true;
            }
            110 => {
                // RFMab, PC1.
                bits[2] = false;
            }
            _ => {}
        }
        let drives: Vec<_> = bits
            .into_iter()
            .enumerate()
            .map(|(i, b)| drive(format!("R{i}"), b))
            .collect();
        session.advance(SimTime(at - 20_000), &drives).unwrap();
        session
            .advance(
                SimTime(at),
                &[
                    drive("CK_t".into(), half % 2 == 0),
                    drive("CK_c".into(), half % 2 != 0),
                ],
            )
            .unwrap();
        if half == 108 || half == 110 {
            // Persist the pending hold confirmation, not just the completed command.
            let bytes = session.snapshot_bytes("rfm-pin-test").unwrap();
            session = ActPinSession::from_snapshot_bytes(&bytes, "rfm-pin-test").unwrap();
            assert_eq!(bytes, session.snapshot_bytes("rfm-pin-test").unwrap());
        }
        session.advance(SimTime(at + 10_000), &[]).unwrap();
        if half == 108 {
            assert_eq!(
                session.inspect_core().raa.unwrap().counts,
                vec![(
                    BankKey {
                        pc: 1,
                        sid: 0,
                        bank: 0
                    },
                    1
                )]
            );
        }
    }
    assert!(session.inspect_core().raa.unwrap().counts.is_empty());
    for pc in 0..2 {
        let bank = BankKey {
            pc,
            sid: 0,
            bank: 0,
        };
        assert_eq!(session.bank(bank), BankState::Idle);
        let address = hbm3_model::memory::BurstAddress {
            channel: 0,
            pc,
            sid: 0,
            bank: 0,
            row: 7,
            column: 3,
        };
        for (i, beat) in session.read_memory(address).iter().enumerate() {
            assert_eq!(beat.value, 100 * (u32::from(pc) + 1) + i as u32);
            assert_eq!(beat.known_mask, u32::MAX);
        }
    }
}
/// A refresh deadline is a core event the pin session must wake for by
/// itself: skipping the poll at the deadline and supplying the next input
/// later yields the same violation time and core state.
#[test]
fn refresh_audit_fails_at_its_own_time_regardless_of_host_polling() {
    let run = |poll: bool| {
        let c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-accounting.json"))
                .unwrap();
        let mut s = ActPinSession::new(
            c.validate().unwrap(),
            SimDuration(10_000),
            SimDuration(10_000),
            "synthetic refresh accounting fixture".into(),
        )
        .unwrap();
        s.advance(
            SimTime(0),
            &[drive("CK_t".into(), false), drive("CK_c".into(), true)],
        )
        .unwrap();
        let wake = s.next_completion().expect("refresh audit wake");
        if poll {
            assert!(s.advance(wake, &[]).is_err());
        } else {
            assert!(s.advance(SimTime(wake.0 + 100 * CK), &[]).is_err());
        }
        let violation = s
            .drain_observations()
            .into_iter()
            .find(|o| o.kind == "PinViolation")
            .unwrap();
        (
            wake,
            violation.at,
            serde_json::to_value(s.inspect_core()).unwrap(),
        )
    };
    let (wake, at, state) = run(false);
    assert_eq!(at, wake);
    assert_eq!((wake, at, state), run(true));
}
