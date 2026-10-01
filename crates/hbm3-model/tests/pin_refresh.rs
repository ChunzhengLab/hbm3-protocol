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
    for all in [false, true] {
        let c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-refresh.json")).unwrap();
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
            if half == 2 {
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
            if half == 2 * (recovery + 1) {
                assert_eq!(s.bank(bank), BankState::Idle);
            }
        }
    }
}
