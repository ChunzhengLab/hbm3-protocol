use hbm3_model::{
    clocked::SampleFrame,
    device::{BankKey, Command},
    pins::Edge,
    row_assembler::{RowAssembler, SampledRow},
    sampling::SampleReport,
    types::{SimDuration, SimTime},
};
fn frame(bits: [bool; 10], edge: Edge) -> SampleFrame {
    SampleFrame {
        at: SimTime(10),
        confirmed_at: SimTime(12),
        edge,
        lanes: bits
            .into_iter()
            .enumerate()
            .map(|(i, b)| SampleReport {
                id: format!("0/{i}"),
                pin: format!("R{i}"),
                sampled_at: SimTime(10),
                finalized_at: SimTime(12),
                value: Some(b),
                rule: "test".into(),
                source: "JESD238B.01 Table 30".into(),
                faults: vec![],
            })
            .collect(),
    }
}
fn decode(code: &str, bits: [bool; 10], edge: Edge) -> Command {
    match RowAssembler::new(code, SimDuration(5))
        .unwrap()
        .push(frame(bits, edge))
        .unwrap()
        .unwrap()
    {
        SampledRow::Half { command, .. } => command,
        _ => panic!("expected half-cycle command"),
    }
}
#[test]
fn rnop_and_precharge_decode_on_both_edges() {
    for edge in [Edge::Rising, Edge::Falling] {
        assert_eq!(decode("0000", [true; 10], edge), Command::RowNop);
        let mut bits = [true; 10];
        bits[1] = false;
        assert_eq!(decode("0000", bits, edge), Command::PrechargeAll { pc: 1 });
        bits[2] = false;
        bits[3] = false;
        assert_eq!(
            decode("0000", bits, edge),
            Command::Precharge {
                bank: BankKey {
                    pc: 0,
                    sid: 0,
                    bank: 15
                }
            }
        );
    }
}
#[test]
fn reserved_unknown_and_falling_act_are_rejected() {
    for bits in [
        [false; 10],
        [
            true, true, true, false, false, false, false, false, false, false,
        ],
        [
            false, true, true, false, false, false, false, false, false, false,
        ],
    ] {
        let mut a = RowAssembler::new("0000", SimDuration(5)).unwrap();
        assert!(a.push(frame(bits, Edge::Falling)).is_err());
    }
    let mut f = frame([true; 10], Edge::Rising);
    f.lanes[9].value = None;
    assert!(
        RowAssembler::new("0000", SimDuration(5))
            .unwrap()
            .push(f)
            .is_err()
    );
}

#[test]
fn precharge_sid_width_and_forbidden_combinations_follow_geometry() {
    let catalog = hbm3_model::act::Catalog::embedded().unwrap();
    for profile in &catalog.profiles {
        for raw_sid in 0..4u8 {
            let mut bits = [true; 10];
            bits[1] = false;
            bits[2] = false;
            bits[4] = raw_sid & 1 != 0;
            bits[5] = raw_sid & 2 != 0;
            let sid = raw_sid & ((1 << profile.sid_bits) - 1);
            let mut assembler = RowAssembler::new(&profile.density_code, SimDuration(5)).unwrap();
            let decoded = assembler.push(frame(bits, Edge::Falling));
            if profile.invalid_sid_values.contains(&sid) {
                assert!(decoded.is_err());
            } else {
                match decoded.unwrap().unwrap() {
                    SampledRow::Half { command, .. } => assert_eq!(
                        command,
                        Command::Precharge {
                            bank: BankKey {
                                pc: 1,
                                sid,
                                bank: 15
                            }
                        }
                    ),
                    _ => panic!("unexpected ACT"),
                }
            }
        }
    }
}

#[test]
fn refresh_and_management_encodings_are_distinct_and_rising_only() {
    let pb = [false; 10];
    assert_eq!(
        decode("0000", pb, Edge::Rising),
        Command::RefreshBank {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0
            }
        }
    );
    let mut ab = [true; 10];
    ab[2] = false;
    ab[8] = false;
    assert_eq!(
        decode("0000", ab, Edge::Rising),
        Command::RefreshAll { pc: 1 }
    );
    for bits in [pb, ab] {
        assert!(
            RowAssembler::new("0000", SimDuration(5))
                .unwrap()
                .push(frame(bits, Edge::Falling))
                .is_err()
        );
    }
    ab[8] = true;
    let mut management_pb = pb;
    management_pb[2] = true;
    assert_eq!(
        decode("0000", ab, Edge::Rising),
        Command::RefreshManagementAll { pc: 1 }
    );
    assert_eq!(
        decode("0000", management_pb, Edge::Rising),
        Command::RefreshManagementBank {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0
            }
        }
    );
    for bits in [ab, management_pb] {
        assert!(
            RowAssembler::new("0000", SimDuration(5))
                .unwrap()
                .push(frame(bits, Edge::Falling))
                .is_err()
        );
    }
}
