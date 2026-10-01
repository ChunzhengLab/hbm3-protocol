use hbm3_model::{
    clocked::SampleFrame,
    column_assembler::ColumnAssembler,
    device::{BankKey, Command},
    pins::Edge,
    sampling::SampleReport,
    types::{SimDuration, SimTime},
};
fn frame(bits: [bool; 8], at: u64, edge: Edge) -> SampleFrame {
    SampleFrame {
        at: SimTime(at),
        confirmed_at: SimTime(at + 1),
        edge,
        lanes: bits
            .into_iter()
            .enumerate()
            .map(|(i, b)| SampleReport {
                id: format!("{at}/{i}"),
                pin: format!("C{i}"),
                sampled_at: SimTime(at),
                finalized_at: SimTime(at + 1),
                value: Some(b),
                rule: "test".into(),
                source: "JESD238B.01 Table 31".into(),
                faults: vec![],
            })
            .collect(),
    }
}
#[test]
fn golden_read_write_ap_addresses_and_first_edge_references() {
    for read in [false, true] {
        for ap in [false, true] {
            let mut a = ColumnAssembler::new("0000", SimDuration(5)).unwrap();
            assert!(
                a.push(frame(
                    [true, false, read, ap, true, true, true, true],
                    10,
                    Edge::Rising
                ))
                .unwrap()
                .is_none()
            );
            let r = a
                .push(frame(
                    [false, false, true, true, true, true, true, true],
                    15,
                    Edge::Falling,
                ))
                .unwrap()
                .unwrap();
            let bank = BankKey {
                pc: 1,
                sid: 0,
                bank: 9,
            };
            let expected = match (read, ap) {
                (true, false) => Command::Read { bank, column: 31 },
                (true, true) => Command::ReadAuto { bank, column: 31 },
                (false, false) => Command::Write { bank, column: 31 },
                (false, true) => Command::WriteAuto { bank, column: 31 },
            };
            assert_eq!(r.command, expected);
            assert_eq!(r.start_rise, SimTime(10));
            assert_eq!(r.decode_complete, SimTime(15));
            assert_eq!(r.confirmed_at, SimTime(16));
        }
    }
}
#[test]
fn cnop_requires_known_falling_v_and_mrs_bits_are_not_swapped() {
    let mut a = ColumnAssembler::new("0000", SimDuration(5)).unwrap();
    a.push(frame([true; 8], 10, Edge::Rising)).unwrap();
    let mut f = frame([false; 8], 15, Edge::Falling);
    f.lanes[7].value = None;
    assert!(a.push(f).is_err());
    let mut a = ColumnAssembler::new("0000", SimDuration(5)).unwrap();
    a.push(frame(
        [false, false, false, true, true, false, true, true],
        10,
        Edge::Rising,
    ))
    .unwrap();
    let r = a
        .push(frame(
            [true, false, false, true, false, true, false, false],
            15,
            Edge::Falling,
        ))
        .unwrap()
        .unwrap();
    assert_eq!(
        r.command,
        Command::ModeRegisterSet {
            address: 19,
            value: 0xa5
        }
    );
}
#[test]
fn missing_falling_and_reserved_opcode_reject_without_output() {
    let mut a = ColumnAssembler::new("0000", SimDuration(5)).unwrap();
    assert!(
        a.push(frame(
            [false, true, false, false, false, false, false, false],
            10,
            Edge::Rising
        ))
        .is_err()
    );
    a.push(frame([true; 8], 20, Edge::Rising)).unwrap();
    assert!(a.push(frame([true; 8], 30, Edge::Rising)).is_err());
    assert!(a.push(frame([true; 8], 35, Edge::Falling)).is_err());
}
