use hbm3_model::{
    act::Catalog,
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator},
    pins::*,
    types::{Address, SimDuration, SimTime},
};
const CK: u64 = 1_000_000;
const HOLD: u64 = 10_000;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap()
}
fn session() -> ActPinSession {
    ActPinSession::new(
        config().validate().unwrap(),
        SimDuration(10_000),
        SimDuration(HOLD),
        "synthetic integration fixture".into(),
    )
    .unwrap()
}
fn drive(pin: &str, value: bool) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value: if value { Logic::One } else { Logic::Zero },
    }
}
fn ck(high: bool) -> Vec<PinDrive> {
    vec![drive("CK_t", high), drive("CK_c", !high)]
}
fn address(bank: u8) -> Address {
    Address {
        channel: 0,
        pc: 1,
        sid: 0,
        bank,
        row: 123,
    }
}
/// Bank `n` of PC1 (a one-argument `bank` elsewhere takes the PC).
fn pc1_bank(n: u8) -> BankKey {
    BankKey {
        pc: 1,
        sid: 0,
        bank: n,
    }
}
fn act(s: &mut ActPinSession, start: u64, bank_id: u8) -> Result<(), String> {
    let pins = Catalog::embedded()
        .unwrap()
        .encode("0000", address(bank_id))
        .unwrap();
    for (phase, bits) in pins.into_iter().enumerate() {
        let at = start + phase as u64 * CK / 2;
        let drives: Vec<_> = bits
            .into_iter()
            .enumerate()
            .map(|(i, b)| drive(&format!("R{i}"), b))
            .collect();
        s.advance(SimTime(at - 20_000), &drives)?;
        s.advance(SimTime(at), &ck(phase != 1))?;
        if phase == 2 {
            assert_eq!(s.bank(pc1_bank(bank_id)), BankState::Idle);
        }
        s.advance(SimTime(at + HOLD), &[])?;
    }
    Ok(())
}
#[test]
fn pin_and_command_paths_share_state_and_actual_activation_time() {
    let mut pins = session();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    act(&mut pins, CK, 9).unwrap();
    assert_eq!(pins.confirmed_until(), Some(SimTime(2 * CK)));
    let mut commands = Simulator::new(config().validate().unwrap());
    commands
        .enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(CK),
            commands: vec![CommandInput {
                id: "pin-act-0".into(),
                command: Command::Activate {
                    bank: pc1_bank(9),
                    row: 123,
                },
            }],
            writes: vec![],
        })
        .unwrap();
    commands.run_until(SimTime(2 * CK)).unwrap();
    assert_eq!(pins.bank(pc1_bank(9)), commands.bank(pc1_bank(9)));
    assert_eq!(pins.drain_observations(), commands.drain_observations());
}
#[test]
fn shared_trrd_check_rejects_second_act_without_hold_added_to_reference() {
    let mut pins = session();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    act(&mut pins, CK, 0).unwrap();
    // Padding falling edge carries a real RNOP.
    let nop: Vec<_> = (0..10).map(|i| drive(&format!("R{i}"), true)).collect();
    pins.advance(SimTime(5 * CK / 2 - 20_000), &nop).unwrap();
    pins.advance(SimTime(5 * CK / 2), &ck(false)).unwrap();
    pins.advance(SimTime(5 * CK / 2 + HOLD), &[]).unwrap();
    let error = act(&mut pins, 3 * CK, 1).unwrap_err();
    assert!(error.contains("Rrd"), "{error}");
    assert_eq!(pins.bank(pc1_bank(0)), BankState::Active { row: 123 });
    assert_eq!(pins.bank(pc1_bank(1)), BankState::Idle);
    assert!(pins.stopped());
}
#[test]
fn bad_last_slot_hold_never_commits_bank_and_invalid_clock_stops_session() {
    let mut pins = session();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    let encoding = Catalog::embedded()
        .unwrap()
        .encode("0000", address(9))
        .unwrap();
    for (phase, bits) in encoding.into_iter().enumerate() {
        let at = CK + phase as u64 * CK / 2;
        let drives: Vec<_> = bits
            .into_iter()
            .enumerate()
            .map(|(i, b)| drive(&format!("R{i}"), b))
            .collect();
        pins.advance(SimTime(at - 20_000), &drives).unwrap();
        pins.advance(SimTime(at), &ck(phase != 1)).unwrap();
        if phase == 2 {
            pins.advance(
                SimTime(at + 1),
                &[PinDrive {
                    pin: "R5".into(),
                    driver: Driver::Controller,
                    value: Logic::X,
                }],
            )
            .unwrap();
            assert!(pins.advance(SimTime(at + HOLD), &[]).is_err());
        } else {
            pins.advance(SimTime(at + HOLD), &[]).unwrap();
        }
    }
    assert_eq!(pins.bank(pc1_bank(9)), BankState::Idle);
    let mut pins = session();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    assert!(pins.advance(SimTime(1), &[drive("CK_t", true)]).is_err());
    assert!(pins.stopped());
}

#[test]
fn missing_second_edge_times_out_without_later_input_and_leaves_bank_idle() {
    let mut pins = session();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    let first = Catalog::embedded()
        .unwrap()
        .encode("0000", address(9))
        .unwrap()[0];
    let drives: Vec<_> = first
        .into_iter()
        .enumerate()
        .map(|(i, b)| drive(&format!("R{i}"), b))
        .collect();
    pins.advance(SimTime(CK - 20_000), &drives).unwrap();
    pins.advance(SimTime(CK), &ck(true)).unwrap();
    assert_eq!(pins.next_completion(), Some(SimTime(CK + HOLD)));
    pins.advance(SimTime(CK + HOLD), &[]).unwrap();
    assert_eq!(pins.next_completion(), Some(SimTime(3 * CK / 2)));
    pins.advance(SimTime(3 * CK / 2 - 1), &[]).unwrap();
    let error = pins.advance(SimTime(3 * CK / 2), &[]).unwrap_err();
    assert!(error.contains("missing CK edge"));
    assert!(pins.stopped());
    assert_eq!(pins.bank(pc1_bank(9)), BankState::Idle);
    let trace = pins.drain_observations();
    // The pin violation is accompanied by the common typed CK failure; no
    // half-received ACT ever reached the core as a command.
    assert_eq!(trace.len(), 2);
    assert!(trace.iter().all(|event| event.command.is_none()));
    assert!(trace.iter().all(|event| event.at == SimTime(3 * CK / 2)));
    assert!(trace.iter().any(|event| event.kind == "PinViolation"));
    let core = pins.inspect_core();
    let diagnostic = core.diagnostics.last().unwrap();
    assert_eq!(
        diagnostic.host_action,
        hbm3_model::response::HostAction::Stop
    );
    match &diagnostic.consequence {
        hbm3_model::response::DeviceConsequence::ClockFailed { fault } => {
            assert_eq!(
                fault.kind,
                hbm3_model::clock_monitor::ClockFaultKind::MissingEdge
            );
            assert_eq!(fault.expected_at, Some(SimTime(3 * CK / 2)));
            assert_eq!(fault.expected_edge, Some(hbm3_model::pins::Edge::Falling));
        }
        other => panic!("unexpected consequence {other:?}"),
    }
    assert!(diagnostic.rules.iter().any(|r| r.rule == "CK"));
}

fn half(s: &mut ActPinSession, at: u64, pre: bool) -> Result<(), String> {
    let mut bits = [true; 10];
    if pre {
        bits[1] = false;
        bits[2] = false;
        bits[4] = false;
        bits[5] = false;
        for i in 0..4 {
            bits[i + 6] = 9 & (1 << i) != 0;
        }
    }
    let drives: Vec<_> = bits
        .into_iter()
        .enumerate()
        .map(|(i, b)| drive(&format!("R{i}"), b))
        .collect();
    s.advance(SimTime(at - 20_000), &drives)?;
    s.advance(SimTime(at), &ck(at.is_multiple_of(CK)))?;
    s.advance(SimTime(at + HOLD), &[])
}
#[test]
fn continuous_clock_rnop_wait_and_falling_precharge_complete_at_original_reference() {
    let mut pins = session();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    act(&mut pins, CK, 9).unwrap();
    for half_cycle in 5..=65 {
        let at = half_cycle * CK / 2;
        half(&mut pins, at, half_cycle == 45).unwrap();
        if half_cycle == 45 {
            assert_eq!(
                pins.bank(pc1_bank(9)),
                BankState::Precharging { until: 32_500_000 }
            );
        }
        if half_cycle == 64 {
            assert!(matches!(
                pins.bank(pc1_bank(9)),
                BankState::Precharging { .. }
            ));
        }
    }
    assert_eq!(pins.bank(pc1_bank(9)), BankState::Idle);
    assert_eq!(pins.confirmed_until(), Some(SimTime(32_500_000)));
}
#[test]
fn same_bank_pre_on_act_padding_is_rejected_by_shared_table32_check() {
    let mut pins = session();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    act(&mut pins, CK, 9).unwrap();
    assert!(
        half(&mut pins, 5 * CK / 2, true)
            .unwrap_err()
            .contains("Table 32")
    );
    assert_eq!(pins.bank(pc1_bank(9)), BankState::Active { row: 123 });
}

#[test]
fn simultaneous_row_column_sampling_read_latency_uses_first_rising_edge() {
    let mut pins = ActPinSession::with_columns(
        {
            let mut c = config();
            let ca = c.ca_input.as_mut().unwrap();
            ca.setup.value = 10_000;
            ca.hold.value = HOLD;
            ca.pulse_width.value = ca.setup.value + ca.hold.value;
            c
        }
        .validate()
        .unwrap(),
        SimDuration(10_000),
        SimDuration(HOLD),
        "synthetic C bus fixture".into(),
    )
    .unwrap();
    pins.advance(SimTime(0), &ck(false)).unwrap();
    let act_bits = Catalog::embedded()
        .unwrap()
        .encode("0000", address(9))
        .unwrap();
    for half_cycle in 2..=40u64 {
        let at = half_cycle * CK / 2;
        let r = if half_cycle <= 4 {
            act_bits[(half_cycle - 2) as usize]
        } else {
            [true; 10]
        };
        let c = match half_cycle {
            24 => [true, false, true, false, true, false, false, true],
            25 => [false, false, true, true, true, true, true, true],
            _ => [true; 8],
        };
        let mut drives: Vec<_> = r
            .into_iter()
            .enumerate()
            .map(|(i, b)| drive(&format!("R{i}"), b))
            .collect();
        drives.extend(
            c.into_iter()
                .enumerate()
                .map(|(i, b)| drive(&format!("C{i}"), b)),
        );
        pins.advance(SimTime(at - 20_000), &drives).unwrap();
        pins.advance(SimTime(at), &ck(at.is_multiple_of(CK)))
            .unwrap();
        pins.advance(SimTime(at + HOLD), &[]).unwrap();
    }
    let beats: Vec<_> = pins
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(beats.len(), 8);
    assert_eq!(beats[0].at, SimTime(18 * CK));
    assert_eq!(beats[7].at, SimTime(19 * CK + 750_000));
    assert!(beats.iter().all(|o| o.beat.unwrap().known_mask == 0));
}
