//! CHANNEL_ID: sections 13.5.9/13.6, Tables 108/118/133/134.
use hbm3_model::{
    config::Config,
    contracts::Status,
    data_trust::UnknownCause,
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::{Instruction, MbistState, PortEvent},
    memory::{Beat, BurstAddress},
    pins::Logic,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-channel-id.json")).unwrap()
}
fn rising(select: bool, capture: bool, shift: bool, input: Logic) -> PortEvent {
    PortEvent::Rising {
        select_wir: select,
        capture,
        shift,
        input,
    }
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![CommandInput {
            id: id.into(),
            command,
        }],
        writes: vec![],
    })
    .unwrap();
}
fn event(s: &mut Simulator, at: &mut u64, e: PortEvent) {
    issue(s, *at, &format!("p-{at}"), Command::TestPort { event: e });
    s.run_until(SimTime(*at)).unwrap();
    *at += 1;
}
fn load(s: &mut Simulator, at: &mut u64, wir: u16) {
    event(s, at, rising(true, false, false, Logic::Zero));
    for bit in 0..13 {
        event(
            s,
            at,
            rising(
                true,
                false,
                true,
                if wir & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            ),
        );
    }
    event(
        s,
        at,
        PortEvent::Falling {
            select_wir: true,
            update: true,
        },
    );
}
fn update(s: &mut Simulator, at: &mut u64, bit: Logic) {
    event(s, at, rising(false, false, false, Logic::Zero));
    event(s, at, rising(false, false, true, bit));
    event(
        s,
        at,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
}
#[test]
fn channel_id_updates_outputs_at_declared_maximum_and_snapshot_preserves_transition() {
    let mut s = Simulator::new(config().validate().unwrap());
    let mut at = 0;
    load(&mut s, &mut at, 0x0b);
    assert_eq!(s.inspect().test_port.mbist, MbistState::NotAccessed);
    event(&mut s, &mut at, rising(false, false, false, Logic::Zero));
    event(&mut s, &mut at, rising(false, false, true, Logic::One));
    event(&mut s, &mut at, rising(false, true, false, Logic::Zero)); // Capture has no effect.
    event(
        &mut s,
        &mut at,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
    let deadline = s.inspect().test_port.channel_id_output.deadline.unwrap();
    assert_eq!(deadline, SimTime(at - 1 + 5 * CK));
    assert!(!s.inspect().test_port.channel_id_output.drive_high);
    let bytes = s.snapshot_bytes("channel-id").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "channel-id").unwrap();
    for model in [&mut s, &mut restored] {
        model.run_until(SimTime(deadline.0 - 1)).unwrap();
        assert!(!model.inspect().test_port.channel_id_output.drive_high);
        model.run_until(deadline).unwrap();
        assert!(model.inspect().test_port.channel_id_output.drive_high);
    }
    assert_eq!(
        s.snapshot_bytes("channel-id").unwrap(),
        restored.snapshot_bytes("channel-id").unwrap()
    );
    let mut reset_model = Simulator::from_snapshot_bytes(
        &s.snapshot_bytes("wrst-channel-id").unwrap(),
        "wrst-channel-id",
    )
    .unwrap();
    let mut reset_at = deadline.0 + 1;
    event(&mut reset_model, &mut reset_at, PortEvent::Reset);
    assert!(!reset_model.inspect().test_port.channel_id_output.drive_high);
    assert!(
        reset_model
            .inspect()
            .test_port
            .channel_id_output
            .deadline
            .is_none()
    );
    assert!(reset_model.inspect().test_port.reset_required.is_some());
    reset_model
        .run_until(SimTime(deadline.0 + 10 * CK))
        .unwrap();
    assert!(!reset_model.inspect().test_port.channel_id_output.drive_high);

    at = deadline.0 + 1;
    load(&mut s, &mut at, 0); // Instruction exit requests default output state.
    let off = s.inspect().test_port.channel_id_output.deadline.unwrap();
    assert_eq!(off, SimTime(at - 1 + 3 * CK));
    s.run_until(SimTime(off.0 - 1)).unwrap();
    assert!(s.inspect().test_port.channel_id_output.drive_high);
    s.run_until(off).unwrap();
    assert!(!s.inspect().test_port.channel_id_output.drive_high);
    assert!(s.inspect().test_port.reset_required.is_some()); // BYPASS is not functional reset.
    let q = s
        .evaluate(
            SimTime(off.0 + CK),
            &CommandInput {
                id: "mission".into(),
                command: Command::RowNop,
            },
        )
        .unwrap();
    assert_eq!(q.decision.status, DecisionStatus::NeedsAction);
    assert!(
        q.decision
            .blockers
            .iter()
            .any(|b| b.rule.rule.contains("CHANNEL_ID requires functional reset"))
    );
}
#[test]
fn channel_id_reversal_unavailable_selection_and_indeterminate_update_are_safe() {
    let mut s = Simulator::new(config().validate().unwrap());
    let mut at = 0;
    load(&mut s, &mut at, 11);
    update(&mut s, &mut at, Logic::One);
    let first = s.inspect().test_port.channel_id_output.deadline.unwrap();
    update(&mut s, &mut at, Logic::Zero);
    let last = s.inspect().test_port.channel_id_output.deadline.unwrap();
    assert!(last < first);
    s.run_until(first).unwrap();
    assert!(!s.inspect().test_port.channel_id_output.drive_high);
    let changes: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|e| e.kind == "ChannelIdOutputChanged")
        .collect();
    assert_eq!(changes.len(), 1);
    assert_eq!(changes[0].at, last);
    let mut other = Simulator::new(config().validate().unwrap());
    let mut at = 0;
    load(&mut other, &mut at, 0x010b);
    update(&mut other, &mut at, Logic::One);
    assert!(other.inspect().test_port.reset_required.is_none());
    assert!(
        other
            .inspect()
            .test_port
            .channel_id_output
            .deadline
            .is_none()
    );
    let mut port = s.inspect().test_port;
    port.apply(
        SimTime(first.0 + 1),
        "unknown",
        &rising(false, false, true, Logic::X),
    )
    .unwrap();
    let before = port.clone();
    assert!(
        port.apply(
            SimTime(first.0 + 2),
            "unknown-update",
            &PortEvent::Falling {
                select_wir: false,
                update: true
            }
        )
        .unwrap_err()
        .contains("unknown")
    );
    assert_eq!(port, before);
    let mut c = config();
    c.channel_id = None;
    let mut m = Simulator::new(c.validate().unwrap());
    let mut at = 0;
    // Load all WIR bits; the final UpdateWIR is rejected atomically for missing timing.
    event(&mut m, &mut at, rising(true, false, false, Logic::Zero));
    for bit in 0..13 {
        event(
            &mut m,
            &mut at,
            rising(
                true,
                false,
                true,
                if 11 & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            ),
        );
    }
    let mut port = m.inspect().test_port;
    let before = port.clone();
    assert!(
        port.apply(
            SimTime(at),
            "load",
            &PortEvent::Falling {
                select_wir: true,
                update: true
            }
        )
        .unwrap_err()
        .contains("tOVCHN")
    );
    assert_eq!(port, before);
    let mut c = config();
    c.channel_id.as_mut().unwrap().drive_high_max.unit = hbm3_model::config::Unit::CkCycles;
    assert!(c.validate().unwrap_err().contains("require fs"));
}
#[test]
fn channel_id_cancels_pending_write_preserves_receipt_history_and_marks_data_unknown() {
    const UPDATE: u64 = 104 * CK + 7 * CK / 8;
    let mut s = Simulator::new(config().validate().unwrap());
    let mut at = 0;
    // Delay instruction update until a WRITE is partly received.
    event(&mut s, &mut at, rising(true, false, false, Logic::Zero));
    for bit in 0..13 {
        event(
            &mut s,
            &mut at,
            rising(
                true,
                false,
                true,
                if 11 & (1 << bit) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            ),
        );
    }
    let b = BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    };
    issue(&mut s, 70 * CK, "a", Command::Activate { bank: b, row: 7 });
    issue(&mut s, 100 * CK, "w", Command::Write { bank: b, column: 3 });
    for i in 0..4 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(104 * CK + u64::from(i) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: "w".into(),
                index: i,
                beat: Beat {
                    value: u32::from(i),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
    // Strictly before beat 4's deadline at 105 CK: a same-time wrapper update
    // would follow the missing-beat audit (docs/standards-and-limits.md same-time policy).
    issue(
        &mut s,
        UPDATE,
        "channel-id",
        Command::TestPort {
            event: PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        },
    );
    s.run_until(SimTime(110 * CK)).unwrap();
    let address = BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    };
    assert!(s.read_memory(address).iter().all(|b| b.known_mask == 0));
    assert!(s.read_memory_evidence(address).iter().all(|e|matches!(&e.unknown[0].cause,UnknownCause::Ieee1500 {instruction,operation,at} if instruction=="CHANNEL_ID" && operation=="channel-id" && *at==SimTime(UPDATE))));
    let inspection = s.inspect();
    let plan = &inspection.operations[0];
    assert!(plan.cancellation.is_some());
    assert!(
        plan.obligations[..4]
            .iter()
            .all(|o| o.status == Status::Confirmed)
    );
    assert!(inspection.test_port.reset_required.is_some());
    assert_eq!(
        inspection.test_port.instruction,
        Instruction::ChannelId { channel_select: 0 }
    );
}
#[test]
fn channel_id_hbm_reset_initialization_and_normal_write_read_are_connected() {
    let mut s = Simulator::new(config().validate().unwrap());
    for line in include_str!("../../../scenarios/channel-id-hbm-reset-rw.jsonl").lines() {
        s.enqueue_batch(serde_json::from_str(line).unwrap())
            .unwrap();
    }
    s.run_until(SimTime(4_001_321_000_000)).unwrap();
    assert!(s.inspect().test_port.reset_required.is_none());
    assert!(!s.inspect().test_port.channel_id_output.drive_high);
    let beats: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|e| e.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(beats.len(), 8);
    for (i, e) in beats.iter().enumerate() {
        assert_eq!(
            e.beat.unwrap(),
            Beat {
                value: 100 + i as u32,
                known_mask: u32::MAX,
                ..Default::default()
            }
        );
    }
}
