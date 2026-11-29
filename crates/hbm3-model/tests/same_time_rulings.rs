//! Independent same-time boundary tests. Row numbers below count the eight body rows
//! of docs/standards-and-limits.md's “同刻与晚确认裁决” table (also identified by their row titles).
//! JEDEC references are to ref/hbm3/JESD238B.01-HBM3.md. Same-time ordering is
//! the project policy, not an assertion that JEDEC specifies a cross-clock race.
//! All times use explicit synthetic fixtures, not vendor compliance values.
//! Expected times/results never use evaluate(), operation plans or a checker.

use hbm3_model::{
    act::Catalog,
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ieee1500::{Instruction, MbistState, PortEvent},
    lifecycle::{InitAction, InitState},
    memory::{Beat, BurstAddress},
    pins::{Driver, Logic, PinDrive},
    types::{Address, SimDuration, SimTime},
    wsp::WspPinSession,
};
use std::collections::BTreeMap;

const CK: u64 = 1_000_000;
const UI: u64 = CK / 4; // §6.1/Figure 10: four transfers per CK.
const HOLD: u64 = 10_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;

fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-channel-id.json")).unwrap()
}

fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}

fn address() -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc: 0,
        sid: 0,
        bank: 0,
        row: 7,
        column: 3,
    }
}

fn batch(at: u64, commands: Vec<CommandInput>, writes: Vec<WriteInput>) -> InputBatch {
    InputBatch {
        at: SimTime(at),
        commands,
        writes,
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}

fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(batch(
        at,
        vec![CommandInput {
            id: id.into(),
            command,
        }],
        vec![],
    ))
    .unwrap();
}

fn reset(s: &mut Simulator, at: u64) {
    issue(
        s,
        at,
        "reset",
        Command::Initialize {
            action: InitAction::FunctionalReset { wrst_low: true },
        },
    );
}

fn activate(s: &mut Simulator) {
    issue(
        s,
        10 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
}

fn write_beat(s: &mut Simulator, at: u64, transfer: &str, index: u8) {
    s.enqueue_batch(batch(
        at,
        vec![],
        vec![WriteInput {
            transfer: transfer.into(),
            index,
            beat: Beat {
                value: 100 + u32::from(index),
                known_mask: u32::MAX,
                ..Default::default()
            },
            raw: None,
        }],
    ))
    .unwrap();
}

fn write_prefix(s: &mut Simulator, count: u8) {
    activate(s);
    issue(
        s,
        30 * CK,
        "write",
        Command::Write {
            bank: bank(),
            column: 3,
        },
    );
    // §6.3.3.3: first data at WRITE + WL*tCK; ideal tDQSS=0, WL=4.
    for index in 0..count {
        write_beat(s, 34 * CK + u64::from(index) * UI, "write", index);
    }
}

#[test]
fn reset_at_ap_start_suppresses_the_start_record() {
    // Row 1 “复位与同刻内部完成”; §4.3 and §6.3.2.3.1/Table 33.
    // RDA=30 CK, RTP=4, ACT second rising reference=11 CK, RAS=20:
    // AP=max(30+4, 11+20)=34 CK. Also run an uncancelled positive control.
    for with_reset in [false, true] {
        let ap: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
        // FunctionalReset also needs the initialization MRS timing contract.
        // Retain it from the channel fixture while copying explicit AP inputs.
        let mut c = config();
        c.features.push("auto_precharge".into());
        c.auto_precharge = ap.auto_precharge;
        let mut s = Simulator::new(c.validate().unwrap());
        activate(&mut s);
        issue(
            &mut s,
            30 * CK,
            "read-ap",
            Command::ReadAuto {
                bank: bank(),
                column: 3,
            },
        );
        if with_reset {
            reset(&mut s, 34 * CK);
        }
        s.run_until(SimTime(50 * CK)).unwrap();
        let observations = s.drain_observations();
        let starts: Vec<_> = observations
            .iter()
            .filter(|o| o.kind == "AutoPrechargeStarted")
            .collect();
        if with_reset {
            assert!(
                starts.is_empty(),
                "reset must preempt same-time AP: {starts:?}"
            );
            assert_eq!(s.initialization_state(), InitState::ResetHeld);
            assert_eq!(s.bank(bank()), BankState::Idle);
            assert!(observations.iter().any(|o| o.kind == "OperationCancelled"
                && o.id == "read-ap"
                && o.at == SimTime(34 * CK)));
            assert!(!observations.iter().any(|o| o.kind == "ReadBeatProduced"));
        } else {
            assert_eq!(starts.len(), 1);
            assert_eq!(starts[0].at, SimTime(34 * CK));
        }
    }
}

fn check_read_reset(prefix: u8) {
    let mut s = Simulator::new(config().validate().unwrap());
    activate(&mut s);
    issue(
        &mut s,
        30 * CK,
        "read",
        Command::Read {
            bank: bank(),
            column: 3,
        },
    );
    // §6.3.3.2, command-level ideal-strobe contract: RL=6, first beat=36 CK.
    let boundary = 36 * CK + u64::from(prefix) * UI;
    reset(&mut s, boundary);
    s.run_until(SimTime(boundary - 1)).unwrap();
    let before: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(before.len(), usize::from(prefix));
    for (index, o) in before.iter().enumerate() {
        assert_eq!(o.id, "read");
        assert_eq!(o.index, Some(index as u8));
        assert_eq!(o.at, SimTime(36 * CK + index as u64 * UI));
    }
    s.run_until(SimTime(50 * CK)).unwrap();
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    let after = s.drain_observations();
    assert!(!after.iter().any(|o| o.kind == "ReadBeatProduced"));
    assert!(
        after
            .iter()
            .any(|o| o.kind == "OperationCancelled" && o.id == "read" && o.at == SimTime(boundary))
    );
}

#[test]
fn reset_at_first_read_beat_delivers_no_data() {
    // Row 2 “复位与同刻采样／输出”; §4.3, §4.1 step 2, §6.3.3.2.
    check_read_reset(0);
}

#[test]
fn reset_at_later_read_beat_preserves_only_the_delivered_prefix() {
    // Row 2 “复位与同刻采样／输出”; §4.3, §4.1 step 2, §6.3.3.2.
    check_read_reset(3);
}

#[test]
fn reset_ignores_later_beats_of_an_accepted_cancelled_write() {
    // Row 2 “复位与同刻采样／输出”; §4.3 permits arbitrary other inputs
    // during reset; ignored-evidence observation is the project policy.
    let mut s = Simulator::new(config().validate().unwrap());
    write_prefix(&mut s, 4);
    reset(&mut s, 35 * CK - 1);
    for index in 4..8 {
        write_beat(&mut s, 34 * CK + u64::from(index) * UI, "write", index);
    }
    s.run_until(SimTime(50 * CK)).unwrap();
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    let observations = s.drain_observations();
    assert!(observations.iter().any(|o| o.kind == "OperationCancelled"
        && o.id == "write"
        && o.at == SimTime(35 * CK - 1)));
    let ignored: Vec<_> = observations
        .iter()
        .filter(|o| o.kind == "InputIgnoredAfterCancellation")
        .collect();
    assert_eq!(ignored.len(), 4);
    for (offset, o) in ignored.iter().enumerate() {
        assert_eq!(o.id, "write");
        assert_eq!(o.at, SimTime(35 * CK + offset as u64 * UI));
    }
    // Do not assert array retention across functional reset: JEDEC leaves it
    // unspecified. The delivered READ history is checked separately above.
}

#[test]
fn reset_does_not_excuse_a_beat_for_a_never_accepted_write() {
    // Row 2 “复位与同刻采样／输出”; §4.3 supplies physical reset context.
    // Rejecting a nonexistent logical transfer is project input-API policy, not
    // a claim about interpreting arbitrary physical DQ during reset.
    let mut s = Simulator::new(config().validate().unwrap());
    reset(&mut s, 35 * CK - 1);
    write_beat(&mut s, 35 * CK, "never-accepted", 0);
    s.run_until(SimTime(35 * CK - 1)).unwrap();
    assert_eq!(s.initialization_state(), InitState::ResetHeld);
    let error = s.run_until(SimTime(35 * CK)).unwrap_err();
    assert!(error.contains("no accepted WRITE"), "{error}");
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "InputIgnoredAfterCancellation")
    );
}

fn shift_instruction(s: &mut Simulator, opcode: u16) {
    // §13.4: 13-bit WIR, LSB first. Only shift here: the destructive WIR
    // update is a separately timed input, after mission work has started.
    issue(
        s,
        0,
        "select-wir",
        Command::TestPort {
            event: PortEvent::Rising {
                select_wir: true,
                capture: false,
                shift: false,
                input: Logic::Zero,
            },
        },
    );
    for bit in 0..13 {
        issue(
            s,
            bit + 1,
            &format!("shift-{bit}"),
            Command::TestPort {
                event: PortEvent::Rising {
                    select_wir: true,
                    capture: false,
                    shift: true,
                    input: if opcode & (1 << bit) == 0 {
                        Logic::Zero
                    } else {
                        Logic::One
                    },
                },
            },
        );
    }
}

fn destructive_update(s: &mut Simulator, at: u64) {
    issue(
        s,
        at,
        "destructive-update",
        Command::TestPort {
            event: PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        },
    );
}

fn check_missing_beat_vs_update(opcode: u16, early: bool) {
    let mut s = Simulator::new(config().validate().unwrap());
    shift_instruction(&mut s, opcode);
    write_prefix(&mut s, 4);
    // Beat 4 is due at WRITE(30)+WL(4)+4 UI = 35 CK; no input supplies it.
    let update = 35 * CK - u64::from(early);
    destructive_update(&mut s, update);
    s.run_until(SimTime(update - 1)).unwrap();
    assert!(s.inspect().test_port.reset_required.is_none());
    if early {
        s.run_until(SimTime(50 * CK)).unwrap();
        assert!(s.inspect().test_port.reset_required.is_some());
        assert!(s.read_memory(address()).iter().all(|b| b.known_mask == 0));
        assert!(
            s.drain_observations()
                .iter()
                .any(|o| o.kind == "OperationCancelled"
                    && o.id == "write"
                    && o.at == SimTime(update))
        );
    } else {
        let error = s.run_until(SimTime(35 * CK)).unwrap_err();
        assert!(
            error.contains("beat") && error.contains("4"),
            "wrong failure: {error}"
        );
        // StrictStop reaches the audit before executing the WSP update.
        assert!(s.inspect().test_port.reset_required.is_none());
        assert!(
            !s.drain_observations()
                .iter()
                .any(|o| o.kind == "OperationCancelled" && o.id == "write")
        );
    }
}

#[test]
fn channel_id_at_missing_beat_deadline_preserves_failure() {
    // Row 3 “输出／审计与同刻 WSP 取消”; §6.3.3.3, §13.5.9, Table 133.
    // JEDEC defines the destructive interaction; project defines the tie.
    check_missing_beat_vs_update(0x0b, false);
}

#[test]
fn channel_id_one_fs_before_missing_beat_deadline_cancels_without_failure() {
    // Row 3 “输出／审计与同刻 WSP 取消”; §6.3.3.3, §13.5.9, Table 133.
    check_missing_beat_vs_update(0x0b, true);
}

#[test]
fn mbist_at_missing_beat_deadline_preserves_failure() {
    // Row 3 “输出／审计与同刻 WSP 取消”; §6.3.3.3, §13.5.4, Table 133.
    check_missing_beat_vs_update(0x06, false);
}

#[test]
fn mbist_one_fs_before_missing_beat_deadline_cancels_without_failure() {
    // Row 3 “输出／审计与同刻 WSP 取消”; §6.3.3.3, §13.5.4, Table 133.
    check_missing_beat_vs_update(0x06, true);
}

#[test]
fn destructive_wsp_update_delivers_same_time_read_beat_then_cancels_tail() {
    // Row 3 “输出／审计与同刻 WSP 取消”; §6.3.3.2, §13.5.4/9, Table 133.
    // This contrasts row 2's RESET_n ordering using the same read boundary.
    for opcode in [0x06, 0x0b] {
        let mut s = Simulator::new(config().validate().unwrap());
        shift_instruction(&mut s, opcode);
        activate(&mut s);
        issue(
            &mut s,
            30 * CK,
            "read",
            Command::Read {
                bank: bank(),
                column: 3,
            },
        );
        let boundary = 36 * CK + 3 * UI;
        destructive_update(&mut s, boundary);
        s.run_until(SimTime(50 * CK)).unwrap();
        let observations = s.drain_observations();
        let beats: Vec<_> = observations
            .iter()
            .filter(|o| o.kind == "ReadBeatProduced")
            .collect();
        assert_eq!(beats.len(), 4, "opcode={opcode:#x}");
        for (index, o) in beats.iter().enumerate() {
            assert_eq!(o.index, Some(index as u8));
            assert_eq!(o.at, SimTime(36 * CK + index as u64 * UI));
        }
        assert!(observations.iter().any(|o| o.kind == "OperationCancelled"
            && o.id == "read"
            && o.at == SimTime(boundary)));
        assert!(s.inspect().test_port.reset_required.is_some());
    }
}

fn pin(name: impl Into<String>, high: bool) -> PinDrive {
    PinDrive {
        pin: name.into(),
        driver: Driver::Controller,
        value: if high { Logic::One } else { Logic::Zero },
    }
}

fn pin_session() -> ActPinSession {
    let c: Config = serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    ActPinSession::with_write_data(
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
        "explicit synthetic setup/hold; not vendor timing".into(),
    )
    .unwrap()
}

fn write_pins() -> Events {
    // Adapted from pin_write.rs, limited to one WRITE. Tables 30/31 encode
    // ACT at 1/1.5/2 CK, WRITE at 13/13.5 CK, row 7/column 3/PC0/bank0.
    let mut e = Events::new();
    e.insert(
        0,
        vec![
            pin("CK_t", false),
            pin("CK_c", true),
            pin("WDQS0_t", false),
            pin("WDQS0_c", true),
            pin("WDQS1_t", false),
            pin("WDQS1_c", true),
        ],
    );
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
    for half in 2..=42u64 {
        let at = half * CK / 2;
        let row = match half {
            2..=4 => act[(half - 2) as usize],
            _ => [true; 10],
        };
        let col = match half {
            26 => [true, false, false, false, false, false, false, false],
            27 => [false, false, false, true, true, false, false, false],
            _ => [true; 8],
        };
        let ds = e.entry(at - 2 * HOLD).or_default();
        ds.extend(
            row.into_iter()
                .enumerate()
                .map(|(i, b)| pin(format!("R{i}"), b)),
        );
        ds.extend(
            col.into_iter()
                .enumerate()
                .map(|(i, b)| pin(format!("C{i}"), b)),
        );
        e.entry(at)
            .or_default()
            .extend([pin("CK_t", half % 2 == 0), pin("CK_c", half % 2 != 0)]);
        e.entry(at + HOLD).or_default();
    }
    // §6.3.3.3: 2-pulse preamble, BL8, 2-pulse postamble; WL=4,
    // tDQSS=0, first WDQS at 13+(4-1)=16 CK; first data at 17 CK.
    for edge in 0..16u64 {
        let at = 16 * CK + edge * UI;
        e.entry(at)
            .or_default()
            .extend([pin("WDQS0_t", edge % 2 == 0), pin("WDQS0_c", edge % 2 != 0)]);
        e.entry(at + HOLD).or_default();
        if (4..12).contains(&edge) {
            let value = 100 + (edge - 4) as u32;
            e.entry(at - 2 * HOLD)
                .or_default()
                .extend((0..32).map(|lane| pin(format!("DQ{lane}"), value & (1 << lane) != 0)));
        }
    }
    e
}

#[test]
fn wdqs_at_data_deadline_waits_for_hold_then_commits_the_beat() {
    // Row 8 “截止输入：已到达但在 hold 内 vs 完全缺失”; §6.3.3.3
    // (successive WDQS captures, data valid window tDIVW), §6.3.3.3.1.
    // docs/architecture.md supplies the pending-versus-missing digital audit policy.
    let mut s = pin_session();
    let e = write_pins();
    let due = 17 * CK;
    for (at, ds) in e.range(..due) {
        s.advance(SimTime(*at), ds).unwrap();
    }
    s.advance(SimTime(due - 1), &[]).unwrap();
    assert_eq!(s.read_memory(address())[0].known_mask, 0);
    s.advance(SimTime(due), &e[&due]).unwrap();
    assert!(!s.stopped());
    assert_eq!(
        s.read_memory(address())[0].known_mask,
        0,
        "data cannot commit before hold closes"
    );
    // The beat latches tWDQS2DQ_I (synthetic 150 ps) after its edge and is
    // confirmed 100 ps later (Table 92 tDIPW - tDIVW/2).
    let confirm = due + 150_000 + 100_000;
    for (at, ds) in e.range((due + 1)..confirm) {
        s.advance(SimTime(*at), ds).unwrap();
    }
    s.advance(SimTime(confirm - 1), &[]).unwrap();
    assert_eq!(s.read_memory(address())[0].known_mask, 0);
    s.advance(
        SimTime(confirm),
        e.get(&confirm).map_or(&[][..], |d| d.as_slice()),
    )
    .unwrap();
    let beat = s.read_memory(address())[0];
    assert_eq!((beat.value, beat.known_mask), (100, u32::MAX));
    for (at, ds) in e.range((confirm + 1)..) {
        s.advance(SimTime(*at), ds).unwrap();
    }
    for (i, beat) in s.read_memory(address()).iter().enumerate() {
        assert_eq!((beat.value, beat.known_mask), (100 + i as u32, u32::MAX));
    }
}

#[test]
fn absent_wdqs_fails_at_deadline_without_a_fictitious_hold_extension() {
    // Row 8 “截止输入：已到达但在 hold 内 vs 完全缺失”; §6.3.3.3
    // (required preamble and data edges), §6.3.3.3.1; docs/architecture.md.
    // Test both first preamble and first data edge; CK still arrives normally.
    for due in [16 * CK, 17 * CK] {
        let mut s = pin_session();
        let mut e = write_pins();
        e.get_mut(&due)
            .unwrap()
            .retain(|d| !d.pin.starts_with("WDQS0_"));
        for (at, ds) in e.range(..due) {
            s.advance(SimTime(*at), ds).unwrap();
        }
        s.advance(SimTime(due - 1), &[]).unwrap();
        assert!(!s.stopped());
        let error = s.advance(SimTime(due), &e[&due]).unwrap_err();
        assert!(error.contains("missing WDQS"), "due={due}: {error}");
        assert!(s.stopped());
        assert!(s.read_memory(address()).iter().all(|b| b.known_mask == 0));
    }
}

fn mbist_waveform() -> Events {
    // §13.2/Figure 100, §13.4, Table 134/Figure 106; copied timing style
    // from wsp.rs: reset LOW 100 ns, WRCK 20 ns, setup 2 ns, hold 0.6 ns.
    let mut e = Events::new();
    e.insert(
        0,
        [
            "WRCK",
            "WRST_n",
            "SelectWIR",
            "CaptureWR",
            "ShiftWR",
            "UpdateWR",
            "WSI",
        ]
        .map(|name| pin(name, false))
        .to_vec(),
    );
    e.insert(100 * CK, vec![pin("WRST_n", true)]);
    for n in 0..=16u64 {
        let rise = (110 + 20 * n) * CK;
        let fall = rise + 10 * CK;
        e.entry(rise - 2 * CK).or_default().extend([
            pin("SelectWIR", n >= 3),
            pin("CaptureWR", false),
            pin("ShiftWR", n >= 4),
            pin("WSI", n >= 4 && 0x06u16 & (1 << (n - 4)) != 0),
        ]);
        e.entry(rise).or_default().push(pin("WRCK", true));
        e.entry(rise + 600_000)
            .or_default()
            .push(pin("ShiftWR", false));
        e.entry(fall - 2 * CK)
            .or_default()
            .push(pin("UpdateWR", n == 16));
        e.entry(fall).or_default().push(pin("WRCK", false));
        e.entry(fall + 600_000)
            .or_default()
            .push(pin("UpdateWR", false));
    }
    e
}

fn run_wsp(s: &mut WspPinSession, e: Events, through: u64) {
    for (at, ds) in e {
        while let Some(next) = s.next_completion().filter(|t| t.0 < at) {
            s.advance(next, &[]).unwrap();
        }
        s.advance(SimTime(at), &ds).unwrap();
    }
    while let Some(next) = s.next_completion().filter(|t| t.0 <= through) {
        s.advance(next, &[]).unwrap();
    }
    if s.external_frontier().is_none_or(|t| t.0 < through) {
        s.advance(SimTime(through), &[]).unwrap();
    }
}

#[test]
fn wrst_at_wrck_update_keeps_bypass_without_destructive_effects() {
    // Row 6 “WRST_n 与 WRCK 更新恰好同刻”; §13.3.4, Table 106,
    // Figure 100. WRST_n reset behavior is normative; reset-before-update
    // at exactly equal timestamps is explicitly the project's policy.
    for with_reset in [false, true] {
        let c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-wsp.json")).unwrap();
        let mut s = WspPinSession::new(c.validate().unwrap()).unwrap();
        let mut e = mbist_waveform();
        if with_reset {
            e.entry(440 * CK).or_default().push(pin("WRST_n", false));
        }
        run_wsp(&mut s, e, 442 * CK); // Includes the 0.5 ns hold confirmation.
        let port = s.inspect_core().test_port;
        if with_reset {
            assert_eq!(port.instruction, Instruction::Bypass);
            assert!(port.reset_required.is_none());
            assert_eq!(port.mbist, MbistState::NotAccessed);
            assert_eq!(s.wso(), Logic::X);
            assert!(
                !s.drain_observations()
                    .iter()
                    .any(|o| o.kind == "OperationCancelled")
            );
        } else {
            // Positive control prevents a malformed waveform from passing
            // solely because the wrapper never left its initial BYPASS.
            assert_ne!(port.instruction, Instruction::Bypass);
            assert!(port.reset_required.is_some());
        }
    }
}

// Scope: rows 4 (two reset-source handoff), 5 (earlier update confirmed after
// WRST_n), and 7 (late-confirmed physical WSP cancellation versus tail fault)
// are not asserted here. Row 3's command-level tests have no physical hold
// lag, and must not be advertised as coverage of rows 5 or 7.
