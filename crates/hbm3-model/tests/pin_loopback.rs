//! DWORD loopback on the pins (section 6.8.2 c/f, REF:5998-6042): MR7
//! enables loopback before PDE, so the AWORD/DWORD buffers stay on in
//! power-down; WRITE beats are latched by the same tWDQS2DQ_I/tDIVW receiver
//! as mission WRITEs and their raw DQ, DBI, ECC and SEV lanes enter the
//! DWORD MISR. Oracle: the command-level path fed the same raw lanes (its
//! Figure 68/Table 116 bit order is anchored in tests/loopback.rs).
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    loopback::RawLanes,
    memory::{Beat, Metadata},
    pins::{Driver, Logic, PinDrive},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;
const NS: u64 = 1_000_000;
const UI: u64 = NS / 4;
const LATCH: u64 = 150_000;
type Events = BTreeMap<u64, Vec<PinDrive>>;
fn cfg() -> Config {
    let mut v: serde_json::Value =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    let pins: serde_json::Value =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-powerup.json")).unwrap();
    v["mrs"] = pins["mrs"].clone();
    v["wsp"] = pins["wsp"].clone();
    v["features"] = serde_json::json!(["refresh", "power_down", "self_refresh", "mrs", "mbist", "read_dbi", "write_dbi"]);
    let m = v.as_object_mut().unwrap();
    m.remove("ca_parity");
    m.remove("refresh_accounting");
    let evidence = serde_json::json!({"kind":"Synthetic","document":"pin loopback regression","locator":"invented fixture, not device timing"});
    v["loopback"] = serde_json::json!({
        "capture_delay":{"value":40 * NS,"unit":"Fs","evidence":evidence},
        "config_delay":{"value":40 * NS,"unit":"Fs","evidence":evidence},
        "register_storage":{"storage":"All","evidence":evidence}
    });
    serde_json::from_value(v).unwrap()
}
fn drive(e: &mut Events, at: u64, pin: impl Into<String>, value: Logic) {
    let pin = pin.into();
    let list = e.entry(at).or_default();
    list.retain(|d| d.pin != pin);
    list.push(PinDrive { pin, driver: Driver::Controller, value });
}
fn bit(b: bool) -> Logic {
    if b { Logic::One } else { Logic::Zero }
}
fn mrs(address: u8, value: u8) -> [[bool; 8]; 2] {
    [
        [false, false, false, address & 16 != 0, value & 32 != 0, value & 64 != 0, value & 128 != 0, address & 1 != 0],
        [address & 2 != 0, address & 4 != 0, address & 8 != 0, value & 1 != 0, value & 2 != 0, value & 4 != 0, value & 8 != 0, value & 16 != 0],
    ]
}
/// WRITE to PC0 bank 0 column 3 (Table 31, as in tests/pin_write.rs).
const WRITE: [[bool; 8]; 2] = [
    [true, false, false, false, false, false, false, false],
    [false, false, false, true, true, false, false, false],
];
/// The eight raw beats: DQ, then DBI/ECC/SEV nibbles per beat.
fn beat(k: u64) -> (Beat, RawLanes) {
    let value = 0x1357_9bdfu32.rotate_left(k as u32 * 5) ^ (k as u32 * 0x0101_0101);
    (
        Beat {
            value,
            known_mask: u32::MAX,
            metadata: Some(Metadata { value: (k % 4) as u8, known_mask: 3 }),
        },
        RawLanes { dbi: (k * 3 % 16) as u8, dbi_known: 15, sev: ((k + 1) % 4) as u8, sev_known: 3 },
    )
}
const PDE: u64 = 60;
const WR: u64 = 80;
/// MR0 (WDBI/RDBI), MR7 Preset then MISR mode, PDE with tCPDED, then one
/// loopback WRITE on PC0 with every raw lane driven at its latch.
fn events() -> (Events, u64) {
    events_with(3, false)
}
/// READ to PC0 bank 0 column 3 (Table 31; READ is C0..C2 = H,L,H).
const READ: [[bool; 8]; 2] = [
    [true, false, true, false, false, false, false, false],
    [false, false, false, true, true, false, false, false],
];
/// The READ (when `read`) follows the WRITE by RD - WR ns.
const RD: u64 = 110;
fn events_with(mode: u8, read: bool) -> (Events, u64) {
    let mut e = Events::new();
    for (p, v) in [
        ("CK_t", false), ("CK_c", true), ("RESET_n", true), ("WRST_n", false),
        ("WRCK", false), ("SelectWIR", false), ("CaptureWR", false), ("ShiftWR", false),
        ("UpdateWR", false), ("WSI", false), ("WDQS0_t", false), ("WDQS0_c", true),
        ("WDQS1_t", false), ("WDQS1_c", true), ("ARFU", false), ("APAR", false),
    ] {
        drive(&mut e, 0, p, bit(v));
    }
    let commands: BTreeMap<u64, [[bool; 8]; 2]> = [
        (10, mrs(0, 3)),
        (25, mrs(7, 1)),
        (40, mrs(7, 1 | (mode << 3))),
    ]
    .into();
    let mut commands = commands;
    commands.insert(WR, WRITE);
    if read {
        commands.insert(RD, READ);
    }
    let end = if read { RD + 20 } else { WR + 20 };
    for half in 2..=2 * end {
        let at = half * NS / 2;
        let cycle = half / 2;
        let rising = half % 2 == 0;
        // Rows: RNOP, PDE held from PDE through tCPDED (10 ns), then R0
        // static LOW (section 6.8.2 c).
        let row: [bool; 10] = if (PDE..PDE + 12).contains(&cycle) {
            std::array::from_fn(|i| i != 0 && i != 2)
        } else if cycle >= PDE + 12 {
            std::array::from_fn(|i| i != 0)
        } else {
            [true; 10]
        };
        let col = commands
            .get(&cycle)
            .map(|c| c[usize::from(!rising)])
            .unwrap_or([true; 8]);
        for (i, b) in row.iter().enumerate() {
            drive(&mut e, at - 20_000, format!("R{i}"), bit(*b));
        }
        for (i, b) in col.iter().enumerate() {
            drive(&mut e, at - 20_000, format!("C{i}"), bit(*b));
        }
        drive(&mut e, at, "CK_t", bit(rising));
        drive(&mut e, at, "CK_c", bit(!rising));
    }
    if read {
        // The host releases the data pins after its WRITE burst.
        let t = (WR + 12) * NS;
        for i in 0..32 {
            drive(&mut e, t, format!("DQ{i}"), Logic::Z);
        }
        for i in 0..4 {
            drive(&mut e, t, format!("DBI{i}"), Logic::Z);
        }
        for i in 0..2 {
            drive(&mut e, t, format!("ECC{i}"), Logic::Z);
            drive(&mut e, t, format!("SEV{i}"), Logic::Z);
        }
        // READ (RL 6): the host drives the 20-edge WDQS train from RD + 4.
        for edge in 0..20u64 {
            let at = (RD + 4) * NS + edge * UI;
            drive(&mut e, at, "WDQS0_t", bit(edge % 2 == 0));
            drive(&mut e, at, "WDQS0_c", bit(edge % 2 != 0));
        }
    }
    // WL 4: WDQS train from WR + 3 ns, data on edges 4..11.
    let first = (WR + 3) * NS;
    for edge in 0..16u64 {
        let at = first + edge * UI;
        drive(&mut e, at, "WDQS0_t", bit(edge % 2 == 0));
        drive(&mut e, at, "WDQS0_c", bit(edge % 2 != 0));
        if (4..12).contains(&edge) {
            let (b, raw) = beat(edge - 4);
            let t = at + LATCH - 125_000;
            for i in 0..32 {
                drive(&mut e, t, format!("DQ{i}"), bit(b.value >> i & 1 != 0));
            }
            for i in 0..4 {
                drive(&mut e, t, format!("DBI{i}"), bit(raw.dbi >> i & 1 != 0));
            }
            let md = b.metadata.unwrap().value;
            for i in 0..2 {
                drive(&mut e, t, format!("ECC{i}"), bit(md >> i & 1 != 0));
                drive(&mut e, t, format!("SEV{i}"), bit(raw.sev >> i & 1 != 0));
            }
        }
    }
    (e, end * NS)
}
fn run(s: &mut ActPinSession, e: &Events, through: u64) -> Result<(), String> {
    for (at, drives) in e.range(..=through) {
        while let Some(t) = s.next_completion().filter(|t| t.0 < *at) {
            s.advance(t, &[])?;
        }
        s.advance(SimTime(*at), drives)?;
    }
    while let Some(t) = s.next_completion().filter(|t| t.0 <= through) {
        s.advance(t, &[])?;
    }
    Ok(())
}
fn session() -> ActPinSession {
    ActPinSession::with_data_strobes(
        cfg().validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic pin loopback fixture".into(),
    )
    .unwrap()
}
/// The command-level oracle: same MRS/PDE/WRITE times, same raw lanes.
fn command_level() -> Simulator {
    command_level_with(3, false)
}
fn command_level_with(mode: u8, read: bool) -> Simulator {
    let mut s = Simulator::new(cfg().validate().unwrap());
    let send = |s: &mut Simulator, at: u64, id: &str, command: Command| {
        s.enqueue_batch(InputBatch {
            at: SimTime(at),
            commands: vec![CommandInput { id: id.into(), command }],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    };
    send(&mut s, 10 * NS, "mr0", Command::ModeRegisterSet { address: 0, value: 3 });
    send(&mut s, 25 * NS, "mr7a", Command::ModeRegisterSet { address: 7, value: 1 });
    send(&mut s, 40 * NS, "mr7b", Command::ModeRegisterSet { address: 7, value: 1 | (mode << 3) });
    send(&mut s, PDE * NS, "pde", Command::PowerDownEnter);
    send(&mut s, WR * NS, "w", Command::Write { bank: BankKey { pc: 0, sid: 0, bank: 0 }, column: 3 });
    for k in 0..8u64 {
        let (b, raw) = beat(k);
        s.enqueue_batch(InputBatch {
            at: SimTime((WR + 4) * NS + k * UI),
            commands: vec![],
            writes: vec![WriteInput { transfer: "w".into(), index: k as u8, beat: b, raw: Some(raw) }],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    }
    if read {
        send(&mut s, RD * NS, "r", Command::Read { bank: BankKey { pc: 0, sid: 0, bank: 0 }, column: 3 });
    }
    s.run_until(SimTime(((if read { RD } else { WR }) + 20) * NS)).unwrap();
    s
}
#[test]
fn a_loopback_write_in_power_down_feeds_the_raw_lanes_to_the_misr() {
    let (e, end) = events();
    let mut s = session();
    run(&mut s, &e, end).unwrap();
    let oracle = command_level();
    assert!(s.loopback().dword_updated.is_some());
    assert_eq!(s.loopback().dword, oracle.loopback().dword);
    // The core stayed in power-down throughout.
    assert!(s.inspect_core().power_down);
}

#[test]
fn power_down_exit_still_registers_after_the_loopback_operation() {
    // R0 HIGH with RNOP/CNOP on a rising edge is PDX (REF:6000 step 6).
    let (mut e, end) = events();
    let pdx = end - 4 * NS;
    for cycle in pdx / NS..end / NS + 1 {
        for half in [2 * cycle, 2 * cycle + 1] {
            for i in 0..10 {
                drive(&mut e, half * NS / 2 - 20_000, format!("R{i}"), Logic::One);
            }
        }
    }
    let mut s = session();
    run(&mut s, &e, end).unwrap();
    assert!(!s.inspect_core().power_down);
    let exits = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.command.as_ref().is_some_and(|c| c.command == Command::PowerDownExit))
        .count();
    assert_eq!(exits, 1);
}
#[test]
fn a_sev_lane_window_violation_fails_the_loopback_beat() {
    // SEV0 changes 5 ps after beat 0's latch (inside tDIVW/2 = 37.5 ps).
    let (mut e, end) = events();
    let latch = (WR + 4) * NS + LATCH;
    let (_, raw) = beat(0);
    drive(&mut e, latch + 5_000, "SEV0", bit(raw.sev & 1 == 0));
    let mut s = session();
    let err = run(&mut s, &e, end).unwrap_err();
    assert!(err.contains("setup/hold"), "{err}");
}

/// Section 6.8.2 f/g (REF:6038-6050): a loopback READ outputs raw lanes —
/// DQ not DBI-encoded even with RDBI on, DBI/ECC/SEV as stored — and, in
/// Register mode, DPAR carries the beat's DQ2 with PL 0. Register mode with
/// all-UI storage reads back the WRITE's raw lanes. Oracle: the
/// command-level LoopbackReadBeat of the same sequence.
#[test]
fn a_loopback_read_drives_raw_lanes_and_copies_dq2_onto_dpar() {
    let (e, end) = events_with(2, true);
    let mut s = session();
    run(&mut s, &e, end).unwrap();
    let pins = s.drain_read_pins();
    let mut c = command_level_with(2, true);
    let oracle: Vec<_> = c
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "LoopbackReadBeat")
        .collect();
    assert_eq!(oracle.len(), 8);
    let level = |b: bool| if b { Logic::One } else { Logic::Zero };
    for (k, o) in oracle.iter().enumerate() {
        // Register mode returns what was written.
        let (written, written_raw) = beat(k as u64);
        let beat = o.beat.unwrap();
        let raw: RawLanes = serde_json::from_str(&o.detail).unwrap();
        assert_eq!((beat.value, raw.dbi, raw.sev), (written.value, written_raw.dbi, written_raw.sev));
        // Data edge k: RD + RL + k UI (tWDQS2DQ_O 0 in this profile).
        let at = (RD + 6) * NS + k as u64 * UI;
        let p = &pins
            .iter()
            .find(|(pc, v)| *pc == 0 && v.at == SimTime(at))
            .unwrap_or_else(|| panic!("no PC0 output at {at}"))
            .1
            .pins;
        assert_eq!(beat.known_mask, u32::MAX);
        for i in 0..32 {
            assert_eq!(p[&format!("DQ{i}")].value, level(beat.value >> i & 1 != 0), "beat {k} DQ{i}");
        }
        for i in 0..4 {
            assert_eq!(p[&format!("DBI{i}")].value, level(raw.dbi >> i & 1 != 0), "beat {k} DBI{i}");
        }
        let md = beat.metadata.unwrap();
        for i in 0..2 {
            assert_eq!(p[&format!("ECC{i}")].value, level(md.value >> i & 1 != 0));
            assert_eq!(p[&format!("SEV{i}")].value, level(raw.sev >> i & 1 != 0));
        }
        assert_eq!(p["DPAR"].value, level(beat.value & 4 != 0), "beat {k} DPAR");
    }
    // Released after the burst.
    let after = pins
        .iter()
        .filter(|(pc, v)| *pc == 0 && v.at.0 > (RD + 9) * NS)
        .last()
        .unwrap();
    assert_eq!(after.1.pins["DPAR"].value, Logic::Z);
    assert_eq!(after.1.pins["SEV0"].value, Logic::Z);
}
#[test]
fn dpar_is_unspecified_outside_lfsr_and_register_reads() {
    // MISR-mode read: REF:6050 defines the copy only for LFSR and Register
    // reads; elsewhere DPAR is X.
    let (e, end) = events_with(3, true);
    let mut s = session();
    run(&mut s, &e, end).unwrap();
    let pins = s.drain_read_pins();
    let at = (RD + 6) * NS;
    let p = &pins.iter().find(|(pc, v)| *pc == 0 && v.at == SimTime(at)).unwrap().1.pins;
    assert_eq!(p["DPAR"].value, Logic::X);
}
