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
    v["features"] = serde_json::json!([
        "refresh",
        "power_down",
        "self_refresh",
        "mrs",
        "mbist",
        "read_dbi",
        "write_dbi"
    ]);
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
    list.push(PinDrive {
        pin,
        driver: Driver::Controller,
        value,
    });
}
fn bit(b: bool) -> Logic {
    if b { Logic::One } else { Logic::Zero }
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
            metadata: Some(Metadata {
                value: (k % 4) as u8,
                known_mask: 3,
            }),
        },
        RawLanes {
            dbi: (k * 3 % 16) as u8,
            dbi_known: 15,
            sev: ((k + 1) % 4) as u8,
            sev_known: 3,
        },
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
        ("CK_t", false),
        ("CK_c", true),
        ("RESET_n", true),
        ("WRST_n", false),
        ("WRCK", false),
        ("SelectWIR", false),
        ("CaptureWR", false),
        ("ShiftWR", false),
        ("UpdateWR", false),
        ("WSI", false),
        ("WDQS0_t", false),
        ("WDQS0_c", true),
        ("WDQS1_t", false),
        ("WDQS1_c", true),
        ("ARFU", false),
        ("APAR", false),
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
            commands: vec![CommandInput {
                id: id.into(),
                command,
            }],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    };
    send(
        &mut s,
        10 * NS,
        "mr0",
        Command::ModeRegisterSet {
            address: 0,
            value: 3,
        },
    );
    send(
        &mut s,
        25 * NS,
        "mr7a",
        Command::ModeRegisterSet {
            address: 7,
            value: 1,
        },
    );
    send(
        &mut s,
        40 * NS,
        "mr7b",
        Command::ModeRegisterSet {
            address: 7,
            value: 1 | (mode << 3),
        },
    );
    send(&mut s, PDE * NS, "pde", Command::PowerDownEnter);
    send(
        &mut s,
        WR * NS,
        "w",
        Command::Write {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            },
            column: 3,
        },
    );
    for k in 0..8u64 {
        let (b, raw) = beat(k);
        s.enqueue_batch(InputBatch {
            at: SimTime((WR + 4) * NS + k * UI),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: "w".into(),
                index: k as u8,
                beat: b,
                raw: Some(raw),
            }],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    }
    if read {
        send(
            &mut s,
            RD * NS,
            "r",
            Command::Read {
                bank: BankKey {
                    pc: 0,
                    sid: 0,
                    bank: 0,
                },
                column: 3,
            },
        );
    }
    s.run_until(SimTime(((if read { RD } else { WR }) + 20) * NS))
        .unwrap();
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
        .filter(|o| {
            o.command
                .as_ref()
                .is_some_and(|c| c.command == Command::PowerDownExit)
        })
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
        assert_eq!(
            (beat.value, raw.dbi, raw.sev),
            (written.value, written_raw.dbi, written_raw.sev)
        );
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
            assert_eq!(
                p[&format!("DQ{i}")].value,
                level(beat.value >> i & 1 != 0),
                "beat {k} DQ{i}"
            );
        }
        for i in 0..4 {
            assert_eq!(
                p[&format!("DBI{i}")].value,
                level(raw.dbi >> i & 1 != 0),
                "beat {k} DBI{i}"
            );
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
        .rfind(|(pc, v)| *pc == 0 && v.at.0 > (RD + 9) * NS)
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
    let p = &pins
        .iter()
        .find(|(pc, v)| *pc == 0 && v.at == SimTime(at))
        .unwrap()
        .1
        .pins;
    assert_eq!(p["DPAR"].value, Logic::X);
}

/// IEEE1500 serial port driven on the pins (as in tests/loopback.rs).
struct Wire {
    e: Events,
    r: u64,
}
impl Wire {
    fn cycle(&mut self, wir: bool, input: Option<Logic>, update: bool) -> u64 {
        let r = self.r;
        for (p, v) in [
            ("SelectWIR", bit(wir)),
            ("WSI", input.unwrap_or(Logic::Zero)),
            ("ShiftWR", bit(input.is_some())),
            ("CaptureWR", Logic::Zero),
        ] {
            drive(&mut self.e, r - 2 * NS, p, v);
        }
        drive(&mut self.e, r, "WRCK", Logic::One);
        drive(&mut self.e, r + 600_000, "ShiftWR", Logic::Zero);
        if update {
            drive(&mut self.e, r + 8 * NS, "UpdateWR", Logic::One);
            drive(&mut self.e, r + 10 * NS + 600_000, "UpdateWR", Logic::Zero);
        }
        drive(&mut self.e, r + 10 * NS, "WRCK", Logic::Zero);
        self.r += 20 * NS;
        r + 10 * NS
    }
    fn program(&mut self, op: u16, v: u64, n: usize) -> u64 {
        self.cycle(true, None, false);
        for i in 0..13 {
            self.cycle(true, Some(bit(op >> i & 1 != 0)), false);
        }
        self.cycle(true, None, true);
        self.cycle(false, None, false);
        for i in 0..n {
            self.cycle(false, Some(bit(v >> i & 1 != 0)), false);
        }
        self.cycle(false, None, true)
    }
}
/// CAPAR on (MR0 at 10 ns), PDE at 30 ns held 12 cycles, CK stopped LOW
/// from 45 ns with the rows (R0 included) LOW; the WSP port initialized
/// (tWINIT1). Returns the session, the port wire and tPARAC.
fn aword_setup(ck_runs_on: bool) -> (ActPinSession, Wire, u64) {
    let mut c = cfg();
    let power: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-pin-power.json")).unwrap();
    c.ca_parity = power.ca_parity;
    c.features.push("ca_parity".into());
    let tparac = c.ca_parity.as_ref().unwrap().report_delay.value;
    let s = ActPinSession::with_data_strobes(
        c.validate().unwrap(),
        SimDuration(10_000),
        SimDuration(10_000),
        "synthetic pin AWORD parity fixture".into(),
    )
    .unwrap();
    // With CK running, the port edges fall in CK's LOW half (x.75 ns), so
    // only the stopped-clock requirement can reject the handover.
    let mut w = Wire {
        e: Events::new(),
        r: 300 * NS + if ck_runs_on { 750_000 } else { 0 },
    };
    for (p, v) in [
        ("CK_t", false),
        ("CK_c", true),
        ("RESET_n", true),
        ("WRST_n", false),
        ("WRCK", false),
        ("SelectWIR", false),
        ("CaptureWR", false),
        ("ShiftWR", false),
        ("UpdateWR", false),
        ("WSI", false),
        ("WDQS0_t", false),
        ("WDQS0_c", true),
        ("WDQS1_t", false),
        ("WDQS1_c", true),
        ("ARFU", false),
        ("APAR", false),
    ] {
        drive(&mut w.e, 0, p, bit(v));
    }
    drive(&mut w.e, 150 * NS, "WRST_n", Logic::One);
    let last = if ck_runs_on { 2 * 1200 } else { 90 };
    for half in 2..last {
        let at = half * NS / 2;
        let cycle = half / 2;
        let rising = half % 2 == 0;
        let row: [bool; 10] = if (30..42).contains(&cycle) {
            std::array::from_fn(|i| i != 0 && i != 2)
        } else if cycle >= 42 {
            [false; 10]
        } else {
            [true; 10]
        };
        let col = if cycle == 10 {
            mrs(0, 0x40)[usize::from(!rising)]
        } else {
            [true; 8]
        };
        let mut ones = row.iter().filter(|b| **b).count() + col.iter().filter(|b| **b).count();
        for (i, b) in row.iter().enumerate() {
            drive(&mut w.e, at - 20_000, format!("R{i}"), bit(*b));
        }
        for (i, b) in col.iter().enumerate() {
            drive(&mut w.e, at - 20_000, format!("C{i}"), bit(*b));
        }
        ones %= 2;
        drive(&mut w.e, at - 20_000, "APAR", bit(ones == 1 && cycle < 42));
        drive(&mut w.e, at, "CK_t", bit(rising));
        drive(&mut w.e, at, "CK_c", bit(!rising));
    }
    for _ in 0..3 {
        w.cycle(false, None, false);
    }
    (s, w, tparac)
}
/// Section 6.8.2 b/h (REF:5988, 6054): with CAPAR on, PDE, CK stopped and
/// the AWORD MISR modes enabled, the CA parity logic stays active: an odd
/// CA cycle among the MISR test cycles is checked and AERR follows tPARAC
/// (the profile's 2 nCK + analog part), even though the device is in
/// power-down; the even cycles report nothing.
#[test]
fn aword_misr_cycles_keep_ca_parity_checking_in_power_down() {
    let (mut s, mut w, tparac) = aword_setup(false);
    // AWORD MISR enable (Preset), then MISR mode.
    w.program(0x0d, 4, 8);
    let valid = w.program(0x0d, 4 | 3, 8) + 40 * NS;
    let start = (valid + 20 * NS).div_ceil(NS) * NS;
    for i in 0..8 {
        drive(&mut w.e, start - 3 * NS, format!("C{i}"), Logic::Zero);
    }
    for cycle in 0..3u64 {
        let r = start + cycle * NS;
        // Cycle 1 drives R1 HIGH on its rising edge: odd CA parity.
        drive(&mut w.e, r - 20_000, "R1", bit(cycle == 1));
        drive(&mut w.e, r, "CK_t", Logic::One);
        drive(&mut w.e, r, "CK_c", Logic::Zero);
        drive(&mut w.e, r + NS / 2 - 20_000, "R1", Logic::Zero);
        drive(&mut w.e, r + NS / 2, "CK_t", Logic::Zero);
        drive(&mut w.e, r + NS / 2, "CK_c", Logic::One);
    }
    let end = start + 3 * NS + tparac + 4 * NS;
    run(&mut s, &w.e, end).unwrap();
    let reports: Vec<_> = s
        .drain_ca_reports()
        .into_iter()
        .filter(|r| r.cycle.0 >= start)
        .collect();
    assert_eq!(reports.len(), 1, "{reports:?}");
    let r = &reports[0];
    assert_eq!(r.cycle, SimTime(start + NS));
    assert_eq!(r.value, Logic::One);
    assert!(r.checked);
    assert_eq!(r.output_from, Some(SimTime(start + NS + tparac)));
    assert!(s.inspect_core().power_down);
}

/// Section 6.8.2 b (REF:5988): Enable 0->1 and 1->0 need CK stopped
/// (CK_t LOW, CK_c HIGH) and R0 LOW at the UpdateWR; during the test R0 is
/// AWORD data and may toggle.
#[test]
fn aword_enable_and_disable_need_ck_stopped_and_r0_low() {
    // R0 HIGH at the enabling UpdateWR.
    let (mut s, mut w, _) = aword_setup(false);
    drive(&mut w.e, w.r - 5 * NS, "R0", Logic::One);
    w.program(0x0d, 4, 8);
    let end = w.r;
    let err = run(&mut s, &w.e, end).unwrap_err();
    assert!(err.contains("AWORD MISR entry"), "{err}");
    // CK still toggling at the enabling UpdateWR.
    let (mut s, mut w, _) = aword_setup(true);
    w.program(0x0d, 4, 8);
    let end = w.r;
    let err = run(&mut s, &w.e, end).unwrap_err();
    assert!(err.contains("AWORD MISR entry"), "{err}");
    // A proper entry, a cycle with R0 HIGH (data), then R0 left HIGH at the
    // disabling UpdateWR.
    let (mut s, mut w, _) = aword_setup(false);
    w.program(0x0d, 4, 8);
    let start = (w.r + 60 * NS).div_ceil(NS) * NS;
    drive(&mut w.e, start - 20_000, "R0", Logic::One);
    drive(&mut w.e, start, "CK_t", Logic::One);
    drive(&mut w.e, start, "CK_c", Logic::Zero);
    drive(&mut w.e, start + NS / 2, "CK_t", Logic::Zero);
    drive(&mut w.e, start + NS / 2, "CK_c", Logic::One);
    w.r = start + 20 * NS;
    w.program(0x0d, 0, 8);
    let end = w.r;
    let err = run(&mut s, &w.e, end).unwrap_err();
    assert!(err.contains("AWORD MISR exit"), "{err}");
    // The same exit with R0 back LOW passes.
    let (mut s, mut w, _) = aword_setup(false);
    w.program(0x0d, 4, 8);
    let start = (w.r + 60 * NS).div_ceil(NS) * NS;
    drive(&mut w.e, start - 20_000, "R0", Logic::One);
    drive(&mut w.e, start, "CK_t", Logic::One);
    drive(&mut w.e, start, "CK_c", Logic::Zero);
    drive(&mut w.e, start + NS / 2 - 20_000, "R0", Logic::Zero);
    drive(&mut w.e, start + NS / 2, "CK_t", Logic::Zero);
    drive(&mut w.e, start + NS / 2, "CK_c", Logic::One);
    w.r = start + 20 * NS;
    w.program(0x0d, 0, 8);
    let end = w.r;
    run(&mut s, &w.e, end).unwrap();
    assert!(!s.loopback().aword_config.enabled);
}

/// Events in (from, to] with the session's own wakeups in between.
fn run_span(s: &mut ActPinSession, e: &Events, from: u64, to: u64) -> Result<(), String> {
    for (at, drives) in e.range(from + 1..=to) {
        while let Some(t) = s.next_completion().filter(|t| t.0 < *at) {
            s.advance(t, &[])?;
        }
        s.advance(SimTime(*at), drives)?;
    }
    while let Some(t) = s.next_completion().filter(|t| t.0 <= to) {
        s.advance(t, &[])?;
    }
    Ok(())
}
/// A snapshot between two latched loopback beats (beat 3 latched, beat 4
/// not) resumes to the same MISR as the continuous run.
#[test]
fn a_snapshot_inside_a_loopback_burst_resumes_like_the_continuous_run() {
    let (e, end) = events();
    let cut = (WR + 4) * NS + 3 * UI + LATCH + 1;
    let mut continuous = session();
    run(&mut continuous, &e, end).unwrap();
    let mut split = session();
    run(&mut split, &e, cut).unwrap();
    let bytes = split.snapshot_bytes("loopback").unwrap();
    let mut restored = ActPinSession::from_snapshot_bytes(&bytes, "loopback").unwrap();
    run_span(&mut restored, &e, cut, end).unwrap();
    assert_eq!(restored.loopback().dword, continuous.loopback().dword);
    assert_eq!(
        restored.snapshot_bytes("end").unwrap(),
        continuous.snapshot_bytes("end").unwrap()
    );
}
/// Both PCs run loopback WRITEs (PC1 one tCK later, its own WDQS1 train and
/// DQ32-63/DBI4-7/ECC2-3/SEV2-3): each PC's MISR bytes match the oracle.
#[test]
fn loopback_writes_on_both_pcs_feed_their_own_misr_bytes() {
    let (mut e, end) = events();
    // PC1 WRITE (Table 31 PC bit) one cycle later.
    let at = (WR + 1) * NS;
    let pc1: [[bool; 8]; 2] = [
        [true, false, false, false, true, false, false, false],
        [false, false, false, true, true, false, false, false],
    ];
    for (half, bits) in [(at, pc1[0]), (at + NS / 2, pc1[1])] {
        for (i, b) in bits.iter().enumerate() {
            drive(&mut e, half - 20_000, format!("C{i}"), bit(*b));
        }
    }
    let first = (WR + 4) * NS;
    for edge in 0..16u64 {
        let t = first + edge * UI;
        drive(&mut e, t, "WDQS1_t", bit(edge % 2 == 0));
        drive(&mut e, t, "WDQS1_c", bit(edge % 2 != 0));
        if (4..12).contains(&edge) {
            let (b, raw) = beat(edge - 4 + 8);
            let d = t + LATCH - 125_000;
            for i in 0..32 {
                drive(
                    &mut e,
                    d,
                    format!("DQ{}", 32 + i),
                    bit(b.value >> i & 1 != 0),
                );
            }
            for i in 0..4 {
                drive(
                    &mut e,
                    d,
                    format!("DBI{}", 4 + i),
                    bit(raw.dbi >> i & 1 != 0),
                );
            }
            let md = b.metadata.unwrap().value;
            for i in 0..2 {
                drive(&mut e, d, format!("ECC{}", 2 + i), bit(md >> i & 1 != 0));
                drive(
                    &mut e,
                    d,
                    format!("SEV{}", 2 + i),
                    bit(raw.sev >> i & 1 != 0),
                );
            }
        }
    }
    let mut s = session();
    run(&mut s, &e, end).unwrap();
    // Oracle with the PC1 WRITE added.
    let mut c = Simulator::new(cfg().validate().unwrap());
    let send = |s: &mut Simulator, at: u64, id: &str, command: Command| {
        s.enqueue_batch(InputBatch {
            at: SimTime(at),
            commands: vec![CommandInput {
                id: id.into(),
                command,
            }],
            writes: vec![],
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    };
    send(
        &mut c,
        10 * NS,
        "mr0",
        Command::ModeRegisterSet {
            address: 0,
            value: 3,
        },
    );
    send(
        &mut c,
        25 * NS,
        "mr7a",
        Command::ModeRegisterSet {
            address: 7,
            value: 1,
        },
    );
    send(
        &mut c,
        40 * NS,
        "mr7b",
        Command::ModeRegisterSet {
            address: 7,
            value: 1 | (3 << 3),
        },
    );
    send(&mut c, PDE * NS, "pde", Command::PowerDownEnter);
    send(
        &mut c,
        WR * NS,
        "w0",
        Command::Write {
            bank: BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            },
            column: 3,
        },
    );
    send(
        &mut c,
        (WR + 1) * NS,
        "w1",
        Command::Write {
            bank: BankKey {
                pc: 1,
                sid: 0,
                bank: 0,
            },
            column: 3,
        },
    );
    let mut writes = BTreeMap::<u64, Vec<WriteInput>>::new();
    for (transfer, offset, base) in [("w0", WR + 4, 0u64), ("w1", WR + 5, 8)] {
        for k in 0..8u64 {
            let (b, raw) = beat(base + k);
            writes
                .entry(offset * NS + k * UI)
                .or_default()
                .push(WriteInput {
                    transfer: transfer.into(),
                    index: k as u8,
                    beat: b,
                    raw: Some(raw),
                });
        }
    }
    for (at, writes) in writes {
        c.enqueue_batch(InputBatch {
            at: SimTime(at),
            commands: vec![],
            writes,
            parities: vec![],
            ecc_reads: vec![],
            ecs_cycles: vec![],
        })
        .unwrap();
    }
    c.run_until(SimTime((WR + 20) * NS)).unwrap();
    assert_eq!(s.loopback().dword, c.loopback().dword);
    // Both halves changed from the PC0-only run.
    let single = command_level();
    assert_eq!(s.loopback().dword[..4], single.loopback().dword[..4]);
    assert_ne!(s.loopback().dword[4..], single.loopback().dword[4..]);
}
/// RESET_n during the burst (after beat 3's latch) forgets the MISR
/// (REF:6020; tests/loopback.rs wrapper_reset_disables_aword_both_resets_forget_misrs)
/// and the later WDQS edges and data do not bring an update back.
#[test]
fn reset_inside_a_loopback_burst_forgets_the_misr_without_revival() {
    let (mut e, end) = events();
    let reset = (WR + 4) * NS + 3 * UI + LATCH + 1;
    drive(&mut e, reset, "RESET_n", Logic::Zero);
    drive(&mut e, reset, "CK_t", Logic::X);
    drive(&mut e, reset, "CK_c", Logic::X);
    let mut e2 = Events::new();
    for (at, ds) in e {
        let keep: Vec<PinDrive> = if at > reset {
            ds.into_iter()
                .filter(|d| d.pin.starts_with("WDQS") || d.pin.starts_with("DQ"))
                .collect()
        } else {
            ds
        };
        if !keep.is_empty() {
            e2.insert(at, keep);
        }
    }
    let mut s = session();
    run(&mut s, &e2, end).unwrap();
    let updated = s.loopback().dword_updated;
    assert!(updated.is_none_or(|t| t.0 <= reset), "{updated:?}");
    // MR7 Enable is gone with the reset (unknown until programmed again).
    assert!(s.inspect_core().mode_registers[7].is_none_or(|v| v & 1 == 0));
}
