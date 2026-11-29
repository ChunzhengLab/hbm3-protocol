//! Independent reset-default oracle, hand-transcribed from JESD238B.01
//! ref/hbm3/JESD238B.01-HBM3.md, Tables 10–27 and 55.
//!
//! §5: no default states except where explicitly noted; a listed encoding is
//! not itself a reset default. the project's MODE_REGISTER_DUMP_SET contract maps
//! RFU/unmodeled vendor fields to X (including RFU entries printed as zero).
//! Expected strings below are OP7..OP0, as printed in the tables. They do not
//! come from register implementation masks or the synthetic profile's values.
//! This exercises normalized IEEE1500 events, not physical WSP AC timing.

use hbm3_model::{
    config::{Config, Startup},
    device::{Command, CommandInput, InputBatch, Simulator},
    ieee1500::{Instruction, PortEvent},
    lifecycle::{InitAction, InitState},
    pins::Logic,
    types::SimTime,
};

const CK: u64 = 1_000_000;

// Driver adapted from tests/mode_register_port.rs; no MRS or WDR Update is sent.
/// Enqueues `command` at `at` fs and runs the simulator (`issue` elsewhere only enqueues).
fn issue_and_run(s: &mut Simulator, at: u64, command: Command) {
    s.enqueue_batch(InputBatch {
        at: SimTime(at),
        commands: vec![CommandInput {
            id: format!("cmd{at}"),
            command,
        }],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    })
    .unwrap();
    s.run_until(SimTime(at)).unwrap();
}

fn event(s: &mut Simulator, at: &mut u64, event: PortEvent) {
    issue_and_run(s, *at, Command::TestPort { event });
    *at += 1;
}

fn rising(select_wir: bool, capture: bool, shift: bool, input: Logic) -> PortEvent {
    PortEvent::Rising {
        select_wir,
        capture,
        shift,
        input,
    }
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
    event(s, at, rising(false, false, false, Logic::Zero));
}

fn awaiting() -> Simulator {
    let mut config: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    config.startup = Startup::Reset;
    let mut s = Simulator::new(config.validate().unwrap());
    for (at, action) in [
        (
            0,
            InitAction::PowerStable {
                reset_low: true,
                wrst_low: true,
            },
        ),
        (CK, InitAction::ClockStatic),
        (200_000_000_000, InitAction::ReleaseReset),
        (200_001_000_000, InitAction::DrivePdeCnop),
        (200_003_000_000, InitAction::StartClock),
        (
            4_200_000_000_000,
            InitAction::ExitPowerDown { wdqs_static: true },
        ),
    ] {
        issue_and_run(&mut s, at, Command::Initialize { action });
    }
    s
}

fn assert_reset_dump(mr: usize, expected_msb_first: &[u8; 8]) {
    assert_reset_dump_bits(mr, expected_msb_first, &[0, 1, 2, 3, 4, 5, 6, 7]);
}

fn assert_reset_dump_bits(mr: usize, expected_msb_first: &[u8; 8], bits: &[usize]) {
    let mut s = awaiting();
    assert_eq!(s.initialization_state(), InitState::AwaitMrs);
    let mut at = 4_200_001_000_000;
    event(&mut s, &mut at, PortEvent::ReleaseReset);
    // Table 108: opcode 10h, channel selection 00h = channel a.
    // Channel a has the defined DA Port Lockout bit (Table 20 NOTE 3).
    load(&mut s, &mut at, 0x0010);
    assert_eq!(
        s.inspect().test_port.instruction,
        Instruction::ModeRegisterDumpSet { channel_select: 0 }
    );
    event(&mut s, &mut at, rising(false, true, false, Logic::X));
    // §13.5.13/Table 122: WDR[8*n+b] = MRn OPb, LSB shifted first.
    // Normalized Shift returns the outgoing bit in serial_out.
    let out: [Logic; 128] = std::array::from_fn(|_| {
        event(&mut s, &mut at, rising(false, false, true, Logic::X));
        s.inspect().test_port.serial_out
    });
    // The driver has never sent MRS or WDR Update; merely observing defaults
    // must not complete initialization.
    assert_eq!(s.initialization_state(), InitState::AwaitMrs);
    let mut mismatches = vec![];
    for &bit in bits {
        let expected = match expected_msb_first[7 - bit] {
            b'0' => Logic::Zero,
            b'1' => Logic::One,
            b'X' => Logic::X,
            _ => panic!("invalid handwritten oracle"),
        };
        let actual = out[mr * 8 + bit];
        if actual != expected {
            mismatches.push(format!(
                "MR{mr} OP{bit}: expected {expected:?}, got {actual:?}"
            ));
        }
    }
    assert!(mismatches.is_empty(), "{}", mismatches.join("; "));
}

macro_rules! reset_default_test {
    ($name:ident, $mr:literal, $expected:literal) => {
        #[test]
        fn $name() {
            assert_reset_dump($mr, $expected);
        }
    };
}

// Table 11 (p32): TM OP7=0, CAPAR OP6=0, TCSR OP2=1 (Default); §6.4.2:
// "Both WPAR and RPAR functions are disabled by default" (OP5/OP4=0).
// WDBI OP1, RDBI OP0 have no default; OP3 is RFU.
#[test]
fn mr0_reset_defaults_and_rfu() {
    assert_reset_dump_bits(0, b"0000X1XX", &[2, 3, 4, 5, 6, 7]);
}

// §5 and Table 11: the DBI fields have no default, so they read X.
#[test]
fn mr0_fields_without_defaults_are_unknown() {
    assert_reset_dump_bits(0, b"0000X1XX", &[0, 1]);
}

// Table 12 (p32): PL OP[7:5] and WL OP[4:0] have no default.
reset_default_test!(mr1_has_no_reset_defaults, 1, b"XXXXXXXX");

// Table 13 (p33): RL OP[7:0] has no default (including its reserved encodings).
reset_default_test!(mr2_has_no_reset_defaults, 2, b"XXXXXXXX");

// Table 14 (p33): Write Recovery to Auto Precharge (WR) OP[7:0]: no default.
reset_default_test!(mr3_has_no_reset_defaults, 3, b"XXXXXXXX");

// Table 15 (p33): Activate to Precharge (RAS) OP[7:0]: no default.
reset_default_test!(mr4_has_no_reset_defaults, 4, b"XXXXXXXX");

// Table 16 (p34): Read to Auto Pre-charge (RTP) OP[3:0]: no default;
// OP[7:4] RFU, whose printed 0000 is not a known dump value under the project contract.
reset_default_test!(mr5_no_default_and_rfu_are_unknown, 5, b"XXXXXXXX");

// Table 17 (p34): Pullup Driver Strength OP[5:3]=010 and Pulldown Driver
// Strength OP[2:0]=010, both "12 mA (Default)". OP[7:6] RFU -> X.
reset_default_test!(mr6_driver_strength_reset_defaults, 6, b"XX010010");

// Table 18 (p35): CATTRIP OP7=0, DWORD Loopback OP0=0 (Default).
// DWORD MISR Control OP[5:3] and DWORD Read Mux Control OP1: no default.
// OP6/OP2 RFU -> X. Table 19 (p36) describes operations only with OP0=1;
// its "Preset" encoding does not declare a reset default for OP[5:3].
reset_default_test!(mr7_reset_defaults_and_unknown_controls, 7, b"0XXXXXX0");

// Table 20 (p36): WDQS2CK OP3=0, ECSLOG OP2=0, DCM OP1=0,
// DA Port Lockout OP0=0 (Default; this test selects channel a).
// OP[7:6] RFU -> X. RFML OP[5:4] "00 - Default Level" names a level,
// not an explicit reset default; leave unknown (§5). NOTE 1 also makes
// these bits RFU on devices without ARFM. Table 55 confirms ECSLOG=0.
#[test]
fn mr8_reset_defaults_and_unknown_rfm_level() {
    assert_reset_dump_bits(8, b"XXXX0000", &[0, 1, 3, 4, 5, 6, 7]);
}

// Table 20's ECS error log auto reset (ECSLOG) is "0 - Disabled (Default)";
// Table 55 also includes MR8 OP2 under "Default All Disabled".
#[test]
fn mr8_ecslog_reset_default() {
    assert_reset_dump_bits(8, b"XXXX0000", &[2]);
}

// Table 21 (p37): ECSRES OP7=0, ECSSRF OP5=0, ECSREF OP4=0,
// ECCTM OP2=0 (Default/default). Table 55 (p131), "Default All Disabled",
// additionally gives ECSCEM (CEm during ECS) OP6=0; it is not X merely
// because Table 21 omits a Default label on this field.
// ECCVEC OP3, SEVR OP1 and MD OP0 have no default -> X.
reset_default_test!(mr9_reset_defaults_include_table55_ecscem, 9, b"0000X0XX");

// Table 22 (p37): Vendor Specific OP[7:0]; no standard default, model -> X.
reset_default_test!(mr10_vendor_fields_are_unknown, 10, b"XXXXXXXX");

// Table 23 (p38): DCA code for WDQS1 (PC1) OP[7:4]=0000 and
// DCA code for WDQS0 (PC0) OP[3:0]=0000 (Default; no correction).
reset_default_test!(mr11_dca_reset_defaults, 11, b"00000000");

// Table 24 (p38): Reserved for Vendor Specific Features OP[7:0].
// The printed 00000000 is not labeled Default; unmodeled vendor bits -> X.
reset_default_test!(mr12_vendor_fields_are_unknown, 12, b"XXXXXXXX");

// Table 25 (p38): RFU OP[7:0]; §5 entire RFU MR is Don't Care, model -> X.
reset_default_test!(mr13_rfu_is_unknown, 13, b"XXXXXXXX");

// Table 26 (p39): Reference voltage for AWORD inputs (VREFCA)
// OP[6:1]=100000, "0.50 x VDDQL (Default)"; OP7/OP0 RFU -> X.
reset_default_test!(mr14_vrefca_reset_default, 14, b"X100000X");

// Table 27 (p39): Reference voltage for DWORD inputs (VREFD)
// OP[6:1]=100000, "0.50 x VDDQL (Default)"; OP7/OP0 RFU -> X.
reset_default_test!(mr15_vrefd_reset_default, 15, b"X100000X");
