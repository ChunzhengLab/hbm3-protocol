//! READ-to-WRITE turnaround from drive occupancy (Table 93 note 18: tRTW
//! is not a device limit; it only avoids bus contention). A READ's device
//! drive runs from tLZ(min) to tHZ(max) (Table 92 with tWDQS2DQ_O(min/max),
//! tQH(min), tDQSQtra); a WRITE's controller drive covers its receive
//! windows, first latch - setup to last latch + hold (tWDQS2DQ_I, tDIVW).
//! The RL/WL bound into each accepted operation decide, so a later MRS moves
//! the turnaround; the declared System tRTW stays the controller's own floor.
//! Synthetic: tCK 1 ns, WL 4, tWDQS2DQ_O 1 ns (min = max), tDQSS 0,
//! tWDQS2DQ_I 150 ps, tDIVW/2 = 37.5 ps, System tRTW 6 tCK.
use hbm3_model::{
    config::{Config, Evidence, EvidenceKind, MrsConfig, Parameter, PinTimingConfig, Timing, Unit},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator},
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn evidence() -> Evidence {
    Evidence {
        kind: EvidenceKind::Synthetic,
        document: "mechanism-test".into(),
        locator: "turnaround fixture".into(),
    }
}
fn fs(value: u64) -> Parameter {
    Parameter {
        value,
        unit: Unit::Fs,
        evidence: evidence(),
    }
}
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic.json")).unwrap();
    c.features.push("mrs".into());
    c.mrs = Some(MrsConfig {
        mrd: fs(4 * CK),
        mode_delay: fs(10 * CK),
        read_to_mrs: fs(12 * CK),
        write_to_mrs: fs(20 * CK),
    });
    c.pin_timing = Some(PinTimingConfig {
        dqss_fs: 0,
        dqss_evidence: evidence(),
        read_output: fs(CK),
        read_output_min: fs(CK),
        read_output_max: fs(CK),
        read_lane_offsets: Default::default(),
        read_offsets_evidence: None,
    });
    if let Some(pd) = c.power_down.as_mut() {
        pd.read_tail_cycles.value = 2;
    }
    // Note 18 at RL 6 / WL 4: RU(4.5 + 1) = 6 tCK.
    c.timings.get_mut(&Timing::Rtw).unwrap().value = 6 * CK;
    c
}
/// Bank `b` of PC0 (a one-argument `bank` elsewhere takes the PC).
fn pc0_bank(b: u8) -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: b,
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
/// READ bank 0 at 70 ns, WRITE bank 4 `gap` tCK later (after an MRS to RL
/// `rl` at 10 ns when given); the WRITE's acceptance result.
fn read_then_write(rl: Option<u8>, gap: u64) -> Result<(), String> {
    run(config(), &[(2, rl)], 0, gap)
}
/// The same on `c`, after MRS `(address, value)` pairs at 10, 14, .. ns, with
/// the WRITE to bank 4 of PC `write_pc`.
fn run(c: Config, mrs: &[(u8, Option<u8>)], write_pc: u8, gap: u64) -> Result<(), String> {
    let mut s = Simulator::new(c.validate().unwrap());
    for (i, (address, value)) in mrs.iter().enumerate() {
        if let Some(value) = value {
            let at = (10 + 4 * i as u64) * CK;
            issue(
                &mut s,
                at,
                &format!("mrs{i}"),
                Command::ModeRegisterSet {
                    address: *address,
                    value: *value,
                },
            );
        }
    }
    let target = BankKey {
        pc: write_pc,
        sid: 0,
        bank: 4,
    };
    issue(
        &mut s,
        30 * CK,
        "act0",
        Command::Activate {
            bank: pc0_bank(0),
            row: 1,
        },
    );
    issue(
        &mut s,
        34 * CK,
        "act4",
        Command::Activate {
            bank: target,
            row: 1,
        },
    );
    issue(
        &mut s,
        70 * CK,
        "read",
        Command::Read {
            bank: pc0_bank(0),
            column: 0,
        },
    );
    let at = (70 + gap) * CK;
    issue(
        &mut s,
        at,
        "write",
        Command::Write {
            bank: target,
            column: 0,
        },
    );
    s.run_until(SimTime(at + CK))
}
#[test]
fn at_the_profile_rl_the_system_trtw_is_the_binding_floor() {
    // RL 6: the READ drives until 70 + 8 + 1 ns + 20 ps; a WRITE 5 tCK later
    // would start driving at 79 ns + 112.5 ps, clear of it, but the
    // controller's declared tRTW (6 tCK) still applies.
    let err = read_then_write(None, 5).unwrap_err();
    assert!(err.contains("Rtw") && !err.contains("contention"), "{err}");
    read_then_write(None, 6).unwrap();
}
#[test]
fn a_higher_rl_moves_the_turnaround_beyond_the_declared_trtw() {
    // RL 8 (MRS): the device drives until 70 + 10 + 1 ns + 20 ps = 81.02 ns.
    // A WRITE 6 tCK later (System tRTW met, data windows adjacent) would
    // drive from 80.1125 ns: bus contention. 7 tCK later it starts at
    // 81.1125 ns.
    let err = read_then_write(Some(8), 6).unwrap_err();
    assert!(err.contains("drive contention"), "{err}");
    read_then_write(Some(8), 7).unwrap();
}
#[test]
fn the_other_pc_keeps_its_own_bus() {
    // Occupancy is per PC (DWORD): the WRITE that contends on PC0 is legal
    // on PC1 beside the same READ.
    assert!(run(config(), &[(2, Some(8))], 0, 6).is_err());
    run(config(), &[(2, Some(8))], 1, 6).unwrap();
}
#[test]
fn parity_latency_moves_both_dpar_drives_alike() {
    // RPAR/WPAR on (MR0 = 0x30), PL 4: DPAR is driven 4 tCK after its data
    // in both directions, so the turnaround boundary after RL 8 stays at 7
    // tCK, and DPAR never contends with data pins.
    let parity = || {
        let mut c: Config =
            serde_json::from_str(include_str!("../../../profiles/synthetic-data-parity.json"))
                .unwrap();
        let base = config();
        c.pin_timing = base.pin_timing;
        c.timings.get_mut(&Timing::Rtw).unwrap().value = 6 * CK;
        c
    };
    let err = run(parity(), &[(0, Some(0x30)), (2, Some(8))], 0, 6).unwrap_err();
    assert!(err.contains("drive contention"), "{err}");
    run(parity(), &[(0, Some(0x30)), (2, Some(8))], 0, 7).unwrap();
}
