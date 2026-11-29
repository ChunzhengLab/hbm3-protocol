//! Independent M3 properties. Sources: ref/hbm3/JESD238B.01-HBM3.md and
//! docs/architecture.md. All expected times below are hand calculations from
//! the cited rules and the named synthetic profiles, never model queries,
//! plans, timing helpers, or the independent checker. Public APIs are used
//! only to supply inputs and observe execution. These are mechanism tests,
//! not an audit of vendor parameters or complete device compliance.

use hbm3_model::{
    act_pin_session::ActPinSession,
    clock_monitor::ClockFaultKind,
    config::Config,
    device::{BankKey, BankState, Command, CommandInput, InputBatch, Simulator},
    ieee1500::Instruction,
    lifecycle::InitState,
    pin_stack::{PinStack, PinStackStep},
    pins::{Driver, Logic, PinDrive},
    response::DeviceConsequence,
    sim::{Kernel, Region},
    types::{SimDuration, SimTime},
};
use std::collections::BTreeMap;

const NS: u64 = 1_000_000;
const ENTRY: u64 = 24 * NS; // On all three declared initial CK grids.
const CLOCK_PROFILE: &str = include_str!("../../../profiles/synthetic-clock-epoch.json");

fn profile(text: &str) -> Config {
    serde_json::from_str(text).unwrap()
}

fn clock_sim(initial_ck_ns: u64) -> Simulator {
    let mut config = profile(CLOCK_PROFILE);
    // Select an initial period from the profile's declared 1/2/8 ns set;
    // retain every declared timing value, including the 16 ns stay floor.
    config.ck_period_fs = initial_ck_ns * NS;
    Simulator::new(config.validate().unwrap())
}

fn enqueue(sim: &mut Simulator, at: u64, id: &str, command: Command) {
    sim.enqueue_batch(InputBatch {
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
}

fn enter_sr(ck_ns: u64) -> Simulator {
    let mut sim = clock_sim(ck_ns);
    enqueue(&mut sim, ENTRY, "enter", Command::SelfRefreshEnter);
    // Table 30: SRE spans a rising and a falling edge; it is decoded (and
    // takes effect) on the falling edge. Eligibility is judged at ENTRY.
    sim.run_until(SimTime(ENTRY + ck_ns * NS / 2)).unwrap();
    assert!(sim.inspect().self_refresh);
    sim
}

fn assert_frequency_fault(sim: &Simulator) {
    assert!(sim.stopped());
    assert!(sim.inspect().diagnostics.iter().any(|d| matches!(
        &d.consequence,
        DeviceConsequence::ClockFailed { fault }
            if fault.kind == ClockFaultKind::FrequencyChange
    )));
}

fn assert_committed(sim: &mut Simulator, id: &str, at: u64) {
    assert!(
        sim.drain_observations().iter().any(|o| {
            o.kind == "CommandCommitted"
                && o.id == id
                && o.command.as_ref().is_some_and(|c| c.start == SimTime(at))
        }),
        "missing executed command {id} at {at}"
    );
}

/// A1 — §6.3.4.2, §6.5, Table 93, Figure 56.
/// Profile time term = 10 ns (at least Table 93's 7.5 ns).
/// entry CK / tCPDED=MAX(10*CK,10) / RU(tCPDED/CK)+1 / elapsed:
///       1 / 10 ns / 11 cycles / 11 ns
///       2 / 20 ns / 11 cycles / 22 ns
///       8 / 80 ns / 11 cycles / 88 ns.
/// Probe one OLD cycle before and exactly at each boundary. SRE at 24 ns
/// makes the reference the entry event rather than absolute time zero.
#[test]
fn a_sre_frequency_change_respects_tcksre_boundary() {
    for (old, new, delay) in [(1, 2, 11), (2, 8, 22), (8, 1, 88)] {
        for (elapsed, allowed) in [(delay - old, false), (delay, true)] {
            let mut sim = enter_sr(old);
            let at = ENTRY + elapsed * NS;
            sim.start_clock_epoch(SimTime(at), new * NS).unwrap();
            let result = sim.run_until(SimTime(at));
            assert_eq!(
                result.is_ok(),
                allowed,
                "{old}->{new}, {elapsed}: {result:?}"
            );
            if allowed {
                assert!(sim.inspect().self_refresh);
                assert!(!sim.stopped());
            } else {
                assert_frequency_fault(&sim);
            }
            let epochs: Vec<_> = sim
                .drain_observations()
                .into_iter()
                .filter(|o| o.kind == "ClockEpochStarted")
                .collect();
            assert_eq!(epochs.len(), usize::from(allowed));
            if allowed {
                assert_eq!(epochs[0].at, SimTime(at));
            }
        }
    }
}

/// A2 — §6.3.4.1, §6.5, Table 93, Figure 48: PD may stop/restart CK,
/// but only SR permits frequency changes. For 1/2/8 ns, tCKPDE is
/// 11/22/88 ns and tPD=tCPDED+6*CK is 16/32/128 ns.
/// Restart at entry+200.25 ns: beyond every entry bound and off every old
/// grid. PDX at restart+5*old CK has five stable cycles and keeps the phase.
#[test]
fn a_power_down_allows_new_phase_but_rejects_new_period() {
    for old in [1, 2, 8] {
        for new in [1, 2, 8] {
            let mut sim = clock_sim(old);
            enqueue(&mut sim, ENTRY, "pde", Command::PowerDownEnter);
            // PDE takes effect when its falling edge completes the decode.
            sim.run_until(SimTime(ENTRY + old * NS / 2)).unwrap();
            assert!(sim.inspect().power_down);
            let restart = ENTRY + 200 * NS + NS / 4;
            sim.start_clock_epoch(SimTime(restart), new * NS).unwrap();
            let result = sim.run_until(SimTime(restart));
            if old != new {
                assert!(result.is_err(), "PD {old}->{new}");
                assert_frequency_fault(&sim);
            } else {
                result.unwrap();
                let exit = restart + 5 * old * NS;
                enqueue(&mut sim, exit, "pdx", Command::PowerDownExit);
                sim.run_until(SimTime(exit)).unwrap();
                assert!(!sim.inspect().power_down);
                assert_committed(&mut sim, "pdx", exit);
            }
        }
    }
}

/// A3 — §6.3.4.2, Table 93 tCKSRX=5 nCK, Figure 56.
/// With 1 ns entry CK, entry stay ends at +16 ns. Restart at +40 ns,
/// so stay is already satisfied: 2 ns CK needs 10 ns, not 8 ns; 8 ns CK
/// needs 40 ns, not 32 ns. Thus a failure cannot be attributed to tCKSR.
#[test]
fn a_srx_requires_five_complete_new_cycles() {
    for new in [2, 8] {
        for cycles in [4, 5] {
            let mut sim = enter_sr(1);
            let restart = ENTRY + 40 * NS;
            sim.start_clock_epoch(SimTime(restart), new * NS).unwrap();
            sim.run_until(SimTime(restart)).unwrap();
            let exit = restart + cycles * new * NS;
            enqueue(&mut sim, exit, "srx", Command::SelfRefreshExit);
            let result = sim.run_until(SimTime(exit));
            if cycles == 4 {
                let error = result.unwrap_err();
                assert!(error.contains("tCKSRX"), "{error}");
                assert!(sim.inspect().self_refresh);
            } else {
                result.unwrap();
                assert!(!sim.inspect().self_refresh);
                assert_committed(&mut sim, "srx", exit);
            }
        }
    }
}

/// A4 — §6.3.4.2, Table 93, Figure 56; Figure 18 NOTE 4 explicitly
/// anchors tXS to ACT's FIRST cycle (ordinary ACT timing uses the second).
/// Profile tRFC=40 ns, hence tRFC+10=50 ns, also its declared tXS time term.
/// New CK 1/2/8 ns => MAX(10*new CK,50)=50/50/80 ns = 50/25/10 cycles.
/// Use both faster and slower transitions; probe exactly one NEW cycle
/// early, then the boundary in a fresh execution. No evaluate() oracle.
#[test]
fn a_txs_uses_exit_epoch_and_allows_exact_boundary() {
    for (old, new, recovery) in [(8, 1, 50), (1, 2, 50), (2, 8, 80)] {
        for (delay, allowed) in [(recovery - new, false), (recovery, true)] {
            let mut sim = enter_sr(old);
            let restart = ENTRY + 200 * NS; // >88 ns tCKSRE and >128 ns tCKSR.
            sim.start_clock_epoch(SimTime(restart), new * NS).unwrap();
            let exit = restart + 5 * new * NS;
            enqueue(&mut sim, exit, "srx", Command::SelfRefreshExit);
            sim.run_until(SimTime(exit)).unwrap();
            assert!(!sim.inspect().self_refresh);
            let at = exit + delay * NS;
            let bank = BankKey {
                pc: 0,
                sid: 0,
                bank: 0,
            };
            enqueue(&mut sim, at, "act", Command::Activate { bank, row: 7 });
            let result = sim.run_until(SimTime(at + 2 * new * NS));
            if allowed {
                result.unwrap();
                assert_eq!(sim.bank(bank), BankState::Active { row: 7 });
                assert_committed(&mut sim, "act", at);
            } else {
                let error = result.unwrap_err();
                assert!(error.contains("tXS"), "{old}->{new}: {error}");
                assert_eq!(sim.bank(bank), BankState::Idle);
            }
        }
    }
}

/// A5 — §6.3.4.2 and Table 93: tCKSR=tCPDED+6*ENTRY CK.
/// 2 ns entry: MAX(20,10)+12=32 ns; 8 ns entry: MAX(80,10)+48=128 ns.
/// Change to 1 ns at +22/+88 ns: five new cycles finish at +27/+93 ns,
/// well BEFORE the +31/+127 negative probes. SRX at +32/+128 is legal.
/// Conversely, 1->8 at +11 ns permits SRX at +51 ns (five new cycles):
/// entry stay was 16 ns, and must not be recomputed as 128 ns.
#[test]
fn a_tcksr_remains_bound_to_entry_epoch() {
    for (old, restart_delay, stay) in [(2, 22, 32), (8, 88, 128)] {
        for (delay, allowed) in [(stay - 1, false), (stay, true)] {
            let mut sim = enter_sr(old);
            sim.start_clock_epoch(SimTime(ENTRY + restart_delay * NS), NS)
                .unwrap();
            sim.run_until(SimTime(ENTRY + restart_delay * NS)).unwrap();
            let exit = ENTRY + delay * NS;
            enqueue(&mut sim, exit, "srx", Command::SelfRefreshExit);
            let result = sim.run_until(SimTime(exit));
            if allowed {
                result.unwrap();
                assert!(!sim.inspect().self_refresh);
                assert_committed(&mut sim, "srx", exit);
            } else {
                let error = result.unwrap_err();
                assert!(
                    error.contains("tCKSR") && !error.contains("tCKSRX"),
                    "{error}"
                );
                assert!(sim.inspect().self_refresh);
            }
        }
    }
    let mut sim = enter_sr(1);
    sim.start_clock_epoch(SimTime(ENTRY + 11 * NS), 8 * NS)
        .unwrap();
    let exit = ENTRY + 51 * NS;
    enqueue(&mut sim, exit, "srx", Command::SelfRefreshExit);
    sim.run_until(SimTime(exit)).unwrap();
    assert!(!sim.inspect().self_refresh);
    assert_committed(&mut sim, "srx", exit);
}

/// A6 — §6.5: frequency changes can occur during self refresh ONLY.
/// All six directed unequal pairs from the declared {1,2,8} ns set must
/// fail in normal operation, including faster clocks. 240 ns is on every
/// old grid, so rejection cannot be explained by an off-grid request.
#[test]
fn a_normal_operation_rejects_every_declared_period_change() {
    for old in [1, 2, 8] {
        for new in [1, 2, 8] {
            if old == new {
                continue;
            }
            let mut sim = clock_sim(old);
            sim.start_clock_epoch(SimTime(240 * NS), new * NS).unwrap();
            assert!(sim.run_until(SimTime(240 * NS)).is_err(), "{old}->{new}");
            assert_frequency_fault(&sim);
            assert!(
                !sim.drain_observations()
                    .iter()
                    .any(|o| o.kind == "ClockEpochStarted")
            );
        }
    }
}

fn bit(pin: &str, high: bool) -> PinDrive {
    PinDrive {
        pin: pin.into(),
        driver: Driver::Controller,
        value: if high { Logic::One } else { Logic::Zero },
    }
}

fn pin_stack(config: Config, channels: &[u8]) -> PinStack {
    PinStack::new(
        channels
            .iter()
            .map(|&channel| {
                let session = ActPinSession::new(
                    config.clone().validate().unwrap(),
                    SimDuration(10_000),
                    SimDuration(10_000),
                    "M3 synthetic CA aperture: 10 ps setup/hold".into(),
                )
                .unwrap();
                (channel, session)
            })
            .collect(),
    )
    .unwrap()
}

fn reset_stack() -> PinStack {
    // Compose only declared capabilities/numbers: refresh plus the MRS
    // profile's initialization timings. Neither profile file is modified.
    let mut config = profile(include_str!("../../../profiles/synthetic-refresh.json"));
    config.mrs = profile(include_str!("../../../profiles/synthetic-mrs.json")).mrs;
    config.features.push("mrs".into());
    pin_stack(config, &[0, 2, 7])
}

fn initial_step(channels: &[u8]) -> PinStackStep {
    PinStackStep {
        at: SimTime(0),
        shared: vec![bit("RESET_n", true)],
        channels: channels
            .iter()
            .map(|&channel| (channel, vec![bit("CK_t", false), bit("CK_c", true)]))
            .collect(),
        ..Default::default()
    }
}

/// B1 — §3/§3.1: independent channel interfaces share RESET_n; §4.3
/// specifies reset with stable power. Start Ready (preinitialized profile),
/// assert the single reset at 9 ns, observe at 10 ns: 1 ns > 10 ps CA hold.
/// All three available channels must be ResetHeld without a CK edge.
#[test]
fn b_shared_reset_assertion_resets_all_pin_channels() {
    let mut stack = reset_stack();
    stack.advance(initial_step(&[0, 2, 7])).unwrap();
    for channel in [0, 2, 7] {
        assert_eq!(
            stack
                .channel(channel)
                .unwrap()
                .inspect_core()
                .initialization,
            InitState::Ready
        );
    }
    stack
        .advance(PinStackStep {
            at: SimTime(9 * NS),
            shared: vec![bit("RESET_n", false)],
            ..Default::default()
        })
        .unwrap();
    stack
        .advance(PinStackStep {
            at: SimTime(10 * NS),
            ..Default::default()
        })
        .unwrap();
    for channel in [0, 2, 7] {
        assert_eq!(
            stack
                .channel(channel)
                .unwrap()
                .inspect_core()
                .initialization,
            InitState::ResetHeld
        );
    }
    assert!(!stack.stopped());
}

type PinSteps = BTreeMap<u64, PinStackStep>;

fn step_at(steps: &mut PinSteps, at: u64) -> &mut PinStackStep {
    steps.entry(at).or_insert_with(|| PinStackStep {
        at: SimTime(at),
        ..Default::default()
    })
}

fn shared(steps: &mut PinSteps, at: u64, pin: &str, high: bool) {
    step_at(steps, at).shared.push(bit(pin, high));
}

/// Physical WSP stimulus, derived from §13.2.3/Figures 100/106, §13.4,
/// Tables 107/108/134. Profile: WRCK=20 ns, reset LOW>=100 ns,
/// setup=1 ns, hold=0.5 ns, tWINIT1=3*20=60 ns.
/// Rise(k)=120+20*k ns (+optional translation); controls settle 2 ns
/// before the sampled edge and clear 1 ns after: both apertures satisfied.
/// k=0..3 idle; 4 selects WIR; 5..17 shift 13 LSB-first bits; 18 updates
/// on the FALL; 19 selects WDR; 20 captures; 21 shifts the DEVICE_ID WDR.
fn device_id_wave(offset: u64) -> (PinSteps, u64, u64) {
    let mut steps = PinSteps::new();
    steps.insert(0, initial_step(&[0, 2]));
    for pin in [
        "WRCK",
        "WRST_n",
        "SelectWIR",
        "CaptureWR",
        "ShiftWR",
        "UpdateWR",
        "WSI",
    ] {
        shared(&mut steps, 0, pin, false);
    }
    shared(&mut steps, offset + 100 * NS, "WRST_n", true);
    for k in 0..=21 {
        let rise = offset + (120 + 20 * k) * NS;
        let select = (4..=18).contains(&k);
        let wir_shift = (5..=17).contains(&k);
        // WIR[12:8]=02h, opcode=0Eh => (2<<8)|0x0e = 0x20e.
        let wsi = wir_shift && (0x20e_u16 & (1 << (k - 5))) != 0;
        for (pin, high) in [
            ("SelectWIR", select),
            ("ShiftWR", wir_shift || k == 21),
            ("CaptureWR", k == 20),
            ("WSI", wsi),
        ] {
            shared(&mut steps, rise - 2 * NS, pin, high);
        }
        shared(&mut steps, rise, "WRCK", true);
        shared(&mut steps, rise + NS, "ShiftWR", false);
        shared(&mut steps, rise + NS, "CaptureWR", false);
        if k == 18 {
            shared(&mut steps, rise + 8 * NS, "UpdateWR", true);
            shared(&mut steps, rise + 11 * NS, "UpdateWR", false);
        }
        shared(&mut steps, rise + 10 * NS, "WRCK", false);
    }
    let wir_edge = offset + 460 * NS; // k=17: 120+20*17.
    let wdr_edge = offset + 540 * NS; // k=21: 120+20*21.
    step_at(&mut steps, wir_edge + NS / 4);
    step_at(&mut steps, wdr_edge + NS / 4);
    (steps, wir_edge, wdr_edge)
}

/// B2 — §3/§3.1, §13.2.3 (WDR enables gated by CHSelect), Table 108
/// NOTE 2, Table 134 NOTE 1: WDR affects only the selected channel; WIR
/// reaches every wrapper. With tHR=0.5 ns and CA hold=0.01 ns, polling
/// 0.25 ns after an edge is inside WSP hold yet beyond CA hold. Therefore
/// unselected channel 0 may pass a WDR edge, while channel 2 must wait;
/// both wait for WIR. The frontier is a docs/architecture.md digital confirmation
/// contract, not an extra JEDEC pin timing. Repeat after a 37 ns translation.
#[test]
fn b_wdr_hold_blocks_only_selected_channel_while_wir_blocks_both() {
    for offset in [0, 37 * NS] {
        let config = profile(include_str!("../../../profiles/synthetic-joint-wsp.json"));
        let mut stack = pin_stack(config, &[0, 2]);
        let (steps, wir_edge, wdr_edge) = device_id_wave(offset);
        let last = *steps.keys().last().unwrap();
        let mut probes = 0;
        for (at, step) in steps {
            stack.advance(step).unwrap();
            if at == wir_edge + NS / 4 || at == wdr_edge + NS / 4 {
                probes += 1;
                let c0 = stack.channel(0).unwrap().confirmed_until().unwrap();
                let c2 = stack.channel(2).unwrap().confirmed_until().unwrap();
                if at == wir_edge + NS / 4 {
                    assert!(
                        c0 < SimTime(wir_edge) && c2 < SimTime(wir_edge),
                        "WIR: {c0:?}, {c2:?}"
                    );
                } else {
                    assert!(c0 > SimTime(wdr_edge), "unselected channel: {c0:?}");
                    assert!(c2 < SimTime(wdr_edge), "selected channel: {c2:?}");
                }
            }
        }
        assert_eq!(probes, 2);
        // Once the port hold has passed, the selected channel moves on too
        // (added on merge: the edge must not hold it forever).
        stack
            .advance(PinStackStep {
                at: SimTime(last + NS),
                ..Default::default()
            })
            .unwrap();
        let c2 = stack.channel(2).unwrap().confirmed_until().unwrap();
        assert!(
            c2 > SimTime(wdr_edge),
            "selected channel after hold: {c2:?}"
        );
        for channel in [0, 2] {
            assert_eq!(
                stack
                    .channel(channel)
                    .unwrap()
                    .inspect_core()
                    .test_port
                    .instruction,
                Instruction::DeviceId { channel_select: 2 }
            );
        }
        assert!(!stack.stopped());
    }
}

/// B3 — §3.1 supplies the shared RESET_n scope. Whole-step rollback and
/// StrictStop are docs/architecture.md policy, NOT a JEDEC physical undo requirement.
/// At 9 ns one shared assertion plus one invalid local pin must change no
/// channel snapshot. Fail first, middle, and last in the [0,2,7] channel
/// order, checking ALL sessions (including the failing/unvisited ones).
/// Compare channel bytes, not whole-stack bytes: the stack must add its
/// stopped/withdrawn-diagnostic state. No protocol timing is inferred here.
#[test]
fn b_shared_step_failure_rolls_back_every_channel_and_stops() {
    for failing in [0, 2, 7] {
        let mut stack = reset_stack();
        stack.advance(initial_step(&[0, 2, 7])).unwrap();
        stack
            .advance(PinStackStep {
                at: SimTime(2 * NS),
                ..Default::default()
            })
            .unwrap();
        let before: BTreeMap<_, _> = [0, 2, 7]
            .into_iter()
            .map(|c| {
                (
                    c,
                    stack
                        .channel(c)
                        .unwrap()
                        .snapshot_bytes("pin-adapter")
                        .unwrap(),
                )
            })
            .collect();
        let facts = stack.facts().to_vec();
        let error = stack
            .advance(PinStackStep {
                at: SimTime(9 * NS),
                shared: vec![bit("RESET_n", false)],
                channels: BTreeMap::from([(failing, vec![bit("NO_SUCH_M3_PIN", true)])]),
                ..Default::default()
            })
            .unwrap_err();
        assert!(error.contains(&format!("channel {failing}")), "{error}");
        assert!(stack.stopped());
        // Device-level state is withdrawn too (added on merge).
        assert_eq!(stack.facts(), facts.as_slice());
        assert!(stack.diagnostics().iter().all(|d| d.withdrawn));
        for (channel, bytes) in before {
            assert_eq!(
                stack
                    .channel(channel)
                    .unwrap()
                    .snapshot_bytes("pin-adapter")
                    .unwrap(),
                bytes,
                "failed channel {failing}, inspected channel {channel}"
            );
        }
    }
}

/// C1 — docs/architecture.md "事件顺序", not a JEDEC timing parameter.
/// Explicit project order below is the oracle (no Region comparison/helper).
/// Start at delta 0, self-schedule => delta 1. From there, each same/earlier
/// region must be delta 2 and every later region delta 1. All 10x10 pairs
/// are exercised; at time+1 fs every region must restart at delta 0.
#[test]
fn c_kernel_region_order_advances_delta_only_when_required() {
    let regions = [
        Region::AsyncReset,
        Region::Completion,
        Region::Drive,
        Region::Resolve,
        Region::Sample,
        Region::Evaluate,
        Region::Commit,
        Region::Audit,
        Region::Wrapper,
        Region::Release,
    ];
    for (source_index, &source) in regions.iter().enumerate() {
        for (target_index, &target) in regions.iter().enumerate() {
            let mut kernel = Kernel::default();
            let at = SimTime(17 * NS);
            kernel.schedule(at, source, "initial").unwrap();
            let (initial, _) = kernel.pop().unwrap();
            assert_eq!(initial.delta, 0);
            kernel.schedule(at, source, "same region").unwrap();
            let (current, _) = kernel.pop().unwrap();
            assert_eq!(current.delta, 1);
            let expected_delta = if target_index <= source_index { 2 } else { 1 };
            let scheduled = kernel.schedule(at, target, "reaction").unwrap();
            assert_eq!(scheduled.delta, expected_delta, "{source:?}->{target:?}");
            kernel
                .schedule(SimTime(at.0 + 1), source, "future")
                .unwrap();
            let (reaction, payload) = kernel.pop().unwrap();
            assert_eq!(
                (reaction.at, reaction.delta, reaction.region, payload),
                (at, expected_delta, target, "reaction")
            );
            let (future, payload) = kernel.pop().unwrap();
            assert_eq!(
                (future.at, future.delta, payload),
                (SimTime(at.0 + 1), 0, "future")
            );
            assert!(kernel.is_empty());
        }
    }
}

/// C2 — docs/architecture.md run_until/open_through/seal contract: sealing t
/// closes every time <=t, including times with no event. Drain first;
/// seal 20 ns; 0, 19.999999 ns, 20 ns all reject, 20.000001 ns accepts.
/// A later attempt to seal 10 ns cannot reopen the closed interval.
#[test]
fn c_kernel_seal_rejects_closed_times_and_keeps_future_open() {
    let mut kernel = Kernel::default();
    kernel
        .schedule(SimTime(10 * NS), Region::Commit, "done")
        .unwrap();
    kernel.pop().unwrap();
    assert!(kernel.is_empty());
    kernel.seal(SimTime(20 * NS));
    kernel.seal(SimTime(10 * NS));
    assert_eq!(kernel.sealed_through(), Some(SimTime(20 * NS)));
    for at in [0, 20 * NS - 1, 20 * NS] {
        assert!(
            kernel
                .schedule(SimTime(at), Region::Release, "closed")
                .is_err()
        );
        assert!(kernel.is_empty());
    }
    kernel
        .schedule(SimTime(20 * NS + 1), Region::AsyncReset, "future")
        .unwrap();
    let (key, payload) = kernel.pop().unwrap();
    assert_eq!(
        (key.at, key.delta, payload),
        (SimTime(20 * NS + 1), 0, "future")
    );
}
