//! Completed vendor ECS cycles, §6.9.4, Tables 55–60/129; synthetic timing.
use hbm3_model::{
    config::Config,
    decision::DecisionStatus,
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    ecc::{ReadOutcome, Severity, SeverityOutput},
    ecs::Cycle,
    ieee1500::{Instruction, PortEvent},
    memory::{Beat, BurstAddress, Metadata},
    pins::Logic,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    serde_json::from_str(include_str!("../../../profiles/synthetic-ecs.json")).unwrap()
}
fn address(pc: u8) -> BurstAddress {
    BurstAddress {
        channel: 0,
        pc,
        sid: 0,
        bank: 0,
        row: 0,
        column: 3,
    }
}
fn bank(pc: u8) -> BankKey {
    BankKey {
        pc,
        sid: 0,
        bank: 0,
    }
}
fn data(value: u32) -> [Beat; 8] {
    std::array::from_fn(|i| Beat {
        value: value + i as u32,
        known_mask: u32::MAX,
        metadata: Some(Metadata {
            value: (i % 4) as u8,
            known_mask: 3,
        }),
    })
}
/// A batch at `at` CK cycles (not fs, unlike `batch` elsewhere).
fn batch_at_ck(at: u64) -> InputBatch {
    InputBatch {
        at: SimTime(at * CK),
        commands: vec![],
        writes: vec![],
        parities: vec![],
        ecc_reads: vec![],
        ecs_cycles: vec![],
    }
}
fn command(s: &mut Simulator, at: u64, id: &str, command: Command) {
    let mut b = batch_at_ck(at);
    b.commands.push(CommandInput {
        id: id.into(),
        command,
    });
    s.enqueue_batch(b).unwrap();
    s.run_until(SimTime((at + 2) * CK)).unwrap();
}
fn seeded() -> Simulator {
    seeded_config(config())
}
fn seeded_config(c: Config) -> Simulator {
    let mut s = Simulator::new(c.validate().unwrap());
    let mut b = batch_at_ck(0);
    b.commands.push(CommandInput {
        id: "mode".into(),
        command: Command::ModeRegisterSet {
            address: 9,
            value: 0x73,
        },
    });
    s.enqueue_batch(b).unwrap();
    for pc in 0..2 {
        let mut b = batch_at_ck(12 + u64::from(pc) * 2);
        b.commands.push(CommandInput {
            id: format!("act{pc}"),
            command: Command::Activate {
                bank: bank(pc),
                row: 0,
            },
        });
        s.enqueue_batch(b).unwrap();
        let mut b = batch_at_ck(24 + u64::from(pc) * 2);
        b.commands.push(CommandInput {
            id: format!("w{pc}"),
            command: Command::WriteAuto {
                bank: bank(pc),
                column: 3,
            },
        });
        s.enqueue_batch(b).unwrap();
        for i in 0..8 {
            let mut b = batch_at_ck(0);
            b.at = SimTime((28 + u64::from(pc) * 2) * CK + u64::from(i) * CK / 4);
            b.writes.push(WriteInput {
                transfer: format!("w{pc}"),
                index: i,
                beat: data(100)[i as usize],
                raw: None,
            });
            s.enqueue_batch(b).unwrap();
        }
    }
    s.run_until(SimTime(80 * CK)).unwrap();
    s.drain_observations();
    s
}
fn result(
    s: &mut Simulator,
    ref_at: u64,
    id: &str,
    severity: Severity,
    corrected: Option<[Beat; 8]>,
    pc: u8,
) {
    command(s, ref_at, &format!("ref{id}"), Command::RefreshAll { pc });
    let mut b = batch_at_ck(ref_at + 5);
    b.ecs_cycles.push(Cycle {
        id: id.into(),
        trigger: format!("ref{id}"),
        started: SimTime(ref_at * CK),
        address: address(pc),
        severity,
        corrected,
        source: "synthetic vendor codeword result".into(),
    });
    s.enqueue_batch(b).unwrap();
    s.run_until(SimTime((ref_at + 40) * CK)).unwrap();
}
fn load(s: &mut Simulator, at: u64, opcode: u16) -> u64 {
    let mut time = at * CK;
    port(
        s,
        time,
        PortEvent::Rising {
            select_wir: true,
            capture: false,
            shift: false,
            input: Logic::Zero,
        },
    );
    time += 1;
    for i in 0..13 {
        let e = PortEvent::Rising {
            select_wir: true,
            capture: false,
            shift: true,
            input: if opcode & (1 << i) == 0 {
                Logic::Zero
            } else {
                Logic::One
            },
        };
        let mut b = batch_at_ck(0);
        b.at = SimTime(time);
        b.commands.push(CommandInput {
            id: format!("wir{time}"),
            command: Command::TestPort { event: e },
        });
        s.enqueue_batch(b).unwrap();
        s.run_until(SimTime(time)).unwrap();
        time += 1;
    }
    let mut b = batch_at_ck(0);
    b.at = SimTime(time);
    b.commands.push(CommandInput {
        id: format!("update{time}"),
        command: Command::TestPort {
            event: PortEvent::Falling {
                select_wir: true,
                update: true,
            },
        },
    });
    s.enqueue_batch(b).unwrap();
    s.run_until(SimTime(time)).unwrap();
    time += 1;
    port(
        s,
        time,
        PortEvent::Rising {
            select_wir: false,
            capture: false,
            shift: false,
            input: Logic::Zero,
        },
    );
    time + 1
}
fn port(s: &mut Simulator, time: u64, event: PortEvent) {
    let mut b = batch_at_ck(0);
    b.at = SimTime(time);
    b.commands.push(CommandInput {
        id: format!("port{time}"),
        command: Command::TestPort { event },
    });
    s.enqueue_batch(b).unwrap();
    s.run_until(SimTime(time)).unwrap();
}
fn capture(s: &mut Simulator, time: u64) {
    port(
        s,
        time,
        PortEvent::Rising {
            select_wir: false,
            capture: true,
            shift: false,
            input: Logic::Zero,
        },
    );
}
fn shift(s: &mut Simulator, time: u64, width: usize) -> Vec<Logic> {
    (0..width)
        .map(|i| {
            port(
                s,
                time + i as u64,
                PortEvent::Rising {
                    select_wir: false,
                    capture: false,
                    shift: true,
                    input: Logic::Zero,
                },
            );
            s.inspect().test_port.serial_out
        })
        .collect()
}
#[test]
fn refab_scrubs_correctable_data_and_metadata_but_ue_ne_do_not_write_back() {
    let mut s = seeded();
    result(&mut s, 100, "ces", Severity::Ces, Some(data(200)), 0);
    assert_eq!(s.read_memory(address(0)), data(200));
    assert_eq!(s.read_memory(address(1)), data(100));
    assert_eq!(s.inspect().ecs.counters[0].current, 1);
    assert!(s.inspect().ecs.logs[0].is_none());
    result(&mut s, 200, "cem", Severity::Cem, Some(data(300)), 0);
    assert_eq!(s.read_memory(address(0)), data(300));
    assert_eq!(s.inspect().ecs.counters[0].current, 1);
    result(&mut s, 300, "ue", Severity::Ue, None, 0);
    result(&mut s, 400, "ne", Severity::Ne, None, 0);
    assert_eq!(s.read_memory(address(0)), data(300));
    assert_eq!(
        s.inspect().ecs.logs[0].as_ref().unwrap().severity,
        Severity::Ue
    );
    assert_eq!(
        s.read_memory_evidence(address(0))[0]
            .ecc
            .as_ref()
            .unwrap()
            .severity,
        Severity::Cem
    );
}
#[test]
fn cem_disabled_keeps_array_and_missing_corrected_data_is_unknown() {
    let mut s = seeded();
    command(
        &mut s,
        90,
        "disable_cem",
        Command::ModeRegisterSet {
            address: 9,
            value: 0x33,
        },
    );
    result(&mut s, 110, "cem", Severity::Cem, Some(data(900)), 0);
    assert_eq!(s.read_memory(address(0)), data(100));
    result(&mut s, 210, "ces", Severity::Ces, None, 0);
    assert!(s.read_memory(address(0)).iter().all(|b| b.known_mask == 0));
    assert!(
        s.read_memory_evidence(address(0))
            .iter()
            .all(|e| !e.unknown.is_empty())
    );
}
#[test]
fn threshold_current_previous_period_scope_and_log_priority_are_independent() {
    let mut s = seeded();
    result(&mut s, 100, "a", Severity::Ces, Some(data(200)), 0);
    assert_eq!(s.inspect().ecs.counters[0].current, 1);
    assert!(s.inspect().ecs.logs[0].is_none()); // ERRCNT == ERRTH is filtered.
    result(&mut s, 200, "b", Severity::Ces, Some(data(300)), 0);
    assert_eq!(s.inspect().ecs.logs[0].as_ref().unwrap().cycle, "b");
    result(&mut s, 300, "c", Severity::Cem, Some(data(400)), 0);
    result(&mut s, 400, "d", Severity::Ces, Some(data(500)), 0);
    assert_eq!(s.inspect().ecs.logs[0].as_ref().unwrap().cycle, "c");
    result(&mut s, 500, "e", Severity::Cem, Some(data(600)), 0);
    assert_eq!(s.inspect().ecs.logs[0].as_ref().unwrap().cycle, "e");
    result(&mut s, 600, "f", Severity::Ces, Some(data(700)), 1);
    assert!(s.inspect().ecs.logs[1].is_none());
    s.run_until(SimTime(1100 * CK)).unwrap();
    assert_eq!(s.inspect().ecs.counters[0].previous, 3);
    assert_eq!(s.inspect().ecs.counters[0].current, 0);
    result(&mut s, 1200, "g", Severity::Ces, Some(data(800)), 0);
    assert_eq!(s.inspect().ecs.counters[0].current, 1);
    assert_eq!(
        s.inspect().ecs.logs[0].as_ref().unwrap().severity,
        Severity::Cem
    );
    s.run_until(SimTime(2100 * CK)).unwrap();
    assert_eq!(s.inspect().ecs.counters[0].previous, 1);
}
#[test]
fn mode_change_requires_reset_and_ecsres_is_self_clearing_without_clearing_counts() {
    let mut s = seeded();
    result(&mut s, 100, "a", Severity::Ces, Some(data(200)), 0);
    let c = Command::ModeRegisterSet {
        address: 9,
        value: 0x33,
    };
    assert_eq!(
        s.evaluate(
            SimTime(200 * CK),
            &CommandInput {
                id: "change".into(),
                command: c
            }
        )
        .unwrap()
        .decision
        .status,
        DecisionStatus::NeedsAction
    );
    command(
        &mut s,
        200,
        "reset",
        Command::ModeRegisterSet {
            address: 9,
            value: 0xb3,
        },
    );
    assert_eq!(s.mode_register(9).unwrap(), Some(0x33));
    assert!(!s.inspect().ecs.modes_locked);
    assert_eq!(s.inspect().ecs.counters[0].current, 1);
    assert!(s.inspect().ecs.logs.iter().all(Option::is_none));
    result(&mut s, 220, "b", Severity::Cem, Some(data(400)), 0);
    assert_eq!(s.read_memory(address(0)), data(200));
}
#[test]
fn ieee1500_log_capture_shift_and_auto_reset_preserve_captured_data() {
    let mut s = seeded();
    result(&mut s, 100, "a", Severity::Ue, None, 0);
    result(&mut s, 200, "b", Severity::Cem, Some(data(300)), 1);
    command(
        &mut s,
        250,
        "auto",
        Command::ModeRegisterSet {
            address: 8,
            value: 4,
        },
    );
    let t = load(&mut s, 270, 0x18);
    assert_eq!(
        s.inspect().test_port.instruction,
        Instruction::EcsErrorLog { channel_select: 0 }
    );
    capture(&mut s, t);
    assert!(s.inspect().ecs.logs.iter().all(Option::is_none));
    let bits = shift(&mut s, t + 1, 216);
    let word = |index: usize| {
        bits[index * 27..(index + 1) * 27]
            .iter()
            .enumerate()
            .fold(0u32, |v, (b, x)| v | u32::from(*x == Logic::One) << b)
    };
    assert_eq!(word(0), 1 | (2 << 1) | (3 << 3));
    assert_eq!(word(1), 1 | (3 << 1) | (3 << 3));
    assert!(bits[54..].iter().all(|b| *b == Logic::Zero));
    // Wrapper reset does not clear the ECS log or the error counter.
    result(&mut s, 350, "c", Severity::Ue, None, 0);
    port(&mut s, 400 * CK, PortEvent::Reset);
    assert_eq!(s.inspect().ecs.logs[0].as_ref().unwrap().cycle, "c");
}
#[test]
fn snapshot_preserves_period_pending_log_and_shift_frontier() {
    let mut s = seeded();
    result(&mut s, 100, "a", Severity::Ue, None, 0);
    let t = load(&mut s, 200, 0x18);
    capture(&mut s, t);
    let prefix = shift(&mut s, t + 1, 9);
    assert_eq!(prefix.len(), 9);
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("ecs").unwrap(), "ecs").unwrap();
    assert_eq!(
        shift(&mut s, t + 10, 207),
        shift(&mut restored, t + 10, 207)
    );
    s.run_until(SimTime(1100 * CK)).unwrap();
    restored.run_until(SimTime(1100 * CK)).unwrap();
    assert_eq!(s.inspect().ecs, restored.inspect().ecs);
}
#[test]
fn self_refresh_cycles_scrub_while_active_and_ordinary_read_uses_modeled_threshold() {
    let mut s = seeded();
    command(&mut s, 100, "sr", Command::SelfRefreshEnter);
    for (t, id) in [(105, "a"), (205, "b")] {
        let mut b = batch_at_ck(t);
        b.ecs_cycles.push(Cycle {
            id: id.into(),
            trigger: "sr".into(),
            started: SimTime((t - 5) * CK),
            address: address(0),
            severity: Severity::Ces,
            corrected: Some(data(200)),
            source: "synthetic vendor SRF cycle".into(),
        });
        s.enqueue_batch(b).unwrap();
        s.run_until(SimTime(t * CK)).unwrap();
    }
    assert_eq!(s.inspect().ecs.counters[0].current, 2);
    command(&mut s, 250, "exit", Command::SelfRefreshExit);
    command(
        &mut s,
        310,
        "act",
        Command::Activate {
            bank: bank(0),
            row: 0,
        },
    );
    command(
        &mut s,
        322,
        "read",
        Command::Read {
            bank: bank(0),
            column: 3,
        },
    );
    let mut b = batch_at_ck(327);
    b.ecc_reads.push(ReadOutcome {
        transfer: "read".into(),
        severity: Severity::Ces,
        output: Some(data(200)),
        ces_above_threshold: None,
        source: "synthetic READ engine".into(),
    });
    s.enqueue_batch(b).unwrap();
    s.run_until(SimTime(340 * CK)).unwrap();
    let sev: Vec<SeverityOutput> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadSeverityProduced")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect();
    assert_eq!(sev.len(), 8);
    assert!(
        sev[4..]
            .iter()
            .all(|s| s.value == [Logic::One, Logic::Zero])
    );
}
#[test]
fn invalid_or_duplicate_cycles_are_atomic_and_do_not_scrub_or_log() {
    let s = seeded();
    for kind in 0..8 {
        let mut model =
            Simulator::from_snapshot_bytes(&s.snapshot_bytes("ecs").unwrap(), "ecs").unwrap();
        command(&mut model, 100, "ref", Command::RefreshAll { pc: 0 });
        let mut cycle = Cycle {
            id: "bad".into(),
            trigger: "ref".into(),
            started: SimTime(100 * CK),
            address: address(0),
            severity: Severity::Ces,
            corrected: Some(data(999)),
            source: "synthetic".into(),
        };
        let mut b = batch_at_ck(105);
        match kind {
            0 => cycle.address.pc = 1,
            1 => cycle.started = SimTime(90 * CK),
            2 => cycle.address.column = 4,
            3 => cycle.severity = Severity::Ue,
            4 => b.ecs_cycles.push(cycle.clone()),
            5 => b.at = SimTime(111 * CK),
            6 => cycle.source.clear(),
            _ => {
                cycle.severity = Severity::Unknown;
                cycle.corrected = None;
            }
        }
        b.ecs_cycles.push(cycle);
        model.enqueue_batch(b).unwrap();
        assert!(model.run_until(SimTime(111 * CK)).is_err());
        assert_eq!(model.read_memory(address(0)), data(100));
        assert_eq!(model.inspect().ecs.counters[0].current, 0);
        assert!(model.inspect().ecs.logs.iter().all(Option::is_none));
    }
}

#[test]
fn ecs_refab_keeps_refresh_credit_and_mbist_invalidates_log_without_false_completion() {
    let mut c = config();
    let mut interval = c.ecs.as_ref().unwrap().period.clone();
    interval.value = 1000 * CK;
    c.refresh_accounting = Some(hbm3_model::config::RefreshAccountingConfig {
        interval,
        epoch_fs: 0,
        temperature: None,
    });
    let mut s = seeded_config(c);
    result(&mut s, 100, "a", Severity::Ue, None, 0);
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .filter(|o| o.bank.pc == 0)
            .all(|o| o.serviced == 1)
    );
    assert!(
        s.inspect()
            .refresh_obligations
            .iter()
            .filter(|o| o.bank.pc == 1)
            .all(|o| o.serviced == 0)
    );
    load(&mut s, 200, 6);
    assert!(!s.inspect().ecs.logs_known);
    let t = load(&mut s, 220, 0x18);
    capture(&mut s, t);
    assert!(shift(&mut s, t + 1, 54).iter().all(|v| *v == Logic::X));
    s.run_until(SimTime(1100 * CK)).unwrap();
    assert!(
        !s.drain_observations()
            .iter()
            .any(|o| o.kind == "EcsCounterPeriod")
    );
}

#[test]
fn vendor_cycles_from_one_refab_can_cover_distinct_accesses() {
    let mut s = seeded();
    command(
        &mut s,
        84,
        "act-extra",
        Command::Activate {
            bank: bank(0),
            row: 0,
        },
    );
    command(
        &mut s,
        96,
        "write-extra",
        Command::WriteAuto {
            bank: bank(0),
            column: 4,
        },
    );
    for index in 0..8 {
        let mut b = batch_at_ck(0);
        b.at = SimTime(100 * CK + u64::from(index) * CK / 4);
        b.writes.push(WriteInput {
            transfer: "write-extra".into(),
            index,
            beat: data(300)[index as usize],
            raw: None,
        });
        s.enqueue_batch(b).unwrap();
    }
    s.run_until(SimTime(140 * CK)).unwrap();
    command(&mut s, 160, "ref", Command::RefreshAll { pc: 0 });
    let mut b = batch_at_ck(165);
    for column in [3, 4] {
        let mut address = address(0);
        address.column = column;
        b.ecs_cycles.push(Cycle {
            id: format!("cycle{column}"),
            trigger: "ref".into(),
            started: SimTime(160 * CK),
            address,
            severity: Severity::Ces,
            corrected: Some(data(u32::from(column) * 100)),
            source: "synthetic vendor-selected distinct accesses; no universal scan order".into(),
        });
    }
    s.enqueue_batch(b).unwrap();
    s.run_until(SimTime(165 * CK)).unwrap();
    assert_eq!(s.inspect().ecs.counters[0].current, 2);
    assert_eq!(s.inspect().ecs.logs[0].as_ref().unwrap().address.column, 4);
}

#[test]
fn scan_deadline_runs_without_engine_inputs_and_never_certifies_unobserved_coverage() {
    let mut c = config();
    let mut interval = c.ecs.as_ref().unwrap().period.clone();
    interval.value = 500 * CK;
    c.ecs.as_mut().unwrap().refresh_interval = Some(interval);
    let mut s = Simulator::new(c.validate().unwrap());
    s.run_until(SimTime(1000 * CK - 1)).unwrap();
    assert!(s.diagnostics().is_empty());
    assert!(s.inspect().ecs.last_scan.is_empty());
    s.run_until(SimTime(1000 * CK)).unwrap();
    assert_eq!(s.diagnostics().len(), 2);
    assert!(
        s.inspect()
            .ecs
            .last_scan
            .iter()
            .all(|a| a.refab_required == Some(2)
                && a.refab_supply_met == Some(false)
                && !a.logical_accesses_complete
                && !a.vendor_codeword_coverage_checked
                && matches!(
                    a.supply_status,
                    Some(hbm3_model::contracts::Status::Failed { .. })
                ))
    );
    assert!(s.diagnostics().iter().all(|d| d.kind
        == hbm3_model::response::DiagnosticKind::EcsSupply
        && d.evidence_complete
        && !d.rules[0].parameters.is_empty()));
}
#[test]
fn average_supply_allows_bursts_and_duplicate_access_does_not_inflate_coverage() {
    let mut c = config();
    let mut interval = c.ecs.as_ref().unwrap().period.clone();
    interval.value = 500 * CK;
    c.ecs.as_mut().unwrap().refresh_interval = Some(interval);
    let mut s = seeded_config(c);
    result(&mut s, 100, "a", Severity::Ces, Some(data(200)), 0);
    result(&mut s, 200, "b", Severity::Ces, Some(data(300)), 0);
    // A gap longer than tECSint is allowed if the full-period supply is sufficient.
    s.run_until(SimTime(1000 * CK)).unwrap();
    let view = s.inspect().ecs;
    let pc0 = view
        .last_scan
        .iter()
        .find(|a| a.pc == 0 && a.sid == 0)
        .unwrap();
    assert_eq!(pc0.refab_supply_met, Some(true));
    assert_eq!(pc0.accesses_seen, 1);
    assert_eq!(pc0.accesses_required, 1 << 22);
    assert!(!pc0.logical_accesses_complete);
    assert_eq!(
        s.diagnostics()
            .iter()
            .filter(|d| d.kind == hbm3_model::response::DiagnosticKind::EcsSupply)
            .count(),
        1
    );
}
#[test]
fn srf_excludes_external_refab_opportunity_time_and_snapshot_preserves_scan_witnesses() {
    let mut c = config();
    let mut interval = c.ecs.as_ref().unwrap().period.clone();
    interval.value = 500 * CK;
    c.ecs.as_mut().unwrap().refresh_interval = Some(interval);
    let mut s = seeded_config(c);
    result(&mut s, 100, "a", Severity::Ne, None, 0);
    result(&mut s, 200, "b", Severity::Ne, None, 1);
    command(&mut s, 300, "sre", Command::SelfRefreshEnter);
    let mut restored =
        Simulator::from_snapshot_bytes(&s.snapshot_bytes("ecs-scan").unwrap(), "ecs-scan").unwrap();
    s.run_until(SimTime(1000 * CK)).unwrap();
    restored.run_until(SimTime(1000 * CK)).unwrap();
    assert_eq!(s.inspect().ecs, restored.inspect().ecs);
    assert!(
        s.inspect()
            .ecs
            .last_scan
            .iter()
            .all(|a| a.refab_required == Some(1) && a.refab_supply_met == Some(true))
    );
    assert!(s.diagnostics().is_empty());
}

#[test]
fn scan_supply_report_pause_keeps_effects_and_resume_has_no_duplicate_diagnostic() {
    let mut c = config();
    let mut interval = c.ecs.as_ref().unwrap().period.clone();
    interval.value = 1000 * CK;
    c.ecs.as_mut().unwrap().refresh_interval = Some(interval);
    let mut s = Simulator::new(c.validate().unwrap());
    s.set_report_policy(hbm3_model::response::ReportPolicy::Pause);
    assert!(s.run_until(SimTime(1000 * CK)).is_err());
    assert!(s.inspect().paused_after_report.is_some());
    assert_eq!(s.inspect().ecs.scan.unwrap().start, SimTime(1000 * CK));
    s.set_report_policy(hbm3_model::response::ReportPolicy::Continue);
    s.resume_after_report().unwrap();
    s.run_until(SimTime(1000 * CK)).unwrap();
    assert_eq!(s.diagnostics().len(), 2);
}

fn accounting_config() -> Config {
    let mut c = config();
    let mut interval = c.ecs.as_ref().unwrap().period.clone();
    interval.value = 100 * CK;
    c.refresh_accounting = Some(hbm3_model::config::RefreshAccountingConfig {
        interval,
        epoch_fs: 0,
        temperature: None,
    });
    let mut interval = c.ecs.as_ref().unwrap().period.clone();
    interval.value = 500 * CK;
    c.ecs.as_mut().unwrap().refresh_interval = Some(interval);
    c
}
fn observed_cycle(trigger: &str, id: &str, start: u64, pc: u8, value: u32) -> Cycle {
    Cycle {
        id: id.into(),
        trigger: trigger.into(),
        started: SimTime(start * CK),
        address: address(pc),
        severity: Severity::Ces,
        corrected: Some(data(value)),
        source: "synthetic observed vendor ECS; no inferred engine execution".into(),
    }
}
fn queue_command(s: &mut Simulator, at: u64, id: &str, cmd: Command) {
    let mut input = batch_at_ck(at);
    input.commands.push(CommandInput {
        id: id.into(),
        command: cmd,
    });
    s.enqueue_batch(input).unwrap();
}
#[test]
fn shared_refab_fact_supplies_debt_and_ecs_while_other_pc_reads_in_parallel() {
    use hbm3_model::contracts::{BackgroundKind, Scope, Status};
    let mut s = seeded_config(accounting_config());
    queue_command(&mut s, 100, "ref0", Command::RefreshAll { pc: 0 });
    let mut input = batch_at_ck(105);
    input
        .ecs_cycles
        .push(observed_cycle("ref0", "scrub", 100, 0, 300));
    s.enqueue_batch(input).unwrap();
    queue_command(
        &mut s,
        110,
        "parallel-act",
        Command::Activate {
            bank: bank(1),
            row: 0,
        },
    );
    queue_command(
        &mut s,
        122,
        "parallel-read",
        Command::Read {
            bank: bank(1),
            column: 3,
        },
    );
    let mut input = batch_at_ck(127);
    input.ecc_reads.push(ReadOutcome {
        transfer: "parallel-read".into(),
        severity: Severity::Ne,
        output: None,
        ces_above_threshold: None,
        source: "synthetic vendor no-error result for the independent PC".into(),
    });
    s.enqueue_batch(input).unwrap();
    s.run_until(SimTime(139 * CK)).unwrap();
    let view = s.inspect();
    let fact = view
        .background_facts
        .iter()
        .find(|f| f.operation == "ref0")
        .unwrap();
    assert_eq!(
        (fact.kind, fact.scope, fact.status.clone()),
        (BackgroundKind::RefreshAll, Scope::Dword(0), Status::Planned)
    );
    assert_eq!(fact.until, Some(SimTime(140 * CK)));
    assert!(fact.evidence.source.contains("6.3.2.5"));
    assert_eq!(fact.ecs.as_ref().unwrap().mr9, 0x73);
    assert_eq!(s.read_memory(address(0)), data(300));
    assert_eq!(s.read_memory(address(1)), data(100));
    let effect = &view.ecs_effects[0];
    assert_eq!(
        (
            effect.operation.as_str(),
            effect.trigger.as_str(),
            effect.status.clone()
        ),
        ("scrub", "ref0", Status::Confirmed)
    );
    assert_eq!(effect.trigger, fact.operation);
    assert_eq!(effect.scan, fact.ecs_scan);
    for obligation in view.refresh_obligations {
        assert_eq!(obligation.serviced, u64::from(obligation.bank.pc == 0));
        assert_eq!(
            obligation.service_dependency.as_deref(),
            (obligation.bank.pc == 0).then_some("ref0")
        );
    }
    assert_eq!(
        view.ecs.scan.unwrap().refab_dependencies,
        [vec!["ref0".to_string()], vec![]]
    );
    let reads: Vec<_> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.id == "parallel-read" && o.kind == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 8);
    assert!(
        reads
            .iter()
            .enumerate()
            .all(|(i, o)| o.beat == Some(data(100)[i]))
    );
    s.run_until(SimTime(140 * CK)).unwrap();
    assert_eq!(s.inspect().background_facts[0].status, Status::Confirmed);
}
#[test]
fn ecs_results_require_live_scoped_facts_and_do_not_partially_commit_invalid_groups() {
    for case in 0..3 {
        let mut s = seeded();
        command(&mut s, 100, "ref0", Command::RefreshAll { pc: 0 });
        let at = if case == 1 { 141 } else { 105 };
        let mut input = batch_at_ck(at);
        if case == 2 {
            input
                .ecs_cycles
                .push(observed_cycle("ref0", "valid", 100, 0, 300));
        }
        let mut cycle = observed_cycle(
            "ref0",
            "invalid",
            if case == 1 { 136 } else { 100 },
            if case == 0 { 1 } else { 0 },
            400,
        );
        if case == 2 {
            cycle.trigger = "missing-input".into();
        }
        input.ecs_cycles.push(cycle);
        s.enqueue_batch(input).unwrap();
        let error = s.run_until(SimTime(at * CK)).unwrap_err();
        assert!(
            error.contains(if case == 0 {
                "same PC"
            } else if case == 1 {
                "during REFab"
            } else {
                "accepted REFab"
            }),
            "{error}"
        );
        assert_eq!(s.read_memory(address(0)), data(100));
        assert_eq!(s.read_memory(address(1)), data(100));
        assert!(s.inspect().ecs_effects.is_empty());
        assert_eq!(s.inspect().ecs.counters[0].current, 0);
        assert!(s.diagnostics().last().unwrap().causes.iter().any(|cause|
            matches!(cause,hbm3_model::response::Cause::EcsInput(cycle) if cycle.id=="invalid" && cycle.source.contains("observed vendor"))));
    }
}
#[test]
fn accepted_ecs_opportunity_keeps_its_modes_after_legal_wrapper_update() {
    use hbm3_model::contracts::ParameterOrigin;
    let mut c = config();
    let port_config: Config = serde_json::from_str(include_str!(
        "../../../profiles/synthetic-mode-register-port.json"
    ))
    .unwrap();
    c.mode_register_port = port_config.mode_register_port;
    let mut s = seeded_config(c);
    command(&mut s, 100, "ref-bound", Command::RefreshAll { pc: 0 });
    let mut image: [u8; 16] =
        std::array::from_fn(|i| s.mode_register(i as u8).unwrap().unwrap_or(0));
    image[9] = 0x33; // Before the first ECS observation, changing CEM is legal.
    let mut at = load(&mut s, 103, 0x10);
    for bit in 0..128 {
        port(
            &mut s,
            at,
            PortEvent::Rising {
                select_wir: false,
                capture: false,
                shift: true,
                input: if image[bit / 8] & (1 << (bit % 8)) == 0 {
                    Logic::Zero
                } else {
                    Logic::One
                },
            },
        );
        at += 1;
    }
    port(
        &mut s,
        at,
        PortEvent::Falling {
            select_wir: false,
            update: true,
        },
    );
    assert_eq!(s.mode_register(9).unwrap(), Some(0x33));
    let mut input = batch_at_ck(105);
    let mut cycle = observed_cycle("ref-bound", "old-cem", 100, 0, 500);
    cycle.severity = Severity::Cem;
    input.ecs_cycles.push(cycle);
    s.enqueue_batch(input).unwrap();
    s.run_until(SimTime(105 * CK)).unwrap();
    assert_eq!(s.read_memory(address(0)), data(500));
    let effect = &s.inspect().ecs_effects[0];
    assert_eq!(
        s.inspect()
            .background_facts
            .iter()
            .find(|f| f.operation == effect.trigger)
            .unwrap()
            .ecs
            .as_ref()
            .unwrap()
            .mr9,
        0x73
    );
    assert!(s.inspect().background_facts.iter().find(|f| f.operation == effect.trigger).unwrap().ecs.as_ref().unwrap().evidence.parameters.iter().any(|p|p.name=="ECSCEM" && p.value==1 && matches!(&p.origin,
        ParameterOrigin::ModeRegister {address:9, encoded:0x73,programming:Some(event),..} if event.operation=="mode")));
}
#[test]
fn sre_fact_suspends_existing_debt_and_snapshot_restores_ecs_and_resumed_deadlines() {
    use hbm3_model::contracts::Status;
    let mut s = seeded_config(accounting_config());
    command(&mut s, 100, "ref-credit", Command::RefreshAll { pc: 0 });
    command(&mut s, 800, "sre-fact", Command::SelfRefreshEnter);
    let paused = s.inspect();
    for obligation in &paused.refresh_obligations {
        assert_eq!(obligation.paused_at, Some(SimTime(800 * CK)));
        assert_eq!(obligation.pause_dependency.as_deref().unwrap(), "sre-fact");
        assert_eq!(obligation.status, Status::Planned);
    }
    assert_eq!(
        paused.ecs.scan.unwrap().suspension_dependency.as_deref(),
        Some("sre-fact")
    );
    let mut input = batch_at_ck(805);
    input
        .ecs_cycles
        .push(observed_cycle("sre-fact", "srf-a", 800, 0, 600));
    s.enqueue_batch(input).unwrap();
    let mut input = batch_at_ck(1005);
    input
        .ecs_cycles
        .push(observed_cycle("sre-fact", "srf-b", 1000, 1, 700));
    s.enqueue_batch(input).unwrap();
    queue_command(&mut s, 1800, "srx-fact", Command::SelfRefreshExit);
    let bytes = s.snapshot_bytes("background-causal").unwrap();
    let mut restored = Simulator::from_snapshot_bytes(&bytes, "background-causal").unwrap();
    s.drain_observations();
    restored.drain_observations();
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(1899 * CK)).unwrap();
        assert_eq!(core.read_memory(address(0)), data(600));
        assert_eq!(core.read_memory(address(1)), data(700));
        let state = core.inspect();
        let sre = state
            .background_facts
            .iter()
            .find(|f| f.operation == "sre-fact")
            .unwrap();
        assert_eq!(sre.status, Status::Confirmed);
        assert_eq!(sre.until, Some(SimTime(1800 * CK)));
        assert_eq!(sre.ended_by.as_deref(), Some("srx-fact"));
        for obligation in state.refresh_obligations {
            assert_eq!(obligation.serviced, u64::from(obligation.bank.pc == 0));
            assert!(obligation.pause_dependency.is_none());
            assert_eq!(
                obligation.deadline,
                Some(SimTime(if obligation.bank.pc == 0 {
                    2000 * CK
                } else {
                    1900 * CK
                }))
            );
        }
        assert!(
            core.run_until(SimTime(1900 * CK))
                .unwrap_err()
                .contains("refresh obligation overdue")
        );
    }
    assert_eq!(s.inspect(), restored.inspect());
    assert_eq!(s.drain_observations(), restored.drain_observations());
    assert_eq!(
        s.snapshot_bytes("background-causal").unwrap(),
        restored.snapshot_bytes("background-causal").unwrap()
    );
}
#[test]
fn destructive_cancel_preserves_confirmed_ecs_and_cannot_revive_window_or_scan_events() {
    use hbm3_model::contracts::Status;
    let mut s = seeded();
    command(&mut s, 100, "cancelled-ref", Command::RefreshAll { pc: 0 });
    let mut input = batch_at_ck(105);
    input.ecs_cycles.push(observed_cycle(
        "cancelled-ref",
        "confirmed-before-cancel",
        100,
        0,
        800,
    ));
    s.enqueue_batch(input).unwrap();
    s.run_until(SimTime(105 * CK)).unwrap();
    load(&mut s, 110, 6);
    let state = s.inspect();
    assert!(matches!(
        state.background_facts[0].status,
        Status::Cancelled { .. }
    ));
    assert_eq!(state.ecs_effects[0].status, Status::Confirmed);
    assert!(matches!(
        state.ecs.last_cancelled_scan.as_ref().unwrap().status,
        Status::Cancelled { .. }
    ));
    let mut restored = Simulator::from_snapshot_bytes(
        &s.snapshot_bytes("cancel-background").unwrap(),
        "cancel-background",
    )
    .unwrap();
    s.drain_observations();
    restored.drain_observations();
    for core in [&mut s, &mut restored] {
        core.run_until(SimTime(1100 * CK)).unwrap();
        assert!(core.inspect().ecs.scan.is_none());
        assert_eq!(core.inspect().ecs_effects.len(), 1);
    }
    assert_eq!(s.inspect(), restored.inspect());
    let observations = s.drain_observations();
    assert_eq!(observations, restored.drain_observations());
    assert!(!observations.iter().any(|o| matches!(
        o.kind.as_str(),
        "BackgroundCompleted" | "EcsScanAssessed" | "EcsCounterPeriod"
    )));
}
#[test]
fn ended_or_cancelled_sre_cannot_supply_a_later_ecs_result() {
    for cancelled in [false, true] {
        let mut s = seeded();
        command(&mut s, 100, "old-sre", Command::SelfRefreshEnter);
        if cancelled {
            load(&mut s, 125, 6);
        } else {
            command(&mut s, 125, "real-srx", Command::SelfRefreshExit);
        }
        let mut input = batch_at_ck(130);
        input
            .ecs_cycles
            .push(observed_cycle("old-sre", "too-late", 125, 0, 900));
        s.enqueue_batch(input).unwrap();
        let error = s.run_until(SimTime(130 * CK)).unwrap_err();
        assert!(
            error.contains(if cancelled {
                "reset required"
            } else {
                "active matching SRE"
            }),
            "{error}"
        );
        assert!(s.inspect().ecs_effects.is_empty());
    }
}
#[test]
fn table57_log_overwrite_priority_all_sixteen_cells() {
    // Table 57 (REF:6480–6508), transcribed by hand; rows previous log,
    // columns current error. ERRTH 0 lets every CEs qualify for logging, so
    // the threshold filter is not what is being observed.
    #[derive(Clone, Copy, PartialEq, Debug)]
    enum Cell {
        Nothing,
        Update,
        Maintain,
    }
    use Cell::*;
    let order = [Severity::Ne, Severity::Ces, Severity::Cem, Severity::Ue];
    let table = [
        [Nothing, Update, Update, Update],
        [Maintain, Update, Update, Update],
        [Maintain, Maintain, Update, Update],
        [Maintain, Maintain, Maintain, Update],
    ];
    let corrected = |s: Severity| matches!(s, Severity::Ces | Severity::Cem).then(|| data(300));
    let mut c = config();
    c.ecs.as_mut().unwrap().threshold.value = 0;
    for (p, previous) in order.into_iter().enumerate() {
        for (n, current) in order.into_iter().enumerate() {
            let mut s = seeded_config(c.clone());
            result(&mut s, 100, "old", previous, corrected(previous), 0);
            result(&mut s, 200, "new", current, corrected(current), 0);
            let log = s.inspect().ecs.logs[0].clone();
            let cell = (previous, current);
            match table[p][n] {
                Nothing => assert!(log.is_none(), "{cell:?}"),
                Update => {
                    let log = log.unwrap();
                    assert_eq!(
                        (log.cycle.as_str(), log.severity),
                        ("new", current),
                        "{cell:?}"
                    );
                }
                Maintain => {
                    let log = log.unwrap();
                    assert_eq!(
                        (log.cycle.as_str(), log.severity),
                        ("old", previous),
                        "{cell:?}"
                    );
                }
            }
        }
    }
}
/// A READ on bank 0 of PC0 after two CEs cycles, with the host's ECC outcome
/// for it in `outcome` (the READ's id is "read") and `parities` in the same
/// batch, under `policy`.
fn ces_read(
    policy: hbm3_model::config::ViolationPolicy,
    outcome: ReadOutcome,
    parities: Vec<hbm3_model::data_parity::WriteParityInput>,
) -> Simulator {
    let mut c = config();
    c.violation_policy = policy;
    let mut s = seeded_config(c);
    command(&mut s, 100, "sr", Command::SelfRefreshEnter);
    for (t, id) in [(105, "a"), (205, "b")] {
        let mut b = batch_at_ck(t);
        b.ecs_cycles.push(Cycle {
            id: id.into(),
            trigger: "sr".into(),
            started: SimTime((t - 5) * CK),
            address: address(0),
            severity: Severity::Ces,
            corrected: Some(data(200)),
            source: "synthetic vendor SRF cycle".into(),
        });
        s.enqueue_batch(b).unwrap();
        s.run_until(SimTime(t * CK)).unwrap();
    }
    command(&mut s, 250, "exit", Command::SelfRefreshExit);
    command(
        &mut s,
        310,
        "act",
        Command::Activate {
            bank: bank(0),
            row: 0,
        },
    );
    command(
        &mut s,
        322,
        "read",
        Command::Read {
            bank: bank(0),
            column: 3,
        },
    );
    let mut b = batch_at_ck(327);
    b.ecc_reads.push(outcome);
    b.parities = parities;
    s.enqueue_batch(b).unwrap();
    s
}
fn ces_outcome(above: Option<bool>) -> ReadOutcome {
    ReadOutcome {
        transfer: "read".into(),
        severity: Severity::Ces,
        output: Some(data(200)),
        ces_above_threshold: above,
        source: "synthetic READ engine".into(),
    }
}
// Review finding: a CES threshold that contradicts the modeled counters is
// found only when the READ's first beat is produced, inside the device's own
// scheduled event. It used to become "candidate rejected" and, under
// RejectAndContinue, the beat event was dropped and the run went on with an
// obligation that could never complete. It is an input error that stops.
#[test]
fn contradicting_ces_evidence_at_beat_time_stops_as_an_input_error_under_every_policy() {
    use hbm3_model::config::ViolationPolicy;
    for policy in [
        ViolationPolicy::StrictStop,
        ViolationPolicy::RejectAndContinue,
    ] {
        let mut contradicted = 0;
        for above in [false, true] {
            let mut s = ces_read(policy, ces_outcome(Some(above)), vec![]);
            if s.run_until(SimTime(340 * CK)).is_ok() {
                continue;
            }
            contradicted += 1;
            assert!(s.stopped(), "{policy:?}");
            let last = serde_json::to_value(s.diagnostics().last().unwrap()).unwrap();
            assert_eq!(last["kind"], "InputError", "{policy:?}: {last}");
            assert!(
                last["message"]
                    .as_str()
                    .unwrap()
                    .contains("contradicts modeled ECS counters")
            );
        }
        assert_eq!(contradicted, 1, "exactly one of the two claims is wrong");
    }
}
// Review finding: one batch's kinds of evidence are independent. A bad parity
// input used to abort the batch before its valid ECC outcome for an accepted
// READ was received, so that READ lost its engine result.
#[test]
fn a_rejected_parity_input_does_not_drop_a_valid_ecc_outcome_in_the_same_batch() {
    use hbm3_model::{config::ViolationPolicy, data_parity::WriteParityInput};
    let bad = WriteParityInput {
        transfer: "no-such-write".into(),
        index: 0,
        value: Logic::Zero,
        dbi: None,
    };
    let mut s = ces_read(
        ViolationPolicy::RejectAndContinue,
        ces_outcome(None),
        vec![bad],
    );
    s.run_until(SimTime(340 * CK)).unwrap();
    let sev: Vec<SeverityOutput> = s
        .drain_observations()
        .into_iter()
        .filter(|o| o.kind == "ReadSeverityProduced")
        .map(|o| serde_json::from_str(&o.detail).unwrap())
        .collect();
    assert_eq!(sev.len(), 8);
    // The engine's CEs result reached the READ: its SEV pins are known.
    assert!(sev.iter().all(|s| s.value.iter().all(|l| *l != Logic::X)));
    let last = serde_json::to_value(s.diagnostics().last().unwrap()).unwrap();
    assert_eq!(last["kind"], "InputError", "{last}");
}
