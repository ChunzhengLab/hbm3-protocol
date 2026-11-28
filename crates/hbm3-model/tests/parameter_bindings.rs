//! Table 33 recovery and §§6.3.2.3.1/6.3.3.3, MR1/MR3–5 Tables 11/14–16.
use hbm3_model::{
    config::{Config, Timing, Unit},
    contracts::{FactKey, ParameterBinding, ParameterOrigin},
    device::{BankKey, Command, CommandInput, InputBatch, Simulator, WriteInput},
    memory::Beat,
    types::SimTime,
};
const CK: u64 = 1_000_000;
fn config() -> Config {
    let mut c: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-ap.json")).unwrap();
    let m: Config =
        serde_json::from_str(include_str!("../../../profiles/synthetic-mrs.json")).unwrap();
    c.mrs = m.mrs;
    c.features.push("mrs".into());
    c.timings.get_mut(&Timing::Wr).unwrap().value = 20 * CK;
    c.auto_precharge.as_mut().unwrap().wr_cycles = 20;
    c.timings.get_mut(&Timing::Rtp).unwrap().value = 4;
    c.timings.get_mut(&Timing::WtrLong).unwrap().value = 4;
    c.timings.get_mut(&Timing::WtrShort).unwrap().value = 4;
    c
}
fn bank() -> BankKey {
    BankKey {
        pc: 0,
        sid: 0,
        bank: 0,
    }
}
fn input(id: &str, command: Command) -> CommandInput {
    CommandInput {
        id: id.into(),
        command,
    }
}
fn issue(s: &mut Simulator, at: u64, id: &str, command: Command) {
    s.enqueue_batch(InputBatch {
        ecc_reads: vec![],
        ecs_cycles: vec![],
        parities: vec![],
        at: SimTime(at),
        commands: vec![input(id, command)],
        writes: vec![],
    })
    .unwrap();
}
fn supply(s: &mut Simulator, id: &str, first: u64) {
    for index in 0..8 {
        s.enqueue_batch(InputBatch {
            ecc_reads: vec![],
            ecs_cycles: vec![],
            parities: vec![],
            at: SimTime(first + u64::from(index) * CK / 4),
            commands: vec![],
            writes: vec![WriteInput {
                transfer: id.into(),
                index,
                beat: Beat {
                    value: index.into(),
                    known_mask: u32::MAX,
                    ..Default::default()
                },
                raw: None,
            }],
        })
        .unwrap();
    }
}
fn setup(automatic: bool) -> Simulator {
    let mut s = Simulator::new(config().validate().unwrap());
    issue(
        &mut s,
        0,
        "wl7",
        Command::ModeRegisterSet {
            address: 1,
            value: 7,
        },
    );
    issue(
        &mut s,
        20 * CK,
        "wr24",
        Command::ModeRegisterSet {
            address: 3,
            value: 24,
        },
    );
    issue(
        &mut s,
        40 * CK,
        "act",
        Command::Activate {
            bank: bank(),
            row: 7,
        },
    );
    issue(
        &mut s,
        60 * CK,
        "write",
        if automatic {
            Command::WriteAuto {
                bank: bank(),
                column: 0,
            }
        } else {
            Command::Write {
                bank: bank(),
                column: 0,
            }
        },
    );
    supply(&mut s, "write", 67 * CK);
    s.run_until(SimTime(69 * CK)).unwrap();
    s
}
fn binding<'a>(parameters: &'a [ParameterBinding], name: &str) -> &'a ParameterBinding {
    parameters.iter().find(|p| p.name == name).unwrap()
}
fn programmed(binding: &ParameterBinding, id: &str, address: u8, value: u8, at: u64) {
    let ParameterOrigin::ModeRegister {
        address: a,
        encoded,
        programming: Some(event),
        initial_profile_field,
        initial_evidence,
    } = &binding.origin
    else {
        panic!("expected MRS origin")
    };
    assert_eq!((*a, *encoded), (address, value));
    assert_eq!(event.operation, id);
    assert_eq!(event.start, SimTime(at));
    assert_eq!(event.applied_at, SimTime(at + CK / 2));
    assert!(initial_profile_field.is_none());
    assert!(initial_evidence.is_none());
}
#[test]
fn recovery_queries_and_actual_rejection_keep_native_parameters_and_origins() {
    let mut s = setup(false);
    let plan = s.inspect().operations.remove(0);
    let rule = &plan.fact(FactKey::RowCloseReady).evidence;
    assert_eq!(plan.fact(FactKey::RowCloseReady).at, SimTime(89 * CK)); // 60 + WL7 + BL8/4 + tWR20.
    let wr = binding(&rule.parameters, "Wr");
    assert_eq!((wr.value, wr.unit), (20 * CK, Unit::Fs));
    let ParameterOrigin::Profile {
        field,
        evidence: Some(evidence),
    } = &wr.origin
    else {
        panic!("expected profile parameter")
    };
    assert_eq!(field, "timings.Wr");
    assert_eq!(evidence.document, "mechanism-test");
    let wl = binding(&rule.parameters, "WL");
    assert_eq!((wl.value, wl.unit), (7, Unit::CkCycles));
    programmed(wl, "wl7", 1, 7, 0);
    assert_eq!(binding(&rule.parameters, "CK").value, CK);
    let candidate = input(
        "rda",
        Command::ReadAuto {
            bank: bank(),
            column: 0,
        },
    );
    let decision = s.evaluate(SimTime(84 * CK), &candidate).unwrap().decision;
    let blocked = decision
        .data
        .blockers
        .iter()
        .find(|b| b.producer.operation == "write")
        .unwrap();
    assert_eq!(blocked.producer_rule.parameters, rule.parameters);
    assert!(
        decision
            .data
            .blockers
            .iter()
            .any(|b| b.rule.rule == "Table33.WRITE_RDA"
                && binding(&b.rule.parameters, "Rtp").unit == Unit::CkCycles)
    );
    assert!(
        s.evaluate(SimTime(85 * CK), &candidate)
            .unwrap()
            .decision
            .data
            .blockers
            .is_empty()
    );
    issue(&mut s, 84 * CK, "rda", candidate.command);
    assert!(s.run_until(SimTime(85 * CK)).is_err());
    let diagnostic = s.diagnostics().last().unwrap();
    assert_eq!(diagnostic.schema, "hbm3-diagnostic-0.37");
    let data = &diagnostic.decision.as_ref().unwrap().data;
    assert_eq!(
        data.blockers
            .iter()
            .find(|b| b.producer.operation == "write")
            .unwrap()
            .producer_rule
            .parameters,
        rule.parameters
    );
}
#[test]
fn accepted_ap_records_mr_recovery_and_activation_reference() {
    let mut s = setup(true);
    let p = s.inspect().operations.remove(0);
    let params = &p.fact(FactKey::AutoPrechargeStart).evidence.parameters;
    programmed(binding(params, "WR"), "wr24", 3, 24, 20 * CK);
    assert_eq!(p.fact(FactKey::AutoPrechargeStart).at, SimTime(93 * CK));
    let activation = binding(params, "activation");
    assert_eq!(activation.value, 41 * CK);
    assert_eq!(
        activation.origin,
        ParameterOrigin::Command {
            operation: "act".into(),
            start: SimTime(40 * CK)
        }
    );
    assert_eq!(
        p.requirements
            .iter()
            .find(|r| r.evidence.rule == "AP.future_close")
            .unwrap()
            .evidence
            .parameters,
        *params
    );
    s.run_until(SimTime(104 * CK)).unwrap();
    assert!(
        s.drain_observations()
            .iter()
            .any(|o| o.kind == "AutoPrechargeStarted" && o.at == SimTime(93 * CK))
    );
}
#[test]
fn later_mrs_and_snapshot_do_not_rewrite_prior_bound_parameters() {
    let mut s = setup(false);
    let prior = s.inspect().operations[0].clone();
    issue(&mut s, 90 * CK, "pre", Command::Precharge { bank: bank() });
    issue(
        &mut s,
        110 * CK,
        "wl4",
        Command::ModeRegisterSet {
            address: 1,
            value: 4,
        },
    );
    issue(
        &mut s,
        130 * CK,
        "act2",
        Command::Activate {
            bank: bank(),
            row: 8,
        },
    );
    issue(
        &mut s,
        150 * CK,
        "write2",
        Command::Write {
            bank: bank(),
            column: 0,
        },
    );
    supply(&mut s, "write2", 154 * CK);
    let snapshot = s.snapshot_bytes("bound-parameters").unwrap();
    let mut resumed = Simulator::from_snapshot_bytes(&snapshot, "bound-parameters").unwrap();
    for core in [&mut s, &mut resumed] {
        core.run_until(SimTime(176 * CK)).unwrap();
        let plans = core.inspect().operations;
        let old = plans.iter().find(|p| p.id == "write").unwrap();
        assert_eq!(old.mode, prior.mode);
        assert_eq!(
            old.fact(FactKey::RowCloseReady).evidence,
            prior.fact(FactKey::RowCloseReady).evidence
        );
        let new = plans.iter().find(|p| p.id == "write2").unwrap();
        let wl = binding(&new.fact(FactKey::DataStart).evidence.parameters, "WL");
        programmed(wl, "wl4", 1, 4, 110 * CK);
        assert_eq!(new.fact(FactKey::RowCloseReady).at, SimTime(176 * CK));
    }
    assert_eq!(
        s.snapshot_bytes("bound-parameters").unwrap(),
        resumed.snapshot_bytes("bound-parameters").unwrap()
    );
}
