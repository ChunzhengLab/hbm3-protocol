#!/usr/bin/env python3
"""Source-anchored mutation checks for the WRITE vertical path.

Runs sequentially, restores exact source bytes even on failure, and refuses to
start if the unmodified test target fails. Do not run alongside another build.
Logs are evidence of these selected mutations, not exhaustive mutation coverage.
"""
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "artifacts/write-contracts/mutations"
OUTPUT.mkdir(parents=True, exist_ok=True)
COMMAND = ["cargo", "+stable", "test", "--offline", "-p", "hbm3-model", "--lib", "--test", "write_contracts", "--test", "transactions", "--test", "responses", "--test", "timing_queries", "--test", "command_evaluation", "--test", "control_evaluation", "--test", "transfer_failures", "--test", "pin_write"]


def run(name):
    with (OUTPUT / f"{name}.log").open("wb") as log:
        return subprocess.run(COMMAND, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=False).returncode


if run("baseline") != 0:
    raise SystemExit("Unmodified baseline failed; refusing mutation run")

# Move the rollback boundary before receipt: this recreates the real regression
# where rejection of a new command erased data for an already accepted WRITE.
INPUT_RECEIPT = """            let input_result = match events.as_slice() {
                [Event::Batch(batch)] => self.contracts.receive_batch(
                    SimTime(time),
                    batch
                        .writes
                        .iter()
                        .map(|w| (w.transfer.as_str(), w.index, w.beat)),
                    self.config.raw().transfer_failure_policy,
                ),
                [Event::SampledWrites { at, beats }] => self.contracts.receive_sampled_batch(
                    *at,
                    beats,
                    self.config.raw().transfer_failure_policy,
                ),
                _ => Ok(vec![]),
            };
            // Accepted-transfer failures commit before candidate rollback,
            // just like valid evidence for already accepted operations.
            let input_result = match input_result {
                Ok(failures) => {
                    let mut fatal = None;
                    for failure in failures {
                        if let Err(error) = self.handle_failure(failure, vec![])
                            && fatal.is_none()
                        {
                            fatal = Some(error);
                        }
                    }
                    if let Some(error) = fatal {
                        return Err(error);
                    }
                    Ok(())
                }
                Err(failure) => Err(failure),
            };"""

mutations = [
    ("early_write_recovery", "column_plan.rs", "add(reference, delay)?", "add(reference, delay.saturating_sub(ck))?"),
    ("bank_scope_widened", "column_plan.rs", "scope: Scope::Bank(bank),", "scope: Scope::Channel,"),
    ("bank_scope_displaced", "column_plan.rs", "scope: Scope::Bank(bank),", "scope: Scope::Bank(BankKey { bank: bank.bank ^ 1, ..bank }),"),
    ("missing_beat_deadline", "device.rs", "for obligation in &plan.obligations {\n                    prepared.events.push((", "for obligation in plan.obligations.iter().filter(|o| o.index != 7) {\n                    prepared.events.push(("),
    ("table33_requirement_removed", "column_plan.rs", "if !input.write {", "if false {"),
    ("adjacent_windows_conflict", "contracts.rs", "a < d && c < b", "a <= d && c <= b"),
    ("state_predicates_not_connected", "device.rs", "crate::transaction::check_peers(&states)?;", "let _ = &states;"),
    ("peer_recovery_facts_omitted", "device.rs", "peers.commit(plan.clone())?;", "let _ = plan;"),
    ("state_scope_ignores_pc_sid", "transaction.rs", "requirement.bank == effect.bank", "requirement.bank.bank == effect.bank.bank"),
    ("candidate_rollback_erases_received_data", "device.rs", INPUT_RECEIPT + "\n            let backup = self.clone();", "            let backup = self.clone();\n" + INPUT_RECEIPT),
    ("report_rejects_committed_data", "device.rs", "self.report_unknown_data(&operation, index, address, !beat.known_mask)\n                        .map_err(Failure::internal)?;", "self.report_unknown_data(&operation, index, address, !beat.known_mask)\n                        .map_err(Failure::internal)?;\n                    return Err(Failure::candidate(\"mutated report rejects data\"));"),
    ("report_pause_cancels_future_work", "device.rs", "self.paused_after_report = Some(diagnostic.id);", "self.paused_after_report = Some(diagnostic.id);\n            self.queue.clear();"),
    ("internal_error_blames_external_obligation", "device.rs", "FailureKind::Internal => (\n                DiagnosticKind::InternalError,", "FailureKind::Internal => (\n                DiagnosticKind::ExternalObligationFailed,"),
    ("core_timing_operator_disconnected", "device.rs", "let rules = crate::timing_bindings::rules(&self.config, family)?;", "let rules = if matches!(family, crate::timing_bindings::Family::Core) { vec![] } else { crate::timing_bindings::rules(&self.config, family)? };"),
    ("act_uses_first_edge_for_array_timing", "timing_bindings.rs", "start.checked_add(ck).ok_or(\"time overflow\")?", "start.checked_add(0).ok_or(\"time overflow\")?"),
    ("cross_sid_ccdr_binding_omitted", "timing_bindings.rs", "if c.raw().timings.contains_key(&Timing::CcdReadSid) {", "if false {"),
    ("timing_evaluator_returns_only_first_blocker", "timing.rs", "out.violations.push(violation);", "out.violations.push(violation);\n            break;"),
    ("disabled_command_features_silently_pass", "device.rs", "if enabled {", "if true {"),
    ("unreceived_beats_project_as_confirmed", "contracts.rs", "Self::pending_input(plan, reference.fact) || fact.at <= now", "fact.at <= now"),
    ("state_uses_first_act_edge", "device.rs", "BankPredicate::Idle,\n                Self::add(issued.start, self.ck())?,", "BankPredicate::Idle,\n                issued.start,"),
    ("future_ap_effect_not_projected", "command_evaluation.rs", "if !forecast {\n            return Ok((state, false, true));", "if true {\n            return Ok((state, false, true));"),
    ("unrelated_queued_commands_block_all_work", "command_evaluation.rs", "if related {", "if true {"),
    ("stale_query_view_accepted", "command_evaluation.rs", "if self.state_version()? != version {", "if false {"),
    ("composite_state_predicates_ignored", "command_evaluation.rs", "certain && requirement.predicate.accepts(&state) && idle_after_reference.is_none()", "true"),
    ("composite_decision_not_enforced_at_commit", "device.rs", "return Err(Failure::decision(decision));\n        }\n        let mut compiled_plan = prepared.data.take();", "let _ = decision;\n        }\n        let mut compiled_plan = prepared.data.take();"),
    ('duplicate_payload_first_wins', 'contracts.rs', 'beats.len() != 1 || obligation.supplied.is_some()', 'obligation.supplied.is_some()'),
    ('failed_milestone_is_executed', 'device.rs', 'if matches!(\n                    plan.fact(fact).status,\n                    crate::contracts::Status::Failed { .. }\n                ) {', 'if false {'),
    ('read_data_causes_dropped', 'device.rs', 'self.observations.last_mut().unwrap().data_evidence = Some(evidence);', 'self.observations.last_mut().unwrap().data_evidence = None;'),
    ('physical_sampling_cause_dropped', 'contracts.rs', 'obligation.input_evidence = Some(evidence.clone());', 'obligation.input_evidence = None;'),
    ('old_data_causes_survive_legal_overwrite', 'memory.rs', 'self.bursts.entry(addr).or_default()[index as usize] = StoredBeat {', 'let evidence = self.bursts.get(&addr).map_or(evidence.clone(), |burst| burst[index as usize].evidence.clone());\n        self.bursts.entry(addr).or_default()[index as usize] = StoredBeat {'),
    ('cross_operation_failure_roots_dropped', 'contracts.rs', 'close.start == reference.fact\n        {\n            for dependency in &close.dependencies {', 'false\n        {\n            for dependency in &close.dependencies {'),
    ('later_batch_error_revives_fatal_state', 'device.rs', 'if !self.stopped && (continue_transfer || continue_candidate) {', 'if continue_transfer || continue_candidate {'),
    ('later_beats_lose_protocol_confidence', 'device.rs', '                    evidence.protocol_failures = self\n                        .contracts\n                        .operation_failures(&operation)\n                        .map_err(Failure::internal)?;', '                    evidence.protocol_failures = vec![];'),
    ('fault_erases_another_confirmed_beat', 'device.rs', 'self.memory\n                    .write_with_evidence(address, reference.index, beat, metadata)?;', 'self.memory\n                    .write_with_evidence(address, 0, beat, metadata)?;'),
]
results = []
for name, filename, before, after in mutations:
    path = ROOT / "crates/hbm3-model/src" / filename
    original = path.read_bytes()
    source = original.decode()
    if source.count(before) != 1:
        raise SystemExit(f"Mutation anchor is not unique: {name}")
    try:
        path.write_text(source.replace(before, after))
        code = run(name)
        log = (OUTPUT / f"{name}.log").read_text()
        # A compiler failure is not a killed semantic mutation.
        killed = code != 0 and "test result: FAILED" in log
        results.append({"mutation": name, "exit_code": code, "killed_by_test": killed})
        print(f"{name}: {'killed' if killed else 'NOT KILLED'}", flush=True)
    finally:
        path.write_bytes(original)

restored = run("restored") == 0
(OUTPUT / "results.json").write_text(json.dumps({"scope": "fixed CK, PL=0, synthetic WRITE contracts, transactions, responses, timing, composite decisions and scoped data fault propagation", "mutations": results, "restored_baseline_passed": restored}, indent=2) + "\n")
if not restored or not all(r["killed_by_test"] for r in results):
    raise SystemExit(1)
