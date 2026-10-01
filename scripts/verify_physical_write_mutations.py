#!/usr/bin/env python3
"""Sequential semantic mutations for the actual pin-to-core WRITE fault path.

Never run alongside edits/builds. Exact source bytes are restored on every path.
Compiler failures do not count as detected semantic mutations.
"""
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "artifacts/physical-write-faults/mutations"
OUTPUT.mkdir(parents=True, exist_ok=True)
COMMAND = ["cargo", "+stable", "test", "--offline", "-p", "hbm3-model", "--lib", "--test", "pin_write", "--test", "write_strobe", "--test", "pin_snapshot", "--test", "transfer_failures", "--test", "write_contracts"]
MUTATIONS = [
    ("physical_confirmation_not_delivered_to_ledger", "act_pin_session.rs", "self.core\n                            .confirm_physical_write_edge(pc as u8, time, edge)?;", "let _ = (pc, time, edge);"),
    ("pending_postamble_ignored_by_projection", "contracts.rs", "&& self.physical_pending(&plan.id)", "&& false"),
    ("milestone_confirmed_before_postamble", "contracts.rs", "&& self.physical_pending(id)", "&& false"),
    ("reset_erases_physical_history", "contracts.rs", "for edge in self.physical_edges.values_mut() {\n            if edge.status == Status::Planned {", "for edge in self.physical_edges.values_mut() {\n            if true {"),
    ("physical_failure_not_delivered_to_core", "act_pin_session.rs", "self.core.fail_physical_write(fault)?;", "let _ = fault;"),
    ("completed_train_member_polluted", "write_strobe.rs", ".filter(|(_, (_, end))| *end >= reference)", ".filter(|_| true)"),
    ("physical_fault_erases_confirmed_data", "contracts.rs", "for o in &mut plan.obligations {\n                if o.status == Status::Planned {", "for o in &mut plan.obligations {\n                if true {"),
    ("postamble_failure_root_ignored", "contracts.rs", "if !plan.physical_failures.is_empty() {", "if false {"),
    ("dq_timing_fault_treated_as_value_uncertainty", "contracts.rs", "&& !timing_faults.is_empty()", "&& false"),
    ("sampling_fault_erases_good_lanes", "device.rs", ".confirmed_data\n                    .as_deref()\n                    .cloned()", ".confirmed_data\n                    .as_deref()\n                    .cloned().filter(|_| false)"),
    ("newly_confirmed_data_dropped_at_physical_fault", "act_pin_session.rs", "beats: receiver.take_confirmed_before_fault(),", "beats: vec![],"),
    ("late_physical_fault_becomes_logical_missing_data", "act_pin_session.rs", "confirmed = confirmed.min(expected.0.saturating_sub(1));", "let _ = expected;"),
]


def run(name):
    with (OUTPUT / f"{name}.log").open("wb") as log:
        return subprocess.run(COMMAND, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=False).returncode


# Validate anchors before starting any builds or modifying any source.
for name, filename, before, _ in MUTATIONS:
    if (ROOT / "crates/hbm3-model/src" / filename).read_text().count(before) != 1:
        raise SystemExit(f"Mutation anchor is not unique: {name}")
if run("baseline"):
    raise SystemExit("Unmodified baseline failed; refusing mutation run")
results = []
for name, filename, before, after in MUTATIONS:
    path = ROOT / "crates/hbm3-model/src" / filename
    original = path.read_bytes()
    try:
        path.write_text(original.decode().replace(before, after))
        code = run(name)
        killed = code != 0 and "test result: FAILED" in (OUTPUT / f"{name}.log").read_text()
        results.append({"mutation": name, "exit_code": code, "killed_by_test": killed})
        print(f"{name}: {'killed' if killed else 'NOT KILLED'}", flush=True)
    finally:
        path.write_bytes(original)
restored = run("restored") == 0
(OUTPUT / "results.json").write_text(json.dumps({"scope": "fixed CK/PL=0 synthetic physical WRITE lifecycle and failure, pending obligations, shared edges, reset, data confidence and confirmation frontiers", "mutations": results, "restored_baseline_passed": restored}, indent=2)+"\n")
if not restored or not all(item["killed_by_test"] for item in results):
    raise SystemExit(1)
