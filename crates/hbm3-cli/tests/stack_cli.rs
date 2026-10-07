//! `run-stack`: the command-level multi-channel scenario, per-channel data
//! kept apart, vendor repair evidence lines, deterministic replay.
use std::{fs, path::PathBuf, process::Command};
fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn run(scenario: &std::path::Path) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("run-stack")
        .arg(scenario)
        .output()
        .unwrap()
}
fn rows(out: &[u8]) -> Vec<serde_json::Value> {
    String::from_utf8(out.to_vec())
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}
#[test]
fn stack_cli_runs_each_channel_on_its_own_data_and_replays_deterministically() {
    let scenario = root().join("scenarios/stack-rw.jsonl");
    let a = run(&scenario);
    assert!(a.status.success(), "{}", String::from_utf8_lossy(&a.stderr));
    assert_eq!(a.stdout, run(&scenario).stdout);
    let rows = rows(&a.stdout);
    assert_eq!(rows[0]["input_mode"], "stack");
    assert_eq!(rows.last().unwrap()["success"], true);
    // basic-rw on both channels; channel b writes values 1000 higher.
    let reads = |channel: u64| -> Vec<u64> {
        rows.iter()
            .filter(|r| {
                r["type"] == "observation"
                    && r["channel"] == channel
                    && r["event"]["kind"] == "ReadBeatProduced"
            })
            .map(|r| r["event"]["beat"]["value"].as_u64().unwrap())
            .collect()
    };
    let (a0, a1) = (reads(0), reads(1));
    assert_eq!(a0.len(), 8);
    assert_eq!(a1, a0.iter().map(|v| v + 1000).collect::<Vec<_>>());
}
#[test]
fn stack_cli_delivers_repair_evidence_and_reports_its_refusal() {
    let dir = std::env::temp_dir().join(format!("hbm3-stack-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let profile = root().join("profiles/synthetic.json");
    let header = serde_json::json!({"schema":"hbm3-stack-input-0.1","channels":{"0":profile},"until_fs":3_000_000});
    // No SELF_REP is running on channel a: the evidence is refused there.
    let evidence = serde_json::json!({"at":1_000_000,"channel":0,"evidence":{"SelfRepair":{"run_at":0,"banks":[],"source":"synthetic vendor result"}}});
    let path = dir.join("evidence.jsonl");
    fs::write(&path, format!("{header}\n{evidence}\n")).unwrap();
    let out = run(&path);
    assert!(!out.status.success());
    let end = rows(&out.stdout).pop().unwrap();
    assert_eq!(end["success"], false);
    let error = end["error"].as_str().unwrap();
    assert!(error.contains("no SELF_REP"), "{error}");
    let mut bad = header.clone();
    bad["schema"] = "hbm3-pin-stack-input-0.1".into();
    let path = dir.join("schema.jsonl");
    fs::write(&path, format!("{bad}\n")).unwrap();
    assert!(!run(&path).status.success());
    fs::remove_dir_all(&dir).unwrap();
}
