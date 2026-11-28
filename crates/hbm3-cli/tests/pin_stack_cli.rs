//! `run-pin-stack`: a multi-channel pin scenario, with per-channel profiles,
//! an unavailable channel floated and a channel-local fault isolated.
use std::{fs, path::PathBuf, process::Command};
fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn run(scenario: &std::path::Path) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("run-pin-stack")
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
fn pin_stack_cli_isolates_a_channel_fault_and_replays_deterministically() {
    let scenario = root().join("scenarios/pin-stack-fault.jsonl");
    let a = run(&scenario);
    assert!(a.status.success(), "{}", String::from_utf8_lossy(&a.stderr));
    assert_eq!(a.stdout, run(&scenario).stdout);
    let rows = rows(&a.stdout);
    assert_eq!(rows[0]["input_mode"], "pin-stack");
    assert!(
        rows[0]["continue_policy"]
            .as_str()
            .unwrap()
            .contains("channel_local")
    );
    let fault = rows.iter().find(|r| r["type"] == "fault").unwrap();
    assert_eq!(fault["channel"], 0);
    assert_eq!(fault["wso"], "X");
    assert!(
        rows.iter()
            .any(|r| r["type"] == "observation"
                && r["event"]["kind"] == "FaultedChannelInputIgnored")
    );
    let end = rows.last().unwrap();
    assert_eq!(end["success"], true);
    assert_eq!(end["stopped"], false);
    assert!(end["faulted"]["0"].is_array());
}
#[test]
fn pin_stack_cli_rejects_a_driven_unavailable_channel_and_bad_schemas() {
    let dir = std::env::temp_dir().join(format!("hbm3-pin-stack-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let profile = root().join("profiles/synthetic.json");
    let header = serde_json::json!({"schema":"hbm3-pin-stack-input-0.1","channels":{"0":profile},"window_source":"synthetic","until_fs":2_000_000});
    let step = |at: u64, channel: u8, value: &str| serde_json::json!({"at":at,"shared":[],"channels":{channel.to_string():[{"pin":"CK_t","driver":"Controller","value":value},{"pin":"CK_c","driver":"Controller","value":"One"}]},"power_stable":false});
    let path = dir.join("driven.jsonl");
    fs::write(
        &path,
        format!(
            "{header}\n{}\n{}\n",
            step(0, 0, "Zero"),
            step(1_000_000, 3, "One")
        ),
    )
    .unwrap();
    let out = run(&path);
    assert!(!out.status.success());
    let end = rows(&out.stdout).pop().unwrap();
    assert_eq!(end["success"], false);
    let error = end["error"].as_str().unwrap();
    assert!(error.contains("floats"), "{error}");
    let mut bad = header.clone();
    bad["schema"] = "hbm3-pin-input-0.1".into();
    let path = dir.join("schema.jsonl");
    fs::write(&path, format!("{bad}\n")).unwrap();
    assert!(!run(&path).status.success());
    fs::remove_dir_all(&dir).unwrap();
}
