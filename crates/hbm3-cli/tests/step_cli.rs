use serde_json::Value;
use std::{
    io::Write,
    path::PathBuf,
    process::{Command, Stdio},
};
fn session(controls: &str) -> Vec<Value> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut child = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("step")
        .arg(root.join("scenarios/basic-rw.jsonl"))
        .arg("--profile")
        .arg(root.join("profiles/synthetic.json"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(controls.as_bytes())
        .unwrap();
    let output = child.wait_with_output().unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    std::str::from_utf8(&output.stdout)
        .unwrap()
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect()
}
#[test]
fn interactive_steps_pause_and_status_or_invalid_controls_do_not_advance() {
    let rows = session("status\ninvalid\nstatus\nnext\nstatus\nnext\nquit\n");
    let states: Vec<_> = rows
        .iter()
        .filter(|r| r["type"] == "status")
        .map(|r| &r["state"])
        .collect();
    assert_eq!(states.len(), 6);
    assert_eq!(states[0], states[1]);
    assert_eq!(states[1], states[2]);
    assert!(states[0]["closed_through"].is_null());
    assert_eq!(states[3]["closed_through"], 0);
    assert_eq!(states[3], states[4]);
    assert_eq!(states[5]["now"], 1_000_000);
    assert_eq!(states[5]["banks"][0][1]["Active"]["row"], 7);
    assert_eq!(rows.last().unwrap()["reason"], "user_quit");
    assert_eq!(
        rows.iter().filter(|r| r["type"] == "control_error").count(),
        1
    );
}
#[test]
fn eof_leaves_simulation_at_current_boundary() {
    let rows = session("");
    assert_eq!(rows.len(), 3);
    assert_eq!(rows[1]["state"]["now"], 0);
    assert!(rows[1]["state"]["closed_through"].is_null());
    assert_eq!(rows[2]["reason"], "control_eof");
}
