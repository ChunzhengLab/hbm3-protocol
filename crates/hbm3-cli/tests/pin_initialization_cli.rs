use serde_json::Value;
use std::{
    fs,
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    process::{Command, Output, Stdio},
};
fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn invoke(args: &[&str], controls: &str) -> Output {
    let mut child = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .args(args)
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
    child.wait_with_output().unwrap()
}
fn rows(out: &Output) -> Vec<Value> {
    std::str::from_utf8(&out.stdout)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}
#[test]
fn actual_powerup_and_mbist_reset_recovery_trace_replay_exactly() {
    check_replays(&[
        ("pin-powerup-rw", "synthetic-pin-powerup"),
        ("pin-wsp-mbist-reset-rw", "synthetic-pin-initialization"),
    ]);
}
#[test]
fn physical_mbist_hbm_reset_recovery_trace_replays_exactly() {
    check_replays(&[("pin-mbist-hbm-reset-rw", "synthetic-pin-initialization")]);
}
fn check_replays(cases: &[(&str, &str)]) {
    let dir = std::env::temp_dir().join(format!(
        "hbm3-init-replay-{}-{}",
        cases[0].0,
        std::process::id()
    ));
    fs::create_dir_all(&dir).unwrap();
    for (scenario, profile) in cases {
        let input = root().join(format!("scenarios/{scenario}.jsonl"));
        let profile = root().join(format!("profiles/{profile}.json"));
        let wave = dir.join("wave.vcd");
        let original = invoke(
            &[
                "run-pins",
                input.to_str().unwrap(),
                "--profile",
                profile.to_str().unwrap(),
                "--vcd",
                wave.to_str().unwrap(),
            ],
            "",
        );
        assert!(
            original.status.success(),
            "{}",
            String::from_utf8_lossy(&original.stderr)
        );
        let records = rows(&original);
        assert_eq!(records.last().unwrap()["success"], true);
        assert_eq!(records.last().unwrap()["initialization"], "Ready");
        let reads: Vec<_> = records
            .iter()
            .filter(|r| r["event"]["kind"] == "ReadBeatProduced")
            .collect();
        assert_eq!(reads.len(), 16);
        assert!(
            reads
                .iter()
                .all(|r| r["event"]["beat"]["known_mask"] == u32::MAX)
        );
        let trace = dir.join("trace.jsonl");
        fs::write(&trace, &original.stdout).unwrap();
        let replay = invoke(
            &[
                "replay",
                input.to_str().unwrap(),
                "--profile",
                profile.to_str().unwrap(),
                "--expect",
                trace.to_str().unwrap(),
            ],
            "",
        );
        assert!(
            replay.status.success(),
            "{}",
            String::from_utf8_lossy(&replay.stderr)
        );
        let verified: Value = serde_json::from_slice(&replay.stdout).unwrap();
        assert_eq!(verified["verified"], true);
        assert_eq!(verified["simulation_success"], true);
        let wave = fs::read_to_string(wave).unwrap();
        let times: Vec<u64> = wave
            .lines()
            .filter_map(|l| l.strip_prefix('#').map(|t| t.parse().unwrap()))
            .collect();
        assert!(times.windows(2).all(|t| t[0] < t[1]));
    }
    fs::remove_dir_all(dir).unwrap();
}
#[test]
fn checkpoint_before_power_evidence_confirmation_recovers_without_source_files() {
    let dir = std::env::temp_dir().join(format!("hbm3-init-checkpoint-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let input = dir.join("input.jsonl");
    let profile = dir.join("profile.json");
    let saved = dir.join("checkpoint");
    fs::copy(root().join("scenarios/pin-powerup-rw.jsonl"), &input).unwrap();
    fs::copy(root().join("profiles/synthetic-pin-powerup.json"), &profile).unwrap();
    let initial = invoke(
        &[
            "step-pins",
            input.to_str().unwrap(),
            "--profile",
            profile.to_str().unwrap(),
        ],
        &format!("next\nsave {}\nquit\n", saved.display()),
    );
    assert!(
        initial.status.success(),
        "{}",
        String::from_utf8_lossy(&initial.stderr)
    );
    assert!(
        rows(&initial)
            .iter()
            .any(|r| r["type"] == "checkpoint" && r["success"] == true)
    );
    fs::remove_file(input).unwrap();
    fs::remove_file(profile).unwrap();
    let mut child = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .args(["resume", saved.to_str().unwrap()])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut controls = child.stdin.take().unwrap();
    let mut records = vec![];
    let mut previous = None;
    // Follow actual completion boundaries rather than assuming a fixed
    // number of host steps for a fixture with two confirmation domains.
    for line in BufReader::new(child.stdout.take().unwrap()).lines() {
        let record: Value = serde_json::from_str(&line.unwrap()).unwrap();
        if record["type"] == "status" {
            if record["finished"] == true {
                writeln!(controls, "quit").unwrap();
            } else {
                let next = record["next_at"].as_u64().unwrap();
                assert!(previous.is_none_or(|at| next > at));
                previous = Some(next);
                writeln!(controls, "next").unwrap();
            }
            controls.flush().unwrap();
        }
        records.push(record);
    }
    let restored = child.wait_with_output().unwrap();
    assert!(
        restored.status.success(),
        "{}",
        String::from_utf8_lossy(&restored.stderr)
    );
    let final_status = records
        .iter()
        .rev()
        .find(|r| r["type"] == "status")
        .unwrap();
    assert_eq!(final_status["finished"], true);
    assert_eq!(final_status["core"]["initialization"], "Ready");
    let read: Vec<_> = records
        .iter()
        .filter(|r| r["event"]["kind"] == "ReadBeatProduced")
        .collect();
    assert_eq!(read.len(), 16);
    assert!(
        read.iter()
            .all(|r| r["event"]["beat"]["known_mask"] == u32::MAX)
    );
    fs::remove_dir_all(dir).unwrap();
}
