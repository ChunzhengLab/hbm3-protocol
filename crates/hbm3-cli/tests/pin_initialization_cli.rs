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

#[test]
fn external_reset_with_wrst_high_preserves_read_prefix_and_replays_exactly() {
    // Figure 5 / R.1-6: keep the wrapper in BYPASS and WRST_n HIGH.
    // RESET_n alone cancels the unfinished READ at its actual time.
    const RESET: u64 = 443_250_000;
    const END: u64 = 444_000_000;
    let dir = std::env::temp_dir().join(format!("hbm3-independent-reset-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let text = fs::read_to_string(root().join("scenarios/pin-wsp-mbist.jsonl")).unwrap();
    let mut lines = text.lines();
    let mut header: Value = serde_json::from_str(lines.next().unwrap()).unwrap();
    header["until_fs"] = END.into();
    let mut records = vec![header];
    for line in lines {
        let mut record: Value = serde_json::from_str(line).unwrap();
        let at = record["at"].as_u64().unwrap();
        if at > END {
            continue;
        }
        let drives = record["drives"].as_array_mut().unwrap();
        for drive in drives.iter_mut() {
            if drive["pin"] == "WSI" {
                drive["value"] = "Zero".into();
            }
        }
        if at == 0 {
            drives.push(serde_json::json!({"pin":"RESET_n","driver":"Controller","value":"One"}));
        }
        if at == RESET {
            drives.retain(|drive| !drive["pin"].as_str().unwrap().starts_with("WDQS"));
            for (pin, value) in [("RESET_n", "Zero"), ("CK_t", "X"), ("CK_c", "X")] {
                drives.push(serde_json::json!({"pin":pin,"driver":"Controller","value":value}));
            }
        }
        records.push(record);
    }
    let input = dir.join("input.jsonl");
    let trace = dir.join("trace.jsonl");
    let profile = root().join("profiles/synthetic-pin-initialization.json");
    fs::write(
        &input,
        records.iter().map(|r| format!("{r}\n")).collect::<String>(),
    )
    .unwrap();
    let original = invoke(
        &[
            "run-pins",
            input.to_str().unwrap(),
            "--profile",
            profile.to_str().unwrap(),
        ],
        "",
    );
    assert!(
        original.status.success(),
        "{}",
        String::from_utf8_lossy(&original.stderr)
    );
    let rows = rows(&original);
    assert_eq!(rows.last().unwrap()["success"], true);
    assert_eq!(rows.last().unwrap()["initialization"], "ResetHeld");
    let reads: Vec<_> = rows
        .iter()
        .filter(|r| r["event"]["kind"] == "ReadBeatProduced")
        .collect();
    assert_eq!(reads.len(), 6);
    assert!(
        reads
            .iter()
            .all(|r| r["event"]["at"].as_u64().unwrap() < RESET)
    );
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
    assert_eq!(
        serde_json::from_slice::<Value>(&replay.stdout).unwrap()["verified"],
        true
    );
    fs::remove_dir_all(dir).unwrap();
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
    let mut final_status = None;
    let mut read = vec![];
    let mut previous = None;
    // Follow actual completion boundaries rather than assuming a fixed
    // number of host steps for a fixture with two confirmation domains.
    // Keep only the latest status and produced read beats rather than
    // retaining every step's full core inspection tree in memory.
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
            final_status = Some(record);
        } else if record["event"]["kind"] == "ReadBeatProduced" {
            read.push(record);
        }
    }
    let restored = child.wait_with_output().unwrap();
    assert!(
        restored.status.success(),
        "{}",
        String::from_utf8_lossy(&restored.stderr)
    );
    let final_status = final_status.unwrap();
    assert_eq!(final_status["finished"], true);
    assert_eq!(final_status["core"]["initialization"], "Ready");
    assert_eq!(read.len(), 16);
    assert!(
        read.iter()
            .all(|r| r["event"]["beat"]["known_mask"] == u32::MAX)
    );
    fs::remove_dir_all(dir).unwrap();
}
