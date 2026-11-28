use std::{fs, path::PathBuf, process::Command};
fn model() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn run(scenario: &std::path::Path, extra: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("run-pins")
        .arg(scenario)
        .arg("--profile")
        .arg(model().join("profiles/synthetic.json"))
        .args(extra)
        .output()
        .unwrap()
}
#[test]
fn pin_cli_replays_deterministically_and_exports_vcd() {
    let scenario = model().join("scenarios/pin-rw.jsonl");
    let vcd = std::env::temp_dir().join(format!("hbm3-cli-{}.vcd", std::process::id()));
    let a = run(&scenario, &["--vcd", vcd.to_str().unwrap()]);
    assert!(a.status.success(), "{}", String::from_utf8_lossy(&a.stderr));
    let b = run(&scenario, &[]);
    assert!(b.status.success());
    assert_eq!(a.stdout, b.stdout);
    let rows: Vec<serde_json::Value> = String::from_utf8(a.stdout)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(rows[0]["input_mode"], "pins");
    assert_eq!(
        rows[0]["provenance"]["input_sha256"],
        "f1f4479c65fd6b3c9cd9f7a4ac9a4aa5f1c2140aa6f4e48d4c66cc307ad6eca6"
    );
    assert_eq!(rows.last().unwrap()["success"], true);
    assert_eq!(rows.last().unwrap()["confirmed_until"], 41_000_000u64);
    let beats: Vec<_> = rows
        .iter()
        .filter(|r| r["event"]["kind"] == "ReadBeatProduced")
        .collect();
    assert_eq!(beats.len(), 16);
    for base in [100u64, 200] {
        for i in 0..8 {
            assert!(
                beats
                    .iter()
                    .any(|r| r["event"]["beat"]["value"] == base + i)
            );
        }
    }
    let wave = fs::read_to_string(&vcd).unwrap();
    assert!(wave.contains("$timescale 1fs $end"));
    assert!(wave.contains("#36000000\nb00000000000000000000000001100100 d0"));
    let times: Vec<u64> = wave
        .lines()
        .filter_map(|l| l.strip_prefix('#').map(|s| s.parse().unwrap()))
        .collect();
    assert!(times.windows(2).all(|w| w[0] < w[1]));
    fs::remove_file(vcd).unwrap();
}
#[test]
fn absent_wdqs_emits_failed_footer_and_no_read_beats() {
    let scenario = model().join("scenarios/pin-rw.jsonl");
    let text = fs::read_to_string(scenario).unwrap();
    let temporary =
        std::env::temp_dir().join(format!("hbm3-missing-wdqs-{}.jsonl", std::process::id()));
    let mut lines = Vec::new();
    for (index, line) in text.lines().enumerate() {
        let mut v: serde_json::Value = serde_json::from_str(line).unwrap();
        if index > 0 && v["at"].as_u64() != Some(0) {
            v["drives"]
                .as_array_mut()
                .unwrap()
                .retain(|d| !d["pin"].as_str().unwrap().starts_with("WDQS0_"));
        }
        lines.push(serde_json::to_string(&v).unwrap());
    }
    fs::write(&temporary, lines.join("\n")).unwrap();
    let r = run(&temporary, &[]);
    fs::remove_file(temporary).unwrap();
    assert!(!r.status.success());
    assert!(String::from_utf8_lossy(&r.stderr).contains("missing WDQS"));
    let text = String::from_utf8(r.stdout).unwrap();
    let end: serde_json::Value = serde_json::from_str(text.lines().last().unwrap()).unwrap();
    assert_eq!(end["success"], false);
    assert!(!text.contains("ReadBeatProduced"));
}
#[test]
fn vcd_cannot_overwrite_scenario() {
    let scenario = model().join("scenarios/pin-rw.jsonl");
    let before = fs::read(&scenario).unwrap();
    let r = run(&scenario, &["--vcd", scenario.to_str().unwrap()]);
    assert!(!r.status.success());
    assert!(String::from_utf8_lossy(&r.stderr).contains("overwrite an input"));
    assert_eq!(before, fs::read(scenario).unwrap());
}
/// Nonzero tDQSS (Table 93) and tWDQS2DQ_O (Table 92) from the profile: the controller drives WDQS
/// tDQSS = 150 ps late, the device answers tWDQS2DQ_O = 2.3 ns after it, so
/// the first READ beat (100) leaves the pins at 36 + 0.15 + 2.3 ns. The
/// logical beats are those of the nominal fixture; the raw input replays to
/// the same trace bytes.
#[test]
fn offsets_profile_moves_read_outputs_in_vcd_and_replays_exactly() {
    let scenario = model().join("scenarios/pin-offsets-rw.jsonl");
    let profile = model().join("profiles/synthetic-pin-offsets.json");
    let dir = std::env::temp_dir().join(format!("hbm3-offsets-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let vcd = dir.join("offsets.vcd");
    let trace = dir.join("trace.jsonl");
    let a = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("run-pins")
        .arg(&scenario)
        .arg("--profile")
        .arg(&profile)
        .arg("--vcd")
        .arg(&vcd)
        .output()
        .unwrap();
    assert!(a.status.success(), "{}", String::from_utf8_lossy(&a.stderr));
    let rows: Vec<serde_json::Value> = String::from_utf8(a.stdout.clone())
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(rows.last().unwrap()["success"], true);
    let beats: Vec<_> = rows
        .iter()
        .filter(|r| r["event"]["kind"] == "ReadBeatProduced")
        .collect();
    assert_eq!(beats.len(), 16);
    for base in [100u64, 200] {
        for i in 0..8 {
            assert!(
                beats
                    .iter()
                    .any(|r| r["event"]["beat"]["value"] == base + i)
            );
        }
    }
    assert!(
        !rows
            .iter()
            .any(|r| r["event"]["kind"] == "DataBusContention")
    );
    let wave = fs::read_to_string(&vcd).unwrap();
    assert!(wave.contains("#38450000\nb00000000000000000000000001100100 d0"));
    assert!(!wave.contains("#36000000\nb00000000000000000000000001100100 d0"));
    fs::write(&trace, &a.stdout).unwrap();
    let replay = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("replay")
        .arg(&scenario)
        .arg("--profile")
        .arg(&profile)
        .arg("--expect")
        .arg(&trace)
        .output()
        .unwrap();
    assert!(
        replay.status.success(),
        "{}",
        String::from_utf8_lossy(&replay.stderr)
    );
    let result: serde_json::Value = serde_json::from_slice(&replay.stdout).unwrap();
    assert_eq!(result["verified"], true);
    fs::remove_dir_all(dir).unwrap();
}
/// With nonzero offsets a missing WDQS edge still fails its obligation: drop
/// one READ WDQS edge of PC0 (the controller drives it tDQSS late) and the
/// run fails at that edge instead of producing read data.
#[test]
fn offsets_profile_still_fails_a_missing_wdqs_edge() {
    let scenario = model().join("scenarios/pin-offsets-rw.jsonl");
    let profile = model().join("profiles/synthetic-pin-offsets.json");
    let text = fs::read_to_string(scenario).unwrap();
    // The PC0 READ train's fifth edge: 34 ns + 150 ps + 4 x 250 ps.
    let dropped = 34_000_000u64 + 150_000 + 4 * 250_000;
    let mut lines = Vec::new();
    for line in text.lines() {
        let mut v: serde_json::Value = serde_json::from_str(line).unwrap();
        if v["at"].as_u64() == Some(dropped) {
            v["drives"]
                .as_array_mut()
                .unwrap()
                .retain(|d| !d["pin"].as_str().unwrap().starts_with("WDQS0_"));
        }
        lines.push(serde_json::to_string(&v).unwrap());
    }
    let temporary =
        std::env::temp_dir().join(format!("hbm3-offsets-missing-{}.jsonl", std::process::id()));
    fs::write(&temporary, lines.join("\n")).unwrap();
    let r = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("run-pins")
        .arg(&temporary)
        .arg("--profile")
        .arg(&profile)
        .output()
        .unwrap();
    fs::remove_file(temporary).unwrap();
    assert!(!r.status.success());
    let stderr = String::from_utf8_lossy(&r.stderr);
    assert!(stderr.contains("missing READ WDQS edge"), "{stderr}");
    let text = String::from_utf8(r.stdout).unwrap();
    let end: serde_json::Value = serde_json::from_str(text.lines().last().unwrap()).unwrap();
    assert_eq!(end["success"], false);
}
#[test]
fn header_window_is_optional_and_must_match_the_profile_ca_input() {
    // Table 92 tIS/tIH come from the profile's ca_input; a header that omits
    // them replays identically, one that contradicts them is rejected.
    let text = fs::read_to_string(model().join("scenarios/pin-rw.jsonl")).unwrap();
    let (header, body) = text.split_once('\n').unwrap();
    let mut header: serde_json::Value = serde_json::from_str(header).unwrap();
    let base = run(&model().join("scenarios/pin-rw.jsonl"), &[]);
    let rows = |o: &std::process::Output| -> Vec<serde_json::Value> {
        String::from_utf8(o.stdout.clone())
            .unwrap()
            .lines()
            .skip(1)
            .map(|l| serde_json::from_str(l).unwrap())
            .collect()
    };
    let write = |h: &serde_json::Value, tag: &str| {
        let path =
            std::env::temp_dir().join(format!("hbm3-header-{tag}-{}.jsonl", std::process::id()));
        fs::write(&path, format!("{h}\n{body}")).unwrap();
        path
    };
    let object = header.as_object_mut().unwrap();
    object.remove("setup_fs");
    object.remove("hold_fs");
    let path = write(&header, "omitted");
    let omitted = run(&path, &[]);
    assert!(
        omitted.status.success(),
        "{}",
        String::from_utf8_lossy(&omitted.stderr)
    );
    assert_eq!(rows(&omitted), rows(&base));
    header["hold_fs"] = serde_json::json!(20000);
    let path = write(&header, "mismatch");
    let rejected = run(&path, &[]);
    assert!(!rejected.status.success());
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("Table 92"));
}
