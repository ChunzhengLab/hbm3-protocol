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
        "aae25f635926494490cd05d5e46dc27ec7cfe6e8fdf85cbf699f8d111a22e9bf"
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
