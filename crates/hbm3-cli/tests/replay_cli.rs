use serde_json::Value;
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
};
fn model() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
struct Fixture {
    dir: PathBuf,
    input: PathBuf,
    profile: PathBuf,
    trace: PathBuf,
}
impl Fixture {
    fn new(name: &str, pins: bool) -> Self {
        let dir = std::env::temp_dir().join(format!("hbm3-replay-{name}-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let f = Self {
            input: dir.join("input.jsonl"),
            profile: dir.join("profile.json"),
            trace: dir.join("trace.jsonl"),
            dir,
        };
        fs::copy(
            model().join(if pins {
                "scenarios/pin-rw.jsonl"
            } else {
                "scenarios/basic-rw.jsonl"
            }),
            &f.input,
        )
        .unwrap();
        fs::copy(model().join("profiles/synthetic.json"), &f.profile).unwrap();
        f
    }
    fn run(&self, pins: bool) -> Output {
        let mut c = Command::new(env!("CARGO_BIN_EXE_hbm3"));
        c.arg(if pins { "run-pins" } else { "run" })
            .arg(&self.input)
            .arg("--profile")
            .arg(&self.profile);
        if !pins {
            c.args(["--until-fs", "60000000"]);
        }
        let output = c.output().unwrap();
        fs::write(&self.trace, &output.stdout).unwrap();
        output
    }
    fn replay(&self, expected: Option<&Path>) -> Output {
        let mut c = Command::new(env!("CARGO_BIN_EXE_hbm3"));
        c.arg("replay")
            .arg(&self.input)
            .arg("--profile")
            .arg(&self.profile);
        if let Some(path) = expected {
            c.arg("--expect").arg(path);
        }
        c.output().unwrap()
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}
fn verified(output: Output, success: bool) {
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let result: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(result["verified"], true);
    assert_eq!(result["simulation_success"], success);
}
#[test]
fn command_and_raw_pin_replay_match_complete_traces() {
    for pins in [false, true] {
        let f = Fixture::new(if pins { "pins" } else { "command" }, pins);
        let original = f.run(pins);
        assert!(original.status.success());
        verified(f.replay(Some(&f.trace)), true);
        if pins {
            let plain = f.replay(None);
            assert!(plain.status.success());
            assert_eq!(plain.stdout, original.stdout);
        }
    }
}
#[test]
fn reproduced_protocol_failure_is_verified_but_not_reported_as_simulation_success() {
    let f = Fixture::new("failure", false);
    fs::write(&f.input,r#"{"at":0,"commands":[{"id":"read","command":{"Read":{"bank":{"pc":0,"sid":0,"bank":0},"column":0}}}],"writes":[]}"#).unwrap();
    assert!(!f.run(false).status.success());
    verified(f.replay(Some(&f.trace)), false);
    assert!(!f.replay(None).status.success());
}
#[test]
fn changed_profile_input_or_version_is_rejected_before_execution() {
    let f = Fixture::new("provenance", false);
    assert!(f.run(false).status.success());
    for path in [&f.input, &f.profile] {
        let original = fs::read(path).unwrap();
        let mut changed = vec![b' '];
        changed.extend(&original);
        fs::write(path, changed).unwrap();
        let result = f.replay(Some(&f.trace));
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
        assert!(String::from_utf8_lossy(&result.stderr).contains("provenance mismatch"));
        fs::write(path, original).unwrap();
    }
    let trace = fs::read_to_string(&f.trace).unwrap();
    let mut lines: Vec<String> = trace.lines().map(str::to_owned).collect();
    let mut header: Value = serde_json::from_str(&lines[0]).unwrap();
    header["provenance"]["model_version"] = Value::String("different".into());
    lines[0] = serde_json::to_string(&header).unwrap();
    fs::write(&f.trace, format!("{}\n", lines.join("\n"))).unwrap();
    assert!(!f.replay(Some(&f.trace)).status.success());
}
#[test]
fn altered_reordered_truncated_or_extended_trace_is_rejected() {
    let f = Fixture::new("corruption", false);
    assert!(f.run(false).status.success());
    let original = fs::read_to_string(&f.trace).unwrap();
    let lines: Vec<&str> = original.lines().collect();
    let mut reordered = lines.clone();
    reordered.swap(1, 2);
    let mut altered = lines.clone();
    altered[1] = "{}";
    let variants = [
        format!("{}\n", lines[..lines.len() - 1].join("\n")),
        format!("{}\n", reordered.join("\n")),
        format!("{}\n", altered.join("\n")),
        format!("{original}{{}}\n"),
    ];
    for variant in variants {
        fs::write(&f.trace, variant).unwrap();
        let result = f.replay(Some(&f.trace));
        assert!(!result.status.success());
        assert!(String::from_utf8_lossy(&result.stderr).contains("replay mismatch"));
    }
}

#[test]
fn explicit_horizon_reproduces_plain_command_run_and_rejects_conflicting_reference() {
    let f = Fixture::new("horizon", false);
    let original = f.run(false);
    assert!(original.status.success());
    let mut command = Command::new(env!("CARGO_BIN_EXE_hbm3"));
    command
        .arg("replay")
        .arg(&f.input)
        .arg("--profile")
        .arg(&f.profile)
        .args(["--until-fs", "60000000"]);
    let plain = command.output().unwrap();
    assert!(plain.status.success());
    assert_eq!(plain.stdout, original.stdout);
    let verified = command.arg("--expect").arg(&f.trace).output().unwrap();
    assert!(verified.status.success());
    let mismatch = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("replay")
        .arg(&f.input)
        .arg("--profile")
        .arg(&f.profile)
        .arg("--expect")
        .arg(&f.trace)
        .args(["--until-fs", "1"])
        .output()
        .unwrap();
    assert!(!mismatch.status.success());
    assert!(String::from_utf8_lossy(&mismatch.stderr).contains("horizon disagrees"));
    assert!(mismatch.stdout.is_empty());
}

#[test]
fn same_package_version_with_different_build_identity_is_rejected() {
    let f = Fixture::new("build-identity", false);
    assert!(f.run(false).status.success());
    let original = fs::read_to_string(&f.trace).unwrap();
    for field in ["source_sha256", "compiler"] {
        let mut lines: Vec<String> = original.lines().map(str::to_owned).collect();
        let mut header: Value = serde_json::from_str(&lines[0]).unwrap();
        header["provenance"]["build_identity"][field] = Value::String("different-build".into());
        lines[0] = serde_json::to_string(&header).unwrap();
        fs::write(&f.trace, format!("{}\n", lines.join("\n"))).unwrap();
        let result = f.replay(Some(&f.trace));
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
        assert!(String::from_utf8_lossy(&result.stderr).contains("provenance mismatch"));
    }
}

#[test]
fn physical_wsp_mbist_recovery_and_failed_reset_trace_replay_exactly() {
    for fail in [false, true] {
        let f = Fixture::new(
            if fail {
                "wsp-reset-failure"
            } else {
                "wsp-mbist"
            },
            false,
        );
        let mut input =
            fs::read_to_string(model().join("scenarios/wsp-mbist-reset-rw.jsonl")).unwrap();
        if fail {
            // Deassert reset one ns before the Table 134 minimum.
            input = input.replace("\"at\":100000000,", "\"at\":99000000,");
        }
        fs::write(&f.input, input).unwrap();
        fs::copy(model().join("profiles/synthetic-wsp.json"), &f.profile).unwrap();
        let original = Command::new(env!("CARGO_BIN_EXE_hbm3"))
            .arg("run-wsp")
            .arg(&f.input)
            .arg("--profile")
            .arg(&f.profile)
            .output()
            .unwrap();
        assert_eq!(
            original.status.success(),
            !fail,
            "{}",
            String::from_utf8_lossy(&original.stderr)
        );
        fs::write(&f.trace, &original.stdout).unwrap();
        verified(f.replay(Some(&f.trace)), !fail);
        let records: Vec<Value> = String::from_utf8(original.stdout)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        if fail {
            assert!(
                records.last().unwrap()["error"]
                    .as_str()
                    .unwrap()
                    .contains("tWRSTL")
            );
        } else {
            let beats: Vec<_> = records
                .iter()
                .filter(|r| r["event"]["kind"] == "ReadBeatProduced")
                .collect();
            assert_eq!(beats.len(), 8);
            for (i, b) in beats.iter().enumerate() {
                assert_eq!(b["event"]["beat"]["value"], 200 + i);
                assert_eq!(b["event"]["beat"]["known_mask"], u32::MAX);
            }
        }
    }
}

#[test]
fn ecs_shared_facts_and_supply_failure_replay_exactly() {
    for (name, profile, horizon, expected_effects) in [
        ("ecs-rw-log", "synthetic-ecs", "1500000000", 3),
        ("ecs-supply-gap", "synthetic-ecs-coverage", "1000000000", 0),
        ("ecs-ended-window", "synthetic-ecs", "500000000", 3),
    ] {
        let f = Fixture::new(name, false);
        let scenario = if name == "ecs-ended-window" {
            "ecs-rw-log"
        } else {
            name
        };
        fs::copy(
            model().join(format!("scenarios/{scenario}.jsonl")),
            &f.input,
        )
        .unwrap();
        if name == "ecs-ended-window" {
            let late = serde_json::json!({
                "at": 500000000, "commands": [], "writes": [],
                "ecs_cycles": [{
                    "id": "late-result", "trigger": "sre", "started": 495000000,
                    "address": {"channel":0,"pc":0,"sid":0,"bank":0,"row":0,"column":3},
                    "severity": "Ne", "source": "synthetic late vendor result after actual SRX"
                }]
            });
            let mut input = fs::read_to_string(&f.input).unwrap();
            input.push_str(&format!("{late}\n"));
            fs::write(&f.input, input).unwrap();
        }
        fs::copy(model().join(format!("profiles/{profile}.json")), &f.profile).unwrap();
        let original = Command::new(env!("CARGO_BIN_EXE_hbm3"))
            .arg("run")
            .arg(&f.input)
            .arg("--profile")
            .arg(&f.profile)
            .arg("--until-fs")
            .arg(horizon)
            .output()
            .unwrap();
        assert!(
            original.status.success() == (name != "ecs-ended-window"),
            "{}",
            String::from_utf8_lossy(&original.stderr)
        );
        fs::write(&f.trace, &original.stdout).unwrap();
        let records: Vec<Value> = String::from_utf8(original.stdout)
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect();
        assert_eq!(
            records
                .iter()
                .filter(|r| r["kind"] == "EcsEffectConfirmed")
                .count(),
            expected_effects
        );
        assert!(records.iter().any(|r| r["kind"] == "BackgroundStarted"));
        if name == "ecs-supply-gap" {
            assert!(
                records
                    .iter()
                    .filter(|r| r["kind"] == "Diagnostic")
                    .any(|r| {
                        let diagnostic: Value =
                            serde_json::from_str(r["detail"].as_str().unwrap()).unwrap();
                        diagnostic["kind"] == "EcsSupply" && diagnostic["host_action"] == "Continue"
                    })
            );
        } else {
            if name == "ecs-ended-window" {
                assert!(
                    records
                        .iter()
                        .filter(|r| r["kind"] == "Diagnostic")
                        .any(|r| {
                            let diagnostic: Value =
                                serde_json::from_str(r["detail"].as_str().unwrap()).unwrap();
                            diagnostic["causes"]
                                .as_array()
                                .unwrap()
                                .iter()
                                .any(|cause| {
                                    cause["EcsInput"]["id"] == "late-result"
                                        && cause["EcsInput"]["source"]
                                            == "synthetic late vendor result after actual SRX"
                                })
                        })
                );
            }
            let reads: Vec<_> = records
                .iter()
                .filter(|r| r["kind"] == "ReadBeatProduced")
                .collect();
            assert_eq!(reads.len(), 8);
            assert!(
                reads
                    .iter()
                    .enumerate()
                    .all(|(i, r)| r["beat"]["value"] == 200 + i
                        && r["beat"]["known_mask"] == u32::MAX)
            );
        }
        verified(f.replay(Some(&f.trace)), name != "ecs-ended-window");
    }
}
