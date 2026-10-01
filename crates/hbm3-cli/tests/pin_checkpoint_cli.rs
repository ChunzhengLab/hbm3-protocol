use serde_json::Value;
use std::{
    fs,
    io::Write,
    path::PathBuf,
    process::{Command, Output, Stdio},
};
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
fn rows(output: &Output) -> Vec<Value> {
    std::str::from_utf8(&output.stdout)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}
fn records(rows: &[Value]) -> Vec<&Value> {
    rows.iter()
        .filter(|r| r["type"] == "observation" || r["type"] == "pins")
        .collect()
}
struct Fixture {
    dir: PathBuf,
    input: PathBuf,
    profile: PathBuf,
}
impl Fixture {
    fn new(name: &str) -> Self {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let dir =
            std::env::temp_dir().join(format!("hbm3-pin-checkpoint-{name}-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let input = dir.join("pins.jsonl");
        let profile = dir.join("profile.json");
        fs::copy(root.join("scenarios/pin-rw.jsonl"), &input).unwrap();
        fs::copy(root.join("profiles/synthetic.json"), &profile).unwrap();
        Self {
            dir,
            input,
            profile,
        }
    }
    fn step(&self, controls: &str) -> Output {
        invoke(
            &[
                "step-pins",
                self.input.to_str().unwrap(),
                "--profile",
                self.profile.to_str().unwrap(),
            ],
            controls,
        )
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}
#[test]
fn raw_pin_step_matches_run_and_checkpoints_resume_partial_act_write_and_read() {
    let f = Fixture::new("success");
    let controls = format!("{}quit\n", "next\n".repeat(1000));
    let baseline = f.step(&controls);
    assert!(
        baseline.status.success(),
        "{}",
        String::from_utf8_lossy(&baseline.stderr)
    );
    let baseline = rows(&baseline);
    let run = invoke(
        &[
            "run-pins",
            f.input.to_str().unwrap(),
            "--profile",
            f.profile.to_str().unwrap(),
        ],
        "",
    );
    assert!(run.status.success());
    assert_eq!(records(&baseline), records(&rows(&run)));
    let last = baseline
        .iter()
        .rev()
        .find(|r| r["type"] == "status")
        .unwrap();
    assert_eq!(last["finished"], true);
    assert_eq!(last["confirmed_until"], 41_000_000);
    let mut saved = Vec::new();
    for target in [1_000_000u64, 17_000_000, 36_000_000] {
        let boundary = baseline
            .iter()
            .position(|r| r["type"] == "status" && r["external_until"].as_u64() == Some(target))
            .unwrap();
        let steps = baseline[..=boundary]
            .iter()
            .filter(|r| r["type"] == "status")
            .count()
            - 1;
        let path = f.dir.join(format!("{target}.snapshot"));
        let initial = f.step(&format!(
            "{}save {}\nquit\n",
            "next\n".repeat(steps),
            path.display()
        ));
        assert!(initial.status.success());
        assert!(
            rows(&initial)
                .iter()
                .any(|r| r["type"] == "checkpoint" && r["success"] == true)
        );
        saved.push((path, boundary, steps));
    }
    fs::remove_file(&f.input).unwrap();
    fs::remove_file(&f.profile).unwrap();
    for (path, boundary, steps) in saved {
        let resumed = invoke(
            &["resume", path.to_str().unwrap()],
            &format!("{}quit\n", "next\n".repeat(1000 - steps)),
        );
        assert!(
            resumed.status.success(),
            "{}",
            String::from_utf8_lossy(&resumed.stderr)
        );
        let resumed = rows(&resumed);
        assert_eq!(resumed[1], baseline[boundary]);
        assert_eq!(resumed[2..], baseline[boundary + 1..]);
        let bytes = fs::read(&path).unwrap();
        let newline = bytes.iter().position(|b| *b == b'\n').unwrap();
        let mut header: Value = serde_json::from_slice(&bytes[..newline]).unwrap();
        header["driver"]["until"] = Value::from(42_000_000);
        let mut changed = serde_json::to_vec(&header).unwrap();
        changed.extend_from_slice(&bytes[newline..]);
        fs::write(&path, changed).unwrap();
        let rejected = invoke(&["resume", path.to_str().unwrap()], "");
        assert!(!rejected.status.success());
        assert!(rejected.stdout.is_empty());
        assert!(String::from_utf8_lossy(&rejected.stderr).contains("identity mismatch"));
    }
}
#[test]
fn missing_strobe_after_restore_fails_at_identical_deadline() {
    let f = Fixture::new("missing");
    let text = fs::read_to_string(&f.input).unwrap();
    let mut batches: Vec<Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    for b in batches.iter_mut().skip(2) {
        b["drives"]
            .as_array_mut()
            .unwrap()
            .retain(|d| !d["pin"].as_str().unwrap().starts_with("WDQS0_"));
    }
    fs::write(
        &f.input,
        batches.iter().map(|b| format!("{b}\n")).collect::<String>(),
    )
    .unwrap();
    let baseline = f.step(&format!("{}quit\n", "next\n".repeat(300)));
    assert!(!baseline.status.success());
    let baseline = rows(&baseline);
    let boundary = baseline
        .iter()
        .position(|r| r["type"] == "status" && r["external_until"] == 1_000_000)
        .unwrap();
    let steps = baseline[..=boundary]
        .iter()
        .filter(|r| r["type"] == "status")
        .count()
        - 1;
    let path = f.dir.join("missing.snapshot");
    let initial = f.step(&format!(
        "{}save {}\nquit\n",
        "next\n".repeat(steps),
        path.display()
    ));
    assert!(initial.status.success());
    let resumed = invoke(
        &["resume", path.to_str().unwrap()],
        &format!("{}quit\n", "next\n".repeat(300 - steps)),
    );
    assert!(!resumed.status.success());
    assert!(String::from_utf8_lossy(&resumed.stderr).contains("missing WDQS"));
    assert_eq!(rows(&resumed)[2..], baseline[boundary + 1..]);
}
