//! How the command line fails: a closed output pipe is an error, not a panic;
//! usage errors and other failures have distinct exit codes; errors name the
//! file and line they come from; each channel fault is reported once.
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn hbm3(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .args(args)
        .current_dir(root())
        .output()
        .expect("run hbm3")
}
fn stderr(output: &std::process::Output) -> String {
    String::from_utf8_lossy(&output.stderr).into_owned()
}
/// A scratch directory removed when the test ends, pass or fail.
struct Scratch(PathBuf);
impl Scratch {
    fn new(tag: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("hbm3-cli-errors-{tag}-{}", std::process::id()));
        fs::create_dir_all(&dir).expect("create scratch directory");
        Self(dir)
    }
    fn file(&self, name: &str, text: &str) -> PathBuf {
        let path = self.0.join(name);
        fs::write(&path, text).expect("write scratch file");
        path
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn a_closed_output_pipe_is_an_error_not_a_panic() {
    let mut child = Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .args([
            "run",
            "scenarios/basic-rw.jsonl",
            "--profile",
            "profiles/synthetic.json",
            "--until-fs",
            "60000000",
        ])
        .current_dir(root())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn hbm3");
    // Close the read end before the trace is written, as `| head -0` would.
    drop(child.stdout.take());
    let output = child.wait_with_output().expect("wait for hbm3");
    assert_eq!(output.status.code(), Some(1), "{}", stderr(&output));
    assert!(!stderr(&output).contains("panicked"), "{}", stderr(&output));
    assert!(stderr(&output).contains("output:"), "{}", stderr(&output));
}

#[test]
fn usage_errors_exit_2_and_other_failures_exit_1() {
    let usage = hbm3(&["run"]);
    assert_eq!(usage.status.code(), Some(2));
    assert!(stderr(&usage).starts_with("usage: hbm3"));

    let option = hbm3(&[
        "run",
        "scenarios/basic-rw.jsonl",
        "--profile",
        "profiles/synthetic.json",
        "--until-fs",
        "soon",
    ]);
    assert_eq!(option.status.code(), Some(2));
    assert!(
        stderr(&option).contains("--until-fs soon"),
        "{}",
        stderr(&option)
    );

    let missing = hbm3(&["validate-profile", "profiles/no-such-profile.json"]);
    assert_eq!(missing.status.code(), Some(1));
    assert!(
        stderr(&missing).starts_with("profile profiles/no-such-profile.json: "),
        "{}",
        stderr(&missing)
    );
}

#[test]
fn input_errors_name_the_file_and_line() {
    let scratch = Scratch::new("lines");
    let base = fs::read_to_string(root().join("scenarios/basic-rw.jsonl")).expect("read scenario");
    let first = base.lines().next().expect("first line");
    // The same timestamp twice: rejected by the model, not by the JSON parser.
    let scenario = scratch.file("twice.jsonl", &format!("{first}\n{first}\n"));
    let profile = root().join("profiles/synthetic.json");
    let output = hbm3(&[
        "run",
        scenario.to_str().expect("UTF-8 path"),
        "--profile",
        profile.to_str().expect("UTF-8 path"),
        "--until-fs",
        "60000000",
    ]);
    assert_eq!(output.status.code(), Some(1));
    let expected = format!("{}:2: ", scenario.display());
    assert!(
        stderr(&output).starts_with(&expected),
        "{}",
        stderr(&output)
    );

    let broken = scratch.file("broken.jsonl", &format!("{first}\nnot json\n"));
    let output = hbm3(&[
        "run",
        broken.to_str().expect("UTF-8 path"),
        "--profile",
        profile.to_str().expect("UTF-8 path"),
    ]);
    let expected = format!("{}:2: ", broken.display());
    assert!(
        stderr(&output).starts_with(&expected),
        "{}",
        stderr(&output)
    );
}

fn pin_stack_trace(scenario: &Path) -> Vec<serde_json::Value> {
    let output = hbm3(&["run-pin-stack", scenario.to_str().expect("UTF-8 path")]);
    String::from_utf8(output.stdout)
        .expect("UTF-8 trace")
        .lines()
        .map(|l| serde_json::from_str(l).expect("JSON trace line"))
        .collect()
}

#[test]
fn each_channel_fault_is_reported_once() {
    let scratch = Scratch::new("faults");
    let text =
        fs::read_to_string(root().join("scenarios/pin-stack-fault.jsonl")).expect("read scenario");
    let profile = root().join("profiles/synthetic.json");
    let profile = profile.to_str().expect("UTF-8 path");
    // Three channels, so one stays healthy and each fault is isolated: channel 0
    // faults at 1 ns and channel 2 at 1.5 ns (unknown pins); channel 1 gets the
    // drives channel 0 gets elsewhere.
    let mut lines: Vec<serde_json::Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).expect("JSON scenario line"))
        .collect();
    lines[0]["channels"] = serde_json::json!({"0": profile, "1": profile, "2": profile});
    for line in &mut lines[1..] {
        let zero = line["channels"]["0"].clone();
        if zero.is_array() && !zero.to_string().contains("NOPE") {
            line["channels"]["1"] = zero;
        }
    }
    let last = lines.pop().expect("last step");
    lines.push(serde_json::json!({"at":1500000,"shared":[],"channels":{"2":[{"pin":"ALSO_NOPE","driver":"Controller","value":"One"}]},"power_stable":false}));
    lines.push(last);
    let text: String = lines.iter().map(|l| format!("{l}\n")).collect();
    let scenario = scratch.file("two-faults.jsonl", &text);
    let trace = pin_stack_trace(&scenario);
    let faults: Vec<u64> = trace
        .iter()
        .filter(|r| r["type"] == "fault")
        .map(|r| r["channel"].as_u64().expect("fault channel"))
        .collect();
    assert_eq!(faults, [0, 2], "{trace:#?}");
}
