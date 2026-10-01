use serde_json::Value;
use std::{
    fs,
    path::PathBuf,
    process::{Command, Output},
};

fn model() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn run(input: &std::path::Path, profile: &std::path::Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_hbm3"))
        .arg("run")
        .arg(input)
        .arg("--profile")
        .arg(profile)
        .args(["--until-fs", "60000000"])
        .output()
        .unwrap()
}
fn rows(output: &Output) -> Vec<Value> {
    std::str::from_utf8(&output.stdout)
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect()
}

#[test]
fn exact_file_hashes_match_independently_computed_fixtures() {
    let input = model().join("scenarios/basic-rw.jsonl");
    let profile = model().join("profiles/synthetic.json");
    let a = run(&input, &profile);
    assert!(a.status.success(), "{}", String::from_utf8_lossy(&a.stderr));
    assert_eq!(a.stdout, run(&input, &profile).stdout);
    let records = rows(&a);
    let p = &records[0]["provenance"];
    // Golden digests computed with Python hashlib, independently of the CLI.
    assert_eq!(
        p["profile_sha256"],
        "d12a73e64cbd638e2a04264291d2da3dd80f63959d741572f1a548cae8d04951"
    );
    assert_eq!(
        p["input_sha256"],
        "a42ed3a48126e0f6e1c55d6f231df3f04550fd002ec43e270d2d72ede1a9ea33"
    );
    assert_eq!(
        p["rule_data_sha256"]["act.json"],
        "ab58094e6af82b99163df501618c63a01556e14cc77804cf86f8a2f9e50b0594"
    );
    assert_eq!(records[0]["requested_until_fs"], 60_000_000);
    assert_eq!(records.last().unwrap()["success"], true);
    assert_eq!(records.last().unwrap()["completed_until_fs"], 60_000_000);
}

#[test]
fn identical_copies_keep_hashes_and_whitespace_changes_are_detected() {
    let dir = std::env::temp_dir().join(format!("hbm3-provenance-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let input = dir.join("input.jsonl");
    let profile = dir.join("profile.json");
    let original_input = model().join("scenarios/basic-rw.jsonl");
    let original_profile = model().join("profiles/synthetic.json");
    fs::copy(&original_input, &input).unwrap();
    fs::copy(&original_profile, &profile).unwrap();
    let original = run(&original_input, &original_profile);
    let copy = run(&input, &profile);
    assert!(copy.status.success());
    assert_eq!(original.stdout, copy.stdout);
    fs::write(
        &profile,
        format!("{}\n", fs::read_to_string(&profile).unwrap()),
    )
    .unwrap();
    let changed_profile = run(&input, &profile);
    assert!(changed_profile.status.success());
    let a = rows(&copy);
    let b = rows(&changed_profile);
    assert_ne!(
        a[0]["provenance"]["profile_sha256"],
        b[0]["provenance"]["profile_sha256"]
    );
    assert_eq!(
        a[0]["provenance"]["input_sha256"],
        b[0]["provenance"]["input_sha256"]
    );
    assert_eq!(a[1..], b[1..]);
    fs::write(&input, format!(" {}", fs::read_to_string(&input).unwrap())).unwrap();
    let changed_input = run(&input, &profile);
    assert!(changed_input.status.success());
    let c = rows(&changed_input);
    assert_ne!(
        b[0]["provenance"]["input_sha256"],
        c[0]["provenance"]["input_sha256"]
    );
    assert_eq!(b[1..], c[1..]);
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn protocol_failure_retains_diagnostics_and_has_failed_footer() {
    let input =
        std::env::temp_dir().join(format!("hbm3-provenance-fail-{}.jsonl", std::process::id()));
    // READ of an idle bank is syntactically valid but violates the protocol.
    fs::write(&input, r#"{"at":0,"commands":[{"id":"read","command":{"Read":{"bank":{"pc":0,"sid":0,"bank":0},"column":0}}}],"writes":[]}"#).unwrap();
    let output = run(&input, &model().join("profiles/synthetic.json"));
    fs::remove_file(input).unwrap();
    assert!(!output.status.success());
    let records = rows(&output);
    assert!(records.iter().any(|r| r["kind"] == "Violation"));
    let end = records.last().unwrap();
    assert_eq!(end["type"], "end");
    assert_eq!(end["success"], false);
    assert!(end["completed_until_fs"].is_null());
    assert!(!end["error"].as_str().unwrap().is_empty());
}
