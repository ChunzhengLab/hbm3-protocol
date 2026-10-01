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
        .map(|line| serde_json::from_str(line).unwrap())
        .collect()
}
#[test]
fn separate_process_restore_needs_no_input_files_and_preserves_remaining_write_read() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let dir = std::env::temp_dir().join(format!("hbm3-checkpoint-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let input = dir.join("input.jsonl");
    let profile = dir.join("profile.json");
    let checkpoint = dir.join("mid write.snapshot");
    fs::copy(root.join("scenarios/basic-rw.jsonl"), &input).unwrap();
    fs::copy(root.join("profiles/synthetic.json"), &profile).unwrap();
    let prefix = "next\n".repeat(6);
    let tail = format!("{}quit\n", "next\n".repeat(40));
    let output = invoke(
        &[
            "step",
            input.to_str().unwrap(),
            "--profile",
            profile.to_str().unwrap(),
        ],
        &format!(
            "{prefix}save {}\nsave {}\n{tail}",
            checkpoint.display(),
            checkpoint.display()
        ),
    );
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let records = rows(&output);
    let saves: Vec<_> = records
        .iter()
        .filter(|r| r["type"] == "checkpoint")
        .collect();
    assert_eq!(saves[0]["success"], true);
    assert_eq!(saves[1]["success"], false);
    fs::remove_file(&input).unwrap();
    fs::remove_file(&profile).unwrap();
    let resumed = invoke(&["resume", checkpoint.to_str().unwrap()], &tail);
    assert!(
        resumed.status.success(),
        "{}",
        String::from_utf8_lossy(&resumed.stderr)
    );
    let resumed = rows(&resumed);
    assert_eq!(resumed[1]["state"]["now"], 16_250_000);
    let save_at = records
        .iter()
        .rposition(|r| r["type"] == "checkpoint")
        .unwrap();
    assert_eq!(&records[save_at + 1..], &resumed[2..]);
    assert_eq!(
        resumed
            .iter()
            .filter(|r| r["event"]["kind"] == "ReadBeatProduced")
            .count(),
        8
    );
    let original = fs::read(&checkpoint).unwrap();
    let mut damaged = original.clone();
    *damaged.last_mut().unwrap() ^= 1;
    fs::write(&checkpoint, damaged).unwrap();
    let failed = invoke(&["resume", checkpoint.to_str().unwrap()], "");
    assert!(!failed.status.success());
    assert!(failed.stdout.is_empty());
    assert!(String::from_utf8_lossy(&failed.stderr).contains("checksum"));
    let newline = original.iter().position(|b| *b == b'\n').unwrap();
    let mut header: Value = serde_json::from_slice(&original[..newline]).unwrap();
    header["provenance"]["build_identity"]["source_sha256"] = Value::String("wrong-build".into());
    let mut modified = serde_json::to_vec(&header).unwrap();
    modified.extend_from_slice(&original[newline..]);
    fs::write(&checkpoint, modified).unwrap();
    let failed = invoke(&["resume", checkpoint.to_str().unwrap()], "");
    assert!(!failed.status.success());
    assert!(String::from_utf8_lossy(&failed.stderr).contains("identity mismatch"));
    fs::remove_dir_all(dir).unwrap();
}
