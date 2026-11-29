//! Replay external input, optionally verifying a complete reference trace byte for byte.
use crate::provenance;
use hbm3_model::act::SOURCE_HASH;
use serde_json::{Value, json};
use std::{
    fs::File,
    io::{self, BufRead, BufReader, Seek, Write},
    process::{Command, Stdio},
};

pub fn run(
    input: &str,
    profile: &str,
    expected: Option<&str>,
    requested_until: Option<u64>,
) -> Result<(), String> {
    let input_text = crate::files::read("input", input)?;
    let profile_text = crate::files::read("profile", profile)?;
    let first: Value = serde_json::from_str(input_text.lines().next().ok_or("empty replay input")?)
        .map_err(|e| format!("invalid replay input header: {e}"))?;
    let pins = first.get("schema").is_some();
    let wsp = first["schema"] == "hbm3-wsp-input-0.1";
    if pins && !wsp && first["schema"] != "hbm3-pin-input-0.1" {
        return Err("unsupported replay input schema".into());
    }
    let mut reference = expected
        .map(|path| {
            File::open(path)
                .map(BufReader::new)
                .map_err(|e| format!("reference trace {path}: {e}"))
        })
        .transpose()?;
    if pins && requested_until.is_some_and(|t| first["until_fs"].as_u64() != Some(t)) {
        return Err("replay horizon disagrees with pin input header".into());
    }
    let mut until = if pins { None } else { requested_until };
    if let Some(reference) = &mut reference {
        let mut line = String::new();
        reference.read_line(&mut line).map_err(|e| e.to_string())?;
        let header: Value = serde_json::from_str(&line)
            .map_err(|e| format!("invalid reference trace header: {e}"))?;
        let schema = if wsp {
            "hbm3-wsp-trace-0.2"
        } else if pins {
            "hbm3-pin-trace-0.21"
        } else {
            "hbm3-command-0.5"
        };
        if header["type"] != "header" || header["schema"] != schema {
            return Err("incompatible reference trace schema/input mode".into());
        }
        if header["source_sha256"] != SOURCE_HASH {
            return Err("reference standard source hash mismatch".into());
        }
        let current = provenance::metadata(&profile_text, &input_text);
        if header["provenance"] != current {
            // Name what differs: a rebuilt binary (source, rustc, profile)
            // changes build_identity although every input hash still matches.
            let differ: Vec<&str> = current
                .as_object()
                .into_iter()
                .flatten()
                .filter(|(key, value)| header["provenance"][key.as_str()] != **value)
                .map(|(key, _)| key.as_str())
                .collect();
            return Err(format!(
                "reference provenance mismatch in {}",
                if differ.is_empty() {
                    "extra reference fields".to_string()
                } else {
                    differ.join(", ")
                }
            ));
        }
        if !pins {
            until = Some(
                header["requested_until_fs"]
                    .as_u64()
                    .ok_or("reference missing command simulation horizon")?,
            );
        }
        if !pins && requested_until.is_some_and(|t| Some(t) != until) {
            return Err("replay horizon disagrees with reference trace".into());
        }
        reference.rewind().map_err(|e| e.to_string())?;
    }

    // Invoke this very executable, preserving the normal run paths and their validations.
    // stderr is inherited to avoid a full pipe deadlocking a long failed run.
    let mut command = Command::new(std::env::current_exe().map_err(|e| e.to_string())?);
    command
        .arg(if wsp {
            "run-wsp"
        } else if pins {
            "run-pins"
        } else {
            "run"
        })
        .arg(input)
        .arg("--profile")
        .arg(profile);
    if let Some(until) = until {
        command.arg("--until-fs").arg(until.to_string());
    }
    let mut child = command
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()
        .map_err(|e| e.to_string())?;
    let mut actual = BufReader::new(child.stdout.take().ok_or("missing replay stdout")?);
    let result = (|| {
        if let Some(reference) = &mut reference {
            let mut actual_line = Vec::new();
            let mut expected_line = Vec::new();
            let mut records = 0u64;
            let mut footer_success = None;
            loop {
                actual_line.clear();
                expected_line.clear();
                let a = actual
                    .read_until(b'\n', &mut actual_line)
                    .map_err(|e| e.to_string())?;
                let b = reference
                    .read_until(b'\n', &mut expected_line)
                    .map_err(|e| e.to_string())?;
                if a == 0 && b == 0 {
                    break;
                }
                records += 1;
                if actual_line != expected_line {
                    return Err(format!(
                        "replay mismatch at trace line {records} (missing, modified or extra record)"
                    ));
                }
                let record: Value = serde_json::from_slice(&actual_line)
                    .map_err(|e| format!("invalid trace line {records}: {e}"))?;
                if footer_success.is_some() {
                    return Err("records after simulation end".into());
                }
                if record["type"] == "end" {
                    footer_success = Some(record["success"].as_bool().ok_or("invalid end record")?);
                }
            }
            Ok(Some((
                records,
                footer_success.ok_or("reference or replay missing end record")?,
            )))
        } else {
            io::copy(&mut actual, &mut io::stdout().lock()).map_err(|e| e.to_string())?;
            Ok(None)
        }
    })();
    if result.is_err() {
        let _ = child.kill();
    }
    let status = child.wait().map_err(|e| e.to_string())?;
    match result? {
        Some((records, simulation_success)) => {
            if status.code() != Some(if simulation_success { 0 } else { 1 }) {
                return Err("replay process status disagrees with simulation footer".into());
            }
            writeln!(
                io::stdout().lock(),
                "{}",
                json!({
                    "schema":"hbm3-replay-result-0.1", "verified":true,
                    "comparison":"exact_trace_bytes", "records":records,
                    "simulation_success":simulation_success
                })
            )
            .map_err(|e| e.to_string())?;
            Ok(())
        }
        None if status.success() => Ok(()),
        None => Err("replayed simulation failed".into()),
    }
}
