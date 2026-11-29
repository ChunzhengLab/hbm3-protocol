//! What every subcommand shares: reading its input files with errors that
//! name the file, writing trace lines through a fallible writer (a closed pipe
//! or a full disk is an error, never a panic), and the exit status.
use hbm3_model::config::Config;
use serde::Serialize;
use std::{fmt, fs, io::Write};

/// Why the command failed, and so its exit status: 2 for a command line that
/// does not parse, 1 for everything else (unreadable input, a rejected
/// profile, a stopped simulation).
#[derive(Debug)]
pub enum Failure {
    Usage(String),
    Failed(String),
}

impl Failure {
    pub fn exit_code(&self) -> u8 {
        match self {
            Self::Usage(_) => 2,
            Self::Failed(_) => 1,
        }
    }
}

impl fmt::Display for Failure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Usage(m) | Self::Failed(m) => f.write_str(m),
        }
    }
}

impl From<String> for Failure {
    fn from(message: String) -> Self {
        Self::Failed(message)
    }
}

impl From<&str> for Failure {
    fn from(message: &str) -> Self {
        Self::Failed(message.into())
    }
}

/// The whole text of an input file; `kind` says what the file is for.
pub fn read(kind: &str, path: &str) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{kind} {path}: {e}"))
}

/// A profile's bytes (hashed into the trace header) and its parsed form.
pub fn profile(path: &str) -> Result<(String, Config), String> {
    let raw = read("profile", path)?;
    let config = serde_json::from_str(&raw).map_err(|e| format!("profile {path}: {e}"))?;
    Ok((raw, config))
}

/// One record as one output line (structs keep their field order).
pub fn emit(out: &mut impl Write, value: impl Serialize) -> Result<(), String> {
    serde_json::to_writer(&mut *out, &value).map_err(|e| format!("output: {e}"))?;
    writeln!(out).map_err(|e| format!("output: {e}"))
}

/// A numeric option value, with the option named when it does not parse.
pub fn number(option: &str, value: &str) -> Result<u64, Failure> {
    value
        .parse()
        .map_err(|e| Failure::Usage(format!("{option} {value}: {e}")))
}
