//! `run-stack`: a command-level multi-channel scenario on one Stack. Each
//! available channel names its own profile; every later line is either a
//! `StackBatch` (stack-wide inputs plus per-channel `InputBatch`es) or vendor
//! repair evidence for one channel, delivered once the stack has run to its
//! time.
use crate::files::emit;
use hbm3_model::{
    act::SOURCE_HASH,
    config::Config,
    pin_stack::RepairEvidence,
    stack::{Stack, StackBatch},
    types::SimTime,
};
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    fs,
    io::{self, Write},
    path::Path,
};
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Header {
    schema: String,
    /// Available channel (a = 0 .. p = 15) -> profile path, relative to the
    /// scenario file.
    channels: BTreeMap<u8, String>,
    until_fs: u64,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EvidenceLine {
    at: SimTime,
    channel: u8,
    evidence: RepairEvidence,
}
enum Line {
    Evidence(EvidenceLine),
    Batch(StackBatch),
}
impl Line {
    fn at(&self) -> SimTime {
        match self {
            Line::Evidence(e) => e.at,
            Line::Batch(b) => b.at,
        }
    }
}
pub(crate) fn run(scenario: &str) -> Result<(), String> {
    let text = crate::files::read("scenario", scenario)?;
    let mut lines = text.lines();
    let first = lines
        .next()
        .ok_or_else(|| format!("{scenario}: missing stack header"))?;
    let header: Header = serde_json::from_str(first).map_err(|e| format!("{scenario}:1: {e}"))?;
    if header.schema != "hbm3-stack-input-0.1" {
        return Err(format!(
            "{scenario}:1: unsupported stack scenario schema {}",
            header.schema
        ));
    }
    let mut inputs = vec![];
    let mut previous = None;
    for (n, raw) in lines.enumerate() {
        // A line with `evidence` is repair evidence; any other is a batch.
        let at_line = |e: &dyn std::fmt::Display| format!("{scenario}:{}: {e}", n + 2);
        let value: serde_json::Value = serde_json::from_str(raw).map_err(|e| at_line(&e))?;
        let line = if value.get("evidence").is_some() {
            Line::Evidence(serde_json::from_value(value).map_err(|e| at_line(&e))?)
        } else {
            Line::Batch(serde_json::from_value(value).map_err(|e| at_line(&e))?)
        };
        if previous.is_some_and(|t| line.at() <= t) || line.at().0 > header.until_fs {
            return Err(at_line(&"lines must increase and stay within until_fs"));
        }
        previous = Some(line.at());
        inputs.push((n + 2, line));
    }
    let base = Path::new(scenario).parent().unwrap_or(Path::new("."));
    let mut profiles = String::new();
    let mut configs = BTreeMap::new();
    let mut policies = BTreeMap::new();
    for (&channel, path) in &header.channels {
        let raw = fs::read_to_string(base.join(path))
            .map_err(|e| format!("channel {channel} profile {path}: {e}"))?;
        profiles.push_str(&raw);
        let c: Config = serde_json::from_str(&raw)
            .map_err(|e| format!("channel {channel} profile {path}: {e}"))?;
        policies.insert(
            channel,
            serde_json::json!({"violation_policy":c.violation_policy,"transfer_failure_policy":c.transfer_failure_policy,"startup":c.startup}),
        );
        configs.insert(channel, c);
    }
    let mut stack = Stack::new(configs)?;
    let mut out = io::BufWriter::new(io::stdout().lock());
    emit(
        &mut out,
        serde_json::json!({"type":"header","schema":"hbm3-stack-trace-0.1","provenance":crate::provenance::metadata(&profiles,&text),"input_mode":"stack","channels":header.channels,"channel_policies":policies,"continue_policy":"a failed step stops the whole stack (device-wide steps are withdrawn everywhere)","outputs":"observations, WSO, TEMP/CATTRIP changes, stack facts and diagnostics","data_timing":"ideal_logical_beats","source_sha256":SOURCE_HASH,"synthetic":true,"until_fs":header.until_fs}),
    )?;
    let mut facts = 0;
    let mut diagnostics = 0;
    let channels: Vec<u8> = header.channels.keys().copied().collect();
    let mut wso: BTreeMap<u8, hbm3_model::pins::Logic> = BTreeMap::new();
    let outcome = (|| {
        for (number, line) in inputs {
            let at_line = |e: String| format!("{scenario}:{number}: {e}");
            match line {
                Line::Batch(batch) => stack.enqueue(batch).map_err(at_line)?,
                Line::Evidence(e) => {
                    let result = stack.run_until(e.at).and_then(|()| match e.evidence {
                        RepairEvidence::SelfRepair(o) => {
                            stack.declare_self_repair_outcome(e.channel, o)
                        }
                        RepairEvidence::Fuse(f) => stack.declare_fuse_outcome(e.channel, f),
                    });
                    report(
                        &mut stack,
                        e.at,
                        &channels,
                        &mut wso,
                        &mut out,
                        &mut facts,
                        &mut diagnostics,
                    )?;
                    result.map_err(at_line)?;
                }
            }
        }
        let until = SimTime(header.until_fs);
        let result = stack.run_until(until);
        report(
            &mut stack,
            until,
            &channels,
            &mut wso,
            &mut out,
            &mut facts,
            &mut diagnostics,
        )?;
        result
    })();
    emit(
        &mut out,
        serde_json::json!({"type":"end","success":outcome.is_ok(),"stopped":stack.stopped(),"requested_until":header.until_fs,"error":outcome.as_ref().err()}),
    )?;
    out.flush().map_err(|e| e.to_string())?;
    outcome
}
fn report(
    stack: &mut Stack,
    at: SimTime,
    channels: &[u8],
    wso: &mut BTreeMap<u8, hbm3_model::pins::Logic>,
    out: &mut impl Write,
    facts: &mut usize,
    diagnostics: &mut usize,
) -> Result<(), String> {
    for (channel, event) in stack.drain_observations() {
        emit(
            out,
            serde_json::json!({"type":"observation","observed_at":at,"channel":channel,"event":event}),
        )?;
    }
    for output in stack.drain_thermal_outputs() {
        emit(
            out,
            serde_json::json!({"type":"thermal","observed_at":at,"output":output}),
        )?;
    }
    for fact in &stack.facts()[*facts..] {
        emit(
            out,
            serde_json::json!({"type":"stack_fact","observed_at":at,"fact":fact}),
        )?;
    }
    *facts = stack.facts().len();
    for d in &stack.diagnostics()[*diagnostics..] {
        emit(
            out,
            serde_json::json!({"type":"diagnostic","observed_at":at,"diagnostic":d}),
        )?;
    }
    *diagnostics = stack.diagnostics().len();
    for &channel in channels {
        let level = stack.wso(channel);
        if wso.insert(channel, level) != Some(level) {
            emit(
                out,
                serde_json::json!({"type":"wso","observed_at":at,"channel":channel,"level":level}),
            )?;
        }
    }
    Ok(())
}
