//! `run-pin-stack`: a multi-channel pin scenario on one PinStack. Each
//! available channel names its own profile (channels may differ, e.g. in
//! CK); every line is one `PinStackStep` (common pins, per-channel pins,
//! power, ECC/ECS evidence).
use crate::files::emit;
use hbm3_model::{
    act::SOURCE_HASH,
    act_pin_session::ActPinSession,
    config::Config,
    pin_stack::{PinStack, PinStackStep},
    types::{SimDuration, SimTime},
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
    window_source: String,
    until_fs: u64,
}
pub(crate) fn run(scenario: &str) -> Result<(), String> {
    let text = crate::files::read("scenario", scenario)?;
    let mut lines = text.lines();
    let first = lines
        .next()
        .ok_or_else(|| format!("{scenario}: missing pin stack header"))?;
    let header: Header = serde_json::from_str(first).map_err(|e| format!("{scenario}:1: {e}"))?;
    if header.schema != "hbm3-pin-stack-input-0.1" {
        return Err(format!(
            "{scenario}:1: unsupported pin stack scenario schema {}",
            header.schema
        ));
    }
    let mut steps = vec![];
    let mut previous = None;
    for (n, line) in lines.enumerate() {
        let step: PinStackStep =
            serde_json::from_str(line).map_err(|e| format!("{scenario}:{}: {e}", n + 2))?;
        if previous.is_some_and(|t| step.at <= t) || step.at.0 > header.until_fs {
            return Err(format!(
                "{scenario}:{}: steps must increase and stay within until_fs",
                n + 2
            ));
        }
        previous = Some(step.at);
        steps.push((n + 2, step));
    }
    let base = Path::new(scenario).parent().unwrap_or(Path::new("."));
    let mut profiles = String::new();
    let mut sessions = BTreeMap::new();
    for (&channel, path) in &header.channels {
        let raw = fs::read_to_string(base.join(path))
            .map_err(|e| format!("channel {channel} profile {path}: {e}"))?;
        profiles.push_str(&raw);
        let c: Config = serde_json::from_str(&raw)
            .map_err(|e| format!("channel {channel} profile {path}: {e}"))?;
        let ca = c
            .ca_input
            .as_ref()
            .and_then(|ca| ca.at(c.ck_period_fs, c.ck_period_fs))
            .ok_or_else(|| {
                format!("channel {channel} profile {path}: pin input requires ca_input (Table 92 tIS/tIH/tCIPW)")
            })?;
        let session = ActPinSession::with_data_strobes(
            c.validate()
                .map_err(|e| format!("channel {channel} profile {path}: {e}"))?,
            SimDuration(ca.setup),
            SimDuration(ca.hold),
            header.window_source.clone(),
        )?;
        sessions.insert(channel, session);
    }
    let mut stack = PinStack::new(sessions)?;
    let mut out = io::BufWriter::new(io::stdout().lock());
    emit(
        &mut out,
        serde_json::json!({"type":"header","schema":"hbm3-pin-stack-trace-0.1","provenance":crate::provenance::metadata(&profiles,&text),"input_mode":"pin-stack","channels":header.channels,"violation_policy":"StrictStop per channel","continue_policy":"channel_local_fault_isolation: a channel's own failure with no common input awaiting confirmation and no device-level dependency stops only that channel; common inputs then stop the stack; power-off rebuilds","outputs":"observations, WSO, TEMP/CATTRIP changes, faults; per-channel read pins are not traced","source_sha256":SOURCE_HASH,"synthetic":true,"window_source":header.window_source,"until_fs":header.until_fs}),
    )?;
    // Faults already reported, so each appears once (power-off clears them).
    let mut faulted = BTreeMap::new();
    let mut diagnostics = 0;
    let mut last = None;
    let until = SimTime(header.until_fs);
    let outcome = (|| {
        for (number, step) in steps {
            let at = step.at;
            let result = stack.advance(step);
            report(&mut stack, at, &mut out, &mut faulted, &mut diagnostics)?;
            result.map_err(|e| format!("{scenario}:{number}: {e}"))?;
            last = Some(at);
        }
        if last.is_none_or(|at| at < until) {
            let result = stack.advance(PinStackStep {
                at: until,
                ..Default::default()
            });
            report(&mut stack, until, &mut out, &mut faulted, &mut diagnostics)?;
            result?;
        }
        Ok::<(), String>(())
    })();
    emit(
        &mut out,
        serde_json::json!({"type":"end","success":outcome.is_ok(),"stopped":stack.stopped(),"faulted":stack.faulted(),"requested_until":header.until_fs,"error":outcome.as_ref().err()}),
    )?;
    out.flush().map_err(|e| e.to_string())?;
    outcome
}
fn report(
    stack: &mut PinStack,
    at: SimTime,
    out: &mut impl Write,
    faulted: &mut BTreeMap<u8, SimTime>,
    diagnostics: &mut usize,
) -> Result<(), String> {
    for (channel, event) in stack.drain_observations() {
        emit(
            out,
            serde_json::json!({"type":"observation","observed_at":at,"channel":channel,"event":event}),
        )?;
    }
    for (channel, output) in stack.drain_wso() {
        emit(
            out,
            serde_json::json!({"type":"wso","observed_at":at,"channel":channel,"output":output}),
        )?;
    }
    for output in stack.drain_thermal_outputs() {
        emit(
            out,
            serde_json::json!({"type":"thermal","observed_at":at,"output":output}),
        )?;
    }
    for d in &stack.diagnostics()[*diagnostics..] {
        emit(
            out,
            serde_json::json!({"type":"diagnostic","observed_at":at,"diagnostic":d}),
        )?;
    }
    *diagnostics = stack.diagnostics().len();
    faulted.retain(|channel, _| stack.faulted().contains_key(channel));
    for (channel, (when, reason)) in stack.faulted() {
        if faulted.insert(*channel, *when) != Some(*when) {
            emit(
                out,
                serde_json::json!({"type":"fault","observed_at":at,"channel":channel,"at":when,"reason":reason,"wso":stack.wso(*channel)}),
            )?;
        }
    }
    Ok(())
}
