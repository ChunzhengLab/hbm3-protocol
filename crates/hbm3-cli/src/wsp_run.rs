//! Physical wrapper input plus logical mission input; one simulator and one clock domain per input.
use hbm3_model::{
    act::SOURCE_HASH, config::Config, device::InputBatch, pins::PinDrive, types::SimTime,
    wsp::WspPinSession,
};
use serde::Deserialize;
use serde_json::json;
use std::{
    fs,
    io::{self, Write},
};
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Header {
    schema: String,
    until_fs: u64,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Batch {
    at: SimTime,
    #[serde(default)]
    drives: Vec<PinDrive>,
    #[serde(default)]
    mission: Option<InputBatch>,
}
fn emit(out: &mut impl Write, value: serde_json::Value) -> Result<(), String> {
    serde_json::to_writer(&mut *out, &value).map_err(|e| e.to_string())?;
    writeln!(out).map_err(|e| e.to_string())
}
fn advance(
    model: &mut WspPinSession,
    at: SimTime,
    drives: &[PinDrive],
    out: &mut impl Write,
) -> Result<(), String> {
    let result = model.advance(at, drives);
    for event in model.drain_observations() {
        emit(
            out,
            json!({"type":"observation","observed_at":at,"event":event}),
        )?;
    }
    for output in model.drain_outputs() {
        emit(out, json!({"type":"wso","observed_at":at,"output":output}))?;
    }
    result
}
pub fn run(scenario: &str, profile: &str) -> Result<(), String> {
    let text = fs::read_to_string(scenario).map_err(|e| e.to_string())?;
    let mut lines = text.lines();
    let header: Header = serde_json::from_str(lines.next().ok_or("missing WSP input header")?)
        .map_err(|e| e.to_string())?;
    if header.schema != "hbm3-wsp-input-0.1" {
        return Err("unsupported WSP input schema".into());
    }
    let batches: Vec<Batch> = lines
        .enumerate()
        .map(|(n, l)| serde_json::from_str(l).map_err(|e| format!("line {}: {e}", n + 2)))
        .collect::<Result<_, _>>()?;
    if batches.windows(2).any(|b| b[0].at >= b[1].at)
        || batches.last().is_some_and(|b| b.at.0 > header.until_fs)
        || batches
            .iter()
            .any(|b| b.mission.as_ref().is_some_and(|m| m.at != b.at))
    {
        return Err(
            "WSP batches must increase, fit the horizon and share their mission timestamp".into(),
        );
    }
    let raw = fs::read_to_string(profile).map_err(|e| e.to_string())?;
    let c: Config = serde_json::from_str(&raw).map_err(|e| e.to_string())?;
    let mut model = WspPinSession::new(c.validate()?)?;
    let mut out = io::BufWriter::new(io::stdout().lock());
    emit(
        &mut out,
        json!({"type":"header","schema":"hbm3-wsp-trace-0.1","provenance":crate::provenance::metadata(&raw,&text),"source_sha256":SOURCE_HASH,"input_mode":"WSP_pins_and_logical_mission","wsp_scope":"single_channel; sourced_common_port_AC; reset_WIR_WDR_WSO; instruction_specific_checks_when_supported; mission_CA_DWORD_pins_and_vendor_MBIST_engine_not_checked","serial_sampling":"control_fault_stops; shifted_serial_fault_becomes_X","clock_contract":"declared_nominal_WRCK_period; minimum_pulses; three_initialization_periods; analog_and_variable_frequency_waveforms_not_certified","until_fs":header.until_fs}),
    )?;
    let result = (|| {
        for batch in batches {
            while let Some(at) = model.next_completion().filter(|at| *at < batch.at) {
                advance(&mut model, at, &[], &mut out)?;
            }
            if let Some(mission) = batch.mission {
                model.enqueue_batch(mission)?;
            }
            advance(&mut model, batch.at, &batch.drives, &mut out)?;
        }
        while let Some(at) = model.next_completion().filter(|at| at.0 <= header.until_fs) {
            advance(&mut model, at, &[], &mut out)?;
        }
        // Close the requested horizon unless it was already the last drive/deadline.
        if model
            .external_frontier()
            .is_none_or(|at| at.0 < header.until_fs)
        {
            advance(&mut model, SimTime(header.until_fs), &[], &mut out)?;
        }
        Ok::<(), String>(())
    })();
    emit(
        &mut out,
        json!({"type":"end","success":result.is_ok(),"error":result.as_ref().err(),"requested_until":header.until_fs,"confirmed_until":model.inspect_core().closed_through}),
    )?;
    out.flush().map_err(|e| e.to_string())?;
    result
}
