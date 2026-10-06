use crate::pin_run::{Batch, parse};
use hbm3_model::{
    act_pin_session::ActPinSession,
    config::Config,
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::VecDeque,
    fs,
    io::{self, BufRead, Write},
};

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct DriverState {
    remaining: VecDeque<Batch>,
    until: SimTime,
    last: Option<SimTime>,
}
pub fn run(input: &str, profile: &str) -> Result<(), String> {
    let text = fs::read_to_string(input).map_err(|e| e.to_string())?;
    let raw = fs::read_to_string(profile).map_err(|e| e.to_string())?;
    let (header, batches) = parse(&text)?;
    let config: Config = serde_json::from_str(&raw).map_err(|e| e.to_string())?;
    let (setup_fs, hold_fs) = crate::pin_run::ca_window(&header, &config)?;
    let model = ActPinSession::with_data_strobes(
        config.validate()?,
        SimDuration(setup_fs),
        SimDuration(hold_fs),
        header.window_source,
    )?;
    session(
        model,
        DriverState {
            remaining: batches.into(),
            until: SimTime(header.until_fs),
            last: None,
        },
        crate::provenance::metadata(&raw, &text),
    )
}
pub fn restore(header: Value, payload: &[u8], identity: &str) -> Result<(), String> {
    let model = ActPinSession::from_snapshot_bytes(payload, identity)?;
    let driver: DriverState =
        serde_json::from_value(header["driver"].clone()).map_err(|e| e.to_string())?;
    let mut previous = driver.last;
    for batch in &driver.remaining {
        if previous.is_some_and(|at| batch.at <= at) || batch.at > driver.until {
            return Err("invalid checkpoint remaining pin inputs".into());
        }
        previous = Some(batch.at);
    }
    if driver.last.is_some_and(|at| at > driver.until) {
        return Err("invalid checkpoint pin horizon".into());
    }
    session(model, driver, header["provenance"].clone())
}
fn emit(out: &mut impl Write, value: Value) -> Result<(), String> {
    writeln!(out, "{value}").map_err(|e| e.to_string())?;
    out.flush().map_err(|e| e.to_string())
}
fn next(model: &ActPinSession, driver: &DriverState) -> Option<SimTime> {
    if driver.last == Some(driver.until) || model.stopped() {
        return None;
    }
    Some(
        driver
            .remaining
            .front()
            .map(|b| b.at)
            .into_iter()
            .chain(model.next_completion())
            .chain(Some(driver.until))
            .min()
            .unwrap(),
    )
}
fn status(model: &ActPinSession, driver: &DriverState, out: &mut impl Write) -> Result<(), String> {
    emit(
        out,
        json!({"type":"status","external_until":driver.last,
        "confirmed_until":model.confirmed_until(),"next_at":next(model,driver),
        "remaining_batches":driver.remaining.len(),"requested_until":driver.until,
        "finished":driver.last==Some(driver.until),"stopped":model.stopped(),"aerr":model.aerr(),"wso":model.wso(),"pending_ca_reports":model.pending_ca_reports(),"core":model.inspect_core()}),
    )
}
fn session(
    mut model: ActPinSession,
    mut driver: DriverState,
    provenance: Value,
) -> Result<(), String> {
    let mut out = io::stdout().lock();
    emit(
        &mut out,
        json!({"type":"header","schema":"hbm3-pin-step-0.1","input_mode":"pins",
        "provenance":provenance,"ca_parity_realization":model.aerr().map(|_| hbm3_model::ca_parity::TRANSITION_REALIZATION),"step_boundary":"next_external_drive_or_internal_completion_or_horizon",
        "controls":["next","status","save <new-path>","quit"]}),
    )?;
    status(&model, &driver, &mut out)?;
    for line in io::stdin().lock().lines() {
        match line.map_err(|e| e.to_string())?.trim() {
            "next" | "n" => {
                let Some(at) = next(&model, &driver) else {
                    status(&model, &driver, &mut out)?;
                    continue;
                };
                // Equal-time external drives must reach sampling before closing hold.
                let batch = driver
                    .remaining
                    .front()
                    .is_some_and(|b| b.at == at)
                    .then(|| driver.remaining.pop_front().unwrap());
                let result = if let Some(batch) = batch {
                    model.advance_with_power(
                        at,
                        &batch.drives,
                        &batch.ecc_reads,
                        &batch.ecs_cycles,
                        batch.power_stable,
                    )
                } else {
                    model.advance(at, &[])
                };
                driver.last = Some(at);
                for output in model.drain_wso() {
                    emit(
                        &mut out,
                        json!({"type":"wso","observed_at":at,"output":output}),
                    )?;
                }
                for event in model.drain_observations() {
                    emit(
                        &mut out,
                        json!({"type":"observation","observed_at":at,"event":event}),
                    )?;
                }
                for (pc, snapshot) in model.drain_read_pins() {
                    emit(
                        &mut out,
                        json!({"type":"pins","observed_at":at,"pc":pc,"snapshot":snapshot}),
                    )?;
                }
                for report in model.drain_ca_reports() {
                    emit(
                        &mut out,
                        json!({"type":"ca_parity","observed_at":at,"report":report}),
                    )?;
                }
                for output in model.drain_ca_outputs() {
                    emit(
                        &mut out,
                        json!({"type":"ca_pins","observed_at":at,"output":output}),
                    )?;
                }
                status(&model, &driver, &mut out)?;
                if let Err(error) = result {
                    emit(
                        &mut out,
                        json!({"type":"end","reason":"simulation_failed","error":error}),
                    )?;
                    return Err(error);
                }
            }
            "status" | "s" => status(&model, &driver, &mut out)?,
            "quit" | "q" => {
                emit(&mut out, json!({"type":"end","reason":"user_quit"}))?;
                return Ok(());
            }
            control if control.starts_with("save ") => {
                let path = control[5..].trim();
                let result = (|| {
                    let header = json!({"schema":"hbm3-pin-checkpoint-0.1","provenance":provenance,"driver":driver});
                    let identity = serde_json::to_string(&header).map_err(|e| e.to_string())?;
                    let payload = model.snapshot_bytes(&identity)?;
                    crate::checkpoint::write(path, &identity, &payload)
                })();
                emit(
                    &mut out,
                    json!({"type":"checkpoint","path":path,"success":result.is_ok(),"error":result.err()}),
                )?;
            }
            _ => emit(
                &mut out,
                json!({"type":"control_error","error":"expected next, status, save <new-path> or quit"}),
            )?,
        }
    }
    emit(&mut out, json!({"type":"end","reason":"control_eof"}))
}
