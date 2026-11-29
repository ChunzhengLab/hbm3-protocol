use hbm3_model::device::{InputBatch, Simulator};
use serde_json::json;
use std::io::{self, BufRead, Write};

pub fn run(input: &str, profile: &str) -> Result<(), String> {
    let text = crate::files::read("input", input)?;
    let (raw, config) = crate::files::profile(profile)?;
    let mut model = Simulator::new(
        config
            .validate()
            .map_err(|e| format!("profile {profile}: {e}"))?,
    );
    for (n, line) in text.lines().enumerate() {
        let batch: InputBatch =
            serde_json::from_str(line).map_err(|e| format!("{input}:{}: {e}", n + 1))?;
        model
            .enqueue_batch(batch)
            .map_err(|e| format!("{input}:{}: {e}", n + 1))?;
    }
    session(model, crate::provenance::metadata(&raw, &text))
}
pub fn session(mut model: Simulator, provenance: serde_json::Value) -> Result<(), String> {
    let mut out = io::stdout().lock();
    writeln!(
        out,
        "{}",
        json!({"type":"header", "schema":"hbm3-step-0.1",
        "input_mode":"command", "step_boundary":"all_events_at_next_physical_timestamp",
        "provenance":provenance,
        "controls":["next", "status", "save <new-path>", "quit"], "unlisted_banks":"Idle"})
    )
    .map_err(|e| e.to_string())?;
    status(&model, &mut out)?;
    for line in io::stdin().lock().lines() {
        match line.map_err(|e| e.to_string())?.trim() {
            "next" | "n" => {
                let result = model.step();
                for event in model.drain_observations() {
                    writeln!(out, "{}", json!({"type":"observation","event":event}))
                        .map_err(|e| e.to_string())?;
                }
                status(&model, &mut out)?;
                if let Err(error) = result {
                    writeln!(
                        out,
                        "{}",
                        json!({"type":"end","reason":"simulation_failed","error":error})
                    )
                    .map_err(|e| e.to_string())?;
                    out.flush().map_err(|e| e.to_string())?;
                    return Err(error);
                }
            }
            "status" | "s" => status(&model, &mut out)?,
            control if control.starts_with("save ") => {
                let path = control[5..].trim();
                let result = crate::checkpoint::save(path, &model, &provenance);
                writeln!(out,"{}",json!({"type":"checkpoint","path":path,"success":result.is_ok(),"error":result.err()})).map_err(|e|e.to_string())?;
                out.flush().map_err(|e| e.to_string())?;
            }
            "quit" | "q" => {
                writeln!(out, "{}", json!({"type":"end","reason":"user_quit"}))
                    .map_err(|e| e.to_string())?;
                return Ok(());
            }
            _ => {
                writeln!(
                    out,
                    "{}",
                    json!({"type":"control_error","error":"expected next, status, save <new-path> or quit"})
                )
                .map_err(|e| e.to_string())?;
                out.flush().map_err(|e| e.to_string())?;
            }
        }
    }
    writeln!(out, "{}", json!({"type":"end","reason":"control_eof"})).map_err(|e| e.to_string())?;
    Ok(())
}
fn status(model: &Simulator, out: &mut impl Write) -> Result<(), String> {
    writeln!(out, "{}", json!({"type":"status","state":model.inspect()}))
        .map_err(|e| e.to_string())?;
    out.flush().map_err(|e| e.to_string())
}
