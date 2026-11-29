// Production code only: no unwrap, no lossy integer casts, and all output goes
// through fallible writers (println! panics on a closed pipe).
#![warn(
    clippy::unwrap_used,
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::print_stdout
)]
mod checkpoint;
mod files;
mod pin_run;
mod pin_stack_run;
mod pin_step;
mod provenance;
mod replay;
mod run;
mod stack_run;
mod step;
mod wsp_run;
use files::{Failure, emit};
use hbm3_model::{
    act::{Catalog, SOURCE_HASH},
    sim::{Input, Scheduler},
    types::SimTime,
};
use serde::Deserialize;
use std::{
    env,
    io::{self, Write},
    process::ExitCode,
};
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Batch {
    at: SimTime,
    events: Vec<Input>,
}
const USAGE: &str = "usage: hbm3 run-wsp <wsp.jsonl> --profile <profile.json> | step-pins <pins.jsonl> --profile <profile.json> | resume <checkpoint> | step <inputs.jsonl> --profile <profile.json> | replay <inputs.jsonl> --profile <profile.json> [--expect <trace.jsonl>] [--until-fs <fs>] | run-pins <pins.jsonl> --profile <profile.json> [--vcd <output.vcd>] | run-pin-stack <stack.jsonl> | run-stack <stack.jsonl> | run <scenario.jsonl> --profile <profile.json> [--until-fs <fs>] | validate-profile <profile.json> | profiles | act <density-code> <rise1|fall1|rise2> <R0..R9> | schedule <synthetic.jsonl>";
fn run() -> Result<(), Failure> {
    let args: Vec<_> = env::args().skip(1).collect();
    let mut out = io::BufWriter::new(io::stdout().lock());
    match args.first().map(String::as_str) {
        Some("resume") if args.len() == 2 => checkpoint::resume(&args[1])?,
        Some("step-pins") if args.len() == 4 && args[2] == "--profile" => {
            pin_step::run(&args[1], &args[3])?;
        }
        Some("step") if args.len() == 4 && args[2] == "--profile" => step::run(&args[1], &args[3])?,
        Some("replay") if args.len() >= 4 && args[2] == "--profile" => {
            let mut expected = None;
            let mut until = None;
            for option in args[4..].chunks(2) {
                let [name, value] = option else {
                    return Err(Failure::Usage(format!(
                        "replay option {} needs a value",
                        option[0]
                    )));
                };
                match name.as_str() {
                    "--expect" if expected.is_none() => expected = Some(value.as_str()),
                    "--until-fs" if until.is_none() => until = Some(files::number(name, value)?),
                    _ => {
                        return Err(Failure::Usage(format!(
                            "unknown or duplicate replay option {name}"
                        )));
                    }
                }
            }
            replay::run(&args[1], &args[3], expected, until)?;
        }
        Some("run-wsp") if args.len() == 4 && args[2] == "--profile" => {
            wsp_run::run(&args[1], &args[3])?;
        }
        Some("run-pin-stack") if args.len() == 2 => pin_stack_run::run(&args[1])?,
        Some("run-stack") if args.len() == 2 => stack_run::run(&args[1])?,
        Some("run-pins")
            if (args.len() == 4 || (args.len() == 6 && args[4] == "--vcd"))
                && args[2] == "--profile" =>
        {
            pin_run::run(&args[1], &args[3], args.get(5).map(String::as_str))?;
        }
        Some("run")
            if (args.len() == 4 || (args.len() == 6 && args[4] == "--until-fs"))
                && args[2] == "--profile" =>
        {
            let until = args
                .get(5)
                .map(|v| files::number("--until-fs", v))
                .transpose()?;
            run::run(&args[1], &args[3], until)?;
        }
        Some("validate-profile") if args.len() == 2 => {
            let (_, config) = files::profile(&args[1])?;
            let checked = config
                .validate()
                .map_err(|e| format!("profile {}: {e}", args[1]))?;
            emit(
                &mut out,
                serde_json::json!({"valid":true,"kind":checked.raw().kind,"density_code":checked.raw().density_code,"refresh_compliance":"not_checked","initialization":checked.raw().startup,"device_timing_validated":false}),
            )?;
        }
        Some("act") if args.len() == 4 => {
            let c = Catalog::embedded()?;
            emit(
                &mut out,
                serde_json::json!({"density_code":args[1],"phase":args[2],"pin":args[3],"value":c.lookup(&args[1],&args[2],&args[3])?,"source_sha256":SOURCE_HASH}),
            )?;
        }
        Some("profiles") if args.len() == 1 => {
            let text = serde_json::to_string_pretty(&Catalog::embedded()?.profiles)
                .map_err(|e| e.to_string())?;
            writeln!(out, "{text}").map_err(|e| format!("output: {e}"))?;
        }
        Some("schedule") if args.len() == 2 => {
            let text = files::read("scenario", &args[1])?;
            let mut scheduler = Scheduler::default();
            for (n, line) in text.lines().enumerate() {
                let b: Batch = serde_json::from_str(line)
                    .map_err(|e| format!("{}:{}: {e}", args[1], n + 1))?;
                scheduler
                    .enqueue_batch(b.at, b.events)
                    .map_err(|e| format!("{}:{}: {e}", args[1], n + 1))?;
            }
            emit(
                &mut out,
                serde_json::json!({"schema":"hbm3-scheduler-0.1","synthetic":true,"unit":"fs","protocol_checked":false}),
            )?;
            for observation in scheduler.run_until(SimTime(u64::MAX))? {
                emit(&mut out, &observation)?;
            }
        }
        _ => return Err(Failure::Usage(USAGE.into())),
    }
    out.flush().map_err(|e| format!("output: {e}"))?;
    Ok(())
}
fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(failure) => {
            eprintln!("{failure}");
            ExitCode::from(failure.exit_code())
        }
    }
}
