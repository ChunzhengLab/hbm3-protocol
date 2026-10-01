mod checkpoint;
mod pin_run;
mod pin_step;
mod provenance;
mod replay;
mod step;
use hbm3_model::{
    act::{Catalog, SOURCE_HASH},
    config::Config,
    sim::{Input, Scheduler},
    types::SimTime,
};
use serde::Deserialize;
use std::{env, fs, process};
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Batch {
    at: SimTime,
    events: Vec<Input>,
}
fn run() -> Result<(), String> {
    let args: Vec<_> = env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("resume") if args.len()==2 => {
            checkpoint::resume(&args[1])?;
        }
        Some("step-pins") if args.len()==4 && args[2]=="--profile" => {
            pin_step::run(&args[1], &args[3])?;
        }
        Some("step") if args.len()==4 && args[2]=="--profile" => {
            step::run(&args[1], &args[3])?;
        }
        Some("replay") if args.len()>=4 && args[2]=="--profile" => {
            let mut expected=None;
            let mut until=None;
            for option in args[4..].chunks(2) {
                if option.len()!=2 { return Err("missing replay option value".into()); }
                match option[0].as_str() {
                    "--expect" if expected.is_none()=>expected=Some(option[1].as_str()),
                    "--until-fs" if until.is_none()=>until=Some(option[1].parse::<u64>().map_err(|e|e.to_string())?),
                    _=>return Err("unknown or duplicate replay option".into()),
                }
            }
            replay::run(&args[1], &args[3], expected, until)?;
        }
        Some("run-pins") if (args.len()==4 || (args.len()==6 && args[4]=="--vcd")) && args[2]=="--profile" => {
            pin_run::run(&args[1],&args[3],args.get(5).map(String::as_str))?;
        }
        Some("run") if (args.len()==4 || (args.len()==6 && args[4]=="--until-fs")) && args[2]=="--profile"=>{
            let raw=fs::read_to_string(&args[3]).map_err(|e|e.to_string())?;
            let config:Config=serde_json::from_str(&raw).map_err(|e|e.to_string())?;
            let refresh_checked=config.refresh_accounting.is_some();
            let startup=config.startup;
            let violation_policy=config.violation_policy;
            let transfer_failure_policy=config.transfer_failure_policy;
            if refresh_checked && args.len()!=6{return Err("refresh accounting requires explicit --until-fs simulation horizon".into());}
            let until=if args.len()==6{args[5].parse::<u64>().map_err(|e|e.to_string())?}else{u64::MAX};
            let mut model=hbm3_model::device::Simulator::new(config.validate()?);
            let text=fs::read_to_string(&args[1]).map_err(|e|e.to_string())?;
            for (n,line) in text.lines().enumerate() {
                let batch:hbm3_model::device::InputBatch=serde_json::from_str(line).map_err(|e|format!("line {}: {e}",n+1))?;
                model.enqueue_batch(batch)?;
            }
            println!("{}",serde_json::json!({"type":"header","schema":"hbm3-command-0.4","provenance":provenance::metadata(&raw,&text),"input_mode":"command","ca_parity_checked":false,"requested_until_fs":until,"violation_policy":violation_policy,"transfer_failure_policy":transfer_failure_policy,"startup":startup,"synthetic":true,"data_timing":"ideal_logical_beats","refresh_compliance":if refresh_checked{"fixed_epoch_bank_accounting"}else{"not_checked"},"source_sha256":SOURCE_HASH}));
            let outcome=model.run_until(SimTime(until));
            for event in model.drain_observations(){println!("{}",serde_json::to_string(&event).map_err(|e|e.to_string())?);}
            println!("{}",serde_json::json!({"type":"end","success":outcome.is_ok(),"requested_until_fs":until,"completed_until_fs":if outcome.is_ok(){Some(until)}else{None},"error":outcome.as_ref().err()}));
            outcome?;
        }
        Some("validate-profile") if args.len()==2=>{
            let raw=fs::read_to_string(&args[1]).map_err(|e|e.to_string())?;
            let config:Config=serde_json::from_str(&raw).map_err(|e|e.to_string())?;
            let checked=config.validate()?;
            println!("{}",serde_json::json!({"valid":true,"kind":checked.raw().kind,"density_code":checked.raw().density_code,"refresh_compliance":"not_checked","initialization":checked.raw().startup,"device_timing_validated":false}));
        }
        Some("act") if args.len()==4=>{
            let c=Catalog::embedded()?;
            println!("{}",serde_json::json!({"density_code":args[1],"phase":args[2],"pin":args[3],"value":c.lookup(&args[1],&args[2],&args[3])?,"source_sha256":SOURCE_HASH}));
        }
        Some("profiles") if args.len()==1=>println!("{}",serde_json::to_string_pretty(&Catalog::embedded()?.profiles).map_err(|e|e.to_string())?),
        Some("schedule") if args.len()==2=>{
            let text=fs::read_to_string(&args[1]).map_err(|e|e.to_string())?;
            let mut scheduler=Scheduler::default();
            for (n,line) in text.lines().enumerate() {
                let b:Batch=serde_json::from_str(line).map_err(|e|format!("line {}: {e}",n+1))?;
                scheduler.enqueue_batch(b.at,b.events)?;
            }
            println!("{}",serde_json::json!({"schema":"hbm3-scheduler-0.1","synthetic":true,"unit":"fs","protocol_checked":false}));
            for observation in scheduler.run_until(SimTime(u64::MAX))? {
                println!("{}",serde_json::to_string(&observation).map_err(|e|e.to_string())?);
            }
        }
        _=>return Err("usage: hbm3 step-pins <pins.jsonl> --profile <profile.json> | resume <checkpoint> | step <inputs.jsonl> --profile <profile.json> | replay <inputs.jsonl> --profile <profile.json> [--expect <trace.jsonl>] [--until-fs <fs>] | run-pins <pins.jsonl> --profile <profile.json> [--vcd <output.vcd>] | run <scenario.jsonl> --profile <profile.json> | validate-profile <profile.json> | profiles | act <density-code> <rise1|fall1|rise2> <R0..R9> | schedule <synthetic.jsonl>".into())
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        process::exit(1);
    }
}
