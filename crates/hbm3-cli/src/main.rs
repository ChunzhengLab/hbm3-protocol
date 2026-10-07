mod checkpoint;
mod pin_run;
mod pin_stack_run;
mod pin_step;
mod provenance;
mod replay;
mod stack_run;
mod step;
mod wsp_run;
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
        Some("run-wsp") if args.len()==4 && args[2]=="--profile" => {wsp_run::run(&args[1],&args[3])?;}
        Some("run-pin-stack") if args.len()==2 => {pin_stack_run::run(&args[1])?;}
        Some("run-stack") if args.len()==2 => {stack_run::run(&args[1])?;}
        Some("run-pins") if (args.len()==4 || (args.len()==6 && args[4]=="--vcd")) && args[2]=="--profile" => {
            pin_run::run(&args[1],&args[3],args.get(5).map(String::as_str))?;
        }
        Some("run") if (args.len()==4 || (args.len()==6 && args[4]=="--until-fs")) && args[2]=="--profile"=>{
            let raw=fs::read_to_string(&args[3]).map_err(|e|e.to_string())?;
            let config:Config=serde_json::from_str(&raw).map_err(|e|e.to_string())?;
            let refresh_checked=config.refresh_accounting.is_some();
            let ecs_checked=config.ecs.is_some();
            let data_parity_checked=config.data_parity.is_some();
            let metadata_checked=config.features.iter().any(|f| f=="metadata");
            let ecc_checked=config.features.iter().any(|f| f=="on_die_ecc");
            let test_checked=config.features.iter().any(|f| f=="ecc_engine_test");
            let mode_port_checked=config.mode_register_port.is_some();
            let alignment_checked=config.wdqs_alignment.is_some();
            let duty_checked=config.duty_cycle.is_some();
            let startup=config.startup;
            let violation_policy=config.violation_policy;
            let transfer_failure_policy=config.transfer_failure_policy;
            if (refresh_checked || ecs_checked) && args.len()!=6{return Err("refresh accounting/ECS requires explicit --until-fs simulation horizon".into());}
            let until=if args.len()==6{args[5].parse::<u64>().map_err(|e|e.to_string())?}else{u64::MAX};
            let mut model=hbm3_model::device::Simulator::new(config.validate()?);
            let text=fs::read_to_string(&args[1]).map_err(|e|e.to_string())?;
            for (n,line) in text.lines().enumerate() {
                let batch:hbm3_model::device::InputBatch=serde_json::from_str(line).map_err(|e|format!("line {}: {e}",n+1))?;
                model.enqueue_batch(batch)?;
            }
            println!("{}",serde_json::json!({"type":"header","schema":"hbm3-command-0.5","provenance":provenance::metadata(&raw,&text),"input_mode":"command","ca_parity_checked":false,"metadata_scope":if metadata_checked {"logical_two_bits_per_UI_MD_controlled"} else {"not_checked"},"ecc_engine_test_scope":if test_checked {"WR_RD_without_core; NE_CEs_Table62; multibit_vendor_outcome; UE_unspecified; retention_unknown"} else {"not_checked"},"ecs_scope":if ecs_checked{"vendor_cycles_REFab_SRE; writeback_counters_logs; average_supply_checkpoints; observed_logical_access_coverage; vendor_codeword_mapping_not_checked"}else{"not_checked"},"on_die_ecc":if ecc_checked {"vendor_outcomes_READ_SEV; test_mode_if_enabled; algorithm_ECS_not_checked"} else {"not_checked"},"data_parity_scope":if data_parity_checked {if metadata_checked {"logical_DPAR_DERR_conditional_MD"} else {"logical_DPAR_DERR_MD0"}} else {"not_checked"},"mode_register_port_scope":if mode_port_checked{"IEEE1500_10h_128bit; tMRSS_tUPDMRS; supported_modes; vendor_MR10_MR12_not_checked; port_AC_not_checked"}else{"not_checked"},"duty_cycle_scope":if duty_checked{"MR8_command_set_MR11_encoding_frequency; physical_measurement_not_checked"}else{"not_checked"},"wdqs_alignment_scope":if alignment_checked{"MR8_command_set; physical_phase_not_checked"}else{"not_checked"},"physical_data_parity_checked":false,"requested_until_fs":until,"violation_policy":violation_policy,"transfer_failure_policy":transfer_failure_policy,"startup":startup,"synthetic":true,"data_timing":"ideal_logical_beats","refresh_compliance":if refresh_checked{"fixed_epoch_bank_accounting"}else{"not_checked"},"source_sha256":SOURCE_HASH}));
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
        _=>return Err("usage: hbm3 run-wsp <wsp.jsonl> --profile <profile.json> | step-pins <pins.jsonl> --profile <profile.json> | resume <checkpoint> | step <inputs.jsonl> --profile <profile.json> | replay <inputs.jsonl> --profile <profile.json> [--expect <trace.jsonl>] [--until-fs <fs>] | run-pins <pins.jsonl> --profile <profile.json> [--vcd <output.vcd>] | run-pin-stack <stack.jsonl> | run-stack <stack.jsonl> | run <scenario.jsonl> --profile <profile.json> | validate-profile <profile.json> | profiles | act <density-code> <rise1|fall1|rise2> <R0..R9> | schedule <synthetic.jsonl>".into())
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        process::exit(1);
    }
}
