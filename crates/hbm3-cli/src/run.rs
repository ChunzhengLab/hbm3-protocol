//! `hbm3 run`: a command-level scenario through one channel, as a trace.
use crate::{
    files::{self, emit},
    provenance,
};
use hbm3_model::{act::SOURCE_HASH, device::InputBatch, types::SimTime};
use std::io::{self, Write};

pub fn run(scenario: &str, profile: &str, until: Option<u64>) -> Result<(), String> {
    let (raw, config) = files::profile(profile)?;
    let refresh_checked = config.refresh_accounting.is_some();
    let ecs_checked = config.ecs.is_some();
    let data_parity_checked = config.data_parity.is_some();
    let metadata_checked = config.has(hbm3_model::config::Feature::Metadata);
    let ecc_checked = config.has(hbm3_model::config::Feature::OnDieEcc);
    let test_checked = config.has(hbm3_model::config::Feature::EccEngineTest);
    let mode_port_checked = config.mode_register_port.is_some();
    let alignment_checked = config.wdqs_alignment.is_some();
    let duty_checked = config.duty_cycle.is_some();
    let startup = config.startup;
    let violation_policy = config.violation_policy;
    let transfer_failure_policy = config.transfer_failure_policy;
    if (refresh_checked || ecs_checked) && until.is_none() {
        return Err(
            "refresh accounting/ECS requires explicit --until-fs simulation horizon".into(),
        );
    }
    let until = until.unwrap_or(u64::MAX);
    let mut model = hbm3_model::device::Simulator::new(
        config
            .validate()
            .map_err(|e| format!("profile {profile}: {e}"))?,
    );
    let text = files::read("scenario", scenario)?;
    for (n, line) in text.lines().enumerate() {
        let batch: InputBatch =
            serde_json::from_str(line).map_err(|e| format!("{scenario}:{}: {e}", n + 1))?;
        model
            .enqueue_batch(batch)
            .map_err(|e| format!("{scenario}:{}: {e}", n + 1))?;
    }
    let mut out = io::BufWriter::new(io::stdout().lock());
    emit(
        &mut out,
        serde_json::json!({"type":"header","schema":"hbm3-command-0.5","provenance":provenance::metadata(&raw,&text),"input_mode":"command","ca_parity_checked":false,"metadata_scope":if metadata_checked {"logical_two_bits_per_UI_MD_controlled"} else {"not_checked"},"ecc_engine_test_scope":if test_checked {"WR_RD_without_core; NE_CEs_Table62; multibit_vendor_outcome; UE_unspecified; retention_unknown"} else {"not_checked"},"ecs_scope":if ecs_checked{"vendor_cycles_REFab_SRE; writeback_counters_logs; average_supply_checkpoints; observed_logical_access_coverage; vendor_codeword_mapping_not_checked"}else{"not_checked"},"on_die_ecc":if ecc_checked {"vendor_outcomes_READ_SEV; test_mode_if_enabled; algorithm_ECS_not_checked"} else {"not_checked"},"data_parity_scope":if data_parity_checked {if metadata_checked {"logical_DPAR_DERR_conditional_MD"} else {"logical_DPAR_DERR_MD0"}} else {"not_checked"},"mode_register_port_scope":if mode_port_checked{"IEEE1500_10h_128bit; tMRSS_tUPDMRS; supported_modes; vendor_MR10_MR12_not_checked; port_AC_not_checked"}else{"not_checked"},"duty_cycle_scope":if duty_checked{"MR8_command_set_MR11_encoding_frequency; physical_measurement_not_checked"}else{"not_checked"},"wdqs_alignment_scope":if alignment_checked{"MR8_command_set; physical_phase_not_checked"}else{"not_checked"},"physical_data_parity_checked":false,"requested_until_fs":until,"violation_policy":violation_policy,"transfer_failure_policy":transfer_failure_policy,"startup":startup,"synthetic":true,"data_timing":"ideal_logical_beats","refresh_compliance":if refresh_checked{"fixed_epoch_bank_accounting"}else{"not_checked"},"source_sha256":SOURCE_HASH}),
    )?;
    let outcome = model.run_until(SimTime(until));
    for event in model.drain_observations() {
        emit(&mut out, &event)?;
    }
    emit(
        &mut out,
        serde_json::json!({"type":"end","success":outcome.is_ok(),"requested_until_fs":until,"completed_until_fs":if outcome.is_ok(){Some(until)}else{None},"error":outcome.as_ref().err()}),
    )?;
    out.flush().map_err(|e| format!("output: {e}"))?;
    outcome
}
