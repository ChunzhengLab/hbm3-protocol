use crate::files::emit;
use hbm3_model::{
    act::SOURCE_HASH,
    act_pin_session::ActPinSession,
    config::Config,
    pins::{Logic, PinDrive},
    read_pins::ReadPinSnapshot,
    types::{SimDuration, SimTime},
};
use serde::{Deserialize, Serialize};
use std::{
    fs,
    io::{self, Write},
    path::Path,
};
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Header {
    pub(crate) schema: String,
    /// Optional: Table 92 tIS/tIH come from the profile's `ca_input`; a
    /// header value must agree with it.
    #[serde(default)]
    pub(crate) setup_fs: Option<u64>,
    #[serde(default)]
    pub(crate) hold_fs: Option<u64>,
    pub(crate) window_source: String,
    pub(crate) until_fs: u64,
}
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Batch {
    pub(crate) at: SimTime,
    pub(crate) drives: Vec<PinDrive>,
    #[serde(default)]
    pub(crate) ecc_reads: Vec<hbm3_model::ecc::ReadOutcome>,
    #[serde(default)]
    pub(crate) ecs_cycles: Vec<hbm3_model::ecs::Cycle>,
    #[serde(default)]
    pub(crate) power_stable: bool,
}
/// The CA sampling window: the profile's tIS/tIH (Table 92), which the
/// optional header values must match.
pub(crate) fn ca_window(header: &Header, c: &Config) -> Result<(u64, u64), String> {
    let ca = c
        .ca_input
        .as_ref()
        .and_then(|ca| ca.at(c.ck_period_fs, c.ck_period_fs))
        .ok_or("pin input requires the profile's ca_input (Table 92 tIS/tIH/tCIPW)")?;
    if header.setup_fs.is_some_and(|v| v != ca.setup)
        || header.hold_fs.is_some_and(|v| v != ca.hold)
    {
        return Err(format!(
            "pin header setup_fs/hold_fs differ from the profile's ca_input tIS/tIH {}/{} fs (Table 92)",
            ca.setup, ca.hold
        ));
    }
    Ok((ca.setup, ca.hold))
}
struct Vcd {
    file: io::BufWriter<fs::File>,
    last: Option<SimTime>,
    pending: std::collections::BTreeMap<SimTime, Vec<String>>,
}
impl Vcd {
    fn new(path: &str) -> Result<Self, String> {
        let mut file =
            io::BufWriter::new(fs::File::create(path).map_err(|e| format!("VCD {path}: {e}"))?);
        writeln!(file,"$comment HBM3 nominal resolved DQ/RDQS and WSO; actual output times, samples delivered after confirmation $end\n$timescale 1fs $end\n$scope module hbm3 $end").map_err(|e|e.to_string())?;
        for pc in 0..2 {
            writeln!(file,"$var wire 32 d{pc} DQ{pc} [31:0] $end\n$var wire 1 t{pc} RDQS{pc}_t $end\n$var wire 1 c{pc} RDQS{pc}_c $end\n$var wire 4 b{pc} DBI{pc} [3:0] $end\n$var wire 1 p{pc} DPAR{pc} $end\n$var wire 1 e{pc} DERR{pc} $end\n$var wire 2 m{pc} ECC{pc} [1:0] $end\n$var wire 2 s{pc} SEV{pc} [1:0] $end\n$var wire 2 r{pc} RD{pc} [1:0] $end").map_err(|e|e.to_string())?;
        }
        writeln!(file, "$var wire 1 a AERR $end").map_err(|e| e.to_string())?;
        writeln!(file, "$var wire 1 w WSO_a $end").map_err(|e| e.to_string())?;
        writeln!(file, "$upscope $end\n$enddefinitions $end").map_err(|e| e.to_string())?;
        Ok(Self {
            file,
            last: None,
            pending: Default::default(),
        })
    }
    fn sample(&mut self, pc: u8, s: &ReadPinSnapshot) -> Result<(), String> {
        let bits: String = (0..32)
            .rev()
            .map(|i| level(s.pins[&format!("DQ{i}")].value))
            .collect();
        let dbi: String = (0..4)
            .rev()
            .map(|i| level(s.pins[&format!("DBI{i}")].value))
            .collect();
        let metadata: String = (0..2)
            .rev()
            .map(|i| level(s.pins[&format!("ECC{i}")].value))
            .collect();
        let severity: String = (0..2)
            .rev()
            .map(|i| level(s.pins[&format!("SEV{i}")].value))
            .collect();
        let redundant: String = (0..2)
            .rev()
            .map(|i| level(s.pins[&format!("RD{i}")].value))
            .collect();
        self.pending.entry(s.at).or_default().push(format!(
            "b{bits} d{pc}\nb{dbi} b{pc}\n{}t{pc}\n{}c{pc}\n{}p{pc}\n{}e{pc}\nb{metadata} m{pc}\nb{severity} s{pc}\nb{redundant} r{pc}",
            level(s.pins["RDQS_t"].value),
            level(s.pins["RDQS_c"].value),
            level(s.pins["DPAR"].value),
            level(s.pins["DERR"].value)
        ));
        Ok(())
    }
    fn time(&mut self, at: SimTime) -> Result<(), String> {
        if self.last.is_some_and(|t| at < t) {
            return Err("VCD time regression".into());
        }
        if self.last != Some(at) {
            writeln!(self.file, "#{}", at.0).map_err(|e| e.to_string())?;
            self.last = Some(at);
        }
        Ok(())
    }
    fn ca(&mut self, output: &hbm3_model::ca_parity::CaParityOutput) -> Result<(), String> {
        self.pending
            .entry(output.at)
            .or_default()
            .push(format!("{}a", level(output.value)));
        Ok(())
    }
    fn wso(&mut self, output: &hbm3_model::wsp::WsoOutput) {
        self.pending
            .entry(output.at)
            .or_default()
            .push(format!("{}w", level(output.value)));
    }
    fn flush(&mut self, through: Option<SimTime>) -> Result<(), String> {
        while let Some(entry) = self.pending.first_entry()
            && through.is_some_and(|through| *entry.key() <= through)
        {
            let (at, records) = entry.remove_entry();
            self.time(at)?;
            for record in records {
                writeln!(self.file, "{record}").map_err(|e| e.to_string())?;
            }
        }
        Ok(())
    }
}
fn level(v: Logic) -> char {
    match v {
        Logic::Zero => '0',
        Logic::One => '1',
        Logic::X => 'x',
        Logic::Z => 'z',
    }
}
pub fn run(scenario: &str, profile: &str, vcd_path: Option<&str>) -> Result<(), String> {
    let text = crate::files::read("scenario", scenario)?;
    let (header, batches) = parse(scenario, &text)?;
    let (raw, c) = crate::files::profile(profile)?;
    let c_start_reset = c.startup == hbm3_model::config::Startup::Reset;
    let refresh_checked = c.refresh_accounting.is_some();
    let ecs_checked = c.ecs.is_some();
    let ca_checked = c.ca_parity.is_some();
    let power_checked = c.power_down.is_some() || c.self_refresh.is_some();
    let data_parity_checked = c.data_parity.is_some();
    let metadata_checked = c.has(hbm3_model::config::Feature::Metadata);
    let alignment_checked = c.wdqs_alignment.is_some();
    let duty_checked = c.duty_cycle.is_some();
    let ecc_checked = c.has(hbm3_model::config::Feature::OnDieEcc);
    let test_checked = c.has(hbm3_model::config::Feature::EccEngineTest);
    let wsp_checked = c.wsp.is_some();
    let (setup_fs, hold_fs) = ca_window(&header, &c)?;
    let mut model = ActPinSession::with_data_strobes(
        c.validate()
            .map_err(|e| format!("profile {profile}: {e}"))?,
        SimDuration(setup_fs),
        SimDuration(hold_fs),
        header.window_source.clone(),
    )?;
    if let Some(path) = vcd_path
        && Path::new(path).exists()
    {
        let target = fs::canonicalize(path).map_err(|e| e.to_string())?;
        for input in [scenario, profile] {
            if target == fs::canonicalize(input).map_err(|e| e.to_string())? {
                return Err("VCD output would overwrite an input file".into());
            }
        }
    }
    let mut vcd = vcd_path.map(Vcd::new).transpose()?;
    let mut out = io::BufWriter::new(io::stdout().lock());
    emit(
        &mut out,
        serde_json::json!({"type":"header","schema":"hbm3-pin-trace-0.21","provenance":crate::provenance::metadata(&raw,&text),"violation_policy":"StrictStop","source_sha256":SOURCE_HASH,"synthetic":true,"input_mode":"pins","wsp_scope":if wsp_checked {"WSP_CA_DWORD_single_core; sourced_common_port_AC; Table133_cancellation; undefined_mission_interface_until_physical_reset_and_initialization; vendor_MBIST_engine_not_checked"} else {"not_checked"},"wsp_confirmation":"WSP_max_hold_then_mission_hold; actual_times_retained","ca_parity_checked":ca_checked,"metadata_scope":if metadata_checked {"physical_ECC_two_bits_per_UI_MD_controlled"} else {"not_checked"},"ecc_engine_test_scope":if test_checked {"WR_RD_without_core; NE_CEs_Table62; multibit_vendor_outcome; UE_unspecified; retention_unknown"} else {"not_checked"},"ecs_scope":if ecs_checked{"vendor_cycles_REFab_SRE; writeback_counters_logs; average_supply_checkpoints; observed_logical_access_coverage; vendor_codeword_mapping_not_checked"}else{"not_checked"},"on_die_ecc":if ecc_checked {"vendor_outcomes_READ_SEV; test_mode_if_enabled; algorithm_ECS_not_checked"} else {"not_checked"},"data_parity_scope":if data_parity_checked {if metadata_checked {"physical_DPAR_DERR_conditional_MD_nominal_strobes"} else {"physical_DPAR_DERR_MD0_nominal_strobes"}} else {"not_checked"},"ca_parity_realization":if ca_checked { Some(hbm3_model::ca_parity::TRANSITION_REALIZATION) } else { None },"duty_cycle_scope":if duty_checked{"MR8_MR11; continuous_even_pulses_tDCMM; internal_tree_and_nonlinear_curve_from_profile; window_average_nominal_realization; mission_DCA_offsets_and_analog_not_checked"}else{"not_checked"},"wdqs_alignment_scope":if alignment_checked{"MR8; nominal_internal_divider; CK_latch_DERR; pulse_exit_checks; internal_offsets_analog_and_refresh_spikes_not_checked"}else{"not_checked"},"low_power_scope":if power_checked{"PDE_PDX_SRE_SRX; CNOP_entry_hold; buffers_and_CA_parity; fixed_frequency_and_phase_clock_stop_restart; RESET_n_supply_frequency_change_not_checked"}else{"not_checked"},"command_timing":"ACT_RNOP_PRE_REF_RD_WR_AP_CNOP_MRS_PDE_PDX_SRE_SRX_subset","data_timing":"nominal_zero_offset_with_wdqs_and_setup_hold","refresh_compliance":if refresh_checked {"fixed_epoch_bank_accounting"} else {"not_checked"},"initialization":if c_start_reset {"physical_RESET_n; explicit_power_stable; Table7; supported_MR0_9_11_14_15; analog_power_ramp_not_checked"} else {"Preinitialized; physical_functional_reset_supported"},"setup_fs":setup_fs,"hold_fs":hold_fs,"window_source":header.window_source,"observation_order":"delivery_time_then_record_type; event.at is protocol time","until_fs":header.until_fs}),
    )?;
    let mut last = None;
    let outcome = (|| {
        for b in batches {
            while let Some(deadline) = model.next_completion().filter(|t| *t < b.at) {
                advance(&mut model, deadline, &[], &mut out, &mut vcd)?;
                last = Some(deadline);
            }
            advance_batch(&mut model, &b, &mut out, &mut vcd)?;
            last = Some(b.at);
        }
        let until = SimTime(header.until_fs);
        while let Some(deadline) = model.next_completion().filter(|t| *t <= until) {
            advance(&mut model, deadline, &[], &mut out, &mut vcd)?;
            last = Some(deadline);
        }
        if last.is_none_or(|at| at < until) {
            advance(&mut model, until, &[], &mut out, &mut vcd)?;
        }
        Ok::<(), String>(())
    })();
    if let Some(vcd) = &mut vcd {
        // The run is terminal: deliver all outputs already observed, including
        // asynchronous WSO beyond the lagging mission confirmation frontier.
        vcd.flush(Some(SimTime(u64::MAX)))?;
        // BufWriter's drop would swallow a write error: surface it here.
        vcd.file.flush().map_err(|e| format!("VCD: {e}"))?;
    }
    emit(
        &mut out,
        serde_json::json!({"type":"end","success":outcome.is_ok(),"confirmed_until":model.confirmed_until(),"initialization":model.inspect_core().initialization,"requested_until":header.until_fs,"error":outcome.as_ref().err()}),
    )?;
    out.flush().map_err(|e| e.to_string())?;
    outcome
}
fn advance(
    model: &mut ActPinSession,
    at: SimTime,
    drives: &[PinDrive],
    out: &mut impl Write,
    vcd: &mut Option<Vcd>,
) -> Result<(), String> {
    advance_batch(
        model,
        &Batch {
            at,
            drives: drives.to_vec(),
            ecc_reads: vec![],
            ecs_cycles: vec![],
            power_stable: false,
        },
        out,
        vcd,
    )
}
fn advance_batch(
    model: &mut ActPinSession,
    batch: &Batch,
    out: &mut impl Write,
    vcd: &mut Option<Vcd>,
) -> Result<(), String> {
    let at = batch.at;
    let result = model.advance_with_power(
        at,
        &batch.drives,
        &batch.ecc_reads,
        &batch.ecs_cycles,
        batch.power_stable,
    );
    for observation in model.drain_observations() {
        emit(
            out,
            serde_json::json!({"type":"observation","observed_at":at,"event":observation}),
        )?;
    }
    for report in model.drain_ca_reports() {
        emit(
            out,
            serde_json::json!({"type":"ca_parity","observed_at":at,"report":report}),
        )?;
    }
    let ca = model.drain_ca_outputs();
    let reads = model.drain_read_pins();
    let wso = model.drain_wso();
    if let Some(vcd) = vcd {
        let mut timeline: Vec<_> = ca
            .iter()
            .enumerate()
            .map(|(i, o)| (o.at, true, i))
            .chain(reads.iter().enumerate().map(|(i, (_, s))| (s.at, false, i)))
            .collect();
        timeline.sort();
        for (_, is_ca, i) in timeline {
            if is_ca {
                vcd.ca(&ca[i])?;
            } else {
                vcd.sample(reads[i].0, &reads[i].1)?;
            }
        }
        for output in &wso {
            vcd.wso(output);
        }
        vcd.flush(model.confirmed_until())?;
    }
    for output in ca {
        emit(
            out,
            serde_json::json!({"type":"ca_pins","observed_at":at,"output":output}),
        )?;
    }
    for (pc, snapshot) in reads {
        emit(
            out,
            serde_json::json!({"type":"pins","observed_at":at,"pc":pc,"snapshot":snapshot}),
        )?;
    }
    for output in wso {
        emit(
            out,
            serde_json::json!({"type":"wso","observed_at":at,"output":output}),
        )?;
    }
    result
}

pub(crate) fn parse(path: &str, text: &str) -> Result<(Header, Vec<Batch>), String> {
    let mut lines = text.lines();
    let first = lines
        .next()
        .ok_or_else(|| format!("{path}: missing pin scenario header"))?;
    let header: Header = serde_json::from_str(first).map_err(|e| format!("{path}:1: {e}"))?;
    if header.schema != "hbm3-pin-input-0.1" {
        return Err(format!(
            "{path}:1: unsupported pin scenario schema {}",
            header.schema
        ));
    }
    let mut batches = Vec::new();
    let mut previous = None;
    for (n, line) in lines.enumerate() {
        let b: Batch = serde_json::from_str(line).map_err(|e| format!("{path}:{}: {e}", n + 2))?;
        if previous.is_some_and(|t| b.at <= t) || b.at.0 > header.until_fs {
            return Err(format!(
                "{path}:{}: batches must increase and stay within until_fs",
                n + 2
            ));
        }
        previous = Some(b.at);
        batches.push(b);
    }
    Ok((header, batches))
}
