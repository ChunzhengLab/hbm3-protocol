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
    pub(crate) setup_fs: u64,
    pub(crate) hold_fs: u64,
    pub(crate) window_source: String,
    pub(crate) until_fs: u64,
}
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Batch {
    pub(crate) at: SimTime,
    pub(crate) drives: Vec<PinDrive>,
}
fn emit(out: &mut impl Write, value: serde_json::Value) -> Result<(), String> {
    serde_json::to_writer(&mut *out, &value).map_err(|e| e.to_string())?;
    writeln!(out).map_err(|e| e.to_string())
}
struct Vcd {
    file: fs::File,
    last: Option<SimTime>,
}
impl Vcd {
    fn new(path: &str) -> Result<Self, String> {
        let mut file = fs::File::create(path).map_err(|e| e.to_string())?;
        writeln!(file,"$comment HBM3 nominal resolved DQ/RDQS; times are confirmed protocol times $end\n$timescale 1fs $end\n$scope module hbm3 $end").map_err(|e|e.to_string())?;
        for pc in 0..2 {
            writeln!(file,"$var wire 32 d{pc} DQ{pc} [31:0] $end\n$var wire 1 t{pc} RDQS{pc}_t $end\n$var wire 1 c{pc} RDQS{pc}_c $end\n$var wire 4 b{pc} DBI{pc} [3:0] $end").map_err(|e|e.to_string())?;
        }
        writeln!(file, "$var wire 1 a AERR $end").map_err(|e| e.to_string())?;
        writeln!(file, "$upscope $end\n$enddefinitions $end").map_err(|e| e.to_string())?;
        Ok(Self { file, last: None })
    }
    fn sample(&mut self, pc: u8, s: &ReadPinSnapshot) -> Result<(), String> {
        self.time(s.at)?;
        let bits: String = (0..32)
            .rev()
            .map(|i| level(s.pins[&format!("DQ{i}")].value))
            .collect();
        let dbi: String = (0..4)
            .rev()
            .map(|i| level(s.pins[&format!("DBI{i}")].value))
            .collect();
        writeln!(
            self.file,
            "b{bits} d{pc}\nb{dbi} b{pc}\n{}t{pc}\n{}c{pc}",
            level(s.pins["RDQS_t"].value),
            level(s.pins["RDQS_c"].value)
        )
        .map_err(|e| e.to_string())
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
        self.time(output.at)?;
        writeln!(self.file, "{}a", level(output.value)).map_err(|e| e.to_string())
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
    let text = fs::read_to_string(scenario).map_err(|e| e.to_string())?;
    let (header, batches) = parse(&text)?;
    let raw = fs::read_to_string(profile).map_err(|e| e.to_string())?;
    let c: Config = serde_json::from_str(&raw).map_err(|e| e.to_string())?;
    let refresh_checked = c.refresh_accounting.is_some();
    let ca_checked = c.ca_parity.is_some();
    let mut model = ActPinSession::with_data_strobes(
        c.validate()?,
        SimDuration(header.setup_fs),
        SimDuration(header.hold_fs),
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
        serde_json::json!({"type":"header","schema":"hbm3-pin-trace-0.5","provenance":crate::provenance::metadata(&raw,&text),"violation_policy":"StrictStop","source_sha256":SOURCE_HASH,"synthetic":true,"input_mode":"pins","ca_parity_checked":ca_checked,"ca_parity_realization":if ca_checked { Some(hbm3_model::ca_parity::TRANSITION_REALIZATION) } else { None },"command_timing":"ACT_RNOP_PRE_REF_RD_WR_AP_CNOP_MRS_subset","data_timing":"nominal_zero_offset_with_wdqs_and_setup_hold","refresh_compliance":if refresh_checked {"fixed_epoch_bank_accounting"} else {"not_checked"},"initialization":"Preinitialized","setup_fs":header.setup_fs,"hold_fs":header.hold_fs,"window_source":header.window_source,"observation_order":"delivery_time_then_record_type; event.at is protocol time","until_fs":header.until_fs}),
    )?;
    let mut last = None;
    let outcome = (|| {
        for b in batches {
            while let Some(deadline) = model.next_completion().filter(|t| *t < b.at) {
                advance(&mut model, deadline, &[], &mut out, &mut vcd)?;
                last = Some(deadline);
            }
            advance(&mut model, b.at, &b.drives, &mut out, &mut vcd)?;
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
    emit(
        &mut out,
        serde_json::json!({"type":"end","success":outcome.is_ok(),"confirmed_until":model.confirmed_until(),"requested_until":header.until_fs,"error":outcome.as_ref().err()}),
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
    let result = model.advance(at, drives);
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
    result
}

pub(crate) fn parse(text: &str) -> Result<(Header, Vec<Batch>), String> {
    let mut lines = text.lines();
    let header: Header = serde_json::from_str(lines.next().ok_or("missing pin scenario header")?)
        .map_err(|e| format!("line 1: {e}"))?;
    if header.schema != "hbm3-pin-input-0.1" {
        return Err("unsupported pin scenario schema".into());
    }
    let mut batches = Vec::new();
    let mut previous = None;
    for (n, line) in lines.enumerate() {
        let b: Batch = serde_json::from_str(line).map_err(|e| format!("line {}: {e}", n + 2))?;
        if previous.is_some_and(|t| b.at <= t) || b.at.0 > header.until_fs {
            return Err(format!(
                "line {}: batches must increase and stay within until_fs",
                n + 2
            ));
        }
        previous = Some(b.at);
        batches.push(b);
    }
    Ok((header, batches))
}
