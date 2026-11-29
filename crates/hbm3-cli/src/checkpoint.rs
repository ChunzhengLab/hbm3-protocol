use hbm3_model::device::Simulator;
use serde_json::{Value, json};
use std::{
    fs::{self, OpenOptions},
    io::{BufRead, BufReader, Read, Write},
};

pub fn save(path: &str, model: &Simulator, provenance: &Value) -> Result<(), String> {
    let header = json!({"schema":"hbm3-command-checkpoint-0.1","provenance":provenance});
    let text = serde_json::to_string(&header).map_err(|e| e.to_string())?;
    let payload = model.snapshot_bytes(&text)?;
    write(path, &text, &payload)
}
pub(crate) fn write(path: &str, text: &str, payload: &[u8]) -> Result<(), String> {
    // Never overwrite an existing checkpoint, input, or unrelated file.
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|e| format!("checkpoint {path}: {e}"))?;
    let result = (|| {
        file.write_all(text.as_bytes())?;
        file.write_all(b"\n")?;
        file.write_all(payload)?;
        file.sync_all()
    })();
    if result.is_err() {
        let _ = fs::remove_file(path);
    }
    result.map_err(|e| e.to_string())
}

pub fn resume(path: &str) -> Result<(), String> {
    let mut input =
        BufReader::new(fs::File::open(path).map_err(|e| format!("checkpoint {path}: {e}"))?);
    let mut line = String::new();
    input.read_line(&mut line).map_err(|e| e.to_string())?;
    let header: Value =
        serde_json::from_str(&line).map_err(|e| format!("checkpoint header: {e}"))?;
    if header["schema"] != "hbm3-command-checkpoint-0.1"
        && header["schema"] != "hbm3-pin-checkpoint-0.1"
    {
        return Err("unsupported checkpoint schema".into());
    }
    if header["provenance"]["build_identity"] != crate::provenance::build_identity() {
        return Err("checkpoint build identity mismatch".into());
    }
    let mut payload = Vec::new();
    input.read_to_end(&mut payload).map_err(|e| e.to_string())?;
    let identity = serde_json::to_string(&header).map_err(|e| e.to_string())?;
    if header["schema"] == "hbm3-pin-checkpoint-0.1" {
        crate::pin_step::restore(header, &payload, &identity)
    } else {
        let model = Simulator::from_snapshot_bytes(&payload, &identity)?;
        crate::step::session(model, header["provenance"].clone())
    }
}
