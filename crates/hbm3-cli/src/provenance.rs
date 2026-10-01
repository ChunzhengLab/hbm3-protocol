//! Hash the exact bytes consumed, not a re-serialized approximation or file path.
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

pub fn sha256(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
pub fn build_identity() -> Value {
    serde_json::from_str(include_str!(concat!(
        env!("OUT_DIR"),
        "/build-identity.json"
    )))
    .expect("build-generated identity")
}

pub fn metadata(profile: &str, input: &str) -> Value {
    json!({
        "model_version": env!("CARGO_PKG_VERSION"),
        "build_identity": build_identity(),
        "standard": "JESD238B.01",
        "time_unit": "fs",
        "diagnostic_schema": hbm3_model::response::DIAGNOSTIC_SCHEMA,
        "profile_sha256": sha256(profile.as_bytes()),
        "input_sha256": sha256(input.as_bytes()),
        "hash_scope": "exact_file_bytes",
        "rule_data_sha256": {
            "act.json": sha256(include_bytes!("../../../spec-data/jesd238b01/act.json"))
        },
        "rule_data_scope": "embedded_ACT_catalog_only; other_rules_are_model_code",
        "seed": null,
        "randomness": "none"
    })
}
