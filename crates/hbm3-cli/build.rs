#![warn(clippy::unwrap_used)]
use sha2::{Digest, Sha256};
use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
};

/// Whether a directory entry is model source or rule data. Anything else in
/// those directories (.DS_Store, editor swap files, *.orig) must not change
/// the identity, or two builds of one commit would refuse each other's
/// checkpoints.
fn is_source(name: &str) -> bool {
    !name.starts_with('.') && (name.ends_with(".rs") || name.ends_with(".json"))
}

fn collect(root: &Path, relative: &str, files: &mut Vec<String>) {
    let path = root.join(relative);
    println!("cargo:rerun-if-changed={}", path.display());
    if path.is_dir() {
        let entries =
            fs::read_dir(&path).unwrap_or_else(|e| panic!("read source directory {relative}: {e}"));
        for entry in entries {
            let entry = entry.unwrap_or_else(|e| panic!("read entry of {relative}: {e}"));
            let name = entry
                .file_name()
                .into_string()
                .unwrap_or_else(|name| panic!("non-UTF-8 source path in {relative}: {name:?}"));
            if entry.path().is_dir() || is_source(&name) {
                collect(root, &format!("{relative}/{name}"), files);
            }
        }
    } else {
        assert!(path.is_file(), "missing build source: {relative}");
        files.push(relative.to_owned());
    }
}

fn main() {
    let manifest =
        PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR"));
    let root = manifest.join("../..");
    let mut files = Vec::new();
    for path in [
        "Cargo.toml",
        "Cargo.lock",
        "rust-toolchain.toml",
        "crates/hbm3-model/Cargo.toml",
        "crates/hbm3-model/src",
        "crates/hbm3-cli/Cargo.toml",
        "crates/hbm3-cli/src",
        "crates/hbm3-cli/build.rs",
        "spec-data",
    ] {
        collect(&root, path, &mut files);
    }
    files.sort();
    // Length-prefix both path and content: different file partitions cannot alias.
    let mut hash = Sha256::new();
    hash.update(b"hbm3-build-source-v1\0");
    for path in &files {
        let bytes =
            fs::read(root.join(path)).unwrap_or_else(|e| panic!("read build source {path}: {e}"));
        hash.update((path.len() as u64).to_le_bytes());
        hash.update(path.as_bytes());
        hash.update((bytes.len() as u64).to_le_bytes());
        hash.update(bytes);
    }
    let compiler = Command::new(env::var_os("RUSTC").expect("cargo sets RUSTC"))
        .arg("-vV")
        .output()
        .expect("query rustc identity");
    assert!(compiler.status.success(), "rustc identity query failed");
    let mut options = serde_json::Map::new();
    for key in [
        "TARGET",
        "HOST",
        "PROFILE",
        "OPT_LEVEL",
        "DEBUG",
        "CARGO_ENCODED_RUSTFLAGS",
    ] {
        println!("cargo:rerun-if-env-changed={key}");
        options.insert(key.to_owned(), env::var(key).unwrap_or_default().into());
    }
    let identity = serde_json::json!({
        "schema": "hbm3-build-identity-0.1",
        "source_sha256": format!("{:x}", hash.finalize()),
        "source_files": files,
        "source_digest_format": "hbm3-build-source-v1: NUL-terminated domain, sorted UTF-8 relative paths, each path/content prefixed by u64 little-endian byte length",
        "compiler": String::from_utf8(compiler.stdout).expect("UTF-8 rustc identity"),
        "options": options,
        "scope": "model/CLI source, manifests, lockfile, embedded spec-data and reported compiler/options; not executable bytes or dependency source attestation"
    });
    fs::write(
        PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"))
            .join("build-identity.json"),
        serde_json::to_vec(&identity).expect("a JSON value always serializes"),
    )
    .expect("write build identity");
}
