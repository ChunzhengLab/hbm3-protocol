#!/usr/bin/env python3
"""Integration audit: independently hash sources and rebuild an isolated mutation."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def build(root):
    subprocess.run(
        ["cargo", "+stable", "build", "--offline", "--manifest-path",
         str(root / "Cargo.toml"), "-p", "hbm3-cli"], check=True,
    )
    return root / "target/debug/hbm3"


def run(binary, root):
    return subprocess.run(
        [str(binary), "run", str(root / "scenarios/basic-rw.jsonl"),
         "--profile", str(root / "profiles/synthetic.json"),
         "--until-fs", "60000000"], check=True, capture_output=True,
    ).stdout


def identity(trace):
    return json.loads(trace.splitlines()[0])["provenance"]["build_identity"]


def check_hash(root, trace):
    info = identity(trace)
    paths = info["source_files"]
    assert paths == sorted(set(paths))
    # Independent Python implementation of the documented digest format.
    digest = hashlib.sha256(b"hbm3-build-source-v1\0")
    for name in paths:
        path = name.encode("utf-8")
        content = (root / name).read_bytes()
        digest.update(len(path).to_bytes(8, "little"))
        digest.update(path)
        digest.update(len(content).to_bytes(8, "little"))
        digest.update(content)
    assert digest.hexdigest() == info["source_sha256"]
    for name in ["crates/hbm3-model/src/device.rs", "crates/hbm3-cli/build.rs",
                 "Cargo.lock", "spec-data/jesd238b01/act.json"]:
        assert name in paths


def main():
    original = run(build(ROOT), ROOT)
    check_hash(ROOT, original)
    with tempfile.TemporaryDirectory(prefix="hbm3-build-audit-") as directory:
        copy = Path(directory) / "model"
        shutil.copytree(ROOT, copy, ignore=shutil.ignore_patterns("target", "artifacts", "__pycache__"))
        binary = build(copy)
        baseline = run(binary, copy)
        assert baseline == original, "checkout path changed deterministic trace"
        reference = Path(directory) / "reference.jsonl"
        reference.write_bytes(baseline)
        source = copy / "crates/hbm3-model/src/device.rs"
        with source.open("a") as file:
            file.write("\n// Isolated build identity mutation audit.\n")
        changed = run(build(copy), copy)
        check_hash(copy, changed)
        assert identity(changed)["source_sha256"] != identity(baseline)["source_sha256"]
        assert changed.splitlines()[1:] == baseline.splitlines()[1:], "comment changed behavior"
        result = subprocess.run(
            [str(binary), "replay", str(copy / "scenarios/basic-rw.jsonl"),
             "--profile", str(copy / "profiles/synthetic.json"), "--expect", str(reference)],
            capture_output=True,
        )
        assert result.returncode != 0 and not result.stdout
        assert b"provenance mismatch" in result.stderr
    print("PASS: independent digest, checkout relocation, actual source rebuild, incompatible replay rejection")


if __name__ == "__main__":
    main()
