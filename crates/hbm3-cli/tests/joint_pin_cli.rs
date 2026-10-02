use serde_json::Value;
use std::{fs, path::PathBuf, process::Command};

#[test]
fn joint_port_cancellation_and_async_wso_replay_with_ordered_vcd() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let dir = std::env::temp_dir().join(format!("hbm3-joint-cli-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let input = dir.join("pins.jsonl");
    let profile = root.join("profiles/synthetic-joint-wsp.json");
    let trace = dir.join("trace.jsonl");
    let vcd = dir.join("pins.vcd");
    // End at async reset itself, before the common confirmation frontier
    // catches up; this also exercises the terminal VCD output drain.
    let rows: Vec<Value> = include_str!("../../../scenarios/pin-wsp-mbist.jsonl")
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let mut rows: Vec<_> = rows
        .into_iter()
        .enumerate()
        .filter_map(|(i, mut r)| {
            if i == 0 {
                r["until_fs"] = Value::from(450_000_000u64);
                Some(r)
            } else {
                (r["at"].as_u64().unwrap() <= 450_000_000).then_some(r)
            }
        })
        .collect();
    for fail in [false, true] {
        if fail {
            // A reset shorter than tWRSTL is a physical WSP failure, and its
            // failed trace must remain a reproducible run result.
            let reset = rows
                .iter_mut()
                .find(|r| r["at"].as_u64() == Some(100_000_000))
                .unwrap();
            reset["at"] = Value::from(99_900_000u64);
            rows[1..].sort_by_key(|r| r["at"].as_u64().unwrap());
        }
        fs::write(
            &input,
            rows.iter().map(|r| format!("{r}\n")).collect::<String>(),
        )
        .unwrap();
        let output = Command::new(env!("CARGO_BIN_EXE_hbm3"))
            .arg("run-pins")
            .arg(&input)
            .arg("--profile")
            .arg(&profile)
            .arg("--vcd")
            .arg(&vcd)
            .output()
            .unwrap();
        assert_eq!(
            output.status.success(),
            !fail,
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        fs::write(&trace, &output.stdout).unwrap();
        let records: Vec<Value> = std::str::from_utf8(&output.stdout)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        assert_eq!(records.last().unwrap()["success"], !fail);
        assert!(
            records[0]["wsp_scope"]
                .as_str()
                .unwrap()
                .contains("single_core")
        );
        let replay = Command::new(env!("CARGO_BIN_EXE_hbm3"))
            .arg("replay")
            .arg(&input)
            .arg("--profile")
            .arg(&profile)
            .arg("--expect")
            .arg(&trace)
            .output()
            .unwrap();
        let verdict: Value = serde_json::from_slice(&replay.stdout).unwrap();
        assert_eq!(
            verdict["verified"],
            true,
            "{}",
            String::from_utf8_lossy(&replay.stderr)
        );
        assert_eq!(verdict["simulation_success"], !fail);
        let wave = fs::read_to_string(&vcd).unwrap();
        assert!(wave.contains("WSO_a"));
        let times: Vec<u64> = wave
            .lines()
            .filter_map(|l| l.strip_prefix('#').map(|s| s.parse().unwrap()))
            .collect();
        assert!(times.windows(2).all(|p| p[0] < p[1]));
        if !fail {
            assert!(
                !records
                    .iter()
                    .any(|r| r["event"]["kind"] == "ReadBeatProduced")
            );
            assert!(records.iter().any(
                |r| r["event"]["kind"] == "TestPortEvent" && r["event"]["at"] == 440_000_000u64
            ));
            assert!(wave.contains("#450000000\nxw"));
        }
    }
    fs::remove_dir_all(dir).unwrap();
}
