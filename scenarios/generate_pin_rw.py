"""Rebuild the deterministic synthetic dual-PC pin fixtures (no simulator outputs).

pin-rw.jsonl drives WDQS at the nominal edges (tDQSS = 0); pin-offsets-rw.jsonl
drives the same commands with the controller tDQSS of profiles/synthetic-pin-offsets.json.
"""
import json
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CK = 1_000_000
catalog = json.loads((ROOT / "spec-data/jesd238b01/act.json").read_text())
profile = next(p for p in catalog["profiles"] if p["density_code"] == "0000")


def drive(at, pin, value):
    value = value if isinstance(value, str) else ("One" if value else "Zero")
    old = events[at].get(pin)
    assert old is None or old == value
    events[at][pin] = value


def act(pc):
    result = [[False] * 10 for _ in range(3)]
    for entry in catalog["pin_mapping"]:
        field = entry["value"]
        if entry["kind"] == "conditional_field" and profile[entry["required_dimension"]] < entry["minimum_bits"]:
            field = entry["fallback"]
        if field in ("H", "L", "V"):
            value = field == "H"
        elif field == "PC":
            value = bool(pc)
        else:
            prefix = next(k for k in ("RA", "BA", "SID") if field.startswith(k))
            value = bool(({"RA": 7, "BA": 0, "SID": 0}[prefix] >> int(field[len(prefix):])) & 1)
        result[["rise1", "fall1", "rise2"].index(entry["phase"])][int(entry["pin"][1:])] = value
    return result


events = defaultdict(dict)


def generate(name, dqss, until):
    events.clear()
    for pin, value in (("CK_t", False), ("CK_c", True), ("WDQS0_t", False), ("WDQS0_c", True), ("WDQS1_t", False), ("WDQS1_c", True)):
        drive(0, pin, value)
    acts = [act(0), act(1)]
    for half in range(2, 2 * (until // CK) + 1):
        at = half * CK // 2
        row = acts[0][half - 2] if 2 <= half <= 4 else acts[1][half - 6] if 6 <= half <= 8 else [True] * 10
        column = [True] * 8
        if half in (26, 28, 60, 62):
            column = [True, False, half >= 60, False, half in (28, 62), False, False, False]
        elif half in (27, 29, 61, 63):
            column = [False, False, False, True, True, False, False, False]
        for prefix, bits in (("R", row), ("C", column)):
            for lane, bit in enumerate(bits):
                drive(at - 20_000, f"{prefix}{lane}", bit)
        # Tables 30/31 note 2: APAR (and ARFU, REF:1991) stay valid even with
        # CA parity disabled.
        drive(at - 20_000, "ARFU", False)
        drive(at - 20_000, "APAR", False)
        drive(at, "CK_t", half % 2 == 0)
        drive(at, "CK_c", half % 2 != 0)
    for pc in range(2):
        for edge in range(16):
            at = (16 + pc) * CK + dqss + edge * CK // 4
            drive(at, f"WDQS{pc}_t", edge % 2 == 0)
            drive(at, f"WDQS{pc}_c", edge % 2 != 0)
            if 4 <= edge < 12:
                value = 100 + pc * 100 + edge - 4
                for lane in range(32):
                    drive(at - 20_000, f"DQ{pc * 32 + lane}", bool(value & (1 << lane)))
        for edge in range(20):
            at = (34 + pc) * CK + dqss + edge * CK // 4
            drive(at, f"WDQS{pc}_t", edge % 2 == 0)
            drive(at, f"WDQS{pc}_c", edge % 2 != 0)
    for lane in range(64):
        drive(21 * CK + CK // 4 + dqss, f"DQ{lane}", "Z")
    header = {"schema": "hbm3-pin-input-0.1", "setup_fs": 10_000, "hold_fs": 10_000,
              "window_source": "synthetic digital window; JESD238B.01 Tables 30/31 Figures 31/40", "until_fs": until}
    with (ROOT / "scenarios" / name).open("w") as out:
        out.write(json.dumps(header, separators=(",", ":")) + "\n")
        for at, values in sorted(events.items()):
            out.write(json.dumps({"at": at, "drives": [{"pin": pin, "driver": "Controller", "value": value} for pin, value in sorted(values.items())]}, separators=(",", ":")) + "\n")


generate("pin-rw.jsonl", 0, 41 * CK + 10_000)
# Read outputs end tWDQS2DQ_O (2.3 ns) later on the pins.
generate("pin-offsets-rw.jsonl", 150_000, 44 * CK + 10_000)
