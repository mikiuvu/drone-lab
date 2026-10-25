"""@file extract_bounded_slice.py
@brief From one simulation run, extract small bounded raw slices and a machine-readable
baseline summary for the landing-failure evidence package.
@note Reads the run directory only. Writes byte-exact copies of the selected log lines; no
line-ending or encoding conversion is applied.
"""

import hashlib
import json
from pathlib import Path

RUN = Path(r"D:\Robomaster code\drone\simulation\runtime\run_20261025_133204")
HERE = Path(__file__).resolve().parents[1]
RAW = HERE / "bounded-raw"
BIAS_WINDOW = [108_500_000, 110_500_000]
# name -> source log, record kind (None = any), window, and required field equalities.
WINDOWS = {
    "tof_input_vehicle0_108.5_110.5s.jsonl": {
        "source": "companion_0.jsonl", "kind": "tof_input", "window": BIAS_WINDOW, "match": {}},
    "estimate_vehicle0_108.5_110.5s.jsonl": {
        "source": "companion_0.jsonl", "kind": "estimate", "window": BIAS_WINDOW, "match": {}},
    "contacts_vehicle0_100_150s.jsonl": {
        "source": "truth_evaluation_only_contacts.jsonl", "kind": None,
        "window": [100_000_000, 150_000_000], "match": {}},
    "truth_vehicle0_108.5_110.5s.jsonl": {
        "source": "truth_evaluation_only.jsonl", "kind": "truth_evaluation_only",
        "window": BIAS_WINDOW, "match": {}},
    "fusion_uwb_independent_map_preferred_vehicle0_108.5_110.5s.jsonl": {
        "source": "companion_0.jsonl", "kind": "fusion", "window": BIAS_WINDOW,
        "match": {"sensor_kind": "uwb", "reason": "independent_map_preferred"}},
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def vehicle0(line):
    return b'"vehicle": 0' in line or b'"vehicle":0' in line


def slice_lines(name, spec):
    source, kind, match = spec["source"], spec["kind"], spec["match"]
    begin, end = spec["window"]
    out = RAW / name
    kept = 0
    with (RUN / source).open("rb") as src, out.open("wb") as dst:
        for line in src:
            if not line.strip():
                continue
            if not vehicle0(line):
                continue
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if kind is not None and row.get("kind") != kind:
                continue
            if any(row.get(field) != value for field, value in match.items()):
                continue
            if not begin <= row.get("sim_time_us", -1) <= end:
                continue
            dst.write(line)
            kept += 1
    return {"file": str(out.relative_to(HERE)), "source": source, "kind": kind,
            "vehicle": 0, "match": match, "window_s": [begin / 1e6, end / 1e6], "lines": kept,
            "bytes": out.stat().st_size, "sha256": sha256(out),
            "source_sha256": sha256(RUN / source)}


def main():
    RAW.mkdir(parents=True, exist_ok=True)
    slices = [slice_lines(name, spec) for name, spec in WINDOWS.items()]
    report = {"run": RUN.name, "run_dir": str(RUN),
              "note": "Each slice is a byte-exact copy of the selected source lines; "
                      "source_sha256 covers the whole source log, sha256 covers the slice.",
              "slices": slices}
    (HERE / "bounded-slices.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
