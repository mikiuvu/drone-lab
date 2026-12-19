"""Check that summary.json and REPORT.md numbers reproduce from the raw run JSON."""
import json
import sys
from pathlib import Path

RUN_DIR = Path(sys.argv[1]).resolve()
summary = json.loads((RUN_DIR / "summary.json").read_text(encoding="utf-8"))
report = (RUN_DIR / "REPORT.md").read_text(encoding="utf-8").splitlines()
receipt = json.loads((RUN_DIR / "receipt.json").read_text(encoding="utf-8"))

COUNTED = {"flow_height", "tof_frame", "vision_submit",
           "target_tracking", "periodic_learning", "intercept_guidance"}
problems = []


def require(condition, message):
    if not condition:
        problems.append(message)


def close(lhs, rhs, tolerance=1e-9):
    return abs(lhs - rhs) <= tolerance * max(1.0, abs(lhs), abs(rhs))


for run, row in zip(receipt["runs"], summary["runs"]):
    payload = json.loads((RUN_DIR / f"{run['case']}.json").read_text(encoding="utf-8"))
    elapsed = payload["elapsed_s"]
    require(run["case"] == row["case"], f"{run['case']}: case mismatch")
    require(row["ticks"] == payload["completed_ticks"], f"{run['case']}: ticks")
    require(row["skipped_ticks"] == payload["skipped_ticks"], f"{run['case']}: skipped_ticks")
    require(row["deadline_misses"] == payload["deadline_misses"], f"{run['case']}: deadline_misses")
    require(close(row["wall_s"], elapsed), f"{run['case']}: wall_s")

    for name, entry in payload["stages"].items():
        stage = row["stage_calls"][name]
        samples = entry.get("samples", 0)
        require(stage["samples"] == samples, f"{run['case']}/{name}: samples")
        if not samples:
            require(stage["mean_ms"] is None, f"{run['case']}/{name}: empty stage mean")
            continue
        require(close(stage["mean_ms"], entry["mean_ms"]), f"{run['case']}/{name}: mean")
        require(close(stage["p50_ms"], entry["p50_ms"]), f"{run['case']}/{name}: p50")
        require(close(stage["p95_ms"], entry["p95_ms"]), f"{run['case']}/{name}: p95")
        require(close(stage["p99_ms"], entry["p99_ms"]), f"{run['case']}/{name}: p99")
        require(close(stage["max_ms"], entry["max_ms"]), f"{run['case']}/{name}: max")
        require(close(stage["total_ms"], entry["mean_ms"] * samples),
                f"{run['case']}/{name}: total")
        require(close(stage["calls_per_s"], samples / elapsed, 1e-9),
                f"{run['case']}/{name}: calls_per_s")
        if name in COUNTED:
            require(stage["accepted"] == entry["accepted"], f"{run['case']}/{name}: accepted")
            require(stage["rejected"] == entry["rejected"], f"{run['case']}/{name}: rejected")
        else:
            require(stage["accepted"] is None, f"{run['case']}/{name}: accepted must be null")

    for name, entry in payload["npu_pipeline"]["stage_ms"].items():
        stage = row["npu_stage_calls"][name]
        require(stage["samples"] == entry["samples"], f"{run['case']}/{name}: npu samples")
        require(close(stage["mean_ms"], entry["mean_ms"]), f"{run['case']}/{name}: npu mean")
        require(close(stage["total_ms"], entry["mean_ms"] * entry["samples"]),
                f"{run['case']}/{name}: npu total")

    pipeline = payload["npu_pipeline"]
    for key in ("worker_submitted", "worker_completed", "polled", "pending_replaced",
                "result_replaced", "stale", "future", "failed", "detected",
                "decoded_candidates", "pnp_selector_calls", "pnp_valid",
                "world_projection_calls", "world_valid", "detected_without_valid_pnp",
                "pnp_valid_without_world", "submit_attempted", "submit_accepted",
                "submit_rejected"):
        require(row[key] == pipeline[key], f"{run['case']}: {key}")
    require(row["pnp_valid_by_class_id"] == pipeline["pnp_valid_by_class_id"],
            f"{run['case']}: pnp_valid_by_class_id")
    require(sum(item[1] for item in pipeline["pnp_valid_by_class_id"]) == pipeline["pnp_valid"],
            f"{run['case']}: class sum != pnp_valid")

    resources = payload["resources"]
    internal = row["rusage_internal"]
    require(close(internal["process_cpu_seconds"], payload["process_cpu_seconds"]),
            f"{run['case']}: process_cpu_seconds")
    require(internal["ru_maxrss_kib"] == payload["peak_rss_kib"], f"{run['case']}: ru_maxrss")
    require(internal["series_samples"] == len(resources), f"{run['case']}: series samples")
    require(internal["series_rss_max_kib"] == max(item["rss_kib"] for item in resources),
            f"{run['case']}: series rss max")
    require(internal["series_memavailable_min_kib"] ==
            min(item["available_memory_kib"] for item in resources),
            f"{run['case']}: series memavailable min")

    monitor = run["monitor"]
    outer = row["monitor_outer"]
    for key in ("process_cpu_seconds", "process_cpu_percent_of_window",
                "machine_cpu_busy_percent", "rss_peak_kb", "vmhwm_peak_kb",
                "memavailable_min_kb", "thermal0_max_mdeg", "loadavg1_max", "window_s"):
        require(outer[key] == monitor[key], f"{run['case']}: monitor {key}")

    # REPORT.md 阶段行必须由同一 JSON 数值格式化得到。
    for name in ("imu_predict", "tof_frame", "flow_height", "vision_submit",
                 "navigation", "target_tracking", "team_impact_schedule"):
        entry = payload["stages"][name]
        if not entry.get("samples"):
            continue
        expected = (f"| {run['case']} | {name} | {entry['samples']} | ")
        require(any(line.startswith(expected) for line in report),
                f"{run['case']}/{name}: REPORT row missing")
        mean_text = f"{entry['mean_ms']:.3f}"
        require(any(line.startswith(expected) and mean_text in line for line in report),
                f"{run['case']}/{name}: REPORT mean mismatch")

    for name in ("npu_forward_ms", "frame_compute_ms"):
        entry = payload["npu_pipeline"]["stage_ms"][name]
        expected = f"| {run['case']} | {name} | {entry['samples']} | "
        require(any(line.startswith(expected) and f"{entry['mean_ms']:.3f}" in line
                    for line in report),
                f"{run['case']}/{name}: REPORT row mismatch")

if problems:
    for item in problems:
        print("FAIL", item)
    raise SystemExit(f"{len(problems)} mismatches")
print(f"verified {len(summary['runs'])} runs against raw JSON and REPORT.md")
