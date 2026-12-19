"""Build compare.json from the A/B metrics already copied back from the board."""
import json
import sys
from pathlib import Path

STAGE_KEYS = ("frame_compute_ms", "npu_preprocess_ms", "npu_forward_ms",
              "npu_output_copy_ms", "npu_decode_ms", "npu_pnp_ms", "npu_world_ms")
STAGE_FIELDS = ("samples", "mean_ms", "p50_ms", "p90_ms", "p95_ms", "p99_ms", "max_ms")
COUNT_KEYS = ("polled", "worker_completed", "worker_submitted", "pending_replaced",
              "result_replaced", "stale", "future", "failed", "detected",
              "decoded_candidates", "pnp_selector_calls", "pnp_valid",
              "world_projection_calls", "world_valid", "detected_without_valid_pnp",
              "pnp_valid_without_world", "pnp_valid_by_class_id", "errors", "error_reasons")


def _pair(value_a, value_b):
    entry = {"A": value_a, "B": value_b}
    if isinstance(value_a, (int, float)) and isinstance(value_b, (int, float)) and value_a:
        entry["B_minus_A"] = value_b - value_a
        entry["B_over_A"] = value_b / value_a
    return entry


def build_compare(out):
    out = Path(out)
    metrics_a = json.loads((out / "A.metrics.json").read_text(encoding="utf-8"))
    metrics_b = json.loads((out / "B.metrics.json").read_text(encoding="utf-8"))
    receipt = json.loads((out / "receipt.json").read_text(encoding="utf-8"))
    runs = {run["case"]: run for run in receipt.get("runs", [])}
    compare = {
        "tag": receipt.get("tag"),
        "board_dir": receipt.get("board_dir"),
        "parameters": receipt.get("parameters"),
        "cases": {
            case: {"label": runs[case]["label"], "model": runs[case]["model"],
                   "model_sha256": runs[case]["model_sha256"],
                   "config": runs[case]["config"], "process_exit": runs[case]["process_exit"],
                   "model_path_reported": metrics["model_path"],
                   "monitor_window_s": metrics["monitor"]["window_s"]}
            for case, metrics in (("A", metrics_a), ("B", metrics_b))
        },
        "throughput": {
            "completed_per_s": _pair(metrics_a["npu"]["worker_completed"] / metrics_a["elapsed_s"],
                                     metrics_b["npu"]["worker_completed"] / metrics_b["elapsed_s"]),
            "polled_per_s": _pair(metrics_a["npu"]["polled"] / metrics_a["elapsed_s"],
                                  metrics_b["npu"]["polled"] / metrics_b["elapsed_s"]),
        },
        "counts": {key: _pair(metrics_a["npu"].get(key), metrics_b["npu"].get(key))
                   for key in COUNT_KEYS},
        "stage_ms": {
            stage: {field: _pair((metrics_a["npu"]["stage_ms"].get(stage) or {}).get(field),
                                 (metrics_b["npu"]["stage_ms"].get(stage) or {}).get(field))
                    for field in STAGE_FIELDS}
            for stage in STAGE_KEYS},
        "kernel_stages": {
            stage: {field: _pair(entry.get(field),
                                 ((metrics_b.get("kernel_stages") or {}).get(stage) or {}).get(field))
                    for field in ("samples", "mean_ms", "p95_ms", "max_ms")}
            for stage, entry in (metrics_a.get("kernel_stages") or {}).items()},
        "cpu": {
            "process_cpu_percent_reported": _pair(metrics_a["process_cpu_percent"],
                                                  metrics_b["process_cpu_percent"]),
            "process_cpu_percent_outer": _pair(metrics_a["monitor"]["process_cpu_percent_of_window"],
                                               metrics_b["monitor"]["process_cpu_percent_of_window"]),
            "peak_rss_kib": _pair(metrics_a["peak_rss_kib"], metrics_b["peak_rss_kib"]),
            "vmhwm_peak_kb": _pair(metrics_a["monitor"]["vmhwm_peak_kb"],
                                   metrics_b["monitor"]["vmhwm_peak_kb"]),
            "statm_rss_peak_kb": _pair(metrics_a["monitor"]["statm_rss_peak_kb"],
                                       metrics_b["monitor"]["statm_rss_peak_kb"]),
            "thermal0_max_mdeg": _pair(metrics_a["monitor"]["thermal0_max_mdeg"],
                                       metrics_b["monitor"]["thermal0_max_mdeg"]),
            "monitor_window_s": _pair(metrics_a["monitor"]["window_s"],
                                      metrics_b["monitor"]["window_s"]),
        },
        "frame_age": {field: _pair((metrics_a["vision"].get("frame_age") or {}).get(field),
                                   (metrics_b["vision"].get("frame_age") or {}).get(field))
                      for field in ("samples", "mean_ms", "p50_ms", "p95_ms", "p99_ms", "max_ms")},
        "deadline": {
            case: {"compute_budget": metrics["npu"]["compute_budget"],
                   "frame_age_budget": metrics["vision"]["frame_age_budget"]}
            for case, metrics in (("A", metrics_a), ("B", metrics_b))},
    }
    target = out / "compare.json"
    if target.exists():
        raise SystemExit(f"refusing to replace {target}")
    target.write_text(json.dumps(compare, ensure_ascii=False, indent=2) + "\n",
                      encoding="utf-8", newline="\n")
    return compare


if __name__ == "__main__":
    result = build_compare(sys.argv[1])
    print(json.dumps({"ok": True, "throughput": result["throughput"]}, ensure_ascii=False))
