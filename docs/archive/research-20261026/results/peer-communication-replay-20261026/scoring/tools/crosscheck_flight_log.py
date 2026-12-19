#!/usr/bin/env python3
# @file crosscheck_flight_log.py
# @brief 用同一套评分函数核对回放 trace 与飞行日志中记录的 estimate 是否给出相同精度。

"""Cross-check the replayed trace against the recorded estimate rows (read-only).

Both are scored with the same functions imported from ``score_comm_pair.py``, so
an exact match shows the scored arm states are the same estimator output that
was logged during the run, not a re-derived trajectory.

Usage:
    python tools/crosscheck_flight_log.py --companion <companion_3.jsonl> \
        --truth <truth_evaluation_only.jsonl> --vehicle 3 \
        --summary out/pair/summary.json --window-end-s 61.053
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import score_comm_pair as scorer  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--companion", required=True)
    parser.add_argument("--truth", required=True)
    parser.add_argument("--vehicle", type=int, default=3)
    parser.add_argument("--summary", help="summary.json of an arm to compare against")
    parser.add_argument("--window-end-s", type=float, required=True)
    arguments = parser.parse_args()

    companion = Path(arguments.companion)
    truth = scorer.load_truth(Path(arguments.truth), arguments.vehicle)
    end_us = arguments.window_end_s * 1e6

    groups = {}
    for number, row in scorer.iter_jsonl(companion):
        if row.get("kind") != "estimate" or row.get("vehicle") != arguments.vehicle:
            continue
        where = f"{companion}:{number}"
        stamp = scorer.non_negative_int(row, "sim_time_us", where)
        groups.setdefault(stamp, []).append(
            {
                "line": number,
                "pose": {
                    "x": scorer.finite_number(row, "x_m", where),
                    "y": scorer.finite_number(row, "y_m", where),
                    "z": scorer.finite_number(row, "z_m", where),
                    "yaw": scorer.finite_number(row, "yaw_rad", where),
                    "xy_valid": row.get("xy_valid"),
                    "xy_structural_valid": row.get("xy_structural_valid"),
                    "flow_valid": row.get("flow_valid"),
                    "z_valid": row.get("z_valid"),
                    "mode": row.get("localization_mode"),
                },
            }
        )

    span_lo, span_hi = truth.span_us
    stamps = sorted(stamp for stamp in groups if span_lo <= stamp <= min(end_us, span_hi))
    poses, _excluded = scorer.interpolate(truth, stamps, drop_uncovered=False)
    samples = [
        (stamp, occurrence, poses[stamp])
        for stamp in stamps
        for occurrence in range(len(groups[stamp]))
    ]
    metrics = scorer.score_arm({"groups": groups}, samples)
    metrics.pop("rows")

    report = {
        "schema": "comm-metrics-flight-log-crosscheck/v1",
        "companion": str(companion),
        "window_end_s": arguments.window_end_s,
        "samples": len(samples),
        "xy_error_m": metrics["xy_error_m"],
        "yaw_error_deg": metrics["yaw_error_deg"],
        "z_error_m": metrics["z_error_m"],
    }
    if arguments.summary:
        with open(arguments.summary, encoding="utf-8") as stream:
            summary = json.load(stream)
        arm = summary["arms"]["off"]
        report["delta_vs_summary_off"] = {
            "samples": len(samples) - arm["n"],
            "xy_rmse_m": metrics["xy_error_m"]["rmse"] - arm["xy_error_m"]["rmse"],
            "xy_p95_m": metrics["xy_error_m"]["p95"] - arm["xy_error_m"]["p95"],
            "xy_max_m": metrics["xy_error_m"]["max"] - arm["xy_error_m"]["max"],
            "yaw_rmse_deg": metrics["yaw_error_deg"]["rmse"] - arm["yaw_error_deg"]["rmse"],
            "z_rmse_m": metrics["z_error_m"]["rmse"] - arm["z_error_m"]["rmse"],
        }
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    deltas = report.get("delta_vs_summary_off")
    if deltas is not None:
        worst = max(abs(value) for value in deltas.values())
        if worst > 1e-9:
            print(f"crosscheck mismatch: worst delta {worst}", file=sys.stderr)
            return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
