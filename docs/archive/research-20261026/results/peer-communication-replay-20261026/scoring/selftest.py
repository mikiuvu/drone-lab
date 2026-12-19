#!/usr/bin/env python3
# @file selftest.py
# @brief 用解析解与真实记录行验证 score_comm_pair.py 不是退化的评分器。

"""Self-test for score_comm_pair.py.

Case ``analytic`` builds a synthetic truth ramp plus estimates at known constant
offsets, so every reported metric has a closed-form expected value.  The test
fails if the scorer reports zero simply because both arms are byte identical.

Case ``recorded`` (optional, ``--companion``) reserializes the vehicle estimate
rows of a recorded run into the trace schema and scores two identical copies.
It checks schema and time-base handling on real stamps.  Both arms use the same
recorded estimates, so the numbers describe that log only; they are a tooling
check and not a communication experiment result.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCORER = HERE / "score_comm_pair.py"


def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False) + "\n")


def write_arm_summary(directory, checksum, raw_value=None):
    """Minimal arm summary carrying only the frozen local-input fingerprint."""
    directory.mkdir(parents=True, exist_ok=True)
    payload = {
        "schema": "comm-pairing-selftest-summary/v1",
        "local_input_checksum_fnv1a64": checksum if raw_value is None else raw_value,
    }
    with (directory / "summary.json").open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(payload, stream, ensure_ascii=False)
        stream.write("\n")


def trace_row(line, state):
    return {
        "rec": "state",
        "line": line,
        "seq": -1,
        "kind": "estimate",
        "phase": "publish",
        "state": state,
        "report": None,
    }


def state(stamp_us, x, y, z, yaw, mode="TRACKING"):
    return {
        "sim_time_us": stamp_us,
        "x": x,
        "y": y,
        "z": z,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": yaw,
        "vx": 0.0,
        "vy": 0.0,
        "vz": 0.0,
        "xy_valid": True,
        "xy_structural_valid": True,
        "flow_valid": True,
        "z_valid": True,
        "mode": mode,
    }


def run_scorer(arguments):
    completed = subprocess.run(
        [sys.executable, str(SCORER), *arguments],
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    return completed


def load_summary(out_dir):
    with (out_dir / "summary.json").open("r", encoding="utf-8") as stream:
        return json.load(stream)


def assert_close(label, actual, expected, tolerance=1e-12):
    if actual is None:
        raise SystemExit(f"{label}: expected {expected!r}, got None")
    if abs(actual - expected) > tolerance * max(1.0, abs(expected)):
        raise SystemExit(f"{label}: expected {expected!r}, got {actual!r}")


def analytic_case(root):
    truth = []
    for index in range(0, 201):
        stamp = index * 10_000  # 0 .. 2.0 s in 10 ms steps
        truth.append(
            {
                "kind": "truth_evaluation_only",
                "vehicle": 7,
                "sim_time_us": stamp,
                "x_m": 0.5 * stamp / 1e6,
                "y_m": -0.25 * stamp / 1e6,
                "z_m": 1.0 + 0.1 * stamp / 1e6,
                "yaw_rad": (stamp / 1e6) * 0.2,
                "landed": False,
            }
        )
    write_jsonl(root / "truth.jsonl", truth)

    # 发布时刻落在真值样本之间，强制走插值分支。
    stamps = [stamp + 5_000 for stamp in (index * 20_000 for index in range(0, 100))]
    dx, dy, dz, dyaw = 0.010, -0.020, 0.005, 0.003
    off_rows = []
    for line, stamp in enumerate(stamps, 1):
        t_s = stamp / 1e6
        off_rows.append(
            trace_row(
                line,
                state(
                    stamp,
                    0.5 * t_s + dx,
                    -0.25 * t_s + dy,
                    1.0 + 0.1 * t_s + dz,
                    t_s * 0.2 + dyaw,
                ),
            )
        )
    write_jsonl(root / "off" / "state-trace.jsonl", off_rows)
    write_jsonl(root / "on" / "state-trace.jsonl", off_rows)
    fixture_checksum = "0123456789abcdef"
    write_arm_summary(root / "off", fixture_checksum)
    write_arm_summary(root / "on", fixture_checksum)

    out = root / "out-identical"
    completed = run_scorer(
        [
            "score",
            "--truth",
            str(root / "truth.jsonl"),
            "--vehicle",
            "7",
            "--off",
            str(root / "off"),
            "--on",
            str(root / "on"),
            "--out",
            str(out),
        ]
    )
    if completed.returncode != 0:
        raise SystemExit(f"analytic scoring failed: {completed.stdout}\n{completed.stderr}")
    summary = load_summary(out)
    expected_xy = math.hypot(dx, dy)
    results = {"analytic_identical_arms": {}}
    for arm in ("off", "on"):
        metrics = summary["arms"][arm]
        assert_close(f"{arm}.xy.rmse", metrics["xy_error_m"]["rmse"], expected_xy)
        assert_close(f"{arm}.xy.p95", metrics["xy_error_m"]["p95"], expected_xy)
        assert_close(f"{arm}.xy.max", metrics["xy_error_m"]["max"], expected_xy)
        assert_close(f"{arm}.yaw.rmse", metrics["yaw_error_rad"]["rmse"], abs(dyaw))
        assert_close(f"{arm}.z.rmse", metrics["z_error_m"]["rmse"], abs(dz))
        assert_close(f"{arm}.z.mean", metrics["z_error_m"]["mean_signed"], dz)
        assert_close(f"{arm}.yaw.mean", metrics["yaw_error_rad"]["mean_signed"], dyaw)
        results["analytic_identical_arms"][arm] = {
            "xy_rmse_m": metrics["xy_error_m"]["rmse"],
            "yaw_mean_rad": metrics["yaw_error_rad"]["mean_signed"],
            "z_mean_m": metrics["z_error_m"]["mean_signed"],
            "samples": metrics["n"],
        }
    if summary["arms"]["off"]["xy_error_m"]["rmse"] == 0.0:
        raise SystemExit("scorer reported zero XY error for known-offset estimates")
    if summary["estimator_isolation_evidence"]["trace_sha256_equal"] is not True:
        raise SystemExit("identical arms were not detected as byte identical")
    gates = summary["gates"]
    if not all(gates[key] is True for key in gates):
        raise SystemExit(f"unexpected gate state: {gates}")
    results["analytic_identical_arms"]["paired_samples"] = summary["time_alignment"]["paired_samples"]
    results["analytic_identical_arms"]["interpolated_hit_rate"] = summary["time_alignment"]["truth_exact_hit_rate"]

    # 负对照：仅改动 on 臂一帧，评分必须出现可测差异。
    on_rows = [json.loads(json.dumps(row)) for row in off_rows]
    on_rows[10]["state"]["x"] += 0.02
    on_rows[10]["state"]["yaw"] += 0.01
    write_jsonl(root / "on-shifted" / "state-trace.jsonl", on_rows)
    write_arm_summary(root / "on-shifted", fixture_checksum)
    shifted_out = root / "out-shifted"
    completed = run_scorer(
        [
            "score",
            "--truth",
            str(root / "truth.jsonl"),
            "--vehicle",
            "7",
            "--off",
            str(root / "off"),
            "--on",
            str(root / "on-shifted"),
            "--out",
            str(shifted_out),
        ]
    )
    if completed.returncode not in (0, 5):
        raise SystemExit(f"shifted scoring failed unexpectedly: {completed.stderr}")
    shifted = load_summary(shifted_out)
    identity = shifted["estimator_isolation_evidence"]["state_identity"]
    if identity["samples_with_pose_difference"] != 1:
        raise SystemExit(f"expected exactly one differing sample, got {identity}")
    delta_yaw = shifted["deltas_on_minus_off"]["yaw_max_abs_deg"]
    if delta_yaw is None or delta_yaw <= 0.0:
        raise SystemExit("yaw perturbation was not reflected in the delta metrics")
    if shifted["estimator_isolation_evidence"]["trace_sha256_equal"]:
        raise SystemExit("perturbed arm still reported as byte identical")
    results["analytic_negative_control"] = {
        "samples_with_pose_difference": identity["samples_with_pose_difference"],
        "deltas_on_minus_off": shifted["deltas_on_minus_off"],
    }

    # 精确命中真值样本：发布时刻与真值行完全重合，必须判定为 exact hit 且不插值。
    exact_rows = []
    for line, truth_row in enumerate(truth[::2], 1):
        stamp = truth_row["sim_time_us"]
        exact_rows.append(
            trace_row(
                line,
                state(
                    stamp,
                    truth_row["x_m"] + dx,
                    truth_row["y_m"] + dy,
                    truth_row["z_m"] + dz,
                    truth_row["yaw_rad"] + dyaw,
                ),
            )
        )
    write_jsonl(root / "exact-off" / "state-trace.jsonl", exact_rows)
    write_jsonl(root / "exact-on" / "state-trace.jsonl", exact_rows)
    write_arm_summary(root / "exact-off", fixture_checksum)
    write_arm_summary(root / "exact-on", fixture_checksum)
    exact_out = root / "out-exact"
    completed = run_scorer(
        [
            "score",
            "--truth",
            str(root / "truth.jsonl"),
            "--vehicle",
            "7",
            "--off",
            str(root / "exact-off"),
            "--on",
            str(root / "exact-on"),
            "--out",
            str(exact_out),
        ]
    )
    if completed.returncode != 0:
        raise SystemExit(f"exact-hit scoring failed: {completed.stderr}")
    exact_summary = load_summary(exact_out)
    hit_rate = exact_summary["time_alignment"]["truth_exact_hit_rate"]
    if hit_rate != 1.0:
        raise SystemExit(f"exact stamps were interpolated instead of taken directly: hit rate {hit_rate}")
    assert_close(
        "exact.xy.rmse",
        exact_summary["arms"]["off"]["xy_error_m"]["rmse"],
        math.hypot(dx, dy),
    )
    results["analytic_exact_hits"] = {
        "paired_samples": exact_summary["time_alignment"]["paired_samples"],
        "truth_exact_hit_rate": hit_rate,
        "xy_rmse_m": exact_summary["arms"]["off"]["xy_error_m"]["rmse"],
        "yaw_mean_rad": exact_summary["arms"]["off"]["yaw_error_rad"]["mean_signed"],
    }

    # 窗口过滤：窗口外的样本必须计入 window_excluded，窗口内必须零缺真值。
    windowed_out = root / "out-windowed"
    completed = run_scorer(
        [
            "score",
            "--truth",
            str(root / "truth.jsonl"),
            "--vehicle",
            "7",
            "--off",
            str(root / "off"),
            "--on",
            str(root / "on"),
            "--window-start-s",
            "0.5",
            "--window-end-s",
            "1.5",
            "--out",
            str(windowed_out),
        ]
    )
    if completed.returncode != 0:
        raise SystemExit(f"windowed scoring failed: {completed.stderr}")
    windowed = load_summary(windowed_out)
    alignment = windowed["time_alignment"]
    expected_inside = sum(1 for stamp in stamps if 500_000 <= stamp <= 1_500_000)
    if alignment["window_excluded_samples"] != len(stamps) - expected_inside:
        raise SystemExit(f"window exclusion count wrong: {alignment['window_excluded_samples']}")
    if alignment["excluded_uncovered_samples"] != 0:
        raise SystemExit("windowed scoring reported uncovered samples inside a covered window")
    if alignment["scored_samples"] != expected_inside:
        raise SystemExit(f"windowed sample count wrong: {alignment['scored_samples']}")
    reconcile = windowed["publish_row_reconciliation"]
    if not (reconcile["off_balances"] and reconcile["on_balances"]):
        raise SystemExit(f"publish row reconciliation does not balance: {reconcile}")
    gates = windowed["gates"]
    if gates["arm_stamps_identical"] is not True or gates["truth_coverage_complete"] is not True:
        raise SystemExit(f"unexpected windowed gate state: {gates}")
    results["analytic_window_filter"] = {
        "window_s": alignment["window_s"],
        "publish_rows_per_arm": reconcile["off_publish_rows"],
        "excluded_by_window": reconcile["excluded_by_window"],
        "scored_samples": reconcile["scored_samples"],
        "excluded_uncovered": reconcile["excluded_uncovered"],
        "gates": gates,
    }

    # 本地输入一致性门：指纹不一致、缺摘要、字段类型错误都必须返回 6，且保留评分结果。
    negative_arms = {
        # label: (summary checksum, raw field override, expected gate value)
        "checksum-mismatch": ("ffffffffffffffff", None, False),
        "summary-missing": (None, None, None),
        "checksum-badtype": ("ignored", 123, None),
    }
    results["input_consistency_gate"] = {}
    for label, (checksum, raw_value, expected_gate) in negative_arms.items():
        arm_dir = root / f"on-{label}"
        write_jsonl(arm_dir / "state-trace.jsonl", off_rows)
        if checksum is not None:
            write_arm_summary(arm_dir, checksum, raw_value=raw_value)
        negative_out = root / f"out-{label}"
        completed = run_scorer(
            [
                "score",
                "--truth",
                str(root / "truth.jsonl"),
                "--vehicle",
                "7",
                "--off",
                str(root / "off"),
                "--on",
                str(arm_dir),
                "--out",
                str(negative_out),
            ]
        )
        if completed.returncode != 6:
            raise SystemExit(f"{label}: expected exit 6, got {completed.returncode}")
        negative = load_summary(negative_out)
        if negative["gates"]["frozen_local_inputs_identically_consumed"] is not expected_gate:
            raise SystemExit(
                f"{label}: gate should be {expected_gate!r}, "
                f"got {negative['gates']['frozen_local_inputs_identically_consumed']!r}"
            )
        reason = negative["estimator_isolation_evidence"]["frozen_local_inputs_reason"]
        if not reason:
            raise SystemExit(f"{label}: no reason recorded for the failed gate")
        if negative["arms"]["off"]["n"] != len(stamps):
            raise SystemExit(f"{label}: scoring results were not preserved")
        results["input_consistency_gate"][label] = {
            "exit": completed.returncode,
            "gate": negative["gates"]["frozen_local_inputs_identically_consumed"],
            "reason": reason,
            "scored_samples": negative["arms"]["off"]["n"],
        }
    return results


def recorded_case(root, companion, vehicle):
    rows = []
    line = 0
    with companion.open("r", encoding="utf-8") as stream:
        for number, text in enumerate(stream, 1):
            if "\"kind\":\"estimate\"" not in text and "\"kind\": \"estimate\"" not in text:
                continue
            row = json.loads(text)
            if row.get("kind") != "estimate" or row.get("vehicle") != vehicle:
                continue
            line += 1
            rows.append(
                trace_row(
                    number,
                    {
                        "sim_time_us": row["sim_time_us"],
                        "x": row["x_m"],
                        "y": row["y_m"],
                        "z": row["z_m"],
                        "roll": 0.0,
                        "pitch": 0.0,
                        "yaw": row["yaw_rad"],
                        "vx": row.get("vx_mps"),
                        "vy": row.get("vy_mps"),
                        "vz": row.get("vz_mps"),
                        "xy_valid": row["xy_valid"],
                        "xy_structural_valid": row["xy_structural_valid"],
                        "flow_valid": row["flow_valid"],
                        "z_valid": row["z_valid"],
                        "mode": row["localization_mode"],
                    },
                )
            )
    write_jsonl(root / "recorded-off" / "state-trace.jsonl", rows)
    write_jsonl(root / "recorded-on" / "state-trace.jsonl", rows)
    write_arm_summary(root / "recorded-off", "fedcba9876543210")
    write_arm_summary(root / "recorded-on", "fedcba9876543210")
    out = root / "out-recorded"
    completed = run_scorer(
        [
            "score",
            "--truth",
            str(TRUTH),
            "--vehicle",
            str(vehicle),
            "--off",
            str(root / "recorded-off"),
            "--on",
            str(root / "recorded-on"),
            "--drop-uncovered",
            "--out",
            str(out),
        ]
    )
    if completed.returncode != 4:
        raise SystemExit(
            f"recorded case must fail coverage with exit 4, got {completed.returncode}: {completed.stderr}"
        )
    summary = load_summary(out)
    alignment = summary["time_alignment"]
    return {
        "publish_rows": alignment["off_publish_rows"],
        "paired_stamps": alignment["paired_stamps"],
        "paired_samples": alignment["paired_samples"],
        "scored_samples": alignment["scored_samples"],
        "repeated_publish_rows": alignment["off_repeated_publish_rows"],
        "stamps_with_repeats": alignment["off_stamps_with_repeats"],
        "max_publish_rows_per_stamp": alignment["max_publish_rows_per_stamp"],
        "excluded_uncovered_stamps": alignment["excluded_uncovered_stamps"],
        "excluded_uncovered_samples": alignment["excluded_uncovered_samples"],
        "excluded_reasons": alignment["excluded_reasons"],
        "truth_exact_hit_rate": alignment["truth_exact_hit_rate"],
        "truth_bracket_gap_max_s": alignment["truth_bracket_gap_s"]["max"],
        "window_s": alignment["window_s"],
        "gates": summary["gates"],
        "xy_rmse_m": summary["arms"]["off"]["xy_error_m"]["rmse"],
        "xy_p95_m": summary["arms"]["off"]["xy_error_m"]["p95"],
        "xy_max_m": summary["arms"]["off"]["xy_error_m"]["max"],
        "yaw_rmse_rad": summary["arms"]["off"]["yaw_error_rad"]["rmse"],
        "z_rmse_m": summary["arms"]["off"]["z_error_m"]["rmse"],
        "xy_valid_rate": summary["arms"]["off"]["validity"]["xy_valid_rate"],
    }


TRUTH = None


def main():
    global TRUTH
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--companion", help="optional companion_<n>.jsonl used for the recorded case")
    parser.add_argument("--truth", help="truth log required by the recorded case")
    parser.add_argument("--vehicle", type=int, default=3)
    parser.add_argument("--keep", help="keep the generated fixtures in this directory")
    arguments = parser.parse_args()
    if arguments.companion and not arguments.truth:
        parser.error("--companion requires --truth")

    results = {}
    if arguments.keep:
        root = Path(arguments.keep)
        root.mkdir(parents=True, exist_ok=True)
        results["analytic"] = analytic_case(root)
        if arguments.companion:
            TRUTH = Path(arguments.truth)
            results["recorded"] = recorded_case(root, Path(arguments.companion), arguments.vehicle)
    else:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            results["analytic"] = analytic_case(root)
            if arguments.companion:
                TRUTH = Path(arguments.truth)
                results["recorded"] = recorded_case(root, Path(arguments.companion), arguments.vehicle)

    print(json.dumps({"schema": "comm-metrics-selftest/v1", "pass": True, "cases": results},
                     ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
