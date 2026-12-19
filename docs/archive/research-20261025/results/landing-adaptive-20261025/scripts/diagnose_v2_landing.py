"""@file diagnose_v2_landing.py
@brief 有界只读诊断：2 号机真值/估计 XY 分歧的越阈时刻、定位模式时间线与对应融合原因。
@note 只读取已采集的 raw jsonl，不写算法、不改动任何运行产物。
"""

import json
import math
from pathlib import Path

RUN = Path("/mnt/d/Robomaster code/drone/work/landing-adaptive-20261025/run_20261025_221944")
VEHICLE = 2
ALIGN_TOL_US = 20000


def rows(path, kind=None):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.strip():
                continue
            row = json.loads(line)
            if kind is None or row.get("kind") == kind:
                yield row


def main():
    land_start = next((row["sim_time_us"] for row in rows(RUN / "team_mission.jsonl")
                       if row.get("mission_phase") == "LAND_ALL"), None)
    truth = [row for row in rows(RUN / "truth_evaluation_only.jsonl", "truth_evaluation_only")
             if row.get("vehicle") == VEHICLE]
    estimates = sorted((row for row in rows(RUN / f"companion_{VEHICLE}.jsonl", "estimate")),
                       key=lambda row: row["sim_time_us"])

    index = 0
    aligned = []
    for row in truth:
        while index + 1 < len(estimates) and estimates[index + 1]["sim_time_us"] <= row["sim_time_us"]:
            index += 1
        best = estimates[index]
        if index + 1 < len(estimates) and abs(estimates[index + 1]["sim_time_us"] - row["sim_time_us"]) < abs(best["sim_time_us"] - row["sim_time_us"]):
            best = estimates[index + 1]
        if abs(best["sim_time_us"] - row["sim_time_us"]) <= ALIGN_TOL_US:
            aligned.append((row, best, math.hypot(row["x_m"] - best["x_m"], row["y_m"] - best["y_m"])))

    print(f"land_all_start_s={land_start / 1e6 if land_start else None}")
    print(f"aligned_pairs={len(aligned)}")
    for tol in (0.2, 0.5, 1.0, 2.0, 5.0):
        hit = next((item for item in aligned if item[2] > tol), None)
        if hit is None:
            print(f"first_err>{tol}: none")
            continue
        row, est, err = hit
        print(f"first_err>{tol}: t={row['sim_time_us'] / 1e6:.3f}s err={err:.4f}m "
              f"truth=({row['x_m']:.3f},{row['y_m']:.3f}) est=({est['x_m']:.3f},{est['y_m']:.3f}) "
              f"mode={est['localization_mode']} xy_valid={est['xy_valid']} unc={est['xy_uncertainty_m']:.3f}")

    print("mode timeline:")
    previous = None
    for est in estimates:
        if est["localization_mode"] != previous:
            print(f"  t={est['sim_time_us'] / 1e6:.3f}s mode={est['localization_mode']} "
                  f"xy_valid={est['xy_valid']} unc={est['xy_uncertainty_m']:.3f} "
                  f"pos_conf={est['position_confidence']:.3f}")
            previous = est["localization_mode"]

    fusions = [row for row in rows(RUN / f"companion_{VEHICLE}.jsonl", "fusion")]
    overall = {}
    for row in fusions:
        overall[row.get("reason", "")] = overall.get(row.get("reason", ""), 0) + 1
    print("fusion reasons (whole run):")
    for reason, count in sorted(overall.items(), key=lambda item: -item[1])[:12]:
        print(f"  {count:6d}  {reason}")
    window = [row for row in fusions if land_start and land_start - 30000000 <= row["sim_time_us"] <= land_start + 5000000]
    counts = {}
    for row in window:
        counts[row.get("reason", "")] = counts.get(row.get("reason", ""), 0) + 1
    print(f"fusion reasons in [land_all-30s, land_all+5s] ({len(window)} rows):")
    for reason, count in sorted(counts.items(), key=lambda item: -item[1])[:12]:
        print(f"  {count:6d}  {reason}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
