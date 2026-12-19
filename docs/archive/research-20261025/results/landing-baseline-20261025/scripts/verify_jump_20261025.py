"""@file verify_jump_20261025.py
@brief Independently locate the first wrong ToF update in the vehicle-0 bias window and record
its before/after state timestamps with a truth cross-check.
@note Uses recorded rows only. The truth log is sampled at roughly 31 Hz in this run, so the
truth points near the jump are interpolated samples of one continuous trajectory, not
independent repeats. Nothing here is fed back into control.
"""

import bisect
import hashlib
import json
from pathlib import Path

RUN = Path(r"D:\Robomaster code\drone\simulation\runtime\run_20261025_133204")
HERE = Path(__file__).resolve().parents[1]
BIAS_WINDOW = (108_500_000, 110_500_000)


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_truth(vehicle):
    rows = []
    with (RUN / "truth_evaluation_only.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("vehicle") == vehicle:
                rows.append(row)
    rows.sort(key=lambda row: row["sim_time_us"])
    return rows


def interpolate(rows, stamp):
    times = [row["sim_time_us"] for row in rows]
    index = bisect.bisect_left(times, stamp)
    if index == 0:
        row = rows[0]
        return {key: row[key] for key in ("x_m", "y_m", "z_m")}, 0.0
    if index >= len(rows):
        row = rows[-1]
        return {key: row[key] for key in ("x_m", "y_m", "z_m")}, 1.0
    low, high = rows[index - 1], rows[index]
    span = high["sim_time_us"] - low["sim_time_us"]
    frac = 0.0 if span == 0 else (stamp - low["sim_time_us"]) / span
    return {key: low[key] + (high[key] - low[key]) * frac for key in ("x_m", "y_m", "z_m")}, frac


def load_accepted(vehicle):
    rows = []
    with (RUN / "companion_0.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("kind") == "tof_input" and row.get("vehicle") == vehicle and row.get("accepted"):
                rows.append(row)
    rows.sort(key=lambda row: row["sim_time_us"])
    return rows


def describe(row, truth):
    before, after = row["estimate_before"], row["estimate_after"]
    pose_before, pose_after = before["pose_m_rad"], after["pose_m_rad"]
    stamp = before["sim_time_us"]
    truth_pose, frac = interpolate(truth, stamp)
    jump = ((pose_after[0] - pose_before[0]) ** 2 + (pose_after[1] - pose_before[1]) ** 2) ** 0.5
    err_before = ((pose_before[0] - truth_pose["x_m"]) ** 2 + (pose_before[1] - truth_pose["y_m"]) ** 2) ** 0.5
    err_after = ((pose_after[0] - truth_pose["x_m"]) ** 2 + (pose_after[1] - truth_pose["y_m"]) ** 2) ** 0.5
    return {
        "exposure_sim_time_us": row["sim_time_us"],
        "fusion_state_time_us": stamp,
        "state_time_matches_after": after["sim_time_us"] == stamp,
        "sensor": row["sensor"],
        "reason": row["reason"],
        "mode_before": before["localization_mode"],
        "mode_after": after["localization_mode"],
        "pose_before_m_rad": pose_before,
        "pose_after_m_rad": pose_after,
        "estimate_jump_xy_m": jump,
        "truth_at_fusion_m": truth_pose,
        "truth_interp_fraction": frac,
        "xy_error_before_m": err_before,
        "xy_error_after_m": err_after,
        "xy_error_delta_m": err_after - err_before,
    }


def main():
    truth = load_truth(0)
    accepted = load_accepted(0)
    gaps = [accepted[i + 1]["sim_time_us"] - accepted[i]["sim_time_us"] for i in range(len(accepted) - 1)]
    window = [row for row in accepted if BIAS_WINDOW[0] <= row["sim_time_us"] <= BIAS_WINDOW[1]]
    first = window[0]
    report = {
        "run": RUN.name,
        "sources": {"companion_0.jsonl": sha256(RUN / "companion_0.jsonl"),
                    "truth_evaluation_only.jsonl": sha256(RUN / "truth_evaluation_only.jsonl")},
        "truth_sampling": {
            "vehicle": 0,
            "rows": len(truth),
            "span_s": [truth[0]["sim_time_us"] / 1e6, truth[-1]["sim_time_us"] / 1e6],
            "median_dt_us": sorted(truth[i + 1]["sim_time_us"] - truth[i]["sim_time_us"]
                                   for i in range(len(truth) - 1))[len(truth) // 2],
        },
        "accepted_tof_frames": {
            "total_in_run": len(accepted),
            "first_in_bias_window": first["sim_time_us"],
            "in_bias_window": len(window),
            "max_gap_us": max(gaps) if gaps else None,
        },
        "first_wrong_update": describe(first, truth),
        "earlier_accepted_frames": [describe(row, truth) for row in accepted if row["sim_time_us"] < BIAS_WINDOW[0]],
        "notes": [
            "exposure_sim_time_us is the frame exposure time (frame.sim_time); fusion_state_time_us "
            "is the estimate_before/after timestamp, which is when the update was applied.",
            "The truth trajectory is a single continuous recording sampled at roughly 31 Hz; the "
            "interpolated value at the fusion time is a cross-check, not an independent repeat.",
            "estimate_before/after pin down one update, but the run logs no estimator internals, so "
            "this is not a bit-exact EKF replay.",
        ],
    }
    (HERE / "jump-verification.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
