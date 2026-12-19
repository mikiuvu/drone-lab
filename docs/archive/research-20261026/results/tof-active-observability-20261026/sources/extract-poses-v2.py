"""Matched poses for the observability probe.

Every pairing carries delta_t and is rejected beyond MATCH_LIMIT_US. Missing sources are null:
tof_input is only emitted while the coordinator is in LAND_ALL/COMPLETE, so early-phase targets
have no raw cells at all (only fusion statistics are comparable there).
"""

import json
import sys
from pathlib import Path

RUN = Path(sys.argv[1])
MATCH_LIMIT_US = 50000
TARGETS = {0: [8.0, 84.0, 88.0], 3: [3.0, 84.0, 88.0]}


def iter_jsonl(path):
    with path.open(encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                yield json.loads(line)
            except Exception:
                continue


def nearest(rows, t_us):
    """Nearest row by |sim_time_us - t_us| within MATCH_LIMIT_US, else (None, None)."""
    best = None
    best_delta = None
    for row in rows:
        delta = abs(row["sim_time_us"] - t_us)
        if best is None or delta < best_delta:
            best, best_delta = row, delta
    if best is not None and best_delta <= MATCH_LIMIT_US:
        return best, best_delta
    return None, best_delta


def main():
    for vehicle, times in TARGETS.items():
        estimates, attitudes, truths = [], [], []
        tof_frames = {}
        for row in iter_jsonl(RUN / f"companion_{vehicle}.jsonl"):
            kind = row.get("kind")
            if kind == "estimate":
                estimates.append(row)
            elif kind == "gyro_yaw_input":
                attitudes.append(row)
            elif kind == "tof_input":
                tof_frames.setdefault(row["sim_time_us"], {})[row["sensor"]] = row
        for row in iter_jsonl(RUN / "truth_evaluation_only.jsonl"):
            if row["vehicle"] == vehicle:
                truths.append(row)

        for t_s in times:
            t_us = int(t_s * 1e6)
            estimate, estimate_delta = nearest(estimates, t_us)
            attitude, attitude_delta = nearest(attitudes, t_us)
            truth, truth_delta = nearest(truths, t_us)
            tof_stamps = sorted(tof_frames)
            tof_stamp = min(tof_stamps, key=lambda s: abs(s - t_us)) if tof_stamps else None
            tof_delta = abs(tof_stamp - t_us) if tof_stamp is not None else None
            if tof_delta is not None and tof_delta > MATCH_LIMIT_US:
                tof_stamp, tof_delta = None, tof_delta

            sensors = None
            if tof_stamp is not None:
                sensors = {}
                for sensor in (0, 1, 2):
                    row = tof_frames[tof_stamp].get(sensor)
                    sensors[sensor] = (sum(1 for x in row["valid"] if x) if row else None)

            print(json.dumps({
                "vehicle": vehicle,
                "t_s": t_s,
                "estimate": ({"x": estimate["x_m"], "y": estimate["y_m"], "z": estimate["z_m"],
                              "yaw_rad": estimate.get("yaw_rad"),
                              "mode": estimate.get("localization_mode"),
                              "delta_t_us": estimate_delta} if estimate else None),
                "processed_attitude": ({"roll_flu_rad": attitude.get("roll_flu_rad"),
                                        "pitch_flu_rad": attitude.get("pitch_flu_rad"),
                                        "yaw_enu_rad": attitude.get("source_yaw_rad"),
                                        "delta_t_us": attitude_delta} if attitude else None),
                "truth_reference": ({"x": truth["x_m"], "y": truth["y_m"], "z": truth["z_m"],
                                     "yaw_rad": truth["yaw_rad"], "delta_t_us": truth_delta}
                                    if truth else None),
                "raw_tof": ({"stamp_us": tof_stamp, "delta_t_us": tof_delta,
                             "valid_cells_per_sensor": sensors} if tof_stamp is not None
                            else {"stamp_us": None, "delta_t_us": tof_delta, "valid_cells_per_sensor": None,
                                  "note": "no raw tof_input within limit (landing-only logging)"}),
            }, ensure_ascii=False))


if __name__ == "__main__":
    main()
