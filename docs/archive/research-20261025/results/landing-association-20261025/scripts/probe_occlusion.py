"""@file probe_occlusion.py
@brief For the four bottom-row sensor-0 cells of the first wrong update, check whether their
measured ray can be explained by an already-landed peer body standing in the way.
@note Peer positions come from the truth log (diagnosis only). Peer attitude comes from each
PX4 ULog with the conversion verified in scripts/audit_contact_impulse.py plus the FLU body
axes used by the estimator. The body is approximated by the collision cylinder
radius 0.052 m / half-height 0.016 m: a hit supports possible occlusion, but a miss does not
rule out props or the visual mesh, which are not in this approximation.
"""

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(r"D:\Robomaster code\drone")
WORK = ROOT / "work/landing-current-20261025"
RUN = ROOT / "simulation/runtime/run_20261025_133204"
PROBE = WORK / "firstframe-probe.json"
OUT = WORK / "firstframe-occlusion.json"

EXPOSURE_US = 109_297_000
CELLS = (58, 59, 60, 61)
PEERS = (1, 2, 3)
BODY_RADIUS_M = 0.052
BODY_HALF_HEIGHT_M = 0.016
NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
FRD_FROM_FLU = np.diag([1.0, -1.0, -1.0])


def quaternion_rotation(quaternion):
    w, x, y, z = quaternion / np.linalg.norm(quaternion)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def slerp(left, right, fraction):
    dot = float(np.dot(left, right))
    if dot < 0:
        right, dot = -right, -dot
    if dot > 0.9995:
        return (1 - fraction) * left + fraction * right
    angle = math.acos(min(max(dot, -1.0), 1.0))
    return (math.sin((1 - fraction) * angle) * left + math.sin(fraction * angle) * right) / math.sin(angle)


def load_truth():
    per = {}
    with (RUN / "truth_evaluation_only.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            per.setdefault(row["vehicle"], []).append(row)
    for rows in per.values():
        rows.sort(key=lambda row: row["sim_time_us"])
    return per


def truth_at(rows, stamp):
    times = [row["sim_time_us"] for row in rows]
    index = min(max(int(np.searchsorted(times, stamp)), 0), len(rows) - 1)
    if index == 0:
        return rows[0]
    low, high = rows[index - 1], rows[index]
    span = high["sim_time_us"] - low["sim_time_us"]
    fraction = 0.0 if span == 0 else (stamp - low["sim_time_us"]) / span
    return {key: low[key] + (high[key] - low[key]) * fraction for key in ("x_m", "y_m", "z_m", "yaw_rad")}


def load_attitude(vehicle):
    stamps, quaternions = [], []
    with (WORK / ("ulog-vehicle_attitude_groundtruth-v%d.csv" % vehicle)).open(encoding="utf-8") as handle:
        next(handle)
        for line in handle:
            parts = [float(value) for value in line.split(",")]
            stamps.append(int(parts[0]))
            quaternions.append(np.array(parts[1:5]))
    return np.array(stamps), quaternions


def attitude_at(stamps, quaternions, stamp):
    """Interpolated quaternion plus how the requested stamp mapped onto the log."""
    if stamp < stamps[0]:
        return quaternions[0], 0.0, "clamped_before_first_sample"
    if stamp > stamps[-1]:
        return quaternions[-1], 1.0, "clamped_after_last_sample"
    index = int(np.searchsorted(stamps, stamp))
    if index == 0:
        return quaternions[0], 0.0, "at_first_sample"
    span = stamps[index] - stamps[index - 1]
    fraction = 0.0 if span == 0 else (stamp - stamps[index - 1]) / span
    return slerp(quaternions[index - 1], quaternions[index], fraction), fraction, "interpolated"


def cylinder_span(origin, ray, center, axis):
    """Ray parameter interval where the ray is inside the peer body cylinder."""
    offset = origin - center
    ray_perp = ray - (ray @ axis) * axis
    off_perp = offset - (offset @ axis) * axis
    a = float(ray_perp @ ray_perp)
    if a < 1e-12:
        return None
    b = 2.0 * float(off_perp @ ray_perp)
    c = float(off_perp @ off_perp) - BODY_RADIUS_M ** 2
    disc = b * b - 4 * a * c
    if disc <= 0:
        return None
    root = math.sqrt(disc)
    low, high = (-b - root) / (2 * a), (-b + root) / (2 * a)
    ray_axial = float(ray @ axis)
    if abs(ray_axial) < 1e-12:
        if abs(float(offset @ axis)) > BODY_HALF_HEIGHT_M:
            return None
    else:
        cap_low = (-BODY_HALF_HEIGHT_M - float(offset @ axis)) / ray_axial
        cap_high = (BODY_HALF_HEIGHT_M - float(offset @ axis)) / ray_axial
        low, high = max(low, min(cap_low, cap_high)), min(high, max(cap_low, cap_high))
    return (low, high) if low <= high else None


def main():
    probe = json.loads(PROBE.read_text(encoding="utf-8"))
    truth = load_truth()
    attitudes = {vehicle: load_attitude(vehicle) for vehicle in PEERS}
    rows = [row for row in probe["rows"] if row["sensor"] == 0 and row["cell"] in CELLS
            and row["variant"] in (0, 2) and row.get("hit")]
    results = []
    for row in rows:
        origin = np.array(row["origin"])
        ray = np.array(row["ray"])
        endpoint = np.array(row["measured_endpoint"])
        entry = {"variant": row["variant"], "sensor": row["sensor"], "cell": row["cell"],
                 "distance_m": row["distance_m"], "map_depth_m": row.get("map_depth_m"),
                 "depth_diff_m": row.get("depth_diff_m"),
                 "measured_endpoint": endpoint.tolist(), "peers": {}}
        for peer in PEERS:
            pose = truth_at(truth[peer], row["frame_us"])
            center = np.array([pose["x_m"], pose["y_m"], pose["z_m"]])
            stamps, quaternions = attitudes[peer]
            quaternion, fraction, mapping = attitude_at(stamps, quaternions, row["frame_us"])
            rotation = NED_TO_ENU @ quaternion_rotation(quaternion) @ FRD_FROM_FLU
            axis = rotation @ np.array([0.0, 0.0, 1.0])
            span = cylinder_span(origin, ray, center, axis)
            entry["peers"][str(peer)] = {
                "center_m": center.tolist(),
                "attitude_slerp_fraction": fraction,
                "attitude_mapping": mapping,
                "attitude_first_us": int(stamps[0]),
                "attitude_last_us": int(stamps[-1]),
                "attitude_age_us": int(row["frame_us"]) - int(stamps[-1]),
                "axis_world": axis.tolist(),
                "endpoint_to_center_m": float(np.linalg.norm(endpoint - center)),
                "endpoint_to_center_xy_m": float(np.linalg.norm((endpoint - center)[:2])),
                "endpoint_to_center_z_m": float(endpoint[2] - center[2]),
                "ray_enters_body_cylinder": span is not None,
                "cylinder_depth_span_m": list(span) if span else None,
                "measured_depth_inside_span": bool(span and span[0] <= row["distance_m"] <= span[1]),
            }
        results.append(entry)
    report = {
        "run": RUN.name,
        "exposure_us": EXPOSURE_US,
        "cells": list(CELLS),
        "body_approximation": {"radius_m": BODY_RADIUS_M, "half_height_m": BODY_HALF_HEIGHT_M,
                               "note": "collision cylinder only; a miss does not rule out props or "
                                       "the visual mesh"},
        "attitude_note": "Peer positions are truth at the exposure stamp. Peer attitudes come from each "
                         "ULog, which for an already-landed and disarmed vehicle may end before the "
                         "exposure stamp; check attitude_mapping per peer. A clamped last sample is a "
                         "stationary-body approximation, so the cylinder result is approximate too.",
        "results": results,
    }
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("exposure=%d cells=%s" % (EXPOSURE_US, list(CELLS)))
    for entry in results:
        print("variant=%d cell=%d d=%.4f map=%.4f diff=%+.4f endpoint=(%.3f, %.3f, %.3f)" % (
            entry["variant"], entry["cell"], entry["distance_m"], entry["map_depth_m"],
            entry["depth_diff_m"], *entry["measured_endpoint"]))
        for peer in PEERS:
            info = entry["peers"][str(peer)]
            print("    peer%d center=(%.3f, %.3f, %.3f) dist3d=%.3f distxy=%.3f dz=%+.3f "
                  "cylinder=%s span=%s inside=%s attitude=%s last_us=%d age_us=%d" % (
                      peer, *info["center_m"], info["endpoint_to_center_m"],
                      info["endpoint_to_center_xy_m"], info["endpoint_to_center_z_m"],
                      info["ray_enters_body_cylinder"], info["cylinder_depth_span_m"],
                      info["measured_depth_inside_span"], info["attitude_mapping"],
                      info["attitude_last_us"], info["attitude_age_us"]))
    print("wrote", OUT)


if __name__ == "__main__":
    main()
