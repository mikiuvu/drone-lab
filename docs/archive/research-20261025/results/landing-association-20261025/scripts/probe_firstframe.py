"""@file probe_firstframe.py
@brief Read-only association probe for the first wrong vehicle-0 ToF update.
@note Rebuilds the exposure pose the way Estimator::fuseTof does and asks the production
TerrainMap::raycast (work/landing-current-20261025/tof-raycast-helper) for the static map depth
along each measured ray.
      Variant 0 is a constant-attitude approximation: the exposure position is rolled back with
      the recorded state velocity, but the rotation is the recorded state attitude. The run does
      not log the estimator's IMU attitude history, so the production attitudeDelta cannot be
      reconstructed from it; variant 0 therefore is a lead, not a replay of the update.
      Variant 2 uses the PX4 ULog ground-truth attitude with the conversion already verified in
      scripts/audit_contact_impulse.py (Hamilton quaternion, body FRD -> local NED) mapped into
      the simulator's ENU frame; the yaw is cross-checked against the recorded truth and state.
      Truth is used for diagnosis only and never enters a control path.
"""

import hashlib
import json
import math
import re
import subprocess
from pathlib import Path

import numpy as np

ROOT = Path(r"D:\Robomaster code\drone")
RUN = ROOT / "simulation/runtime/run_20261025_133204"
WORK = ROOT / "work/landing-current-20261025"
HELPER = WORK / "tof-raycast-helper"
TYPES_HPP = ROOT / "simulation/companion/include/companion/types.hpp"
TERRAIN = ROOT / "simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap"
ULG = WORK / "wsl-px4/run_20261025_133204/px4_0/log/2026-10-25/05_32_20.ulg"
OUT = WORK / "firstframe-probe.json"

TARGET = (109_297_000, 0)          # exposure stamp, sensor of the first accepted bad update
NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
# The estimator body axes are FLU (x forward, y left, z up); the ULog quaternion is body FRD.
FRD_FROM_FLU = np.diag([1.0, -1.0, -1.0])


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def config_default(name):
    """Read a Config default straight out of the current header, with its source location."""
    text = TYPES_HPP.read_text(encoding="utf-8")
    match = re.search(r"\b%s\{([0-9.eE+-]+)\}" % re.escape(name), text)
    if not match:
        raise RuntimeError("no default for %s in %s" % (name, TYPES_HPP))
    line = text[:match.start()].count("\n") + 1
    return float(match.group(1)), "%s:%d" % (TYPES_HPP.relative_to(ROOT), line)


def rot(roll, pitch, yaw):
    return (np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
            @ np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
            @ np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)], [0, math.sin(roll), math.cos(roll)]]))


def euler(rotation):
    """Inverse of rot(): roll, pitch, yaw for a body-to-world matrix."""
    return (math.atan2(rotation[2, 1], rotation[2, 2]),
            math.asin(-min(max(rotation[2, 0], -1.0), 1.0)),
            math.atan2(rotation[1, 0], rotation[0, 0]))


def quaternion_rotation(quaternion):
    """Body-FRD vector into local NED, matching scripts/audit_contact_impulse.py."""
    w, x, y, z = quaternion / np.linalg.norm(quaternion)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]), (w, x, y, z)


def slerp(left, right, fraction):
    dot = float(np.dot(left, right))
    if dot < 0:
        right, dot = -right, -dot
    if dot > 0.9995:
        return (1 - fraction) * left + fraction * right
    angle = math.acos(min(max(dot, -1.0), 1.0))
    return (math.sin((1 - fraction) * angle) * left + math.sin(fraction * angle) * right) / math.sin(angle)


def body_ray(mount, cell):
    row, col = cell // 8, cell % 8
    u = (col - 3.5) / 4.0 * math.tan(mount["horizontal_fov_rad"] / 2)
    v = (row - 3.5) / 4.0 * math.tan(mount["vertical_fov_rad"] / 2)
    return rot(mount["roll_rad"], mount["pitch_down_rad"], mount["yaw_rad"]) @ np.array([1.0, -u, -v])


def scan_log():
    """One pass. The cache stops growing at the target row; the fusion record is read separately."""
    seen, fusion, stopped = [], None, False
    with (RUN / "companion_0.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            kind = row.get("kind")
            if kind == "fusion" and row.get("sensor_kind") == "tof" and \
                    row["sim_time_us"] == TARGET[0] and row.get("accepted"):
                fusion = row
            elif kind == "tof_input" and not stopped:
                seen.append(row)
                if (row["sim_time_us"], row["sensor"]) == TARGET:
                    stopped = True
    cache = {}
    for row in seen:
        cache[row["sensor"]] = row
    return cache, fusion


def load_ulog_attitude():
    stamps, quaternions = [], []
    with (WORK / "ulog-vehicle_attitude_groundtruth-v0.csv").open(encoding="utf-8") as handle:
        next(handle)
        for line in handle:
            parts = [float(value) for value in line.split(",")]
            stamps.append(int(parts[0]))
            quaternions.append(np.array(parts[1:5]))
    return np.array(stamps), quaternions


def load_truth():
    rows = []
    with (RUN / "truth_evaluation_only.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("vehicle") == 0:
                rows.append(row)
    rows.sort(key=lambda row: row["sim_time_us"])
    return rows


def truth_at(rows, stamp):
    times = [row["sim_time_us"] for row in rows]
    index = min(max(int(np.searchsorted(times, stamp)), 0), len(rows) - 1)
    if index == 0:
        return rows[0]
    low, high = rows[index - 1], rows[index]
    span = high["sim_time_us"] - low["sim_time_us"]
    fraction = 0.0 if span == 0 else (stamp - low["sim_time_us"]) / span
    return {key: low[key] + (high[key] - low[key]) * fraction for key in ("x_m", "y_m", "z_m", "yaw_rad")}


def ulog_attitude_at(stamps, quaternions, stamp):
    if stamp < stamps[0] or stamp > stamps[-1]:
        raise RuntimeError("stamp %d is outside the ULog attitude coverage [%d, %d]"
                           % (stamp, stamps[0], stamps[-1]))
    index = int(np.searchsorted(stamps, stamp))
    if index == 0:
        return quaternions[0], 0.0
    span = stamps[index] - stamps[index - 1]
    fraction = 0.0 if span == 0 else (stamp - stamps[index - 1]) / span
    return slerp(quaternions[index - 1], quaternions[index], fraction), fraction


def run_helper(queries):
    query_file = HELPER / "firstframe-queries.txt"
    query_file.write_text("\n".join(
        "%d %.17g %.17g %.17g %.17g %.17g %.17g %.17g" % query for query in queries) + "\n",
        encoding="utf-8")
    result = subprocess.run(
        ["wsl", "-d", "Ubuntu-22.04", "--exec",
         "/mnt/d/Robomaster code/drone/work/landing-current-20261025/tof-raycast-helper/raycast_query",
         "/mnt/d/Robomaster code/drone/simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap",
         "/mnt/d/Robomaster code/drone/work/landing-current-20261025/tof-raycast-helper/firstframe-queries.txt"],
        capture_output=True, check=True)
    # Keep the helper's own bytes; WSL rewrites stderr as UTF-16 so decoding is for display only.
    (HELPER / "firstframe-helper-stdout.txt").write_bytes(result.stdout)
    (HELPER / "firstframe-helper-stderr.bin").write_bytes(result.stderr)
    stdout = result.stdout.decode("utf-8", "replace")
    stderr = result.stderr.decode("utf-8", "replace")
    hits = {}
    for line in stdout.splitlines():
        parts = line.split()
        if not parts:
            continue
        hits[int(parts[0])] = None if parts[1] == "nan" else [float(value) for value in parts[1:]]
    if len(hits) != len(queries):
        raise RuntimeError("helper returned %d results for %d queries" % (len(hits), len(queries)))
    return hits, stderr.strip(), query_file


def main():
    range_gate, range_source = config_default("terrain_range_gate_m")
    plane_gate, plane_source = config_default("terrain_plane_gate_m")
    mounts = json.loads((RUN / "companion_config.json").read_text(encoding="utf-8"))["companion"]["tof_mounts"]
    cache, fusion = scan_log()
    target = cache[TARGET[1]]
    before = target["estimate_before"]
    fusion_us = before["sim_time_us"]
    prior = before["pose_m_rad"]
    velocity = np.array(before["velocity_enu_mps"])
    state_rotation = rot(prior[3], prior[4], prior[5])
    after = target["estimate_after"]
    after_prior = after["pose_m_rad"]
    after_velocity = np.array(after["velocity_enu_mps"])
    after_rotation = rot(after_prior[3], after_prior[4], after_prior[5])
    truth = load_truth()
    stamps, quaternions = load_ulog_attitude()

    # Cross-check the ULog attitude convention against the recorded truth and state yaw.
    quaternion, fraction = ulog_attitude_at(stamps, quaternions, fusion_us)
    rotation_ned, quaternion = quaternion_rotation(quaternion)
    world_only = NED_TO_ENU @ rotation_ned
    ulog_rotation = world_only @ FRD_FROM_FLU
    ulog_roll, ulog_pitch, ulog_yaw = euler(ulog_rotation)
    rotation_definition = (ROOT / "simulation/companion/src/estimator.cpp").read_text(
        encoding="utf-8").splitlines()[17].strip()
    cross_check = {
        "stamp_us": fusion_us,
        "ulog_slerp_fraction": fraction,
        "ulog_quaternion_wxyz": list(quaternion),
        "ulog_euler_enu_rad": [ulog_roll, ulog_pitch, ulog_yaw],
        "ulog_euler_without_frd_from_flu_rad": list(euler(world_only)),
        "state_euler_rad": prior[3:6],
        "truth_yaw_rad": truth_at(truth, fusion_us)["yaw_rad"],
        "rotation_definition": rotation_definition,
    }

    cells = []
    for sensor in sorted(cache):
        frame = cache[sensor]
        age = (fusion_us - frame["sim_time_us"]) * 1e-6
        variants = {
            0: (np.array(prior[0:3]) - velocity * age, state_rotation),
            1: (np.array(prior[0:3]), state_rotation),
            3: (np.array(after_prior[0:3]) - after_velocity * age, after_rotation),
        }
        truth_pose = truth_at(truth, frame["sim_time_us"])
        quaternion, _ = ulog_attitude_at(stamps, quaternions, frame["sim_time_us"])
        rotation_ned, _ = quaternion_rotation(quaternion)
        variants[2] = (np.array([truth_pose["x_m"], truth_pose["y_m"], truth_pose["z_m"]]),
                       NED_TO_ENU @ rotation_ned @ FRD_FROM_FLU)
        for cell, (distance, valid) in enumerate(zip(frame["distance_m"], frame["valid"])):
            if not valid or distance <= 0:
                continue
            for variant, (origin_xyz, rotation) in variants.items():
                origin = origin_xyz + rotation @ np.array(mounts[sensor]["translation_body_m"])
                ray = rotation @ body_ray(mounts[sensor], cell)
                cells.append({"id": variant * 10_000 + sensor * 100 + cell, "sensor": sensor,
                              "cell": cell, "variant": variant, "frame_us": frame["sim_time_us"],
                              "age_ms": age * 1000.0, "distance_m": distance, "origin": origin, "ray": ray})
    queries = [(c["id"], *c["origin"], *c["ray"], c["distance_m"] + range_gate) for c in cells]
    hits, stderr, query_file = run_helper(queries)

    rows = []
    for cell in cells:
        hit = hits[cell["id"]]
        entry = {key: cell[key] for key in ("sensor", "cell", "variant", "frame_us", "age_ms", "distance_m")}
        entry["origin"] = cell["origin"].tolist()
        entry["ray"] = cell["ray"].tolist()
        if hit is None:
            entry["hit"] = False
        else:
            endpoint = cell["origin"] + cell["distance_m"] * cell["ray"]
            residual = float(np.array(hit[4:7]) @ (endpoint - np.array(hit[1:4])))
            entry.update({"hit": True, "map_depth_m": hit[0], "depth_diff_m": cell["distance_m"] - hit[0],
                          "plane_residual_m": residual,
                          "measured_endpoint": endpoint.tolist(),
                          "range_gate_ok": abs(cell["distance_m"] - hit[0]) <= range_gate,
                          "plane_gate_ok": abs(residual) <= plane_gate,
                          "observed": abs(cell["distance_m"] - hit[0]) <= range_gate and abs(residual) <= plane_gate})
        rows.append(entry)

    summary = {}
    for variant in (0, 1, 2, 3):
        subset = [entry for entry in rows if entry["variant"] == variant]
        observed = [entry for entry in subset if entry.get("observed")]
        residuals = [entry["plane_residual_m"] for entry in observed]
        summary[str(variant)] = {
            "cells": len(subset),
            "hits": sum(1 for entry in subset if entry["hit"]),
            "observed": len(observed),
            "residual_rms_m": float(np.sqrt(np.mean(np.square(residuals)))) if residuals else None,
            "residual_max_abs_m": float(max(abs(value) for value in residuals)) if residuals else None,
            "worst_cells": sorted(
                ({"sensor": entry["sensor"], "cell": entry["cell"], "age_ms": entry["age_ms"],
                  "distance_m": entry["distance_m"], "map_depth_m": entry["map_depth_m"],
                  "depth_diff_m": entry["depth_diff_m"], "plane_residual_m": entry["plane_residual_m"]}
                 for entry in observed),
                key=lambda item: -abs(item["plane_residual_m"]))[:5],
        }

    # Per-cell support before vs after the update, to test whether consistent cells were dropped.
    compare = {}
    for cell in sorted({(entry["sensor"], entry["cell"]) for entry in rows}):
        by_variant = {entry["variant"]: entry for entry in rows if (entry["sensor"], entry["cell"]) == cell}
        compare["%d:%d" % cell] = {
            "before_observed": bool(by_variant[0].get("observed")),
            "before_plane_residual_m": by_variant[0].get("plane_residual_m"),
            "after_observed": bool(by_variant[3].get("observed")),
            "after_plane_residual_m": by_variant[3].get("plane_residual_m"),
            "truth_observed": bool(by_variant[2].get("observed")),
            "truth_plane_residual_m": by_variant[2].get("plane_residual_m"),
            "truth_consistent_mm_level": bool(
                by_variant[2].get("observed") and abs(by_variant[2]["plane_residual_m"]) <= 0.02),
        }

    report = {
        "run": RUN.name,
        "target": {"exposure_us": TARGET[0], "sensor": TARGET[1], "fusion_us": fusion_us},
        "cache": {str(sensor): {
            "frame_us": cache[sensor]["sim_time_us"],
            "age_ms": (fusion_us - cache[sensor]["sim_time_us"]) / 1000.0,
            "own_accepted": cache[sensor]["accepted"], "own_reason": cache[sensor]["reason"],
            "valid_cells": sum(1 for d, v in zip(cache[sensor]["distance_m"], cache[sensor]["valid"]) if v and d > 0),
            "assimilated_unknown": True,
        } for sensor in sorted(cache)},
        "logged_update": {key: fusion.get(key) for key in
                          ("inliers", "fit_rank", "fit_translation_m", "fit_yaw_rad", "residual_rms_m")},
        "gates": {"terrain_range_gate_m": {"value": range_gate, "source": range_source},
                  "terrain_plane_gate_m": {"value": plane_gate, "source": plane_source}},
        "ulog_attitude_cross_check": cross_check,
        "ulog_attitude_coverage": {
            "vehicle": 0,
            "first_us": int(stamps[0]),
            "last_us": int(stamps[-1]),
            "fusion_stamp_us": fusion_us,
            "fusion_stamp_covered": bool(stamps[0] <= fusion_us <= stamps[-1]),
            "frame_stamp_covered": {str(sensor): bool(stamps[0] <= cache[sensor]["sim_time_us"] <= stamps[-1])
                                    for sensor in sorted(cache)},
        },
        "variants": {"0": "exposure_xyz_rollback_constant_attitude",
                     "1": "fusion_pose_no_rollback",
                     "2": "truth_position_ulog_attitude",
                     "3": "after_update_pose_constant_attitude"},
        "summary": summary,
        "before_after_compare": compare,
        "inputs": {
            "companion_0.jsonl": sha256(RUN / "companion_0.jsonl"),
            "truth_evaluation_only.jsonl": sha256(RUN / "truth_evaluation_only.jsonl"),
            "companion_config.json": sha256(RUN / "companion_config.json"),
            "terrain_sah_rmtmap": sha256(TERRAIN),
            "helper_source": sha256(HELPER / "raycast_query.cc"),
            "helper_binary": sha256(HELPER / "raycast_query"),
            "query_input": sha256(query_file),
            "helper_stdout": sha256(HELPER / "firstframe-helper-stdout.txt"),
            "helper_stderr_bytes": sha256(HELPER / "firstframe-helper-stderr.bin"),
            "ulog_vehicle_0": sha256(ULG),
            "ulog_attitude_csv": sha256(WORK / "ulog-vehicle_attitude_groundtruth-v0.csv"),
            "types_hpp": sha256(TYPES_HPP),
            "estimator_cpp": sha256(ROOT / "simulation/companion/src/estimator.cpp"),
            "terrain_cpp": sha256(ROOT / "simulation/companion/src/terrain.cpp"),
        },
        "helper_stderr": stderr,
        "rows": rows,
    }
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("target exposure=%d sensor=%d fusion=%d" % (TARGET[0], TARGET[1], fusion_us))
    for sensor in sorted(cache):
        frame = cache[sensor]
        print("cache sensor=%d t=%d age_ms=%.1f own_accepted=%s reason=%s valid=%d" % (
            sensor, frame["sim_time_us"], (fusion_us - frame["sim_time_us"]) / 1000.0,
            frame["accepted"], frame["reason"],
            sum(1 for d, v in zip(frame["distance_m"], frame["valid"]) if v and d > 0)))
    print("logged update:", json.dumps(report["logged_update"], ensure_ascii=False))
    print("gates:", json.dumps(report["gates"], ensure_ascii=False))
    print("ulog cross-check:", json.dumps(cross_check, ensure_ascii=False))
    print("ulog coverage:", json.dumps(report["ulog_attitude_coverage"], ensure_ascii=False))
    print("helper:", stderr.encode("ascii", "replace").decode("ascii"))
    for variant in (0, 1, 2, 3):
        print("variant=%d %s -> %s" % (variant, report["variants"][str(variant)],
                                       json.dumps(summary[str(variant)], ensure_ascii=False)))
    lost = [key for key, value in compare.items()
            if value["before_observed"] and not value["after_observed"]]
    gained = [key for key, value in compare.items()
              if not value["before_observed"] and value["after_observed"]]
    consistent = [key for key, value in compare.items() if value["truth_observed"]]
    mm_level = [key for key, value in compare.items() if value["truth_consistent_mm_level"]]
    dropped_consistent = [key for key in lost if compare[key]["truth_consistent_mm_level"]]
    print("cells observed before=%d after=%d lost=%d gained=%d" % (
        sum(1 for value in compare.values() if value["before_observed"]),
        sum(1 for value in compare.values() if value["after_observed"]), len(lost), len(gained)))
    print("lost cells:", lost)
    print("gained cells:", gained)
    print("truth-observed cells=%d, truth-consistent(mm<=20mm) cells=%d" % (len(consistent), len(mm_level)))
    print("truth-consistent cells dropped after the update:", dropped_consistent)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
