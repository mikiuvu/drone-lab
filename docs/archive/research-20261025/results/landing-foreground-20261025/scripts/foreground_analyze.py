"""@file foreground_analyze.py
@brief 汇总三帧真值几何射线查询：实测轴向深度与静态地图命中面的差异，并按数值阈值分类。
@note 点到面残差与轴向深度差是同一个量的两种写法：对平面有 n·(endpoint-point)=(d-d_map)·(n·ray)，
      因此 n·ray 很小时残差必然很小，不能读成深度一致。真值只用于诊断对照，不进入控制路径。
"""

import json
import math
import os
import sys

CONSISTENT_M = 0.02
FOREGROUND_M = -0.05


def parse_helper(path):
    results = {}
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            fields = line.split()
            if not fields:
                continue
            query_id = int(fields[0])
            if len(fields) == 2 and fields[1] == "nan":
                results[query_id] = None
            else:
                results[query_id] = {
                    "depth_m": float(fields[1]),
                    "point": [float(fields[2]), float(fields[3]), float(fields[4])],
                    "normal": [float(fields[5]), float(fields[6]), float(fields[7])],
                }
    return results


def parse_query_ids(path):
    ids = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            fields = line.split()
            if fields:
                ids.append(int(fields[0]))
    return ids


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def classify(axial_diff):
    if axial_diff <= FOREGROUND_M:
        return "foreground_return"
    if axial_diff <= -CONSISTENT_M:
        return "slightly_foreground"
    if axial_diff < CONSISTENT_M:
        return "consistent_with_map"
    return "behind_map"


def main():
    work = sys.argv[1]
    out_dir = sys.argv[2]
    with open(os.path.join(work, "frames.json"), encoding="utf-8") as handle:
        meta = json.load(handle)
    helper = parse_helper(os.path.join(work, "helper-stdout.txt"))
    query_ids = parse_query_ids(os.path.join(work, "queries.txt"))
    assert len(set(query_ids)) == len(query_ids), "查询 id 不唯一"
    missing = sorted(set(query_ids) - set(helper))
    extra = sorted(set(helper) - set(query_ids))
    assert not missing and not extra, (
        "helper 结果 id 集合与查询不一致: 缺 %s，多 %s" % (missing[:8], extra[:8]))
    assert len(helper) == len(query_ids), (
        "helper 结果条数 %d 与查询条数 %d 不一致" % (len(helper), len(query_ids)))

    frames_out = []
    for frame in meta["frames"]:
        origin = frame["origin_m"]
        peer3 = frame["peer3_position_m"]
        cells = []
        for cell in frame["valid_cells"]:
            ray = cell["ray_world"]
            depth = cell["depth_m"]
            hit_4m = helper[cell["id_4m"]]
            hit_prod = helper[cell["id_production"]]
            endpoint = [origin[axis] + depth * ray[axis] for axis in range(3)]
            row = {
                "cell": cell["cell"], "row": cell["row"], "col": cell["col"],
                "measured_depth_m": depth,
                "ray_world": ray,
                "map_hit_within_4m": hit_4m is not None,
                "map_hit_within_production_range": hit_prod is not None,
            }
            if hit_4m is not None:
                normal = hit_4m["normal"]
                point = hit_4m["point"]
                n_dot_ray = dot(normal, ray)
                residual = dot(normal, [endpoint[axis] - point[axis] for axis in range(3)])
                axial_diff = depth - hit_4m["depth_m"]
                row.update({
                    "map_depth_m": hit_4m["depth_m"],
                    "map_point": point,
                    "map_normal": normal,
                    "n_dot_ray": n_dot_ray,
                    "measured_minus_map_axial_m": axial_diff,
                    "plane_residual_m": residual,
                    "axial_from_residual_m": (residual / n_dot_ray) if abs(n_dot_ray) > 1e-12 else None,
                    "classification": classify(axial_diff),
                })
                if hit_prod is not None:
                    row["map_depth_in_production_range_m"] = hit_prod["depth_m"]
                    row["range_gate_abs_diff_m"] = abs(depth - hit_prod["depth_m"])
            row["endpoint_m"] = endpoint
            row["endpoint_to_peer3_3d_m"] = math.dist(endpoint, peer3)
            row["endpoint_to_peer3_xy_m"] = math.dist(endpoint[:2], peer3[:2])
            row["endpoint_to_peer3_dz_m"] = endpoint[2] - peer3[2]
            cells.append(row)

        hits = [row for row in cells if row["map_hit_within_4m"]]
        misses = [row for row in cells if not row["map_hit_within_4m"]]
        summary = {
            "valid_cells": len(cells),
            "map_hits_within_4m": len(hits),
            "map_misses_within_4m": len(misses),
            "map_miss_cells": [row["cell"] for row in misses],
            "max_negative_axial_diff_m": min((row["measured_minus_map_axial_m"] for row in hits),
                                             default=None),
            "classification_counts": {},
        }
        for row in hits:
            key = row["classification"]
            summary["classification_counts"][key] = summary["classification_counts"].get(key, 0) + 1
        frames_out.append({
            "sensor": frame["sensor"],
            "input_line": frame["input_line"],
            "exposure_s": frame["exposure_s"],
            "exposure_sim_time_us": frame["exposure_sim_time_us"],
            "is_target_frame": frame["is_target_frame"],
            "truth_position_m": frame["truth_position_m"],
            "truth_yaw_rad": frame["truth_yaw_rad"],
            "yaw_from_rotation_rad": frame["yaw_from_rotation_rad"],
            "yaw_difference_rad": frame["yaw_difference_rad"],
            "truth_span": frame["truth_span"],
            "attitude_span": frame["attitude_span"],
            "origin_m": origin,
            "peer3_position_m": peer3,
            "summary": summary,
            "cells": cells,
        })

    report = {
        "run": meta["run"],
        "cache_rule": meta["cache_rule"],
        "max_depth_m": meta["max_depth_m"],
        "production_range_gate_m": meta["production_range_gate_m"],
        "classification_thresholds_m": {
            "consistent_with_map": "abs(d - d_map) <= 0.02",
            "slightly_foreground": "-0.05 < d - d_map <= -0.02",
            "foreground_return": "d - d_map <= -0.05",
            "behind_map": "d - d_map >= 0.02",
        },
        "identity_note": "对平面命中点有 n·(endpoint-point) = (d - d_map)·(n·ray)，"
                         "故 axial_from_residual_m 与 measured_minus_map_axial_m 是同一个量；"
                         "n·ray 接近 0 时平面残差必然很小，不能读成深度一致。",
        "frames": frames_out,
    }
    os.makedirs(out_dir, exist_ok=True)
    target = os.path.join(out_dir, "foreground-analysis.json")
    with open(target, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(report, ensure_ascii=False, indent=2) + "\n")

    for frame in frames_out:
        print("sensor=%d line=%d exposure=%.3f s valid=%d map_hits=%d misses=%d max_negative=%s"
              % (frame["sensor"], frame["input_line"], frame["exposure_s"],
                 frame["summary"]["valid_cells"], frame["summary"]["map_hits_within_4m"],
                 frame["summary"]["map_misses_within_4m"],
                 ("%.6f" % frame["summary"]["max_negative_axial_diff_m"])
                 if frame["summary"]["max_negative_axial_diff_m"] is not None else "n/a"))
        for row in frame["cells"]:
            if not row["map_hit_within_4m"]:
                print("   cell %2d d=%.9f  MISS within 4 m" % (row["cell"], row["measured_depth_m"]))
                continue
            print("   cell %2d d=%.9f d_map=%.9f diff=%+.9f n·ray=%+.6f residual=%+.9f "
                  "axial_eq=%+.9f %s | peer3 3d=%.6f xy=%.6f dz=%+.6f"
                  % (row["cell"], row["measured_depth_m"], row["map_depth_m"],
                     row["measured_minus_map_axial_m"], row["n_dot_ray"], row["plane_residual_m"],
                     row["axial_from_residual_m"], row["classification"],
                     row["endpoint_to_peer3_3d_m"], row["endpoint_to_peer3_xy_m"],
                     row["endpoint_to_peer3_dz_m"]))
    print("wrote %s" % target)


if __name__ == "__main__":
    main()
