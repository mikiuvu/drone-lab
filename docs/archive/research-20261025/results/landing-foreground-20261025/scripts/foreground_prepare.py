"""@file foreground_prepare.py
@brief 为 110.609 s 关键坏更新准备三帧真值几何查询。
@note 帧来源：按 companion_0.jsonl 原始 tof_input 日志顺序推进，在第 69908 行处理完立即停止，
      取当时每 sensor 的最新帧。这是记录顺序下的缓存候选，不等于估计器内部缓存。
      位置取 truth_evaluation_only 车辆 0 在该帧曝光时刻的插值；姿态取 ULog
      vehicle_attitude_groundtruth 在该曝光时刻的四元数 slerp；覆盖范围外直接报错，不夹末帧。
      射线用生产 Estimator::tofRayBody 的同一公式，轴向深度 d 未归一化。
"""

import glob
import json
import math
import os
import sys

import numpy as np
from pyulog import ULog

TARGET_LINE = 69908
MAX_DEPTH_M = 4.0
PRODUCTION_RANGE_GATE_M = 0.35
NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
FLU_TO_FRD = np.diag([1.0, -1.0, -1.0])
ID_4M_BASE = 0
ID_PRODUCTION_BASE = 500000
YAW_CROSS_CHECK_TOL_RAD = 1e-3


def wrap_angle(angle):
    """把角度差折回 (-pi, pi]，避免在 ±pi 附近误判。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def rotation(roll, pitch, yaw):
    """生产 rotation(r,p,y)=Rz(y)Ry(p)Rx(r)，把 FLU 向量转到 ENU。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def tof_ray_body(mount, row, col):
    u = (col - 3.5) / 4.0 * math.tan(mount["horizontal_fov_rad"] / 2.0)
    v = (row - 3.5) / 4.0 * math.tan(mount["vertical_fov_rad"] / 2.0)
    return rotation(mount["roll_rad"], mount["pitch_down_rad"], mount["yaw_rad"]) @ np.array([1.0, -u, -v])


def quaternion_to_ned_frd(q):
    """q=(w,x,y,z) 为 FRD 机体到 NED 世界的旋转。"""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def slerp(qa, qb, fraction):
    a = np.asarray(qa, dtype=float)
    b = np.asarray(qb, dtype=float)
    dot = float(a @ b)
    if dot < 0.0:
        b = -b
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        result = a + fraction * (b - a)
        return result / np.linalg.norm(result)
    theta = math.acos(dot)
    return (math.sin((1 - fraction) * theta) * a + math.sin(fraction * theta) * b) / math.sin(theta)


def load_cache_frames(companion_path):
    latest = {}
    with open(companion_path, encoding="utf-8") as handle:
        for lineno, line in enumerate(handle, 1):
            if not line.strip():
                continue
            record = json.loads(line)
            if record.get("kind") == "tof_input":
                latest[record["sensor"]] = {"input_line": lineno, "record": record}
            if lineno == TARGET_LINE:
                break
    return latest


def load_truth(run, vehicle):
    rows = []
    with open(os.path.join(run, "truth_evaluation_only.jsonl"), encoding="utf-8") as handle:
        for line in handle:
            record = json.loads(line)
            if record["vehicle"] == vehicle:
                rows.append(record)
    rows.sort(key=lambda row: row["sim_time_us"])
    return rows


def bracket(rows, stamp, label):
    for index in range(1, len(rows)):
        if rows[index - 1]["sim_time_us"] <= stamp <= rows[index]["sim_time_us"]:
            return rows[index - 1], rows[index], index - 1, index
    raise AssertionError("%s: %d us 落在覆盖范围 %d..%d us 之外"
                         % (label, stamp, rows[0]["sim_time_us"], rows[-1]["sim_time_us"]))


def load_attitude(ulog_path):
    dataset = next(data for data in ULog(ulog_path).data_list
                   if data.name == "vehicle_attitude_groundtruth")
    stamps = [int(value) for value in dataset.data["timestamp"]]
    quats = [tuple(float(dataset.data["q[%d]" % index][row]) for index in range(4))
             for row in range(len(stamps))]
    order = sorted(range(len(stamps)), key=lambda index: stamps[index])
    return [stamps[i] for i in order], [quats[i] for i in order], sorted(dataset.data.keys())


def main():
    run = sys.argv[1]
    config_path = sys.argv[2]
    ulog_path = sys.argv[3]
    out_dir = sys.argv[4]
    os.makedirs(out_dir, exist_ok=True)

    with open(config_path, encoding="utf-8") as handle:
        config = json.load(handle)
    mounts = config["companion"]["tof_mounts"]

    cache = load_cache_frames(os.path.join(run, "companion_0.jsonl"))
    truth0 = load_truth(run, 0)
    truth3 = load_truth(run, 3)
    att_stamps, att_quats, att_fields = load_attitude(ulog_path)

    frames = []
    queries = []
    for sensor in sorted(cache):
        entry = cache[sensor]
        record = entry["record"]
        exposure_us = record["sim_time_us"]
        left, right, left_index, right_index = bracket(truth0, exposure_us, "truth vehicle 0")
        span = right["sim_time_us"] - left["sim_time_us"]
        fraction = 0.0 if span <= 0 else (exposure_us - left["sim_time_us"]) / span
        position = np.array([left[axis] + fraction * (right[axis] - left[axis])
                             for axis in ("x_m", "y_m", "z_m")])
        truth_yaw = left["yaw_rad"] + fraction * (right["yaw_rad"] - left["yaw_rad"])

        for index in range(1, len(att_stamps)):
            if att_stamps[index - 1] <= exposure_us <= att_stamps[index]:
                att_left, att_right = index - 1, index
                break
        else:
            raise AssertionError("attitude: %d us 落在覆盖范围 %d..%d us 之外"
                                 % (exposure_us, att_stamps[0], att_stamps[-1]))
        att_span = att_stamps[att_right] - att_stamps[att_left]
        att_fraction = 0.0 if att_span <= 0 else (exposure_us - att_stamps[att_left]) / att_span
        quat = slerp(att_quats[att_left], att_quats[att_right], att_fraction)
        r_world_from_body = NED_TO_ENU @ quaternion_to_ned_frd(quat) @ FLU_TO_FRD
        yaw_from_r = math.atan2(r_world_from_body[1, 0], r_world_from_body[0, 0])
        yaw_difference = wrap_angle(yaw_from_r - truth_yaw)
        assert abs(yaw_difference) <= YAW_CROSS_CHECK_TOL_RAD, (
            "sensor %d 曝光 %d us: 姿态旋转得到的航向与真值航向相差 %.6e rad，超出 %.0e rad 交叉门限"
            % (sensor, exposure_us, yaw_difference, YAW_CROSS_CHECK_TOL_RAD))

        mount = mounts[sensor]
        mount_translation = np.array(mount["translation_body_m"])
        origin = position + r_world_from_body @ mount_translation
        valid = record["valid"]
        distances = record["distance_m"]

        cells = []
        for cell in range(len(valid)):
            if not valid[cell]:
                continue
            depth = float(distances[cell])
            body_ray = tof_ray_body(mount, cell // 8, cell % 8)
            ray = r_world_from_body @ body_ray
            id_4m = ID_4M_BASE + sensor * 10000 + cell
            id_prod = ID_PRODUCTION_BASE + sensor * 10000 + cell
            queries.append((id_4m, origin, ray, MAX_DEPTH_M))
            queries.append((id_prod, origin, ray, depth + PRODUCTION_RANGE_GATE_M))
            cells.append({
                "cell": cell, "row": cell // 8, "col": cell % 8,
                "depth_m": depth,
                "body_ray": body_ray.tolist(), "ray_world": ray.tolist(),
                "id_4m": id_4m, "id_production": id_prod,
            })

        peer_left, peer_right, _, _ = bracket(truth3, exposure_us, "truth vehicle 3")
        peer_span = peer_right["sim_time_us"] - peer_left["sim_time_us"]
        peer_fraction = 0.0 if peer_span <= 0 else (exposure_us - peer_left["sim_time_us"]) / peer_span
        peer3_position = np.array([peer_left[axis] + peer_fraction * (peer_right[axis] - peer_left[axis])
                                   for axis in ("x_m", "y_m", "z_m")])

        frames.append({
            "sensor": sensor,
            "input_line": entry["input_line"],
            "exposure_sim_time_us": exposure_us,
            "exposure_s": exposure_us / 1e6,
            "is_target_frame": entry["input_line"] == TARGET_LINE,
            "truth_position_m": position.tolist(),
            "truth_span": {
                "left_time_us": left["sim_time_us"], "right_time_us": right["sim_time_us"],
                "left_index": left_index, "right_index": right_index, "fraction": fraction,
                "left_position_m": [left["x_m"], left["y_m"], left["z_m"]],
                "right_position_m": [right["x_m"], right["y_m"], right["z_m"]],
            },
            "truth_yaw_rad": truth_yaw,
            "attitude_span": {
                "left_time_us": att_stamps[att_left], "right_time_us": att_stamps[att_right],
                "left_index": att_left, "right_index": att_right, "fraction": att_fraction,
                "quaternion": quat.tolist(), "fields": att_fields,
            },
            "yaw_from_rotation_rad": yaw_from_r,
            "yaw_difference_rad": yaw_difference,
            "yaw_cross_check_tolerance_rad": YAW_CROSS_CHECK_TOL_RAD,
            "r_world_from_body": r_world_from_body.tolist(),
            "mount": mount,
            "origin_m": origin.tolist(),
            "peer3_position_m": peer3_position.tolist(),
            "accepted": record.get("accepted"),
            "reason": record.get("reason"),
            "valid_cells": cells,
        })

    query_ids = [query[0] for query in queries]
    assert len(set(query_ids)) == len(query_ids), "查询 id 不唯一"
    query_path = os.path.join(out_dir, "queries.txt")
    with open(query_path, "w", encoding="utf-8") as handle:
        for query_id, origin, ray, max_depth in queries:
            handle.write("%d %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n"
                         % (query_id, origin[0], origin[1], origin[2],
                            ray[0], ray[1], ray[2], max_depth))
    meta = {
        "run": os.path.basename(run),
        "cache_rule": "按 companion_0.jsonl 原始 tof_input 日志顺序推进到第 %d 行处理完即停止，"
                      "取当时每 sensor 的最新帧；这是记录顺序下的缓存候选，不是估计器内部缓存重放。"
                      % TARGET_LINE,
        "max_depth_m": MAX_DEPTH_M,
        "production_range_gate_m": PRODUCTION_RANGE_GATE_M,
        "id_bases": {"four_meter": ID_4M_BASE, "production_range": ID_PRODUCTION_BASE},
        "frames": frames,
    }
    meta_path = os.path.join(out_dir, "frames.json")
    with open(meta_path, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
    print("frames=%d queries=%d" % (len(frames), len(queries)))
    for frame in frames:
        print("  sensor=%d line=%d exposure=%.6f s valid_cells=%d truth=(%.6f, %.6f, %.6f) "
              "yaw_truth=%.9f yaw_from_R=%.9f diff=%+.3e"
              % (frame["sensor"], frame["input_line"], frame["exposure_s"],
                 len(frame["valid_cells"]), frame["truth_position_m"][0],
                 frame["truth_position_m"][1], frame["truth_position_m"][2],
                 frame["truth_yaw_rad"], frame["yaw_from_rotation_rad"],
                 frame["yaw_difference_rad"]))
    print("wrote %s" % meta_path)
    print("wrote %s" % query_path)


if __name__ == "__main__":
    main()
