"""@file ulog_attitude_check.py
@brief Bounded ULog cross-check of vehicle 2 attitude/yaw around the 52-54s drift window.

Reads the existing px4_2 ULog read-only. Time axis: the ULog boot timestamp is used as
sim_time_us; the offset is not assumed but measured by matching vehicle_attitude_groundtruth
yaw (NED->ENU) to the json truth, and the measured metric is written to the output.
Yaw conversion: yaw_enu = wrap(pi/2 - yaw_ned). Nearest-sample lookups report the actual sample
timestamp and delta; when no sample is within the coverage tolerance the value is reported as
uncovered instead of being clamped.
"""

import bisect
import hashlib
import json
import math
from pathlib import Path

from pyulog import ULog

ULOG = Path(r"D:\Robomaster code\drone\work\landing-adaptive-20261025\wsl-px4\run_20261025_221944\px4_2\log\2026-10-25\14_19_58.ulg")
RUN = Path(r"D:\Robomaster code\drone\work\landing-adaptive-20261025\run_20261025_221944")
OUT = Path(r"D:\Robomaster code\drone\work\flow-drift-origin-20261025\outputs")
STAMPS = [52.0, 53.0, 53.2, 53.5, 54.0]
TABLE_RANGE = (52.0, 54.5)
RESET_SCAN = (48.0, 58.0)
COVERAGE_TOL_US = 40000


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_ned(q0, q1, q2, q3):
    return math.atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3))


def to_enu(y):
    return wrap(math.pi / 2.0 - y)


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def dataset_series(ulog, name, fields):
    data = ulog.get_dataset(name).data
    times = [int(x) for x in data["timestamp"]]
    columns = {field: [float(x) for x in data[field]] for field in fields if field in data}
    return times, columns, data


def nearest(times, t_us, tol_us):
    index = bisect.bisect_left(times, t_us)
    candidates = [k for k in (index - 1, index, index + 1) if 0 <= k < len(times)]
    if not candidates:
        return None, None
    best = min(candidates, key=lambda k: abs(times[k] - t_us))
    delta = times[best] - t_us
    if abs(delta) > tol_us:
        return None, delta
    return best, delta


def load_json_truth():
    rows = []
    with (RUN / "truth_evaluation_only.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if row.get("kind") == "truth_evaluation_only" and row.get("vehicle") == 2:
                rows.append((row["sim_time_us"], row["yaw_rad"]))
    rows.sort()
    return rows, [t for t, _ in rows]


def truth_yaw_at(rows, times, t_us):
    index = bisect.bisect_left(times, t_us)
    if index <= 0 or index >= len(times):
        return None
    t0, y0 = rows[index - 1]
    t1, y1 = rows[index]
    return y0 + (t_us - t0) / (t1 - t0) * wrap(y1 - y0)


def offset_metric(gt_times, gt_yaw_ned, truth_rows, truth_times):
    best = None
    for offset_us in range(-2000000, 2000001, 5000):
        errors = []
        for i in range(0, len(gt_times), 40):
            t_sim = gt_times[i] + offset_us
            reference = truth_yaw_at(truth_rows, truth_times, t_sim)
            if reference is None:
                continue
            errors.append(abs(wrap(to_enu(gt_yaw_ned[i]) - reference)))
        if errors:
            mean = sum(errors) / len(errors)
            if best is None or mean < best[1]:
                best = (offset_us, mean)
    return best


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    ulog = ULog(str(ULOG))

    att_t, att_c, att_d = dataset_series(ulog, "vehicle_attitude", ["q[0]", "q[1]", "q[2]", "q[3]", "quat_reset_counter"])
    gt_t, gt_c, gt_d = dataset_series(ulog, "vehicle_attitude_groundtruth", ["q[0]", "q[1]", "q[2]", "q[3]", "quat_reset_counter"])
    gyro_t, gyro_c, _ = dataset_series(ulog, "vehicle_angular_velocity", ["xyz[0]", "xyz[1]", "xyz[2]"])
    gt_yaw_ned = [yaw_ned(gt_c["q[0]"][i], gt_c["q[1]"][i], gt_c["q[2]"][i], gt_c["q[3]"][i]) for i in range(len(gt_t))]

    truth_rows, truth_times = load_json_truth()
    best = offset_metric(gt_t, gt_yaw_ned, truth_rows, truth_times)
    offset_us, mean_err_rad = best

    # companion estimate nearest
    est = {}
    with (RUN / "companion_2.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if row.get("kind") == "estimate":
                est[row["sim_time_us"]] = row
    est_times = sorted(est)

    def estimate_at(t_us):
        index = bisect.bisect_left(est_times, t_us)
        candidates = [k for k in (index - 1, index, index + 1) if 0 <= k < len(est_times)]
        key = min(candidates, key=lambda k: abs(est_times[k] - t_us))
        return est[est_times[key]], est_times[key] - t_us

    reset_events = []
    prev_counter = None
    for i, t_us in enumerate(att_t):
        if not (RESET_SCAN[0] <= t_us / 1e6 <= RESET_SCAN[1]):
            continue
        counter = int(att_d["quat_reset_counter"][i])
        if prev_counter is not None and counter != prev_counter:
            event = {"t_s": round(t_us / 1e6, 4), "counter_from": prev_counter, "counter_to": counter}
            if "delta_q_reset[0]" in att_d:
                event["delta_q_reset"] = [
                    float(att_d[f"delta_q_reset[{k}]"][i]) for k in range(4)
                ] if all(f"delta_q_reset[{k}]" in att_d for k in range(4)) else None
            reset_events.append(event)
        prev_counter = counter

    table = []
    t_us = int(TABLE_RANGE[0] * 1e6)
    while t_us <= int(TABLE_RANGE[1] * 1e6):
        ia, da = nearest(att_t, t_us, COVERAGE_TOL_US)
        ig, dg = nearest(gt_t, t_us, COVERAGE_TOL_US)
        iy, dy = nearest(gyro_t, t_us, COVERAGE_TOL_US)
        estimate, de = estimate_at(t_us)
        reference = truth_yaw_at(truth_rows, truth_times, t_us)
        att_enu = None if ia is None else to_enu(yaw_ned(att_c["q[0]"][ia], att_c["q[1]"][ia], att_c["q[2]"][ia], att_c["q[3]"][ia]))
        gt_enu = None if ig is None else to_enu(yaw_ned(gt_c["q[0]"][ig], gt_c["q[1]"][ig], gt_c["q[2]"][ig], gt_c["q[3]"][ig]))
        entry = {
            "t_sim_s": round(t_us / 1e6, 3),
            "estimate_yaw_deg": math.degrees(estimate["yaw_rad"]),
            "estimate_sample_delta_us": de,
            "px4_attitude_yaw_enu_deg": None if att_enu is None else math.degrees(att_enu),
            "px4_attitude_sample_t_us": None if ia is None else att_t[ia],
            "px4_attitude_sample_delta_us": da,
            "px4_groundtruth_yaw_enu_deg": None if gt_enu is None else math.degrees(gt_enu),
            "px4_groundtruth_sample_t_us": None if ig is None else gt_t[ig],
            "json_truth_yaw_deg": None if reference is None else math.degrees(reference),
            "gyro_xyz_radps": None if iy is None else [gyro_c["xyz[0]"][iy], gyro_c["xyz[1]"][iy], gyro_c["xyz[2]"][iy]],
            "gyro_sample_delta_us": dy,
        }
        if att_enu is not None and reference is not None:
            entry["px4_attitude_yaw_err_deg"] = math.degrees(wrap(att_enu - reference))
        if reference is not None:
            entry["estimate_yaw_err_deg"] = math.degrees(wrap(estimate["yaw_rad"] - reference))
        if att_enu is not None:
            entry["estimate_minus_px4_attitude_deg"] = math.degrees(wrap(estimate["yaw_rad"] - att_enu))
        table.append(entry)
        t_us += 100000

    key_rows = [entry for entry in table if any(abs(entry["t_sim_s"] - s) < 1e-6 for s in STAMPS)]

    params = {}
    for key, value in ulog.initial_parameters.items():
        if key.startswith("EKF2_EV") or key.startswith("EKF2_AID") or key in ("EKF2_HGT_MODE", "EKF2_GPS_CTRL"):
            params[key] = value

    payload = {
        "ulog": {"path": str(ULOG), "size_bytes": ULOG.stat().st_size, "sha256": sha256(ULOG)},
        "time_axis": {
            "method": "scan integer offset of vehicle_attitude_groundtruth timestamps vs json truth yaw; report best offset and mean |dyaw|",
            "best_offset_us": offset_us,
            "mean_abs_yaw_err_deg": math.degrees(mean_err_rad),
            "yaw_conversion": "yaw_enu = wrap(pi/2 - yaw_ned)",
        },
        "coverage_tolerance_us": COVERAGE_TOL_US,
        "attitude_reset_events_48_58s": reset_events,
        "ekf2_params": params,
        "key_stamps": key_rows,
        "dense_table_52_54_5s": table,
    }
    (OUT / "ulog_attitude_check.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    print("offset metric:", offset_us, "us mean|dyaw|=", round(math.degrees(mean_err_rad), 6), "deg")
    print("attitude reset events 48-58s:", json.dumps(reset_events))
    print(f"\n{'t_sim':>7} {'est_yaw':>9} {'px4att':>9} {'px4gt':>9} {'truth':>9} {'px4err':>8} {'esterr':>8} {'est-px4':>8} {'att_dt':>7} {'gyro_dt':>7}")
    for entry in table:
        print(f"{entry['t_sim_s']:7.1f} {entry['estimate_yaw_deg']:+9.3f} "
              f"{('%+.3f' % entry['px4_attitude_yaw_enu_deg']) if entry['px4_attitude_yaw_enu_deg'] is not None else '   None':>9} "
              f"{('%+.3f' % entry['px4_groundtruth_yaw_enu_deg']) if entry['px4_groundtruth_yaw_enu_deg'] is not None else '   None':>9} "
              f"{('%+.3f' % entry['json_truth_yaw_deg']) if entry['json_truth_yaw_deg'] is not None else '   None':>9} "
              f"{('%+.3f' % entry['px4_attitude_yaw_err_deg']) if 'px4_attitude_yaw_err_deg' in entry else '  None':>8} "
              f"{('%+.3f' % entry['estimate_yaw_err_deg']) if 'estimate_yaw_err_deg' in entry else '  None':>8} "
              f"{('%+.3f' % entry['estimate_minus_px4_attitude_deg']) if 'estimate_minus_px4_attitude_deg' in entry else '  None':>8} "
              f"{entry['px4_attitude_sample_delta_us']:7d} {entry['gyro_sample_delta_us']:7d}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
