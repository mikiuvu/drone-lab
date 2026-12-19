"""@file gyro_yaw_replay.py
@brief Bounded 50-57s offline gyro-only attitude replay from the px4_2 ULog.

Reads four sources only: vehicle_angular_velocity, vehicle_attitude,
vehicle_attitude_groundtruth, and the run truth jsonl. Seeds the quaternion at 50.0s from the
PX4 vehicle_attitude estimate (not the truth) and integrates the FRD body rate with
q[k+1] = normalize(q[k] * exp(0.5*(w[k]+w[k+1]) * dt)). No attitude/yaw correction is applied
after the seed. Gyro z alone is never used as yaw: the yaw emerges from the full 3-axis
quaternion.

Increment scoring re-seeds every reference at the same 50.0s instant so only the initial
relative yaw increment is graded. Yaw is reported in ENU (wrap(pi/2 - yaw_ned)); the ULog
groundtruth quaternion is converted to ENU before unwrapping. Hard asserts guard the
references: the attitude seed equals the integration seed, every path increment is exactly 0
at the seed, and the ULog groundtruth ENU yaw tracks the json truth over the window.
"""

import bisect
import hashlib
import json
import math
from datetime import datetime, timezone
from pathlib import Path

from pyulog import ULog

ULOG = Path(r"D:\Robomaster code\drone\work\landing-adaptive-20261025\wsl-px4\run_20261025_221944\px4_2\log\2026-10-25\14_19_58.ulg")
RUN = Path(r"D:\Robomaster code\drone\work\landing-adaptive-20261025\run_20261025_221944")
OUT = Path(r"D:\Robomaster code\drone\work\gyro-yaw-replay-20261025\outputs")

T0_US = 50_000_000
T1_US = 57_000_000
TARGETS_S = [51.0, 52.0, 52.912, 53.0, 54.0, 57.0]
DEG = 180.0 / math.pi
GT_TRUTH_TOL_DEG = 0.2


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def to_enu(y_ned):
    return wrap(math.pi / 2.0 - y_ned)


def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]


def q_exp(vx, vy, vz):
    angle = math.sqrt(vx * vx + vy * vy + vz * vz)
    if angle < 1e-9:
        return [1.0, 0.5 * vx, 0.5 * vy, 0.5 * vz]
    s = math.sin(0.5 * angle) / angle
    return [math.cos(0.5 * angle), s * vx, s * vy, s * vz]


def q_norm(q):
    n = math.sqrt(sum(c * c for c in q))
    return [c / n for c in q]


def q_yaw_ned(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def q_roll_pitch(q):
    """ZYX roll/pitch of a NED-FRD quaternion (PX4 vehicle_attitude convention)."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch


def q_at(cols, k):
    return [cols[f"q[{j}]"][k] for j in range(4)]


def series(ulog, name, fields):
    data = ulog.get_dataset(name).data
    t = [int(x) for x in data["timestamp"]]
    cols = {f: [float(x) for x in data[f]] for f in fields}
    return t, cols, data


def interp_unwrapped(times, yaws, t):
    if t < times[0] or t > times[-1]:
        return None
    i = bisect.bisect_left(times, t)
    if i == 0:
        return yaws[0]
    if i >= len(times):
        return yaws[-1]
    t0, t1 = times[i - 1], times[i]
    y0, y1 = yaws[i - 1], yaws[i]
    frac = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
    return y0 + frac * wrap(y1 - y0)


def nearest(times, t):
    i = bisect.bisect_left(times, t)
    cands = [k for k in (i - 1, i, i + 1) if 0 <= k < len(times)]
    best = min(cands, key=lambda k: abs(times[k] - t))
    return best, times[best] - t


def enu_unwrapped_from_quat(times, quat_cols):
    """ENU yaw series from a NED quaternion log, unwrapped for interpolation."""
    raw = [to_enu(q_yaw_ned(q_at(quat_cols, k))) for k in range(len(times))]
    unwrapped = [raw[0]]
    for v in raw[1:]:
        unwrapped.append(unwrapped[-1] + wrap(v - unwrapped[-1]))
    return raw, unwrapped


def integrate(rate_t, w, seed_t, seed_q):
    """Integrate the 3-axis body rate; return (times, quats, nonfinite, gaps)."""
    idx = [k for k, t in enumerate(rate_t) if seed_t <= t <= T1_US]
    q = list(seed_q)
    times = [seed_t]
    quats = [list(q)]
    nonfinite = 0
    gaps = []
    prev_t = seed_t
    prev_w = None
    for k in idx:
        wk = [w[0][k], w[1][k], w[2][k]]
        if not all(math.isfinite(c) for c in wk):
            nonfinite += 1
            continue
        dt = (rate_t[k] - prev_t) / 1e6
        if dt <= 0.0:
            continue
        mid = wk if prev_w is None else [0.5 * (prev_w[j] + wk[j]) for j in range(3)]
        q = q_norm(q_mul(q, q_exp(mid[0] * dt, mid[1] * dt, mid[2] * dt)))
        times.append(rate_t[k])
        quats.append(list(q))
        if dt > 0.020:
            gaps.append({"t_s": rate_t[k] / 1e6, "dt_ms": round(dt * 1e3, 3)})
        prev_t = rate_t[k]
        prev_w = wk
    return times, quats, nonfinite, gaps


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def load_truth():
    """json truth (already ENU) sorted and unwrapped."""
    times, yaws = [], []
    with (RUN / "truth_evaluation_only.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if row.get("kind") == "truth_evaluation_only" and row.get("vehicle") == 2:
                times.append(int(row["sim_time_us"]))
                yaws.append(float(row["yaw_rad"]))
    order = sorted(range(len(times)), key=lambda i: times[i])
    times = [times[i] for i in order]
    yaws = [yaws[i] for i in order]
    unwrapped = [yaws[0]]
    for y in yaws[1:]:
        unwrapped.append(unwrapped[-1] + wrap(y - unwrapped[-1]))
    return times, unwrapped


def evaluate(seed_t, times, quats, att_t, att_q, att_reset, gt_t, gt_unwrapped, truth_t, truth_unwrapped):
    """Score the integrated yaw increment against PX4 attitude and truth increments."""
    integ_enu = [to_enu(q_yaw_ned(q)) for q in quats]
    assert times[0] == seed_t, "integrated series must start at the seed"
    seed_integ_enu = integ_enu[0]

    seed_att_idx, seed_att_d = nearest(att_t, seed_t)
    att_seed_enu = to_enu(q_yaw_ned(q_at(att_q, seed_att_idx)))
    truth_seed_enu = interp_unwrapped(truth_t, truth_unwrapped, seed_t)
    gt_seed_enu = interp_unwrapped(gt_t, gt_unwrapped, seed_t)
    assert truth_seed_enu is not None and gt_seed_enu is not None, "truth must cover the seed"
    # the attitude seed and the integration seed are the same quaternion by construction
    assert abs(wrap(att_seed_enu - seed_integ_enu)) < 1e-9, (
        f"attitude seed {att_seed_enu} != integration seed {seed_integ_enu}")

    def att_enu(t):
        k, d = nearest(att_t, t)
        return to_enu(q_yaw_ned(q_at(att_q, k))), att_t[k], d, int(att_reset[k])

    def row_at(t_query):
        k, d = nearest(times, t_query)
        t_eval = times[k]
        a_enu, a_t, a_d, a_cnt = att_enu(t_eval)
        tr_enu = interp_unwrapped(truth_t, truth_unwrapped, t_eval)
        gt_enu = interp_unwrapped(gt_t, gt_unwrapped, t_eval)
        integ_inc = wrap(integ_enu[k] - seed_integ_enu)
        att_inc = wrap(a_enu - att_seed_enu)
        truth_inc = None if tr_enu is None else wrap(tr_enu - truth_seed_enu)
        gt_inc = None if gt_enu is None else wrap(gt_enu - gt_seed_enu)
        return {
            "t_query_s": t_query / 1e6,
            "t_eval_s": round(t_eval / 1e6, 4),
            "eval_sample_delta_us": d,
            "integ_yaw_enu_deg": integ_enu[k] * DEG,
            "integ_inc_deg": integ_inc * DEG,
            "px4_attitude_yaw_enu_deg": a_enu * DEG,
            "px4_attitude_t_s": round(a_t / 1e6, 4),
            "px4_attitude_sample_delta_us": a_d,
            "px4_attitude_quat_reset_counter": a_cnt,
            "px4_attitude_inc_deg": att_inc * DEG,
            "truth_yaw_enu_deg": None if tr_enu is None else tr_enu * DEG,
            "truth_inc_deg": None if truth_inc is None else truth_inc * DEG,
            "gt_yaw_enu_deg": None if gt_enu is None else gt_enu * DEG,
            "gt_inc_deg": None if gt_inc is None else gt_inc * DEG,
            "inc_err_vs_px4_attitude_deg": wrap(integ_inc - att_inc) * DEG,
            "inc_err_vs_truth_deg": None if truth_inc is None else wrap(integ_inc - truth_inc) * DEG,
            "inc_err_vs_gt_deg": None if gt_inc is None else wrap(integ_inc - gt_inc) * DEG,
        }

    rows = [row_at(int(target * 1e6)) for target in TARGETS_S]
    seed_row = row_at(seed_t)
    # every path increment is exactly 0 at the seed; each score is 0
    for name in ("integ_inc_deg", "px4_attitude_inc_deg", "truth_inc_deg", "gt_inc_deg",
                 "inc_err_vs_px4_attitude_deg", "inc_err_vs_truth_deg", "inc_err_vs_gt_deg"):
        assert abs(seed_row[name]) < 1e-9, f"{name} not zero at seed: {seed_row[name]}"
    assert abs(seed_row["t_eval_s"] - seed_t / 1e6) < 1e-9, "seed row must sit at the seed instant"

    def aggregate(key):
        vals = []
        for k in range(len(times)):
            t = times[k]
            integ_inc = wrap(integ_enu[k] - seed_integ_enu)
            if key == "px4":
                a_enu, _, _, _ = att_enu(t)
                err = wrap(integ_inc - wrap(a_enu - att_seed_enu))
            else:
                if key == "truth":
                    ref, base = interp_unwrapped(truth_t, truth_unwrapped, t), truth_seed_enu
                else:
                    ref, base = interp_unwrapped(gt_t, gt_unwrapped, t), gt_seed_enu
                if ref is None:
                    continue
                err = wrap(integ_inc - wrap(ref - base))
            vals.append((t / 1e6, err * DEG))
        rms = math.sqrt(sum(v * v for _, v in vals) / len(vals))
        t_max, v_max = max(vals, key=lambda p: abs(p[1]))
        return {"n": len(vals), "rms_deg": rms, "max_abs_deg": abs(v_max), "max_at_s": round(t_max, 4), "signed_at_max_deg": v_max}

    return {
        "seed_yaw_enu_deg": seed_integ_enu * DEG,
        "px4_attitude_seed_yaw_enu_deg": att_seed_enu * DEG,
        "px4_attitude_seed_t_s": round(att_t[seed_att_idx] / 1e6, 4),
        "px4_attitude_seed_sample_delta_us": seed_att_d,
        "truth_seed_yaw_enu_deg": truth_seed_enu * DEG,
        "gt_seed_yaw_enu_deg": gt_seed_enu * DEG,
        "seed_integ_vs_truth_deg": wrap(seed_integ_enu - truth_seed_enu) * DEG,
        "seed_row": seed_row,
        "rows": rows,
        "aggregate": {"vs_px4_attitude": aggregate("px4"), "vs_truth": aggregate("truth"), "vs_gt": aggregate("gt")},
    }


def gt_truth_cross_check(gt_t, gt_unwrapped, truth_t, truth_unwrapped):
    diffs = []
    for t in truth_t:
        if not (T0_US <= t <= T1_US):
            continue
        g = interp_unwrapped(gt_t, gt_unwrapped, t)
        tr = interp_unwrapped(truth_t, truth_unwrapped, t)
        if g is None or tr is None:
            continue
        diffs.append(abs(wrap(g - tr)) * DEG)
    return {"n": len(diffs), "max_deg": max(diffs), "mean_deg": sum(diffs) / len(diffs)}


def score_series(times, incs, ref_fn):
    """RMS/max of a path increment series against a reference increment function ref_fn(t_us)."""
    vals = []
    for t, inc in zip(times, incs):
        ref = ref_fn(t)
        if ref is None:
            continue
        vals.append((t / 1e6, wrap(inc - ref) * DEG))
    rms = math.sqrt(sum(v * v for _, v in vals) / len(vals))
    t_max, v_max = max(vals, key=lambda p: abs(p[1]))
    return {"n": len(vals), "rms_deg": rms, "max_abs_deg": abs(v_max), "max_at_s": round(t_max, 4), "signed_at_max_deg": v_max}


def component_euler_incs(seed_t, times, window_vav, vav_t, vav_c, att_t, att_c):
    """Component math path: at every gyro sample take the PX4 roll/pitch estimate and form the
    Euler yaw rate in the FLU frame (r = roll_FRD, p = -pitch_FRD, gyro = (x, -y, -z)),
    psi_dot = (gy*sin(r) + gz*cos(r)) / cos(p), then integrate trapezoidally from a zero
    increment at the seed. No truth and no absolute yaw are used. Returns (incs, rows, diag)
    on the same time grid as the full-quaternion path.
    """
    rows = []
    psi_dot = []
    for k in window_vav:
        att_k, att_d = nearest(att_t, vav_t[k])
        roll_frd, pitch_frd = q_roll_pitch(q_at(att_c, att_k))
        r_flu = roll_frd
        p_flu = -pitch_frd
        cos_p = math.cos(p_flu)
        gx = vav_c["xyz[0]"][k]
        gy = -vav_c["xyz[1]"][k]
        gz = -vav_c["xyz[2]"][k]
        psi_dot.append((gy * math.sin(r_flu) + gz * math.cos(r_flu)) / cos_p)
        rows.append({
            "sample_us": vav_t[k],
            "t_s": round(vav_t[k] / 1e6, 6),
            "roll_flu_rad": r_flu,
            "pitch_flu_rad": p_flu,
            "gyro_flu_x_radps": gx,
            "gyro_flu_y_radps": gy,
            "gyro_flu_z_radps": gz,
            "psi_dot_flu_radps": psi_dot[-1],
            "att_sample_delta_us": att_d,
        })
    incs = [0.0]
    acc = 0.0
    prev_t = seed_t
    for i, k in enumerate(window_vav):
        dt = (vav_t[k] - prev_t) / 1e6
        acc += (psi_dot[i] if i == 0 else 0.5 * (psi_dot[i - 1] + psi_dot[i])) * dt
        incs.append(acc)
        prev_t = vav_t[k]
    assert len(incs) == len(times), "component grid must match the full-quaternion grid"
    diag = {
        "frame": "FLU (r = roll_FRD, p = -pitch_FRD, gyro = (x, -y, -z))",
        "psi_dot": "psi_dot = (gy*sin(r) + gz*cos(r)) / cos(p)",
        "att_sample_delta_us_max": max(abs(r["att_sample_delta_us"]) for r in rows),
        "min_abs_cos_pitch_flu": min(abs(math.cos(r["pitch_flu_rad"])) for r in rows),
        "uses_truth_or_absolute_yaw": False,
    }
    return incs, rows, diag


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    ulog = ULog(str(ULOG))

    vav_t, vav_c, _ = series(ulog, "vehicle_angular_velocity", ["xyz[0]", "xyz[1]", "xyz[2]"])
    vav_ts = [int(x) for x in ulog.get_dataset("vehicle_angular_velocity").data["timestamp_sample"]]
    att_t, att_c, att_d = series(ulog, "vehicle_attitude", ["q[0]", "q[1]", "q[2]", "q[3]", "quat_reset_counter"])
    gt_t, gt_c, gt_d = series(ulog, "vehicle_attitude_groundtruth", ["q[0]", "q[1]", "q[2]", "q[3]", "quat_reset_counter"])
    truth_t, truth_unwrapped = load_truth()
    gt_raw_enu, gt_unwrapped = enu_unwrapped_from_quat(gt_t, gt_c)

    # seed at 50.0s from the PX4 vehicle_attitude estimate (not truth)
    seed_k, seed_d = nearest(att_t, T0_US)
    seed_q = q_at(att_c, seed_k)
    seed_t = att_t[seed_k]
    assert seed_t == T0_US, f"expected an attitude sample at 50.0s, got {seed_t/1e6}s"

    cross = gt_truth_cross_check(gt_t, gt_unwrapped, truth_t, truth_unwrapped)
    assert cross["max_deg"] <= GT_TRUTH_TOL_DEG, f"ULog groundtruth ENU yaw vs json truth exceeds {GT_TRUTH_TOL_DEG} deg: {cross}"

    times, quats, nonfinite, gaps = integrate(vav_t, [vav_c["xyz[0]"], vav_c["xyz[1]"], vav_c["xyz[2]"]], seed_t, seed_q)
    primary = evaluate(seed_t, times, quats, att_t, att_c, att_d["quat_reset_counter"], gt_t, gt_unwrapped, truth_t, truth_unwrapped)

    # diagnostic only: why gyro z alone is not yaw (naive sum of w_z dt vs quaternion NED increment)
    naive = []
    acc = 0.0
    prev_t = seed_t
    for k in range(len(vav_t)):
        if not (seed_t <= vav_t[k] <= T1_US):
            continue
        dt = (vav_t[k] - prev_t) / 1e6
        if dt > 0:
            acc += vav_c["xyz[2]"][k] * dt
        prev_t = vav_t[k]
        naive.append((vav_t[k], acc))
    naive_t = [t for t, _ in naive]
    naive_by_target = {}
    for target in TARGETS_S:
        k, _ = nearest(times, int(target * 1e6))
        nk, _ = nearest(naive_t, times[k])
        integ_ned_inc = wrap(q_yaw_ned(quats[k]) - q_yaw_ned(quats[0])) * DEG
        naive_by_target[str(target)] = {
            "gyro_z_naive_ned_inc_deg": naive[nk][1] * DEG,
            "quaternion_ned_inc_deg": integ_ned_inc,
            "difference_deg": naive[nk][1] * DEG - integ_ned_inc,
        }

    esb = ulog.get_dataset("estimator_sensor_bias").data
    esb_t = [int(x) for x in esb["timestamp"]]
    ek, _ = nearest(esb_t, seed_t)
    gyro_bias = [float(esb[f"gyro_bias[{j}]"][ek]) for j in range(3)]

    window_vav = [k for k in range(len(vav_t)) if seed_t <= vav_t[k] <= T1_US]
    dts = [vav_t[window_vav[k + 1]] - vav_t[window_vav[k]] for k in range(len(window_vav) - 1)]
    coverage = {
        "n_samples_50_57": len(window_vav),
        "seed_to_first_sample_us": vav_t[window_vav[0]] - seed_t,
        "t_first_s": round(vav_t[window_vav[0]] / 1e6, 4),
        "t_last_s": round(vav_t[window_vav[-1]] / 1e6, 4),
        "dt_us_min": min(dts),
        "dt_us_max": max(dts),
        "dt_us_median": sorted(dts)[len(dts) // 2],
        "nonfinite_samples": nonfinite,
        "gap_count_over_20ms": len(gaps),
        "gaps": gaps,
    }

    # component math path (PX4 roll/pitch into the Euler yaw rate) on the same grid
    comp_incs, comp_rows, comp_diag = component_euler_incs(seed_t, times, window_vav, vav_t, vav_c, att_t, att_c)

    att_seed_idx, _ = nearest(att_t, seed_t)
    att_seed_enu = to_enu(q_yaw_ned(q_at(att_c, att_seed_idx)))
    truth_seed_enu = interp_unwrapped(truth_t, truth_unwrapped, seed_t)
    gt_seed_enu = interp_unwrapped(gt_t, gt_unwrapped, seed_t)

    def att_inc_fn(t):
        k, _ = nearest(att_t, t)
        return wrap(to_enu(q_yaw_ned(q_at(att_c, k))) - att_seed_enu)

    def truth_inc_fn(t):
        ref = interp_unwrapped(truth_t, truth_unwrapped, t)
        return None if ref is None else wrap(ref - truth_seed_enu)

    def gt_inc_fn(t):
        ref = interp_unwrapped(gt_t, gt_unwrapped, t)
        return None if ref is None else wrap(ref - gt_seed_enu)

    integ_enu = [to_enu(q_yaw_ned(q)) for q in quats]
    inc_full = [wrap(v - integ_enu[0]) for v in integ_enu]
    inc_px4 = [att_inc_fn(t) for t in times]
    metrics = {
        "fullquat_vs_truth": score_series(times, inc_full, truth_inc_fn),
        "fullquat_vs_gt": score_series(times, inc_full, gt_inc_fn),
        "fullquat_vs_px4_attitude": score_series(times, inc_full, att_inc_fn),
        "component_euler_vs_truth": score_series(times, comp_incs, truth_inc_fn),
        "component_euler_vs_gt": score_series(times, comp_incs, gt_inc_fn),
        "component_euler_vs_px4_attitude": score_series(times, comp_incs, att_inc_fn),
        "px4_attitude_vs_truth": score_series(times, inc_px4, truth_inc_fn),
        "px4_attitude_vs_gt": score_series(times, inc_px4, gt_inc_fn),
    }
    assert abs(metrics["fullquat_vs_truth"]["rms_deg"] - primary["aggregate"]["vs_truth"]["rms_deg"]) < 1e-9
    assert abs(metrics["fullquat_vs_gt"]["rms_deg"] - primary["aggregate"]["vs_gt"]["rms_deg"]) < 1e-9
    assert abs(metrics["fullquat_vs_px4_attitude"]["rms_deg"] - primary["aggregate"]["vs_px4_attitude"]["rms_deg"]) < 1e-9

    csv_path = OUT / "component_path_inputs_50_57.csv"
    csv_lines = ["sample_us,t_s,roll_flu_rad,pitch_flu_rad,gyro_flu_x_radps,gyro_flu_y_radps,gyro_flu_z_radps,psi_dot_flu_radps,truth_inc_enu_rad"]
    for r in comp_rows:
        ref = truth_inc_fn(r["sample_us"])
        csv_lines.append(
            f"{r['sample_us']},{r['t_s']:.6f},{r['roll_flu_rad']:.9f},{r['pitch_flu_rad']:.9f},"
            f"{r['gyro_flu_x_radps']:.9f},{r['gyro_flu_y_radps']:.9f},{r['gyro_flu_z_radps']:.9f},"
            f"{r['psi_dot_flu_radps']:.9f},{'' if ref is None else format(ref, '.9f')}")
    csv_path.write_text("\n".join(csv_lines) + "\n", encoding="utf-8")

    comp_by_target = {}
    for target in TARGETS_S:
        k, _ = nearest(times, int(target * 1e6))
        comp_by_target[str(target)] = {
            "t_eval_s": round(times[k] / 1e6, 4),
            "component_inc_deg": comp_incs[k] * DEG,
            "fullquat_inc_deg": inc_full[k] * DEG,
            "truth_inc_deg": None if truth_inc_fn(times[k]) is None else truth_inc_fn(times[k]) * DEG,
        }

    payload = {
        "schema": 1,
        "task": "gyro-yaw-replay-20261025",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "ulog": {"path": str(ULOG), "size_bytes": ULOG.stat().st_size, "sha256": sha256(ULOG)},
        "run": str(RUN),
        "vehicle": 2,
        "window_s": [50.0, 57.0],
        "integration": {
            "rate_topic": "vehicle_angular_velocity",
            "rate_units": "rad/s in FRD body frame (xyz[0..2])",
            "method": "q[k+1] = normalize(q[k] * exp(0.5*(w[k]+w[k+1]) * dt)); trapezoidal rate, per-step normalization",
            "first_step_rate": "single sample w[0] over [seed_t, t[0]] (4 ms constant-rate fill from the 50.0s seed to the first 50.004s gyro sample)",
            "time_base": "timestamp (identical to timestamp_sample for this topic)",
            "seed": {
                "topic": "vehicle_attitude",
                "t_s": round(seed_t / 1e6, 4),
                "sample_delta_us": seed_d,
                "q": seed_q,
                "yaw_ned_deg": q_yaw_ned(seed_q) * DEG,
                "yaw_enu_deg": to_enu(q_yaw_ned(seed_q)) * DEG,
                "quat_reset_counter": int(att_d["quat_reset_counter"][seed_k]),
            },
            "no_attitude_yaw_correction_after_seed": True,
            "yaw_from_full_quaternion_not_gyro_z": True,
            "coverage": coverage,
        },
        "yaw_conversion": "yaw_enu = wrap(pi/2 - yaw_ned); ULog groundtruth converted to ENU before unwrapping",
        "scoring": "each path re-seeded at the same 50.0s instant; only the initial relative yaw increment is graded",
        "primary": primary,
        "component_euler_path": dict(comp_diag, per_target=comp_by_target),
        "metrics": metrics,
        "gyro_z_only_diagnostic": naive_by_target,
        "limitations": {
            "seed_is_ekf_estimate_not_truth": True,
            "seed_yaw_error_enu_deg": primary["seed_integ_vs_truth_deg"],
            "gyro_bias_not_removed": True,
            "ekf_gyro_bias_radps_at_seed": gyro_bias,
            "bias_z_magnitude_estimate_deg_over_7s": gyro_bias[2] * 7.0 * DEG,
            "bias_z_note": "magnitude estimate assuming a constant z bias; not a measured yaw drift",
            "rate_source_note": "the logged vehicle_angular_velocity topic publishes at about 100 Hz; the actual runner angular-velocity chain uses HIGHRES_IMU, which this offline replay does not reproduce. Representative offline verification, not a runner-chain reproduction.",
        },
        "cross_checks": {
            "gt_vs_truth_enu_yaw_50_57s": cross,
            "vav_timestamp_minus_timestamp_sample_us": sorted(set(vav_t[k] - vav_ts[k] for k in window_vav)),
            "px4_attitude_quat_reset_50_57s": "counter 1 -> 2 at 52.912s (delta_q_reset about z, 30.25 deg NED)",
            "groundtruth_quat_reset_counter_50_57s": sorted(set(int(gt_d["quat_reset_counter"][k]) for k in range(len(gt_t)) if T0_US <= gt_t[k] <= T1_US)),
        },
    }
    (OUT / "gyro_yaw_replay.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    print(f"ULog {ULOG.name} sha256 {payload['ulog']['sha256']}")
    print(f"seed vehicle_attitude t={seed_t/1e6:.4f}s delta={seed_d}us q={[round(c,7) for c in seed_q]} yaw_ned={q_yaw_ned(seed_q)*DEG:.4f}deg yaw_enu={primary['seed_yaw_enu_deg']:.4f}deg")
    print(f"seed refs (ENU deg): integ={primary['seed_yaw_enu_deg']:.6f} att={primary['px4_attitude_seed_yaw_enu_deg']:.6f} truth={primary['truth_seed_yaw_enu_deg']:.6f} gt={primary['gt_seed_yaw_enu_deg']:.6f}")
    print(f"seed integ vs truth = {primary['seed_integ_vs_truth_deg']:.4f} deg (absolute seed error, allowed)")
    print(f"gt vs truth ENU yaw 50-57s: n={cross['n']} max={cross['max_deg']:.6f} deg mean={cross['mean_deg']:.6f} deg (tol {GT_TRUTH_TOL_DEG})")
    print(f"coverage 50-57s: n={coverage['n_samples_50_57']} dt={coverage['dt_us_min']}..{coverage['dt_us_max']}us (median {coverage['dt_us_median']}) nonfinite={nonfinite} gaps>20ms={len(gaps)}")
    print(f"gyro bias at seed (rad/s) {gyro_bias} -> constant-z-bias magnitude estimate over 7s {payload['limitations']['bias_z_magnitude_estimate_deg_over_7s']:.4f} deg")
    print(f"{'t_tgt':>7} {'t_eval':>8} {'integ_inc':>9} {'att_inc':>9} {'truth_inc':>9} {'gt_inc':>9} {'err_px4':>8} {'err_truth':>9} {'err_gt':>8} {'att_cnt':>7} {'att_dt_us':>9}")
    for row in primary["rows"]:
        print(f"{row['t_query_s']:7.3f} {row['t_eval_s']:8.4f} {row['integ_inc_deg']:+9.3f} {row['px4_attitude_inc_deg']:+9.3f} "
              f"{row['truth_inc_deg']:+9.3f} {row['gt_inc_deg']:+9.3f} "
              f"{row['inc_err_vs_px4_attitude_deg']:+8.3f} {row['inc_err_vs_truth_deg']:+9.3f} {row['inc_err_vs_gt_deg']:+8.3f} "
              f"{row['px4_attitude_quat_reset_counter']:7d} {row['px4_attitude_sample_delta_us']:9d}")
    for key, label in [("vs_px4_attitude", "vs PX4 attitude"), ("vs_truth", "vs truth(json)"), ("vs_gt", "vs groundtruth")]:
        agg = primary["aggregate"][key]
        print(f"aggregate {label:>14}: n={agg['n']} rms={agg['rms_deg']:.4f} deg max={agg['max_abs_deg']:.4f} deg at {agg['max_at_s']}s")
    for key in ("fullquat_vs_truth", "component_euler_vs_truth", "px4_attitude_vs_truth",
                "fullquat_vs_gt", "component_euler_vs_gt", "px4_attitude_vs_gt"):
        m = metrics[key]
        print(f"metrics {key:>28}: n={m['n']} rms={m['rms_deg']:.4f} deg max={m['max_abs_deg']:.4f} deg at {m['max_at_s']}s")
    print(f"component path: att_sample_delta_us_max={comp_diag['att_sample_delta_us_max']} "
          f"min|cos(p_flu)|={comp_diag['min_abs_cos_pitch_flu']:.4f} csv_rows={len(comp_rows)} -> {csv_path.name}")
    print("gyro_z-only diagnostic (NED deg): " + json.dumps(naive_by_target))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
