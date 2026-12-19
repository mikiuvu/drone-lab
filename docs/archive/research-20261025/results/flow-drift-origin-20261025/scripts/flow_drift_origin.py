"""@file flow_drift_origin.py
@brief Bounded read-only diagnosis of vehicle 2 yaw/XY divergence origin in run_20261025_221944.

Reads only the already-collected raw jsonl (companion_2 / truth_evaluation_only / team_mission)
and never writes into the run directory or the control path. Truth is used for scoring only.

Truth time base: truth_evaluation_only.jsonl rows for vehicle 2, linear interpolation in
sim_time_us for x/y/z, shortest-arc interpolation for yaw. Scoring stamps are asserted to sit
inside the truth span with a reasonable bracket gap, so no silent extrapolation occurs.
The reference velocity is the secant over the bracketing truth interval, not a central
difference.
"""

import bisect
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path

RUN = Path(r"D:\Robomaster code\drone\work\landing-adaptive-20261025\run_20261025_221944")
OUT = Path(r"D:\Robomaster code\drone\work\flow-drift-origin-20261025\outputs")
VEHICLE = 2
WINDOW = (40.0, 57.0)
NAMED = [48, 50, 51, 52, 53, 54, 55, 56, 57]
ONSET_THRESHOLDS_M = [0.05, 0.1, 0.2, 0.5, 1.0, 5.0]
ONSET_THRESHOLDS_DEG = [2.0, 5.0, 10.0, 20.0, 30.0]
MAX_TRUTH_BRACKET_GAP_S = 0.1
KEY_STAMPS_S = [53.001, 53.181, 53.521, 54.001]

SRC = {
    "companion_2": RUN / "companion_2.jsonl",
    "truth_evaluation_only": RUN / "truth_evaluation_only.jsonl",
    "team_mission": RUN / "team_mission.jsonl",
}


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def rot2(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, -s), (s, c))


def iter_rows(path, kind=None):
    with path.open(encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            if not line.strip():
                continue
            row = json.loads(line)
            if kind is None or row.get("kind") == kind:
                yield line_no, row


def line_offsets(path):
    offsets = [0]
    with path.open("rb") as stream:
        while True:
            block = stream.readline()
            if not block:
                break
            offsets.append(offsets[-1] + len(block))
    return offsets


def raw_line(path, line_no):
    with path.open(encoding="utf-8") as stream:
        for index, line in enumerate(stream, 1):
            if index == line_no:
                return line.rstrip("\n")
    return ""


def snippet(text, limit=600):
    return text if len(text) <= limit else text[:limit] + "...<truncated>"


def write_json(path, payload):
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


class TruthSeries:
    """Vehicle-2 truth sampled at its own sim_time_us, interpolated onto estimate stamps."""

    def __init__(self, rows):
        rows = sorted(rows, key=lambda item: item[1]["sim_time_us"])
        self.line_numbers = []
        self.rows = []
        for line_no, row in rows:
            if self.rows and row["sim_time_us"] == self.rows[-1]["sim_time_us"]:
                continue
            self.line_numbers.append(line_no)
            self.rows.append(row)
        self.times = [row["sim_time_us"] for row in self.rows]
        if any(b <= a for a, b in zip(self.times, self.times[1:])):
            raise ValueError("truth timestamps are not strictly increasing after dedup")

    def _bracket(self, t_us):
        index = bisect.bisect_left(self.times, t_us)
        if index <= 0:
            if t_us < self.times[0]:
                raise ValueError(f"scoring stamp {t_us} precedes truth span {self.times[0]}")
            return 0, 0
        if index >= len(self.times):
            if t_us > self.times[-1]:
                raise ValueError(f"scoring stamp {t_us} follows truth span {self.times[-1]}")
            return len(self.times) - 1, len(self.times) - 1
        return index - 1, index

    def pose(self, t_us):
        lo, hi = self._bracket(t_us)
        r0, r1 = self.rows[lo], self.rows[hi]
        t0, t1 = r0["sim_time_us"], r1["sim_time_us"]
        gap_s = (t1 - t0) / 1e6
        if lo != hi and gap_s > MAX_TRUTH_BRACKET_GAP_S:
            raise ValueError(f"truth bracket gap {gap_s:.4f}s at {t_us} exceeds limit")
        frac = 0.0 if t1 == t0 else (t_us - t0) / (t1 - t0)
        x = r0["x_m"] + frac * (r1["x_m"] - r0["x_m"])
        y = r0["y_m"] + frac * (r1["y_m"] - r0["y_m"])
        z = r0["z_m"] + frac * (r1["z_m"] - r0["z_m"])
        yaw = wrap(r0["yaw_rad"] + frac * wrap(r1["yaw_rad"] - r0["yaw_rad"]))
        return {
            "x_m": x, "y_m": y, "z_m": z, "yaw_rad": yaw,
            "bracket_lo_us": t0, "bracket_hi_us": t1,
            "bracket_lo_line": self.line_numbers[lo], "bracket_hi_line": self.line_numbers[hi],
            "bracket_gap_s": gap_s,
        }

    def velocity_secant(self, t_us):
        """Secant velocity over the bracketing truth interval (not a central difference)."""
        lo, hi = self._bracket(t_us)
        if lo == hi:
            return 0.0, 0.0
        r0, r1 = self.rows[lo], self.rows[hi]
        dt = (r1["sim_time_us"] - r0["sim_time_us"]) / 1e6
        return (r1["x_m"] - r0["x_m"]) / dt, (r1["y_m"] - r0["y_m"]) / dt


def load_estimates(companion_path):
    rows = [(line_no, row) for line_no, row in iter_rows(companion_path, "estimate")]
    rows.sort(key=lambda item: item[1]["sim_time_us"])
    deduped = []
    seen = set()
    dropped = 0
    for line_no, row in rows:
        key = (
            row["sim_time_us"], row["x_m"], row["y_m"], row["yaw_rad"],
            row["vx_mps"], row["vy_mps"], row["localization_mode"],
        )
        if key in seen:
            dropped += 1
            continue
        seen.add(key)
        deduped.append((line_no, row))
    return deduped, dropped


def build_window(estimates, truth, offsets):
    rows = []
    for line_no, row in estimates:
        t_us = row["sim_time_us"]
        t_s = t_us / 1e6
        if not (WINDOW[0] <= t_s <= WINDOW[1]):
            continue
        pose = truth.pose(t_us)
        vtx, vty = truth.velocity_secant(t_us)
        yaw_est = row["yaw_rad"]
        yaw_err = wrap(yaw_est - pose["yaw_rad"])
        dx = row["x_m"] - pose["x_m"]
        dy = row["y_m"] - pose["y_m"]
        dvx = row["vx_mps"] - vtx
        dvy = row["vy_mps"] - vty
        rows.append({
            "line": line_no,
            "byte_offset": offsets[line_no - 1],
            "sim_time_us": t_us,
            "t_s": round(t_s, 4),
            "yaw_est_rad": yaw_est,
            "yaw_truth_rad": pose["yaw_rad"],
            "yaw_err_deg": math.degrees(yaw_err),
            "x_err_m": dx,
            "y_err_m": dy,
            "xy_err_m": math.hypot(dx, dy),
            "v_est_mps": [row["vx_mps"], row["vy_mps"]],
            "v_truth_secant_mps": [vtx, vty],
            "dv_mps": [dvx, dvy],
            "dv_norm_mps": math.hypot(dvx, dvy),
            "speed_est_mps": math.hypot(row["vx_mps"], row["vy_mps"]),
            "speed_truth_secant_mps": math.hypot(vtx, vty),
            "xy_uncertainty_m": row["xy_uncertainty_m"],
            "position_confidence": row["position_confidence"],
            "localization_mode": row["localization_mode"],
            "xy_valid": row["xy_valid"],
            "flow_valid": row["flow_valid"],
            "truth_bracket_us": [pose["bracket_lo_us"], pose["bracket_hi_us"]],
            "truth_bracket_gap_s": pose["bracket_gap_s"],
            "truth_bracket_lines": [pose["bracket_lo_line"], pose["bracket_hi_line"]],
        })
    return rows


def find_onsets(rows):
    """First threshold crossing inside the scanned window (40-57s), not whole-run earliest."""
    onsets = {"scope": "first crossing within scanned window 40-57s", "xy_err_m": {}, "yaw_err_deg": {}, "yaw_step_deg": {}}
    for threshold in ONSET_THRESHOLDS_M:
        hit = next((r for r in rows if r["xy_err_m"] > threshold), None)
        onsets["xy_err_m"][str(threshold)] = None if hit is None else {
            "t_s": hit["t_s"], "value": hit["xy_err_m"], "mode": hit["localization_mode"], "line": hit["line"],
        }
    for threshold in ONSET_THRESHOLDS_DEG:
        hit = next((r for r in rows if abs(r["yaw_err_deg"]) > threshold), None)
        onsets["yaw_err_deg"][str(threshold)] = None if hit is None else {
            "t_s": hit["t_s"], "value": hit["yaw_err_deg"], "mode": hit["localization_mode"], "line": hit["line"],
        }
    prev = None
    for row in rows:
        row["yaw_step_deg"] = 0.0 if prev is None else math.degrees(wrap(row["yaw_est_rad"] - prev["yaw_est_rad"]))
        prev = row
    for threshold in ONSET_THRESHOLDS_DEG:
        hit = next((r for r in rows if abs(r["yaw_step_deg"]) > threshold), None)
        onsets["yaw_step_deg"][str(threshold)] = None if hit is None else {
            "t_s": hit["t_s"], "value": hit["yaw_step_deg"], "mode": hit["localization_mode"], "line": hit["line"],
        }
    return onsets


def named_rows(rows):
    result = {}
    for second in NAMED:
        best = min(rows, key=lambda r: abs(r["t_s"] - second))
        result[str(second)] = best
    return result


def projection_test(rows):
    """Planar test of whether the world velocity error equals an exact yaw-error rotation of
    the reference velocity: predicted = (R2(delta) - I) * v_truth_secant, delta = yaw_est - yaw_truth.

    This is a kinematics check on logged estimate/truth only. It does not validate the measured
    optical-flow input (not logged), and the residual is reported without claiming causality.
    """
    samples = []
    for row in rows:
        vtx, vty = row["v_truth_secant_mps"]
        dvx, dvy = row["dv_mps"]
        delta = math.radians(row["yaw_err_deg"])
        (r00, r01), (r10, r11) = rot2(delta)
        predx = (r00 - 1.0) * vtx + r01 * vty
        predy = r10 * vtx + (r11 - 1.0) * vty
        dv_norm = math.hypot(dvx, dvy)
        pred_norm = math.hypot(predx, predy)
        resid = math.hypot(dvx - predx, dvy - predy)
        dot = dvx * predx + dvy * predy
        cos_angle = None
        if dv_norm > 1e-6 and pred_norm > 1e-6:
            cos_angle = max(-1.0, min(1.0, dot / (dv_norm * pred_norm)))
        samples.append({
            "t_s": row["t_s"], "dv_norm": dv_norm, "pred_norm": pred_norm,
            "resid_norm": resid, "cos_angle": cos_angle,
        })
    active = [s for s in samples if s["dv_norm"] > 0.05]

    def mean(values):
        values = [v for v in values if v is not None]
        return None if not values else sum(values) / len(values)

    return {
        "model": "predicted_dv = (R2(yaw_err) - I) * v_truth_secant (exact planar rotation)",
        "caveat": "kinematic check on logged estimate/truth only; does not validate measured flow input and is not causal evidence",
        "samples_total": len(samples),
        "samples_active_dv_gt_0.05": len(active),
        "mean_dv_norm": mean([s["dv_norm"] for s in active]),
        "mean_pred_norm": mean([s["pred_norm"] for s in active]),
        "mean_resid_norm": mean([s["resid_norm"] for s in active]),
        "mean_cos_angle": mean([s["cos_angle"] for s in active]),
    }


def collect_events(estimates, fusions, window, companion_path, offsets):
    events = []
    prev_mode = None
    for line_no, row in estimates:
        t_s = row["sim_time_us"] / 1e6
        if not (window[0] <= t_s <= window[1]):
            prev_mode = row["localization_mode"]
            continue
        if row["localization_mode"] != prev_mode:
            events.append({
                "type": "mode_transition", "t_s": round(t_s, 4), "from": prev_mode,
                "to": row["localization_mode"], "line": line_no,
                "byte_offset": offsets[line_no - 1],
                "raw": snippet(raw_line(companion_path, line_no)),
            })
            prev_mode = row["localization_mode"]

    seen_reason = set()
    for line_no, row in fusions:
        t_s = row["sim_time_us"] / 1e6
        if not (window[0] <= t_s <= window[1]):
            continue
        key = (row.get("sensor_kind"), row.get("reason"), row.get("accepted"))
        if key in seen_reason:
            continue
        seen_reason.add(key)
        events.append({
            "type": "fusion_reason_first", "t_s": round(t_s, 4),
            "sensor_kind": row.get("sensor_kind"), "reason": row.get("reason"),
            "accepted": row.get("accepted"), "gated": row.get("gated"), "stale": row.get("stale"),
            "line": line_no, "byte_offset": offsets[line_no - 1],
            "raw": snippet(raw_line(companion_path, line_no)),
        })

    gate_lines = [
        line_no for line_no, row in fusions
        if row.get("sensor_kind") == "optical_flow" and not row.get("accepted")
        and window[0] <= row["sim_time_us"] / 1e6 <= window[1]
    ]
    return events, gate_lines


def tof_fit_candidates(fusions, window):
    """Per-row ToF structural-fit candidate parameters; these are not EKF before/after state pairs."""
    candidates = []
    for line_no, row in fusions:
        if row.get("sensor_kind") != "tof":
            continue
        t_s = row["sim_time_us"] / 1e6
        if not (window[0] <= t_s <= window[1]):
            continue
        if row.get("fit_translation_m") in (None, 0.0) and row.get("fit_dx_m") in (None, 0.0):
            continue
        candidates.append({
            "t_s": round(t_s, 4), "reason": row.get("reason"), "accepted": row.get("accepted"),
            "fit_dx_m": row.get("fit_dx_m"), "fit_dy_m": row.get("fit_dy_m"),
            "fit_yaw_rad": row.get("fit_yaw_rad"), "fit_translation_m": row.get("fit_translation_m"),
            "fit_rank": row.get("fit_rank"), "inliers": row.get("inliers"),
            "residual_rms_m": row.get("residual_rms_m"), "line": line_no,
        })
    return candidates


def key_raw_lines(estimates, truth, companion_path, companion_offsets, truth_path, truth_offsets):
    """Complete raw estimate lines at the key stamps plus their truth bracketing rows."""
    entries = []
    for stamp in KEY_STAMPS_S:
        row = min((r for _, r in estimates), key=lambda r: abs(r["sim_time_us"] / 1e6 - stamp))
        line_no = next(ln for ln, r in estimates if r is row)
        pose = truth.pose(row["sim_time_us"])
        entry = {
            "requested_stamp_s": stamp,
            "estimate": {
                "t_s": round(row["sim_time_us"] / 1e6, 4), "line": line_no,
                "byte_offset": companion_offsets[line_no - 1], "raw": raw_line(companion_path, line_no),
            },
            "truth_bracket": [
                {"line": ln, "byte_offset": truth_offsets[ln - 1], "raw": raw_line(truth_path, ln)}
                for ln in (pose["bracket_lo_line"], pose["bracket_hi_line"])
            ],
        }
        entries.append(entry)
    return entries


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    companion_path = SRC["companion_2"]
    truth_path = SRC["truth_evaluation_only"]
    companion_offsets = line_offsets(companion_path)
    truth_offsets = line_offsets(truth_path)

    truth_rows = [
        (line_no, row) for line_no, row in iter_rows(truth_path, "truth_evaluation_only")
        if row.get("vehicle") == VEHICLE
    ]
    truth = TruthSeries(truth_rows)
    estimates, duplicates_dropped = load_estimates(companion_path)
    fusions = sorted(
        ((line_no, row) for line_no, row in iter_rows(companion_path, "fusion")),
        key=lambda item: item[1]["sim_time_us"],
    )

    rows = build_window(estimates, truth, companion_offsets)
    onsets = find_onsets(rows)
    named = named_rows(rows)
    events, gate_lines = collect_events(estimates, fusions, (48.0, 57.0), companion_path, companion_offsets)
    fit_candidates = tof_fit_candidates(fusions, (48.0, 57.0))
    projection = projection_test(rows)
    key_lines = key_raw_lines(estimates, truth, companion_path, companion_offsets, truth_path, truth_offsets)

    mission_phases = []
    prev_phase = None
    for line_no, row in iter_rows(SRC["team_mission"]):
        phase = row.get("mission_phase")
        if phase != prev_phase:
            mission_phases.append({"line": line_no, "t_s": round(row["sim_time_us"] / 1e6, 4), "mission_phase": phase})
            prev_phase = phase

    meta = {
        "run_dir": str(RUN),
        "vehicle": VEHICLE,
        "truth_time_base": "linear interpolation of truth_evaluation_only vehicle-2 rows in sim_time_us; yaw shortest-arc; bracket gap asserted <= 0.1s; stamps outside truth span raise",
        "reference_velocity": "secant over the bracketing truth interval",
        "estimate_duplicate_rows_dropped": duplicates_dropped,
        "sources": {
            name: {"path": str(path), "size_bytes": path.stat().st_size, "sha256": sha256(path)}
            for name, path in SRC.items()
        },
        "identifiability": {
            "flow_input_logged": False,
            "tof_input_time_range_s": [80.653, 138.337],
            "uwb_input_time_range_s": [80.801, 138.441],
            "imu_input_time_range_s": [80.801, 138.441],
            "attitude_input_time_range_s": [80.801, 138.441],
            "note": (
                "tof_input/uwb_input/imu_input/attitude_input are recorded only from ~80.8s (landing). "
                "In the 48-57s window only estimate (50Hz) and fusion decisions "
                "(sensor_kind/reason/accepted) exist; the raw optical-flow measurement is not logged, "
                "so the flow input cannot be verified from raw."
            ),
        },
        "fusion_reason_counts_window_48_57": dict(Counter(
            f"{row.get('sensor_kind')}|{row.get('reason')}|accepted={row.get('accepted')}"
            for _, row in fusions if 48.0 <= row["sim_time_us"] / 1e6 <= 57.0
        )),
    }

    write_json(OUT / "meta_sources.json", meta)
    write_json(OUT / "onsets.json", onsets)
    write_json(OUT / "named_table_48_57.json", named)
    write_json(OUT / "events_window_48_57.json", events)
    write_json(OUT / "tof_fit_candidates_48_57.json", fit_candidates)
    write_json(OUT / "projection_test.json", projection)
    write_json(OUT / "mission_phases.json", mission_phases)
    write_json(OUT / "key_raw_lines.json", key_lines)

    csv_path = OUT / "window_table_40_57.csv"
    columns = [
        "t_s", "line", "byte_offset", "xy_err_m", "yaw_err_deg", "yaw_step_deg",
        "speed_est_mps", "speed_truth_secant_mps", "dv_norm_mps", "dvx_mps", "dvy_mps",
        "xy_uncertainty_m", "position_confidence", "localization_mode", "xy_valid", "flow_valid",
        "truth_bracket_gap_s",
    ]
    with csv_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for row in rows:
            dvx, dvy = row["dv_mps"]
            writer.writerow([
                row["t_s"], row["line"], row["byte_offset"], f"{row['xy_err_m']:.6f}",
                f"{row['yaw_err_deg']:.4f}", f"{row['yaw_step_deg']:.4f}",
                f"{row['speed_est_mps']:.4f}", f"{row['speed_truth_secant_mps']:.4f}",
                f"{row['dv_norm_mps']:.4f}", f"{dvx:.4f}", f"{dvy:.4f}",
                f"{row['xy_uncertainty_m']:.6f}", f"{row['position_confidence']:.4f}",
                row["localization_mode"], row["xy_valid"], row["flow_valid"],
                f"{row['truth_bracket_gap_s']:.4f}",
            ])

    summary = {
        "window_s": WINDOW,
        "window_sample_count": len(rows),
        "named_rows": {
            second: {
                "t_s": named[str(second)]["t_s"],
                "xy_err_m": named[str(second)]["xy_err_m"],
                "yaw_err_deg": named[str(second)]["yaw_err_deg"],
                "dv_norm_mps": named[str(second)]["dv_norm_mps"],
                "localization_mode": named[str(second)]["localization_mode"],
                "xy_uncertainty_m": named[str(second)]["xy_uncertainty_m"],
            }
            for second in NAMED
        },
        "onsets": onsets,
        "projection_test": projection,
        "optical_flow_rejected_count_window": len(gate_lines),
        "tof_fit_candidate_count_window": len(fit_candidates),
        "event_count": len(events),
        "identifiability": meta["identifiability"],
    }
    write_json(OUT / "summary.json", summary)

    print("window samples:", len(rows), "estimate duplicate rows dropped:", duplicates_dropped)
    for second in NAMED:
        r = named[str(second)]
        print(f"  t={r['t_s']:6.3f} xy_err={r['xy_err_m']:.4f} yaw_err_deg={r['yaw_err_deg']:+7.3f} "
              f"dv={r['dv_norm_mps']:.4f} mode={r['localization_mode']:12} unc={r['xy_uncertainty_m']:.4f}")
    print("onsets xy:", json.dumps(onsets["xy_err_m"]))
    print("onsets yaw_err_deg:", json.dumps(onsets["yaw_err_deg"]))
    print("projection:", json.dumps(projection))
    print("flow rejected in window:", len(gate_lines), "tof fit candidates:", len(fit_candidates), "events:", len(events))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
