#!/usr/bin/env python3
# @file score_comm_pair.py
# @brief 只读评估邻机通信 off/on 配对回放中的发布估计精度。

"""Read-only accuracy scoring for the peer-communication off/on pairing.

Inputs are the ``state-trace.jsonl`` publish estimates written by the Layer A
communication pairing replay of one frozen simulation run, plus that run's
``truth_evaluation_only.jsonl``.  Truth is used for offline scoring only and is
never fed back into the replay, the estimator, or any control path.

Sub-commands
------------
``inspect``  describe the truth log (path, schema, byte size, SHA-256, time base,
             sample spacing, gaps) and optionally cross-check publish stamps
             against the recorded companion estimate rows.
``score``    score both arms on the identical publish sample set.

Exit codes: 0 complete, 2 missing/unreadable input, 3 schema error, 4 truth coverage
incomplete, 5 arm alignment failure, 6 frozen local-input fingerprint missing or
not identical.  A run only exits 0 when all three gates are true.
"""

from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import math
import sys
from pathlib import Path

SCHEMA = "comm-metrics-score/v1"
TRUTH_KIND = "truth_evaluation_only"
# 真值插值区间上限；与 docs/research-20261025/.../flow_drift_origin.py 一致。
MAX_TRUTH_BRACKET_GAP_S = 0.1
QUANTILE = 0.95
PAIR_CSV = "pairs.csv"


class ScoringError(Exception):
    exit_code = 2
    code = "scoring_error"


class SchemaError(ScoringError):
    exit_code = 3


class TruthCoverageError(ScoringError):
    exit_code = 4

    def __init__(self, message, code="uncovered"):
        super().__init__(message)
        self.code = code


class ArmAlignmentError(ScoringError):
    exit_code = 5


class InputConsistencyError(ScoringError):
    exit_code = 6


def wrap(angle):
    """Shortest-arc wrap into [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def source_entry(path):
    info = path.stat()
    return {
        "path": str(path),
        "bytes": info.st_size,
        "sha256": sha256_file(path),
    }


def iter_jsonl(path):
    """Yield (line_number, object); blank lines are skipped, malformed lines raise."""
    with path.open("r", encoding="utf-8") as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except ValueError as error:
                raise SchemaError(f"{path}:{number}: invalid JSON ({error})") from None
            if not isinstance(row, dict):
                raise SchemaError(f"{path}:{number}: row is not a JSON object")
            yield number, row


def finite_number(row, key, where):
    value = row.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SchemaError(f"{where}: field '{key}' is not a number")
    value = float(value)
    if not math.isfinite(value):
        raise SchemaError(f"{where}: field '{key}' is not finite")
    return value


def non_negative_int(row, key, where):
    value = row.get(key)
    if isinstance(value, bool) or not isinstance(value, int):
        raise SchemaError(f"{where}: field '{key}' is not an integer")
    if value < 0:
        raise SchemaError(f"{where}: field '{key}' is negative")
    return value


class TruthSeries:
    """Truth poses of one vehicle sampled at its own sim_time_us."""

    def __init__(self, rows, max_gap_s=MAX_TRUTH_BRACKET_GAP_S):
        self.max_gap_s = max_gap_s
        self.line_numbers = []
        self.rows = []
        self.duplicates_dropped = 0
        for line_number, row in rows:
            if self.rows and row["sim_time_us"] == self.rows[-1]["sim_time_us"]:
                previous = self.rows[-1]
                if any(previous[key] != row[key] for key in ("x_m", "y_m", "z_m", "yaw_rad")):
                    raise SchemaError(
                        f"truth line {line_number}: duplicate sim_time_us "
                        f"{row['sim_time_us']} with conflicting pose"
                    )
                self.duplicates_dropped += 1
                continue
            self.line_numbers.append(line_number)
            self.rows.append(row)
        if not self.rows:
            raise SchemaError("truth log contains no usable rows for the requested vehicle")
        self.times = [row["sim_time_us"] for row in self.rows]
        if any(b <= a for a, b in zip(self.times, self.times[1:])):
            raise SchemaError("truth timestamps are not strictly increasing after dedup")

    @property
    def span_us(self):
        return self.times[0], self.times[-1]

    def bracket(self, stamp_us):
        index = bisect.bisect_left(self.times, stamp_us)
        # 精确命中真值样本时直接取该行，既不插值也不受区间间隙门控。
        if index < len(self.times) and self.times[index] == stamp_us:
            return index, index
        if index <= 0:
            if stamp_us < self.times[0]:
                raise TruthCoverageError(
                    f"scoring stamp {stamp_us} precedes truth span {self.times[0]}; "
                    "refusing to extrapolate",
                    code="before_truth_span",
                )
            return 0, 0
        if index >= len(self.times):
            if stamp_us > self.times[-1]:
                raise TruthCoverageError(
                    f"scoring stamp {stamp_us} follows truth span {self.times[-1]}; "
                    "refusing to extrapolate",
                    code="after_truth_span",
                )
            return len(self.times) - 1, len(self.times) - 1
        return index - 1, index

    def pose(self, stamp_us):
        lo, hi = self.bracket(stamp_us)
        r0, r1 = self.rows[lo], self.rows[hi]
        t0, t1 = r0["sim_time_us"], r1["sim_time_us"]
        gap_s = (t1 - t0) / 1e6
        if lo != hi and gap_s > self.max_gap_s:
            raise TruthCoverageError(
                f"truth bracket gap {gap_s:.6f}s at stamp {stamp_us} exceeds {self.max_gap_s}s",
                code="truth_bracket_gap_exceeded",
            )
        frac = 0.0 if t1 == t0 else (stamp_us - t0) / (t1 - t0)
        return {
            "x_m": r0["x_m"] + frac * (r1["x_m"] - r0["x_m"]),
            "y_m": r0["y_m"] + frac * (r1["y_m"] - r0["y_m"]),
            "z_m": r0["z_m"] + frac * (r1["z_m"] - r0["z_m"]),
            "yaw_rad": wrap(r0["yaw_rad"] + frac * wrap(r1["yaw_rad"] - r0["yaw_rad"])),
            "bracket_lo_us": t0,
            "bracket_hi_us": t1,
            "bracket_lo_line": self.line_numbers[lo],
            "bracket_hi_line": self.line_numbers[hi],
            "bracket_gap_s": gap_s,
            "exact_hit": lo == hi,
            "lookahead_us": t1 - stamp_us,
        }

    def spacing_us(self):
        return sorted(b - a for a, b in zip(self.times, self.times[1:]))


def load_truth(path, vehicle, max_gap_s=MAX_TRUTH_BRACKET_GAP_S):
    rows = []
    other_kinds = 0
    other_vehicles = 0
    for line_number, row in iter_jsonl(path):
        if row.get("kind") != TRUTH_KIND:
            other_kinds += 1
            continue
        if row.get("vehicle") != vehicle:
            other_vehicles += 1
            continue
        where = f"{path}:{line_number}"
        rows.append(
            (
                line_number,
                {
                "sim_time_us": non_negative_int(row, "sim_time_us", where),
                "x_m": finite_number(row, "x_m", where),
                "y_m": finite_number(row, "y_m", where),
                "z_m": finite_number(row, "z_m", where),
                "yaw_rad": finite_number(row, "yaw_rad", where),
                },
            )
        )
    series = TruthSeries(rows, max_gap_s=max_gap_s)
    series.stats = {
        "other_kind_rows_skipped": other_kinds,
        "other_vehicle_rows_skipped": other_vehicles,
    }
    return series


def describe_truth(series):
    spacing = series.spacing_us()
    span_lo, span_hi = series.span_us
    return {
        "vehicle_rows": len(series.rows),
        "duplicate_stamps_dropped": series.duplicates_dropped,
        "span_us": [span_lo, span_hi],
        "span_s": [span_lo / 1e6, span_hi / 1e6],
        "spacing_us": {
            "min": spacing[0],
            "median": spacing[len(spacing) // 2],
            "max": spacing[-1],
            "distinct": len(set(spacing)),
        },
        "interpolation": (
            "linear in sim_time_us for x/y/z; shortest-arc for yaw; "
            f"bracket gap asserted <= {MAX_TRUTH_BRACKET_GAP_S}s; "
            "stamps outside the truth span are rejected instead of extrapolated"
        ),
    }


def resolve_trace(path):
    if path.is_dir():
        return path / "state-trace.jsonl"
    return path


def load_trace(path):
    """Collect publish-slot estimate states, grouped by their own state time.

    A recorded trace may publish more than once at the same state time (for
    example while the state clock is not advancing).  Those rows are kept in
    file order and paired between arms by occurrence index, so no sample is
    silently dropped.
    """
    groups = {}
    order = []
    sequence = []
    counts = {"state_rows": 0, "publish_rows": 0, "other_state_rows": 0, "control_rows": 0}
    for line_number, row in iter_jsonl(path):
        record = row.get("rec")
        if record == "control":
            counts["control_rows"] += 1
            continue
        if record != "state":
            raise SchemaError(f"{path}:{line_number}: unexpected rec {record!r}")
        counts["state_rows"] += 1
        if row.get("kind") != "estimate" or row.get("phase") != "publish":
            counts["other_state_rows"] += 1
            continue
        state = row.get("state")
        if not isinstance(state, dict):
            raise SchemaError(f"{path}:{line_number}: publish row has no state object")
        where = f"{path}:{line_number}"
        stamp = non_negative_int(state, "sim_time_us", where)
        pose = {
            "x": finite_number(state, "x", where),
            "y": finite_number(state, "y", where),
            "z": finite_number(state, "z", where),
            "yaw": finite_number(state, "yaw", where),
            "xy_valid": state.get("xy_valid"),
            "xy_structural_valid": state.get("xy_structural_valid"),
            "flow_valid": state.get("flow_valid"),
            "z_valid": state.get("z_valid"),
            "mode": state.get("mode"),
        }
        for flag in ("xy_valid", "xy_structural_valid", "flow_valid", "z_valid"):
            if not isinstance(pose[flag], bool):
                raise SchemaError(f"{where}: field 'state.{flag}' is not a boolean")
        counts["publish_rows"] += 1
        sequence.append(stamp)
        if stamp not in groups:
            groups[stamp] = []
            order.append(stamp)
        groups[stamp].append({"line": line_number, "pose": pose})
    if not order:
        raise SchemaError(f"{path}: no publish estimate rows found")
    if any(b < a for a, b in zip(sequence, sequence[1:])):
        raise SchemaError(f"{path}: publish stamps are not monotonically non-decreasing")
    repeats = [len(rows) - 1 for rows in groups.values() if len(rows) > 1]
    return {
        "path": path,
        "groups": groups,
        "stamps": sorted(groups),
        "counts": counts,
        "repeated_publish_rows": sum(repeats),
        "stamps_with_repeats": len(repeats),
        "max_rows_per_stamp": max(len(rows) for rows in groups.values()),
    }


def nearest_rank(sorted_values, quantile):
    """Nearest-rank quantile on an ascending sequence: index ceil(q*n)-1, 1-based."""
    if not sorted_values:
        return None
    rank = math.ceil(quantile * len(sorted_values))
    rank = min(max(rank, 1), len(sorted_values))
    return sorted_values[rank - 1]


def summarize_non_negative(values):
    if not values:
        return {"n": 0, "mean": None, "rmse": None, "p95": None, "max": None, "median": None}
    ordered = sorted(values)
    total = sum(values)
    return {
        "n": len(values),
        "mean": total / len(values),
        "rmse": math.sqrt(sum(v * v for v in values) / len(values)),
        "p95": nearest_rank(ordered, QUANTILE),
        "max": ordered[-1],
        "median": nearest_rank(ordered, 0.5),
    }


def summarize_signed(values, to_degrees=False):
    if not values:
        return {
            "n": 0,
            "mean_signed": None,
            "rmse": None,
            "p95_abs": None,
            "max_abs": None,
            "median_abs": None,
        }
    scale = 180.0 / math.pi if to_degrees else 1.0
    ordered = sorted(abs(v) for v in values)
    return {
        "n": len(values),
        "mean_signed": scale * sum(values) / len(values),
        "rmse": scale * math.sqrt(sum(v * v for v in values) / len(values)),
        "p95_abs": scale * nearest_rank(ordered, QUANTILE),
        "max_abs": scale * ordered[-1],
        "median_abs": scale * nearest_rank(ordered, 0.5),
    }


def rate(count, total):
    return None if not total else count / total


def score_arm(trace, samples):
    """Score one arm against the pre-interpolated truth poses of the paired samples."""
    xy_errors = []
    yaw_errors = []
    z_errors = []
    validity = {"xy_valid": 0, "xy_structural_valid": 0, "z_valid": 0, "flow_valid": 0}
    modes = {}
    rows = []
    for stamp, occurrence, truth_pose in samples:
        entry = trace["groups"][stamp][occurrence]
        pose = entry["pose"]
        dx = pose["x"] - truth_pose["x_m"]
        dy = pose["y"] - truth_pose["y_m"]
        dz = pose["z"] - truth_pose["z_m"]
        yaw_error = wrap(pose["yaw"] - truth_pose["yaw_rad"])
        xy_errors.append(math.hypot(dx, dy))
        yaw_errors.append(yaw_error)
        z_errors.append(dz)
        for flag in validity:
            validity[flag] += 1 if pose[flag] else 0
        modes[pose["mode"]] = modes.get(pose["mode"], 0) + 1
        rows.append(
            {
                "sim_time_us": stamp,
                "occurrence": occurrence,
                "line": entry["line"],
                "est_x_m": pose["x"],
                "est_y_m": pose["y"],
                "est_z_m": pose["z"],
                "est_yaw_rad": pose["yaw"],
                "truth_x_m": truth_pose["x_m"],
                "truth_y_m": truth_pose["y_m"],
                "truth_z_m": truth_pose["z_m"],
                "truth_yaw_rad": truth_pose["yaw_rad"],
                "dx_m": dx,
                "dy_m": dy,
                "dz_m": dz,
                "xy_err_m": math.hypot(dx, dy),
                "yaw_err_rad": yaw_error,
                "yaw_err_deg": math.degrees(yaw_error),
                "xy_valid": pose["xy_valid"],
                "xy_structural_valid": pose["xy_structural_valid"],
                "flow_valid": pose["flow_valid"],
                "z_valid": pose["z_valid"],
                "mode": pose["mode"],
                "truth_bracket_lo_us": truth_pose["bracket_lo_us"],
                "truth_bracket_hi_us": truth_pose["bracket_hi_us"],
                "truth_bracket_gap_s": truth_pose["bracket_gap_s"],
                "truth_exact_hit": truth_pose["exact_hit"],
            }
        )
    n = len(rows)
    return {
        "n": n,
        "xy_error_m": summarize_non_negative(xy_errors),
        "yaw_error_rad": summarize_signed(yaw_errors),
        "yaw_error_deg": summarize_signed(yaw_errors, to_degrees=True),
        "z_error_m": summarize_signed(z_errors),
        "validity": {
            "xy_valid_rate": rate(validity["xy_valid"], n),
            "xy_structural_valid_rate": rate(validity["xy_structural_valid"], n),
            "z_valid_rate": rate(validity["z_valid"], n),
            "flow_valid_rate": rate(validity["flow_valid"], n),
            "counts": {key: value for key, value in validity.items()},
        },
        "localization_modes": modes,
        "rows": rows,
    }


def compare_arm_states(off, on, pairs):
    """Field-level identity of the two arms over the shared sample set (evidence only)."""
    pose_diffs = 0
    state_diffs = 0
    max_delta = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
    first_example = None
    for stamp, occurrence in pairs:
        left_entry = off["groups"][stamp][occurrence]
        right_entry = on["groups"][stamp][occurrence]
        left = left_entry["pose"]
        right = right_entry["pose"]
        differing = [key for key in ("x", "y", "z", "yaw") if left[key] != right[key]]
        if differing:
            pose_diffs += 1
            for key in differing:
                max_delta[key] = max(max_delta[key], abs(left[key] - right[key]))
            if first_example is None:
                first_example = {
                    "sim_time_us": stamp,
                    "fields": differing,
                    "off": {key: left[key] for key in differing},
                    "on": {key: right[key] for key in differing},
                    "off_line": left_entry["line"],
                    "on_line": right_entry["line"],
                }
        if left != right:
            state_diffs += 1
    return {
        "samples_compared": len(pairs),
        "samples_with_pose_difference": pose_diffs,
        "samples_with_state_object_difference": state_diffs,
        "max_abs_pose_delta": max_delta,
        "first_pose_difference": first_example,
    }


def interpolate(series, stamps, drop_uncovered):
    """Interpolate truth onto the shared stamps; never extrapolate.

    Without ``drop_uncovered`` any stamp the truth log cannot bracket aborts the
    scoring run.  With it, those stamps are excluded and reported instead of
    being scored against a guess.
    """
    poses = {}
    excluded = []
    for stamp in stamps:
        try:
            pose = series.pose(stamp)
        except TruthCoverageError as error:
            if not drop_uncovered:
                raise
            excluded.append({"sim_time_us": stamp, "code": error.code, "detail": str(error)})
            continue
        poses[stamp] = pose
    return poses, excluded


def load_arm_summary(directory):
    path = directory / "summary.json"
    if not path.is_file():
        return {"present": False, "path": str(path)}
    try:
        with path.open("r", encoding="utf-8") as stream:
            payload = json.load(stream)
    except (OSError, ValueError) as error:
        return {"present": True, "path": str(path), "error": str(error)}
    keys = (
        "layer",
        "arm",
        "vehicle",
        "run_dir",
        "peer_delivery",
        "local_input_checksum_fnv1a64",
        "peer_checksum_fnv1a64",
        "peer_messages_loaded",
        "peer_delivered",
        "peer_parse_ok",
        "peer_parse_fail",
        "peer_cache_final",
        "state_trace_records",
        "comparison_records",
        "records_ideal",
        "records_over_1e-6",
        "fields_over_1e-9",
        "exact_field_mismatches",
        "estimate_rows",
        "first_gyro_us",
        "final_state_time_us",
        "stop_reason",
        "stop_line",
        "control_slots",
        "control_fresh_peer_slots",
        "control_avoidance_slots",
    )
    return {
        "present": True,
        "path": str(path),
        "bytes": path.stat().st_size,
        "sha256": sha256_file(path),
        "fields": {key: payload.get(key) for key in keys},
    }


def input_checksum_state(arm_summary):
    """Return (checksum, reason) for one arm's frozen local-input fingerprint.

    A missing summary, an unreadable file, or a missing/non-string field all mean the
    gate cannot be verified; the caller treats that as a failure, never as a pass.
    """
    path = arm_summary.get("path")
    if not arm_summary.get("present"):
        return None, f"missing arm summary {path}"
    if "error" in arm_summary:
        return None, f"unreadable arm summary {path}: {arm_summary['error']}"
    value = arm_summary.get("fields", {}).get("local_input_checksum_fnv1a64")
    if not isinstance(value, str) or not value.strip():
        return None, f"{path}: local_input_checksum_fnv1a64 missing or not a non-empty string"
    return value, None


def companion_estimate_stamps(path, vehicle):
    stamps = []
    for line_number, row in iter_jsonl(path):
        if row.get("kind") != "estimate" or row.get("vehicle") != vehicle:
            continue
        where = f"{path}:{line_number}"
        stamps.append(non_negative_int(row, "sim_time_us", where))
    return stamps


def inspect_command(arguments):
    truth_path = Path(arguments.truth)
    if not truth_path.is_file():
        raise ScoringError(f"truth log not found: {truth_path}")
    series = load_truth(truth_path, arguments.vehicle, arguments.max_truth_gap_s)
    report = {
        "schema": "comm-metrics-inspect/v1",
        "vehicle": arguments.vehicle,
        "truth": source_entry(truth_path),
        "truth_profile": describe_truth(series),
        "truth_profile_skips": series.stats,
        "max_truth_bracket_gap_s": arguments.max_truth_gap_s,
    }
    if arguments.companion:
        companion_path = Path(arguments.companion)
        if not companion_path.is_file():
            raise ScoringError(f"companion log not found: {companion_path}")
        stamps = companion_estimate_stamps(companion_path, arguments.vehicle)
        if not stamps:
            raise SchemaError(f"{companion_path}: no estimate rows for vehicle {arguments.vehicle}")
        span_lo, span_hi = series.span_us
        inside = [stamp for stamp in stamps if span_lo <= stamp <= span_hi]
        report["companion"] = {
            **source_entry(companion_path),
            "estimate_rows": len(stamps),
            "first_estimate_us": stamps[0],
            "last_estimate_us": stamps[-1],
            "estimate_rows_inside_truth_span": len(inside),
            "estimate_rows_outside_truth_span": len(stamps) - len(inside),
        }
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 0


def score_command(arguments):
    truth_path = Path(arguments.truth)
    if not truth_path.is_file():
        raise ScoringError(f"truth log not found: {truth_path}")
    off_dir = Path(arguments.off)
    on_dir = Path(arguments.on)
    off_trace_path = resolve_trace(off_dir)
    on_trace_path = resolve_trace(on_dir)
    for path in (off_trace_path, on_trace_path):
        if not path.is_file():
            raise ScoringError(f"state trace not found: {path}")

    series = load_truth(truth_path, arguments.vehicle, arguments.max_truth_gap_s)
    off = load_trace(off_trace_path)
    on = load_trace(on_trace_path)

    off_stamps = set(off["groups"])
    on_stamps = set(on["groups"])
    shared = sorted(off_stamps & on_stamps)
    off_only = sorted(off_stamps - on_stamps)
    on_only = sorted(on_stamps - off_stamps)
    if not shared:
        raise ArmAlignmentError("off/on traces share no publish stamp; nothing can be paired")

    shared_all = list(shared)
    window_excluded_stamps = []
    if arguments.window_start_s is not None or arguments.window_end_s is not None:
        start = -math.inf if arguments.window_start_s is None else arguments.window_start_s * 1e6
        end = math.inf if arguments.window_end_s is None else arguments.window_end_s * 1e6
        shared = [stamp for stamp in shared if start <= stamp <= end]
        window_excluded_stamps = [stamp for stamp in shared_all if stamp not in set(shared)]
        if not shared:
            raise ArmAlignmentError("no paired publish stamp inside the requested window")
    window_excluded_samples = sum(len(off["groups"][stamp]) for stamp in window_excluded_stamps)
    shared_samples_all = sum(len(off["groups"][stamp]) for stamp in shared_all)

    # 同一时间戳可能出现多行发布；两臂按文件内出现次序逐行配对。
    size_mismatches = []
    pairs = []
    for stamp in shared:
        left_rows = off["groups"][stamp]
        right_rows = on["groups"][stamp]
        if len(left_rows) != len(right_rows):
            size_mismatches.append(
                {"sim_time_us": stamp, "off_rows": len(left_rows), "on_rows": len(right_rows)}
            )
            continue
        for occurrence in range(len(left_rows)):
            pairs.append((stamp, occurrence))
    if not pairs:
        raise ArmAlignmentError("no row-level paired sample; every shared stamp has unequal row counts")

    # 两臂共用同一批插值结果，避免各自插值引入差异。
    truth_by_stamp, excluded = interpolate(series, shared, arguments.drop_uncovered)
    samples = [
        (stamp, occurrence, truth_by_stamp[stamp])
        for stamp, occurrence in pairs
        if stamp in truth_by_stamp
    ]
    if not samples:
        raise TruthCoverageError("no paired stamp could be bracketed by the truth log")
    off_score = score_arm(off, samples)
    on_score = score_arm(on, samples)
    off_metrics = {key: value for key, value in off_score.items() if key != "rows"}
    on_metrics = {key: value for key, value in on_score.items() if key != "rows"}

    gaps = [truth_by_stamp[stamp]["bracket_gap_s"] for stamp in shared if stamp in truth_by_stamp]
    exact_hits = sum(1 for stamp in shared if stamp in truth_by_stamp and truth_by_stamp[stamp]["exact_hit"])
    lookahead = [truth_by_stamp[stamp]["lookahead_us"] for stamp in shared if stamp in truth_by_stamp]
    alignment = compare_arm_states(off, on, pairs)
    off_summary = load_arm_summary(off_dir)
    on_summary = load_arm_summary(on_dir)

    # publish 行数的三分账：整段行数 = 窗口外排除 + 已配对样本（真值覆盖不足的样本再从中扣除）。
    reconcile = {
        "off_publish_rows": off["counts"]["publish_rows"],
        "on_publish_rows": on["counts"]["publish_rows"],
        "excluded_by_window": window_excluded_samples,
        "paired_samples": len(pairs),
        "excluded_uncovered": len(pairs) - len(samples),
        "scored_samples": len(samples),
        "off_balances": off["counts"]["publish_rows"] == window_excluded_samples + len(pairs),
        "on_balances": on["counts"]["publish_rows"] == window_excluded_samples + len(pairs),
    }

    checksum_off, reason_off = input_checksum_state(off_summary)
    checksum_on, reason_on = input_checksum_state(on_summary)
    if reason_off or reason_on:
        frozen_inputs_equal = None
        frozen_inputs_reason = reason_off or reason_on
    elif checksum_off == checksum_on:
        frozen_inputs_equal = True
        frozen_inputs_reason = f"off/on local_input_checksum_fnv1a64 equal ({checksum_off})"
    else:
        frozen_inputs_equal = False
        frozen_inputs_reason = (
            f"off/on local_input_checksum_fnv1a64 differ (off={checksum_off}, on={checksum_on})"
        )

    gates = {
        "arm_stamps_identical": not off_only and not on_only and not size_mismatches,
        "truth_coverage_complete": not excluded,
        "frozen_local_inputs_identically_consumed": frozen_inputs_equal,
    }
    result = {
        "schema": SCHEMA,
        "vehicle": arguments.vehicle,
        "scope": {
            "comparison": (
                "peer message delivery off/on inside one frozen local-input estimator replay "
                "of a single recorded run; both arms replay the same sensor stream"
            ),
            "truth_usage": "offline scoring only; truth is never an input to replay, estimator, or control",
            "supports": [
                "accuracy of the published estimate in each arm over the identical sample set",
                "whether enabling peer parse/consumption changed the published estimate",
            ],
            "does_not_support": [
                "closed-loop mission benefit of peer communication",
                "effects of PX4 closed loop, sensor timing, or image delay",
                "any claim about flight behaviour or landing accuracy",
            ],
        },
        "inputs": {
            "truth": source_entry(truth_path),
            "off_trace": source_entry(off_trace_path),
            "on_trace": source_entry(on_trace_path),
            "off_summary": off_summary,
            "on_summary": on_summary,
        },
        "truth_profile": describe_truth(series),
        "truth_profile_skips": series.stats,
        "truth_span_us": list(series.span_us),
        "time_alignment": {
            "method": (
                "identical publish sim_time_us values present in both arms; "
                "truth interpolated onto each stamp without extrapolation"
            ),
            "window_us": [shared[0], shared[-1]],
            "window_s": [shared[0] / 1e6, shared[-1] / 1e6],
            "window_filter_provided": (
                arguments.window_start_s is not None or arguments.window_end_s is not None
            ),
            "window_excluded_stamps": len(window_excluded_stamps),
            "window_excluded_samples": window_excluded_samples,
            "window_excluded_examples": window_excluded_stamps[:10],
            "shared_stamps_before_window_filter": len(shared_all),
            "shared_samples_before_window_filter": shared_samples_all,
            "paired_stamps": len(shared),
            "paired_samples": len(pairs),
            "scored_samples": len(samples),
            "off_state_rows": off["counts"]["state_rows"],
            "on_state_rows": on["counts"]["state_rows"],
            "off_control_rows": off["counts"]["control_rows"],
            "on_control_rows": on["counts"]["control_rows"],
            "off_publish_rows": off["counts"]["publish_rows"],
            "on_publish_rows": on["counts"]["publish_rows"],
            "paired_fraction_of_off_publish": rate(len(samples), off["counts"]["publish_rows"]),
            "paired_fraction_of_on_publish": rate(len(samples), on["counts"]["publish_rows"]),
            "off_only_stamps": len(off_only),
            "on_only_stamps": len(on_only),
            "off_only_examples": off_only[:10],
            "on_only_examples": on_only[:10],
            "row_count_mismatched_stamps": len(size_mismatches),
            "row_count_mismatch_examples": size_mismatches[:10],
            "excluded_uncovered_stamps": len(excluded),
            "excluded_uncovered_samples": len(pairs) - len(samples),
            "excluded_examples": excluded[:10],
            "excluded_reasons": {
                code: sum(1 for item in excluded if item["code"] == code)
                for code in {item["code"] for item in excluded}
            },
            "off_repeated_publish_rows": off["repeated_publish_rows"],
            "on_repeated_publish_rows": on["repeated_publish_rows"],
            "off_stamps_with_repeats": off["stamps_with_repeats"],
            "on_stamps_with_repeats": on["stamps_with_repeats"],
            "max_publish_rows_per_stamp": max(off["max_rows_per_stamp"], on["max_rows_per_stamp"]),
            "truth_bracket_gap_s": {
                "max": max(gaps) if gaps else None,
                "limit": series.max_gap_s,
            },
            "truth_exact_hit_rate": rate(exact_hits, len(shared)),
            "truth_lookahead_us_max": max(lookahead) if lookahead else None,
        },
        "coverage_definitions": {
            "paired_samples": "publish stamps present in both arms inside the requested window",
            "truth_match_rate": "paired samples scored against an interpolated truth pose; 1.0 required",
            "xy_valid_rate": "share of paired samples whose published state has xy_valid true",
            "xy_structural_valid_rate": "share with xy_structural_valid true",
            "z_valid_rate": "share with z_valid true",
            "flow_valid_rate": "share with flow_valid true",
            "error_population": "every paired finite published estimate, including xy_valid false",
        },
        "estimator_isolation_evidence": {
            "trace_sha256_equal": result_sha_equal(off_trace_path, on_trace_path),
            "frozen_local_input_checksums": [checksum_off, checksum_on],
            "frozen_local_inputs_equal": frozen_inputs_equal,
            "frozen_local_inputs_reason": frozen_inputs_reason,
            "state_identity": alignment,
            "note": (
                "identical traces are evidence that peer consumption left the localizer untouched; "
                "accuracy below is still scored independently against truth for each arm"
            ),
        },
        "gates": gates,
        "publish_row_reconciliation": reconcile,
        "arms": {"off": off_metrics, "on": on_metrics},
        "deltas_on_minus_off": {
            "xy_rmse_m": difference(
                on_score["xy_error_m"]["rmse"], off_score["xy_error_m"]["rmse"]
            ),
            "xy_p95_m": difference(on_score["xy_error_m"]["p95"], off_score["xy_error_m"]["p95"]),
            "xy_max_m": difference(on_score["xy_error_m"]["max"], off_score["xy_error_m"]["max"]),
            "yaw_rmse_rad": difference(
                on_score["yaw_error_rad"]["rmse"], off_score["yaw_error_rad"]["rmse"]
            ),
            "yaw_max_abs_deg": difference(
                on_score["yaw_error_deg"]["max_abs"], off_score["yaw_error_deg"]["max_abs"]
            ),
            "z_rmse_m": difference(on_score["z_error_m"]["rmse"], off_score["z_error_m"]["rmse"]),
        },
    }

    out_dir = Path(arguments.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    write_pairs(out_dir / PAIR_CSV, samples, off, on)
    with (out_dir / "summary.json").open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")

    summary_text = {
        "publish_rows_per_arm": off["counts"]["publish_rows"],
        "excluded_by_window": window_excluded_samples,
        "excluded_uncovered": len(pairs) - len(samples),
        "paired_samples": len(samples),
        "window_s": [shared[0] / 1e6, shared[-1] / 1e6],
        "gates": gates,
        "off": {
            "xy_rmse_m": off_score["xy_error_m"]["rmse"],
            "xy_p95_m": off_score["xy_error_m"]["p95"],
            "xy_max_m": off_score["xy_error_m"]["max"],
            "yaw_rmse_rad": off_score["yaw_error_rad"]["rmse"],
            "z_rmse_m": off_score["z_error_m"]["rmse"],
        },
        "on": {
            "xy_rmse_m": on_score["xy_error_m"]["rmse"],
            "xy_p95_m": on_score["xy_error_m"]["p95"],
            "xy_max_m": on_score["xy_error_m"]["max"],
            "yaw_rmse_rad": on_score["yaw_error_rad"]["rmse"],
            "z_rmse_m": on_score["z_error_m"]["rmse"],
        },
    }
    print(json.dumps(summary_text, ensure_ascii=False, allow_nan=False))
    if not gates["arm_stamps_identical"]:
        raise ArmAlignmentError(
            f"off/on publish rows do not align (off_only={len(off_only)}, on_only={len(on_only)}, "
            f"row_count_mismatched_stamps={len(size_mismatches)}); "
            "scored the shared subset and wrote it to the output directory"
        )
    if excluded:
        raise TruthCoverageError(
            f"{len(excluded)} paired stamp(s) ({len(pairs) - len(samples)} rows) could not be "
            "bracketed by the truth log and were excluded; coverage is incomplete"
        )
    if gates["frozen_local_inputs_identically_consumed"] is not True:
        raise InputConsistencyError(
            "frozen local input stream is not verified identical for both arms: "
            + frozen_inputs_reason
        )
    return 0


def difference(left, right):
    if left is None or right is None:
        return None
    return left - right


def result_sha_equal(left, right):
    return sha256_file(left) == sha256_file(right)


def write_pairs(path, samples, off, on):
    columns = [
        "sim_time_us",
        "occurrence",
        "t_s",
        "off_line",
        "on_line",
        "truth_x_m",
        "truth_y_m",
        "truth_z_m",
        "truth_yaw_rad",
        "off_x_m",
        "off_y_m",
        "off_z_m",
        "off_yaw_rad",
        "off_xy_err_m",
        "off_yaw_err_rad",
        "off_z_err_m",
        "off_xy_valid",
        "off_mode",
        "on_x_m",
        "on_y_m",
        "on_z_m",
        "on_yaw_rad",
        "on_xy_err_m",
        "on_yaw_err_rad",
        "on_z_err_m",
        "on_xy_valid",
        "on_mode",
        "truth_bracket_lo_us",
        "truth_bracket_hi_us",
        "truth_bracket_gap_s",
    ]
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write(",".join(columns) + "\n")
        for stamp, occurrence, truth_pose in samples:
            left_entry = off["groups"][stamp][occurrence]
            right_entry = on["groups"][stamp][occurrence]
            left = left_entry["pose"]
            right = right_entry["pose"]
            row = [
                stamp,
                occurrence,
                stamp / 1e6,
                left_entry["line"],
                right_entry["line"],
                truth_pose["x_m"],
                truth_pose["y_m"],
                truth_pose["z_m"],
                truth_pose["yaw_rad"],
                left["x"],
                left["y"],
                left["z"],
                left["yaw"],
                math.hypot(left["x"] - truth_pose["x_m"], left["y"] - truth_pose["y_m"]),
                wrap(left["yaw"] - truth_pose["yaw_rad"]),
                left["z"] - truth_pose["z_m"],
                "true" if left["xy_valid"] else "false",
                left["mode"],
                right["x"],
                right["y"],
                right["z"],
                right["yaw"],
                math.hypot(right["x"] - truth_pose["x_m"], right["y"] - truth_pose["y_m"]),
                wrap(right["yaw"] - truth_pose["yaw_rad"]),
                right["z"] - truth_pose["z_m"],
                "true" if right["xy_valid"] else "false",
                right["mode"],
                truth_pose["bracket_lo_us"],
                truth_pose["bracket_hi_us"],
                truth_pose["bracket_gap_s"],
            ]
            stream.write(",".join(text(value) for value in row) + "\n")


def text(value):
    if isinstance(value, float):
        return format(value, ".17g")
    return str(value)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    def add_common(target):
        target.add_argument("--truth", required=True, help="truth_evaluation_only.jsonl of the replayed run")
        target.add_argument("--vehicle", type=int, default=3, help="vehicle id scored (default 3)")
        target.add_argument(
            "--max-truth-gap-s",
            type=float,
            default=MAX_TRUTH_BRACKET_GAP_S,
            help=f"maximum accepted truth interpolation bracket (default {MAX_TRUTH_BRACKET_GAP_S})",
        )

    inspect_parser = sub.add_parser("inspect", help="describe the truth log and optional companion stamps")
    add_common(inspect_parser)
    inspect_parser.add_argument("--companion", help="optional companion_<n>.jsonl for a time-base cross-check")
    inspect_parser.set_defaults(handler=inspect_command)

    score_parser = sub.add_parser("score", help="score off/on arms on an identical sample set")
    add_common(score_parser)
    score_parser.add_argument("--off", required=True, help="off arm directory or state-trace.jsonl")
    score_parser.add_argument("--on", required=True, help="on arm directory or state-trace.jsonl")
    score_parser.add_argument("--window-start-s", type=float, help="inclusive lower bound in seconds")
    score_parser.add_argument("--window-end-s", type=float, help="inclusive upper bound in seconds")
    score_parser.add_argument(
        "--drop-uncovered",
        action="store_true",
        help="exclude stamps the truth log cannot bracket and report them instead of aborting",
    )
    score_parser.add_argument("--out", default="out", help="output directory (default ./out)")
    score_parser.set_defaults(handler=score_command)
    return parser


def main(argv=None):
    arguments = build_parser().parse_args(argv)
    try:
        return arguments.handler(arguments)
    except ScoringError as error:
        print(f"scoring failed: {error}", file=sys.stderr)
        return error.exit_code


if __name__ == "__main__":
    raise SystemExit(main())
