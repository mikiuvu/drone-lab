"""@file guard_analysis_20261025.py
@brief 按原始日志顺序关联 0 号 tof_input 与 tof fusion 记录，核对降落窗口内的支持保留拒绝、
       首次增大真值误差的 accepted 修正及其支持数。
@note 融合时刻取 estimate_before.sim_time_us（状态时刻），不是 fusion 记录的曝光时刻；
      真值只用于诊断对照，不进入控制路径。配对前提用 assert 核对，任一条不成立即失败退出：
      曝光一致、accepted/reason 一致、estimate_before/after 状态时刻一致、行号唯一不重叠，
      以及 pending 输入既不被后续 tof_input 覆盖、也不在文件结束时悬空。
      输出先写临时文件，校验后原子替换。
"""

import bisect
import hashlib
import json
import math
import os
import sys

HOME = (-1.1923819999999998, -1.032375)
ERROR_EPS_M = 1e-6


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_truth(run):
    rows = []
    with open(os.path.join(run, "truth_evaluation_only.jsonl"), encoding="utf-8") as fh:
        for line in fh:
            record = json.loads(line)
            if record["vehicle"] == 0:
                rows.append(record)
    rows.sort(key=lambda record: record["sim_time_us"])
    return rows, [record["sim_time_us"] for record in rows]


def load_pairs(run):
    """按原始行顺序把 tof_input 与其后紧跟的 tof fusion 记录配对，并记录未配对、覆盖与悬空情况。"""
    pairs, unpaired, overwritten = [], [], []
    dangling = None
    pending = None
    path = os.path.join(run, "companion_0.jsonl")
    with open(path, encoding="utf-8") as fh:
        for lineno, line in enumerate(fh, 1):
            if not line.strip():
                continue
            record = json.loads(line)
            kind = record.get("kind")
            if kind == "tof_input":
                if pending is not None:
                    overwritten.append({"input_line": pending[0],
                                        "replaced_by_line": lineno,
                                        "sim_time_us": pending[1]["sim_time_us"]})
                pending = (lineno, record)
            elif kind == "fusion" and record.get("sensor_kind") == "tof":
                if pending is None:
                    unpaired.append({"line": lineno, "sim_time_us": record["sim_time_us"],
                                     "reason": record.get("reason")})
                else:
                    pairs.append({"input_line": pending[0], "fusion_line": lineno,
                                  "input": pending[1], "fusion": record})
                    pending = None
    if pending is not None:
        dangling = {"input_line": pending[0], "sim_time_us": pending[1]["sim_time_us"]}
    return pairs, unpaired, overwritten, dangling


def check_pairing(pairs, unpaired, overwritten, dangling=None):
    """核对配对前提。任一条不成立即抛 AssertionError，不做静默修正。"""
    problems = []
    if overwritten:
        problems.append("pending tof_input 被后续 tof_input 覆盖 %d 次，前几条 %s"
                        % (len(overwritten), overwritten[:5]))
    if dangling:
        problems.append("文件结束时仍有未配对的 pending tof_input: %s" % (dangling,))
    input_lines = [pair["input_line"] for pair in pairs]
    fusion_lines = [pair["fusion_line"] for pair in pairs]
    if len(set(input_lines)) != len(input_lines):
        problems.append("input_line 重复 %d 条" % (len(input_lines) - len(set(input_lines))))
    if len(set(fusion_lines)) != len(fusion_lines):
        problems.append("fusion_line 重复 %d 条" % (len(fusion_lines) - len(set(fusion_lines))))
    if set(input_lines) & set(fusion_lines):
        problems.append("同一行既作 input 又作 fusion: %s" % sorted(set(input_lines) & set(fusion_lines))[:5])
    exposure_mismatch, acceptance_mismatch, stamp_mismatch, missing_stamp = [], [], [], []
    for pair in pairs:
        source, fusion = pair["input"], pair["fusion"]
        if source["sim_time_us"] != fusion["sim_time_us"]:
            exposure_mismatch.append([pair["input_line"], pair["fusion_line"],
                                      source["sim_time_us"], fusion["sim_time_us"]])
        if (bool(source.get("accepted")) != bool(fusion.get("accepted"))
                or source.get("reason") != fusion.get("reason")):
            acceptance_mismatch.append([pair["input_line"], pair["fusion_line"]])
        before = source.get("estimate_before") or {}
        after = source.get("estimate_after") or {}
        if not before.get("sim_time_us") or not after.get("sim_time_us"):
            missing_stamp.append([pair["input_line"]])
        elif before["sim_time_us"] != after["sim_time_us"]:
            stamp_mismatch.append([pair["input_line"], before["sim_time_us"], after["sim_time_us"]])
    if exposure_mismatch:
        problems.append("tof_input 与 fusion 曝光时刻不一致 %d 条，前几条 %s"
                        % (len(exposure_mismatch), exposure_mismatch[:5]))
    if acceptance_mismatch:
        problems.append("accepted/reason 不一致 %d 条，前几条 %s"
                        % (len(acceptance_mismatch), acceptance_mismatch[:5]))
    if missing_stamp:
        problems.append("estimate_before/after 缺少状态时刻 %d 条，前几条 %s"
                        % (len(missing_stamp), missing_stamp[:5]))
    if stamp_mismatch:
        problems.append("estimate_before/after 状态时刻不一致 %d 条，前几条 %s"
                        % (len(stamp_mismatch), stamp_mismatch[:5]))
    assert not problems, "配对前提不成立:\n" + "\n".join(problems)
    return {
        "same_exposure": {"checked": len(pairs), "violations": 0},
        "accepted_reason_match": {"checked": len(pairs), "violations": 0},
        "state_stamp_match": {"checked": len(pairs), "violations": 0},
        "row_uniqueness": {"input_lines_unique": True, "fusion_lines_unique": True,
                           "input_fusion_overlap": 0},
        "pending_not_overwritten": {"overwritten": 0, "dangling_at_eof": 0},
    }


def interpolate_truth(truth, times, stamp):
    """在相邻两个真值样本间线性插值。落在采样区间外返回 (None, None)，不外推、不夹取。"""
    index = bisect.bisect_left(times, stamp)
    if index <= 0 or index >= len(truth):
        return None, None
    left, right = truth[index - 1], truth[index]
    span = right["sim_time_us"] - left["sim_time_us"]
    fraction = 0.0 if span <= 0 else (stamp - left["sim_time_us"]) / span
    return ({axis: left[axis] + fraction * (right[axis] - left[axis])
             for axis in ("x_m", "y_m", "z_m")}, fraction)


def describe(pair, truth, times):
    source = pair["input"]
    fusion = pair["fusion"]
    before = source.get("estimate_before") or {}
    after = source.get("estimate_after") or {}
    fusion_time = before.get("sim_time_us")
    truth_at, fraction = interpolate_truth(truth, times, fusion_time) if fusion_time else (None, None)
    row = {
        "input_line": pair["input_line"],
        "fusion_line": pair["fusion_line"],
        "sensor": source.get("sensor"),
        "exposure_sim_time_us": source["sim_time_us"],
        "exposure_s": source["sim_time_us"] / 1e6,
        "fusion_state_time_us": fusion_time,
        "fusion_state_s": (fusion_time / 1e6) if fusion_time else None,
        "accepted": fusion.get("accepted"),
        "reason": fusion.get("reason"),
        "input_accepted": source.get("accepted"),
        "input_reason": source.get("reason"),
        "inliers": fusion.get("inliers"),
        "residual_rms_m": fusion.get("residual_rms_m"),
        "fit_translation_m": fusion.get("fit_translation_m"),
        "fit_dx_m": fusion.get("fit_dx_m"),
        "fit_dy_m": fusion.get("fit_dy_m"),
        "fit_yaw_rad": fusion.get("fit_yaw_rad"),
        "support_initial": fusion.get("support_initial"),
        "support_retained": fusion.get("support_retained"),
        "mode_before": before.get("localization_mode"),
        "mode_after": after.get("localization_mode"),
        "truth_covered": truth_at is not None,
        "truth_interp_fraction": fraction,
        "truth_at_fusion_m": truth_at,
    }
    if truth_at and before.get("pose_m_rad") and after.get("pose_m_rad"):
        bx, by = before["pose_m_rad"][0], before["pose_m_rad"][1]
        ax, ay = after["pose_m_rad"][0], after["pose_m_rad"][1]
        row["xy_error_before_m"] = math.hypot(bx - truth_at["x_m"], by - truth_at["y_m"])
        row["xy_error_after_m"] = math.hypot(ax - truth_at["x_m"], ay - truth_at["y_m"])
        row["xy_error_delta_m"] = row["xy_error_after_m"] - row["xy_error_before_m"]
        row["estimate_jump_xy_m"] = math.hypot(ax - bx, ay - by)
    return row


def main():
    run = sys.argv[1]
    here = os.path.dirname(os.path.abspath(__file__))
    truth, times = load_truth(run)
    pairs, unpaired, overwritten, dangling = load_pairs(run)
    invariants = check_pairing(pairs, unpaired, overwritten, dangling)
    rows = [describe(pair, truth, times) for pair in pairs]
    covered = [row for row in rows if row["truth_covered"]]
    uncovered = [row for row in rows if not row["truth_covered"]]
    outside = [row for row in covered
               if not (0.0 <= row["truth_interp_fraction"] <= 1.0)]
    assert not outside, ("真值插值比例超出相邻样本区间 %d 条，前几条 %s"
                         % (len(outside), [row["input_line"] for row in outside][:5]))
    invariants["truth_interpolation"] = {
        "truth_vehicle0_samples": len(truth),
        "truth_time_range_us": [times[0], times[-1]] if times else None,
        "evaluated_rows": len(rows),
        "covered": len(covered),
        "uncovered_out_of_range": len(uncovered),
        "uncovered_lines": [row["input_line"] for row in uncovered][:20],
        "clamped_fractions": 0,
        "uncovered_note": "区间外的行跳过误差统计并计数，不外推、不夹取。",
    }
    rejected = [row for row in rows if row["reason"] == "terrain_support_retention_gate"]
    accepted = [row for row in rows if row["accepted"]]
    worse = [row for row in accepted if row.get("xy_error_delta_m", 0.0) > ERROR_EPS_M]
    first_worse = worse[0] if worse else None
    mismatches = [row for row in rows
                  if bool(row["accepted"]) != bool(row["input_accepted"])
                  or row["reason"] != row["input_reason"]]

    summary = {
        "run": os.path.basename(run),
        "sources": {
            "companion_0.jsonl": sha256(os.path.join(run, "companion_0.jsonl")),
            "truth_evaluation_only.jsonl": sha256(os.path.join(run, "truth_evaluation_only.jsonl")),
        },
        "pairing": {
            "rule": "tof_input 行与其后紧跟的同曝光 tof fusion 行配对，保留原始行号",
            "paired": len(pairs),
            "unpaired_tof_fusion_without_input": len(unpaired),
            "unpaired_lines": [row["line"] for row in unpaired][:20],
        },
        "invariants": invariants,
        "recording_window_s": [min(row["exposure_s"] for row in rows),
                               max(row["exposure_s"] for row in rows)] if rows else None,
        "terrain_fusion_frames_in_window": len(rows),
        "accepted_in_window": len(accepted),
        "pairing_mismatches": [{"input_line": row["input_line"], "fusion_line": row["fusion_line"],
                                "fusion": [row["accepted"], row["reason"]],
                                "input": [row["input_accepted"], row["input_reason"]]}
                               for row in mismatches],
        "retention_rejections_in_window": len(rejected),
        "retention_rejection_rows": rejected,
        "error_increasing_accepted_count": len(worse),
        "first_error_increasing_accepted": first_worse,
        "error_increasing_accepted_rows": worse,
        "notes": [
            "fusion_state_time_us 取自 estimate_before.sim_time_us，是更新施加时刻；fusion 记录的"
            " sim_time_us 是曝光时刻。",
            "真值以约 31 Hz 单条连续轨迹采样，融合时刻的值由相邻样本插值得到，是交叉核对而非独立重复。",
            "记录门控为 mission_phase in {LAND_ALL, COMPLETE}，因此配对行即降落窗口内的帧。",
        ],
    }

    print("run=%s paired=%d unpaired=%d" % (summary["run"], len(pairs), len(unpaired)))
    print("recording window %.3f .. %.3f s, terrain fusion frames=%d accepted=%d"
          % (summary["recording_window_s"][0], summary["recording_window_s"][1], len(rows), len(accepted)))
    print("invariants: exposure/reason/stamp violations 0, rows unique, "
          "pending overwritten 0, pending dangling at eof 0")
    print("truth interpolation: covered=%d uncovered_out_of_range=%d clamped=0 (truth range %.3f .. %.3f s)"
          % (len(covered), len(uncovered), times[0] / 1e6, times[-1] / 1e6))
    print("retention rejections in window=%d" % len(rejected))
    print("pairing mismatches (input accepted/reason vs fusion)=%d" % len(mismatches))
    for row in rejected:
        print("  %8.3f s sensor=%d support=%s/%s inliers=%s rms=%.4f dx=%+.4f dy=%+.4f yaw=%+.4f "
              "mode %s->%s lines %d/%d"
              % (row["fusion_state_s"], row["sensor"], row["support_retained"], row["support_initial"],
                 row["inliers"], row["residual_rms_m"], row["fit_dx_m"], row["fit_dy_m"],
                 row["fit_yaw_rad"], row["mode_before"], row["mode_after"],
                 row["input_line"], row["fusion_line"]))
    print("error-increasing accepted corrections=%d" % len(worse))
    for row in worse[:12]:
        print("  fusion %8.3f s (exposure %8.3f s) sensor=%d support=%s/%s inliers=%s rms=%.4f "
              "|d|=%.4f err %.4f -> %.4f (%+.4f) mode %s->%s"
              % (row["fusion_state_s"], row["exposure_s"], row["sensor"], row["support_retained"],
                 row["support_initial"], row["inliers"], row["residual_rms_m"],
                 row["fit_translation_m"], row["xy_error_before_m"], row["xy_error_after_m"],
                 row["xy_error_delta_m"], row["mode_before"], row["mode_after"]))

    target = os.path.join(here, "guard-analysis-20261025.json")
    temporary = target + ".tmp"
    with open(temporary, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    with open(temporary, encoding="utf-8") as handle:
        json.load(handle)
    os.replace(temporary, target)
    print("wrote %s" % target)


if __name__ == "__main__":
    main()
