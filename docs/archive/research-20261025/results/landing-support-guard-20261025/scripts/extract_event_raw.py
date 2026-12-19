"""@file extract_event_raw.py
@brief 抽取 110.609 s 关键事件的有界原始字节：0 号 tof_input、其后同曝光的 tof fusion，
       以及真值中夹住该融合状态时刻的相邻两条车辆 0 样本。
@note 输出保持原始字节，不做换行归一化；重算误差与 guard-analysis-20261025.json 中同一
      input_line 的行逐项比对，不一致即断言失败。
"""

import hashlib
import json
import os
import sys

STATE_TIME_US = 110609000
EXPOSURE_TIME_US = 110551000
SENSOR = 0
EXPECTED_INPUT_LINE = 69908
EXPECTED_FUSION_LINE = 69909
EXPECTED_TRUTH_LEFT_US = 110595000
EXPECTED_TRUTH_RIGHT_US = 110618000
ERROR_TOLERANCE_M = 1e-9


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def read_lines(path):
    """返回 [(lineno, offset, raw_bytes)]，保留原始行尾。"""
    rows = []
    offset = 0
    with open(path, "rb") as handle:
        for lineno, raw in enumerate(handle, 1):
            rows.append((lineno, offset, raw))
            offset += len(raw)
    return rows, offset


def locate_pair(companion_lines):
    pending = None
    for lineno, _offset, raw in companion_lines:
        if not raw.strip():
            continue
        record = json.loads(raw.decode("utf-8"))
        kind = record.get("kind")
        if kind == "tof_input":
            pending = (lineno, record)
        elif kind == "fusion" and record.get("sensor_kind") == "tof" and pending is not None:
            source = pending[1]
            state = (source.get("estimate_before") or {}).get("sim_time_us")
            if (state == STATE_TIME_US and source.get("sim_time_us") == EXPOSURE_TIME_US
                    and source.get("sensor") == SENSOR):
                return pending[0], lineno, source, record
            pending = None
    raise AssertionError("未找到 state=%d us exposure=%d us sensor=%d 的配对"
                         % (STATE_TIME_US, EXPOSURE_TIME_US, SENSOR))


def locate_truth_bracket(truth_lines):
    previous = None
    for lineno, offset, raw in truth_lines:
        record = json.loads(raw.decode("utf-8"))
        if record.get("vehicle") != 0:
            continue
        entry = (lineno, offset, raw, record)
        if previous is not None and previous[3]["sim_time_us"] <= STATE_TIME_US <= record["sim_time_us"]:
            return previous, entry
        previous = entry
    raise AssertionError("未找到夹住 state=%d us 的相邻车辆 0 真值样本" % STATE_TIME_US)


def segment(entry):
    lineno, offset, raw, record = entry
    return {
        "line": lineno,
        "offset": offset,
        "bytes": len(raw),
        "sha256": sha256_bytes(raw),
        "terminator": "crlf" if raw.endswith(b"\r\n") else "lf",
        "record": record,
    }


def main():
    run = sys.argv[1]
    out_dir = sys.argv[2]
    analysis_path = sys.argv[3]
    companion = os.path.join(run, "companion_0.jsonl")
    truth = os.path.join(run, "truth_evaluation_only.jsonl")
    companion_lines, companion_bytes = read_lines(companion)
    truth_lines, truth_bytes = read_lines(truth)

    input_line, fusion_line, source, fusion = locate_pair(companion_lines)
    assert input_line == EXPECTED_INPUT_LINE and fusion_line == EXPECTED_FUSION_LINE, (
        "配对行号与预期不符: %d/%d" % (input_line, fusion_line))
    left, right = locate_truth_bracket(truth_lines)
    assert left[3]["sim_time_us"] == EXPECTED_TRUTH_LEFT_US, "左侧真值样本时刻不符: %d" % left[3]["sim_time_us"]
    assert right[3]["sim_time_us"] == EXPECTED_TRUTH_RIGHT_US, "右侧真值样本时刻不符: %d" % right[3]["sim_time_us"]

    before = source.get("estimate_before") or {}
    after = source.get("estimate_after") or {}
    assert before.get("sim_time_us") == STATE_TIME_US == after.get("sim_time_us"), (
        "estimate_before/after 状态时刻与事件不符")
    span = right[3]["sim_time_us"] - left[3]["sim_time_us"]
    fraction = (STATE_TIME_US - left[3]["sim_time_us"]) / span
    truth_at = {axis: left[3][axis] + fraction * (right[3][axis] - left[3][axis])
                for axis in ("x_m", "y_m", "z_m")}
    bx, by = before["pose_m_rad"][0], before["pose_m_rad"][1]
    ax, ay = after["pose_m_rad"][0], after["pose_m_rad"][1]
    error_before = ((bx - truth_at["x_m"]) ** 2 + (by - truth_at["y_m"]) ** 2) ** 0.5
    error_after = ((ax - truth_at["x_m"]) ** 2 + (ay - truth_at["y_m"]) ** 2) ** 0.5

    with open(analysis_path, encoding="utf-8") as handle:
        analysis = json.load(handle)
    rows = [row for row in analysis["error_increasing_accepted_rows"]
            if row["input_line"] == input_line]
    assert len(rows) == 1, "guard-analysis-20261025.json 中 input_line=%d 的行数不是 1" % input_line
    row = rows[0]
    for key, value in (("xy_error_before_m", error_before), ("xy_error_after_m", error_after)):
        assert abs(row[key] - value) <= ERROR_TOLERANCE_M, (
            "%s 与 guard-analysis-20261025.json 不一致: %.12f vs %.12f" % (key, value, row[key]))
    assert row["support_initial"] == fusion["support_initial"] == 12, "support_initial 不是 12"
    assert row["support_retained"] == fusion["support_retained"] == 10, "support_retained 不是 10"
    assert fusion.get("accepted") is True, "fusion 记录不是 accepted"

    raw_pair = companion_lines[input_line - 1][2] + companion_lines[fusion_line - 1][2]
    raw_truth = left[2] + right[2]
    os.makedirs(out_dir, exist_ok=True)
    pair_path = os.path.join(out_dir, "tof-input-%d.fusion-%d.jsonl" % (input_line, fusion_line))
    truth_path = os.path.join(out_dir, "truth-vehicle0-%d-%d.jsonl" % (left[0], right[0]))
    with open(pair_path, "wb") as handle:
        handle.write(raw_pair)
    with open(truth_path, "wb") as handle:
        handle.write(raw_truth)

    summary = {
        "run": os.path.basename(run),
        "event": "0 号 ToF 地形更新，融合状态时刻 110.609 s，曝光 110.551 s，accepted",
        "selection": {
            "rule": "estimate_before.sim_time_us=110609000 且 sim_time_us=110551000 且 sensor=0",
            "companion_input_line": input_line,
            "companion_fusion_line": fusion_line,
            "truth_filter": "vehicle == 0，取夹住融合状态时刻的相邻两条样本",
            "truth_left_line": left[0],
            "truth_right_line": right[0],
        },
        "sources": {
            "companion_0.jsonl": {
                "authoritative_path": "simulation/runtime/%s/companion_0.jsonl" % os.path.basename(run),
                "analyzed_copy": companion, "bytes": companion_bytes,
                "sha256": sha256_bytes(open(companion, "rb").read())},
            "truth_evaluation_only.jsonl": {
                "authoritative_path": "simulation/runtime/%s/truth_evaluation_only.jsonl" % os.path.basename(run),
                "analyzed_copy": truth, "bytes": truth_bytes,
                "sha256": sha256_bytes(open(truth, "rb").read())},
        },
        "raw_segments": {
            "tof_input": segment((input_line, companion_lines[input_line - 1][1],
                                  companion_lines[input_line - 1][2], source)),
            "fusion": segment((fusion_line, companion_lines[fusion_line - 1][1],
                               companion_lines[fusion_line - 1][2], fusion)),
            "truth_left": segment(left),
            "truth_right": segment(right),
        },
        "recomputed": {
            "fusion_state_time_us": STATE_TIME_US,
            "fusion_state_s": STATE_TIME_US / 1e6,
            "exposure_sim_time_us": EXPOSURE_TIME_US,
            "exposure_s": EXPOSURE_TIME_US / 1e6,
            "truth_interp_fraction": fraction,
            "truth_at_fusion_m": truth_at,
            "pose_before_xy_m": [bx, by],
            "pose_after_xy_m": [ax, ay],
            "xy_error_before_m": error_before,
            "xy_error_after_m": error_after,
            "xy_error_delta_m": error_after - error_before,
            "mode_before": before.get("localization_mode"),
            "mode_after": after.get("localization_mode"),
            "support_initial": fusion["support_initial"],
            "support_retained": fusion["support_retained"],
            "retained_ratio": fusion["support_retained"] / fusion["support_initial"],
        },
        "cross_check": {
            "reference": "guard-analysis-20261025.json",
            "input_line": input_line,
            "tolerance_m": ERROR_TOLERANCE_M,
            "xy_error_before_m": row["xy_error_before_m"],
            "xy_error_after_m": row["xy_error_after_m"],
            "result": "match",
        },
        "bounded_raw": {
            "tof_input_fusion": {"path": os.path.basename(pair_path), "bytes": len(raw_pair),
                                 "sha256": sha256_bytes(raw_pair)},
            "truth_bracket": {"path": os.path.basename(truth_path), "bytes": len(raw_truth),
                              "sha256": sha256_bytes(raw_truth)},
        },
    }
    target = os.path.join(out_dir, "event-110609-recompute.json")
    temporary = target + ".tmp"
    with open(temporary, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    with open(temporary, encoding="utf-8") as handle:
        json.load(handle)
    os.replace(temporary, target)
    print("input_line=%d fusion_line=%d truth_lines=%d/%d fraction=%.12f"
          % (input_line, fusion_line, left[0], right[0], fraction))
    print("before=%.12f after=%.12f delta=%+.12f support=%d/%d mode %s->%s"
          % (error_before, error_after, error_after - error_before, fusion["support_retained"],
             fusion["support_initial"], before.get("localization_mode"), after.get("localization_mode")))
    print("wrote %s" % target)


if __name__ == "__main__":
    main()
