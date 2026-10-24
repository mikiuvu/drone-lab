"""逐条比较两份回放 trace 的核心字段。

只从两份 trace 中同时去掉本次新增的 3 个输入字段 imu_yaw / imu_acc / height_z，
其余字段（pose、vel、49 项 cov、全部有效性标志、mode、参考字段，以及每条
FusionReport 的全字段）逐条按规范化 JSON 比较，并核对必需字段是否都在。
"""
import json
import sys

NEW_INPUT_FIELDS = ("imu_yaw", "imu_acc", "height_z")
TICK_REQUIRED = ("pose", "vel", "cov", "mode", "xy_valid", "xy_structural_valid",
                 "initialized", "z_valid", "degenerate_geometry", "reference_seq")
TOF_REQUIRED = ("accepted", "stale", "gated", "degenerate", "inliers",
                "innovation_norm", "fit_rank", "fit_translation_m", "fit_yaw_rad",
                "bounded_recovery_requested", "recovery_gate", "reason")


def load(path):
    rows = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def core(record):
    return {key: value for key, value in record.items() if key not in NEW_INPUT_FIELDS}


def main():
    left = load(sys.argv[1])
    right = load(sys.argv[2])
    if len(left) != len(right):
        print(f"record count differs: {len(left)} vs {len(right)}")
        return 1
    differing = 0
    kinds = {}
    missing = 0
    cov_lengths = set()
    for index, (a, b) in enumerate(zip(left, right)):
        if a.get("kind") not in ("tick", "tof") or b.get("kind") not in ("tick", "tof"):
            print(f"line {index}: unknown record kind")
            return 1
        kinds[a.get("kind")] = kinds.get(a.get("kind"), 0) + 1
        required = TICK_REQUIRED if a.get("kind") == "tick" else TOF_REQUIRED
        for key in required:
            if key not in a:
                missing += 1
                print(f"line {index}: missing {key}")
        if a.get("kind") == "tick":
            cov_lengths.add(len(a.get("cov", [])))
        if json.dumps(core(a), sort_keys=True) != json.dumps(core(b), sort_keys=True):
            differing += 1
            if differing <= 3:
                print(f"line {index}: core fields differ")
    print(f"records={len(left)} kinds={kinds} cov_lengths={sorted(cov_lengths)}")
    print(f"missing_required={missing} core_differing={differing}")
    return 0 if differing == 0 and missing == 0 and cov_lengths == {49} else 1


if __name__ == "__main__":
    sys.exit(main())
