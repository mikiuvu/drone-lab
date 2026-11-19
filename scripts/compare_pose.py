"""@file compare_pose.py
@brief 把某台机的估计位置与真值位置并排打印，用来判断「真的卡住了」还是「估计器跑飞了」。

用法：python scripts/compare_pose.py <run 目录> <机号> <起秒> <止秒> [采样间隔秒]
"""

import json
import sys
from pathlib import Path


def load(run, vehicle, kinds):
    rows = {}
    for name in kinds:
        path = run / name
        if not path.exists():
            continue
        with path.open(encoding="utf-8") as handle:
            for line in handle:
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                if item.get("vehicle") != vehicle:
                    continue
                stamp = item.get("sim_time_us", 0) / 1e6
                rows.setdefault(name, []).append((stamp, item))
    for series in rows.values():
        series.sort(key=lambda row: row[0])
    return rows


def at(series, stamp):
    """取不晚于 stamp 的最近一条。"""
    found = None
    for item_stamp, item in series:
        if item_stamp > stamp:
            break
        found = item
    return found


def main():
    run = Path(sys.argv[1])
    vehicle = int(sys.argv[2])
    begin, end = float(sys.argv[3]), float(sys.argv[4])
    step = float(sys.argv[5]) if len(sys.argv) > 5 else 0.5
    rows = load(run, vehicle, ["companion_%d.jsonl" % vehicle, "truth_evaluation_only.jsonl"])
    estimated = [(s, i) for s, i in rows.get("companion_%d.jsonl" % vehicle, [])
                 if i.get("kind") == "estimate"]
    truth = rows.get("truth_evaluation_only.jsonl", [])
    print(f"机 {vehicle}  t={begin}..{end}")
    print("     时刻     估计位置                    真值位置                    误差")
    stamp = begin
    while stamp <= end:
        estimate = at(estimated, stamp)
        actual = at(truth, stamp)
        if estimate and actual:
            dx = estimate.get("x_m", 0) - actual.get("x_m", 0)
            dy = estimate.get("y_m", 0) - actual.get("y_m", 0)
            dz = estimate.get("z_m", 0) - actual.get("z_m", 0)
            print(f"  {stamp:7.2f}  ({estimate.get('x_m',0):+7.3f},{estimate.get('y_m',0):+7.3f},"
                  f"{estimate.get('z_m',0):+6.3f})  "
                  f"({actual.get('x_m',0):+7.3f},{actual.get('y_m',0):+7.3f},"
                  f"{actual.get('z_m',0):+6.3f})  "
                  f"({dx:+5.2f},{dy:+5.2f},{dz:+5.2f})  "
                  f"{'已着陆' if actual.get('landed') else ''}")
        stamp += step


if __name__ == "__main__":
    main()
