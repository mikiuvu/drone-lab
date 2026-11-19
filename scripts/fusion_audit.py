"""@file fusion_audit.py
@brief 按时间窗统计某台机各传感器的融合接受/拒绝情况，用来定位「估计器被什么带偏了」。

用法：python scripts/fusion_audit.py <run 目录> <机号> <起秒> <止秒> [分桶秒数]
"""

import collections
import json
import sys
from pathlib import Path


def main():
    run = Path(sys.argv[1])
    vehicle = int(sys.argv[2])
    begin, end = float(sys.argv[3]), float(sys.argv[4])
    bucket = float(sys.argv[5]) if len(sys.argv) > 5 else 2.0
    path = run / f"companion_{vehicle}.jsonl"
    if not path.exists():
        print(f"没有 {path.name}")
        return
    counts = collections.defaultdict(collections.Counter)
    reasons = collections.defaultdict(collections.Counter)
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            try:
                item = json.loads(line)
            except ValueError:
                continue
            if item.get("kind") != "fusion":
                continue
            stamp = item.get("sim_time_us", 0) / 1e6
            if stamp < begin or stamp > end:
                continue
            slot = int((stamp - begin) / bucket)
            kind = item.get("sensor_kind", "?")
            if item.get("accepted"):
                counts[slot][kind + ":收"] += 1
            elif item.get("gated"):
                counts[slot][kind + ":门限"] += 1
                reasons[slot][f"{kind}:门限:{item.get('reason','')}"] += 1
            elif item.get("stale"):
                counts[slot][kind + ":过期"] += 1
                reasons[slot][f"{kind}:过期:{item.get('reason','')}"] += 1
            elif item.get("degenerate"):
                counts[slot][kind + ":退化"] += 1
                reasons[slot][f"{kind}:退化:{item.get('reason','')}"] += 1
            else:
                counts[slot][kind + ":拒"] += 1
                reasons[slot][f"{kind}:{item.get('reason','')}"] += 1
    print(f"机 {vehicle}  t={begin}..{end}，每桶 {bucket} s")
    for slot in sorted(counts):
        stamp = begin + slot * bucket
        items = "  ".join(f"{k}={v}" for k, v in sorted(counts[slot].items()))
        print(f"  t={stamp:6.1f}  {items}")
        if reasons[slot]:
            print(f"          拒绝原因: {dict(reasons[slot])}")


if __name__ == "__main__":
    main()
