"""@file vision_gate_stats.py
@brief 统计 companion 日志里的 visual_gate 事件，判断视觉就绪判据被哪一项否决。

`visual_gate` 由 runner 在视觉闭环每次迭代时发出，把像素闭环（`detectArmorStrips`）
与 PnP（`detectRmArmor`）两条路各自的判决分开记录。撞击阶段卡住时用它区分三种成因：
检测失败、测距失败，还是就绪判据本身太严。

用法：
    python scripts/vision_gate_stats.py <run 目录> [起始秒] [结束秒]
"""

import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

FLAGS = (
    "pixel_detected",
    "pixel_clipped",
    "pixel_range_valid",
    "pixel_ready",
    "pnp_valid",
    "pnp_measured",
    "visual_ready",
)
NUMERIC = (
    "pixel_ang",
    "pixel_vert",
    "pixel_range_m",
    "pixel_age_s",
    "pnp_age_s",
    "rel_y_m",
)


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    run = Path(sys.argv[1])
    start = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    end = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
    start_us, end_us = int(start * 1e6), int(end * 1e6)

    for path in sorted(run.glob("companion_*.jsonl")):
        vehicle = path.stem.split("_")[1]
        counts: Counter[str] = Counter()
        values: defaultdict[str, list[float]] = defaultdict(list)
        total = 0
        with path.open(encoding="utf-8") as handle:
            for line in handle:
                if not line.strip():
                    continue
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                if item.get("kind") != "visual_gate":
                    continue
                stamp = item.get("sim_time_us", 0)
                if not start_us <= stamp <= end_us:
                    continue
                total += 1
                for flag in FLAGS:
                    if item.get(flag):
                        counts[flag] += 1
                for key in NUMERIC:
                    value = item.get(key)
                    if isinstance(value, (int, float)):
                        values[key].append(float(value))
        if not total:
            continue
        print(f"\n== 机 {vehicle}  visual_gate 共 {total} 条 ==")
        for flag in FLAGS:
            print(f"  {flag:20s} {counts[flag]:6d}  {counts[flag] / total * 100:5.1f}%")
        for key in NUMERIC:
            series = sorted(values[key])
            if not series:
                continue
            mid = series[len(series) // 2]
            print(f"  {key:20s} p50 {mid:+.4f}  min {series[0]:+.4f}  max {series[-1]:+.4f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
