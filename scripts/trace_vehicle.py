"""@file trace_vehicle.py
@brief 打印某台机在指定时间窗内的位置、指令速度与阶段，用于看清俯冲实际怎么飞的。

用法：python scripts/trace_vehicle.py <run 目录> <机号> <起秒> <止秒> [采样间隔秒]
"""

import json
import sys
from pathlib import Path


def main():
    run = Path(sys.argv[1])
    vehicle = int(sys.argv[2])
    begin, end = float(sys.argv[3]), float(sys.argv[4])
    step = float(sys.argv[5]) if len(sys.argv) > 5 else 0.25
    path = run / f"companion_{vehicle}.jsonl"
    if not path.exists():
        print(f"没有 {path.name}")
        return
    rows = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            try:
                item = json.loads(line)
            except ValueError:
                continue
            stamp = item.get("sim_time_us", 0) / 1e6
            if stamp < begin or stamp > end:
                continue
            kind = item.get("kind")
            if kind == "estimate":
                rows.append((stamp, "estimate", item))
            elif kind == "control_intention":
                rows.append((stamp, "intention", item))
            elif kind == "impact_candidate":
                rows.append((stamp, "impact", item))
    rows.sort(key=lambda row: row[0])
    print(f"机 {vehicle}  t={begin}..{end}")
    last = -1e9
    for stamp, kind, item in rows:
        if kind == "impact":
            extra = {k: v for k, v in item.items()
                     if k not in ("kind", "source", "vehicle", "sim_time_us")}
            print(f"    t={stamp:7.2f} 撞击候选 {json.dumps(extra, ensure_ascii=False)}")
            continue
        if stamp - last < step:
            continue
        last = stamp
        if kind == "estimate":
            print(f"    t={stamp:7.2f} 位置 ({item.get('x_m',0):+7.3f},{item.get('y_m',0):+7.3f},"
                  f"{item.get('z_m',0):+6.3f}) 速度 ({item.get('vx_mps',0):+5.2f},"
                  f"{item.get('vy_mps',0):+5.2f},{item.get('vz_mps',0):+5.2f})")
        else:
            print(f"    t={stamp:7.2f} 指令 模式={item.get('mode','?'):10s} "
                  f"机体系速度 ({item.get('vx_flu_mps',0):+5.2f},"
                  f"{item.get('vy_flu_mps',0):+5.2f},"
                  f"{item.get('vz_flu_mps',0):+5.2f}) "
                  f"偏航率 {item.get('yaw_rate_ref_rad_s',0):+5.2f}")


if __name__ == "__main__":
    main()
