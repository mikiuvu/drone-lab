"""@file diagnose_run.py
@brief 汇总一次运行的阶段时间线、俯冲尝试、压力命中与归位误差，用于排查现场异常。

用法：python scripts/diagnose_run.py [run 目录]
"""

import json
import sys
from pathlib import Path

RUNS = Path("simulation/runtime")


def events(path, kind=None):
    """按时刻升序返回事件；kind 为 None 时返回全部。"""
    out = []
    if not path.exists():
        return out
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            try:
                item = json.loads(line)
            except ValueError:
                continue
            if kind is None or item.get("kind") == kind:
                out.append(item)
    out.sort(key=lambda item: item.get("sim_time_us", 0))
    return out


def main():
    if len(sys.argv) > 1:
        run = Path(sys.argv[1])
    else:
        run = max((p for p in RUNS.glob("run_*") if p.is_dir()), key=lambda p: p.name)
    print(f"run {run.name}")

    print("=== 任务阶段（只打变化）")
    last = None
    for item in events(run / "team_mission.jsonl"):
        stamp = item.get("sim_time_us", 0) / 1e6
        key = (item.get("phase"), item.get("active_vehicle", -1), tuple(item.get("skipped") or ()))
        if key == last:
            continue
        last = key
        print(f"    t={stamp:7.2f}  {str(key[0]):14s} 活动机={key[1]:2d} 跳过={list(key[2])}")

    print("=== 各机俯冲与命中")
    for vehicle in (0, 1, 2, 3):
        path = run / f"companion_{vehicle}.jsonl"
        if not path.exists():
            continue
        print(f"--- 机 {vehicle}")
        for item in events(path):
            kind = item.get("kind")
            stamp = item.get("sim_time_us", 0) / 1e6
            if kind == "dive_aim":
                print(f"    t={stamp:7.2f} 落点 {item.get('aim_source'):16s} "
                      f"y={item.get('aim_y_m'):+.3f} 置信 {item.get('predicted_confidence',0):.2f} "
                      f"提交={item.get('committed')}")
            elif kind in ("weak_impact", "dive_miss", "impact", "contact_final",
                          "unrecoverable", "command_request", "command_ack"):
                extra = {k: v for k, v in item.items()
                         if k not in ("kind", "source", "vehicle", "sim_time_us")}
                print(f"    t={stamp:7.2f} {kind:16s} {json.dumps(extra, ensure_ascii=False)}")

    print("=== 真值侧压力事件")
    contacts = events(run / "truth_evaluation_only_contacts.jsonl", "armor_pressure")
    for item in contacts:
        print(f"    t={item.get('sim_time_us',0)/1e6:7.2f} "
              f"{json.dumps({k: v for k, v in item.items() if k not in ('kind','source')}, ensure_ascii=False)}")

    # 落地检测一旦触发，飞控按「已着陆」处理、指令速度归零，之后所有俯冲指令都是空转。
    # 因此这一跳变是判断「是不是撞上基地趴窝了」的关键。
    print("=== 真值侧 landed 跳变")
    state = {}
    for line in (run / "truth_evaluation_only.jsonl").open(encoding="utf-8"):
        try:
            item = json.loads(line)
        except ValueError:
            continue
        vehicle = item.get("vehicle")
        stamp = item.get("sim_time_us", 0) / 1e6
        landed = bool(item.get("landed"))
        if vehicle not in state:
            state[vehicle] = landed
            continue
        if landed != state[vehicle]:
            state[vehicle] = landed
            print(f"    t={stamp:7.2f} 机 {vehicle} landed -> {str(landed):5s} "
                  f"({item.get('x_m',0):+7.3f},{item.get('y_m',0):+7.3f},"
                  f"{item.get('z_m',0):+6.3f})")


if __name__ == "__main__":
    main()
