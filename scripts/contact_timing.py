"""@file contact_timing.py
@brief 统计一次仿真运行里撞击任务的时间去向，用于定位「识别装甲板并撞击」阶段的耗时。
@note 只读取运行目录中的日志，不启动仿真、不修改任何文件。
用法示例：
    python scripts/contact_timing.py simulation/runtime/run_20261005_175453
    python scripts/contact_timing.py <run> --vehicle 0 --trace
"""

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

EPS = 1e-9

# 控制指令归因：把每条 CONTACT 速度指令对应回产生它的代码分支。
STOP = "全停（跟随/整定/等待）"
LOST = "丢失后退 -0.15"
ZERO_FWD = "前向被清零（跟踪未达标）"
BACK = "拦截点在身后（后退）"
PUSH = "拦截推进"


def classify(item):
    """@brief 把一条 CONTACT 控制指令归因到产生它的分支。
    @param item control_intention 事件字典。
    @return 分支标签。
    @note 前向分量恒为 -0.15 且横向、垂向为零时，对应「跟踪失效后短时后退」分支；
    前向恰为零而仍有横移，对应「跟踪未达 measured 门限时清零前向」分支。
    """
    x = item.get("vx_flu_mps", 0.0)
    y = item.get("vy_flu_mps", 0.0)
    z = item.get("vz_flu_mps", 0.0)
    if abs(x) < EPS and abs(y) < EPS and abs(z) < EPS:
        return STOP
    if abs(x + 0.15) < 1e-6 and abs(y) < EPS and abs(z) < EPS:
        return LOST
    if abs(x) < EPS:
        return ZERO_FWD
    if x < 0.0:
        return BACK
    return PUSH


def read_phases(run):
    """@brief 读取协调器阶段日志，得到阶段序列与总时长。
    @param run 运行目录。
    @return (阶段列表, 末条记录时间 us)；阶段项为 (时间 us, 阶段名, 当前机号)。
    """
    phases, last = [], 0
    with (run / "team_mission.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            try:
                item = json.loads(line)
            except ValueError:
                continue
            last = max(last, item.get("sim_time_us", 0))
            phase = item.get("phase")
            if phase and (not phases or phases[-1][1] != phase):
                phases.append(
                    (item.get("sim_time_us", 0), phase, item.get("active_vehicle"))
                )
    return phases, last


def contact_windows(phases, last):
    """@brief 从阶段序列中取出每架机的 CONTACT 时间窗。
    @param phases read_phases 返回的阶段列表。
    @param last 末条记录时间 us。
    @return 机号到 (起始 us, 结束 us) 的字典。
    """
    windows = {}
    for index, (stamp, phase, active) in enumerate(phases):
        if phase != "CONTACT" or active is None or active < 0:
            continue
        end = phases[index + 1][0] if index + 1 < len(phases) else last
        windows[active] = (stamp, end)
    return windows


def scan(run, vehicle, begin, end):
    """@brief 扫描单机日志，统计指定窗口内的指令构成与视觉质量。
    @param run 运行目录。
    @param vehicle 机号。
    @param begin 窗口起点 us。
    @param end 窗口终点 us。
    @return 统计字典。
    """
    buckets = Counter()
    poses, ages, ranges = [], [], []
    detect = Counter()
    with (run / f"companion_{vehicle}.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            try:
                item = json.loads(line)
            except ValueError:
                continue
            stamp = item.get("sim_time_us", 0)
            if not begin <= stamp <= end:
                continue
            kind = item.get("kind")
            if kind == "control_intention" and item.get("mode") == "CONTACT":
                buckets[classify(item)] += 1
            elif kind == "visual_pose":
                poses.append(stamp / 1e6)
                ages.append(item.get("frame_age_ms", 0.0))
            elif kind == "vision":
                detect["total"] += 1
                if item.get("detected"):
                    detect["ok"] += 1
            elif kind == "impact_candidate":
                ranges.append(item.get("range_m", 0.0))
    gaps = [poses[i + 1] - poses[i] for i in range(len(poses) - 1)]
    return {
        "buckets": buckets,
        "ages": ages,
        "gaps": gaps,
        "detect": detect,
        "ranges": ranges,
    }


def percentile(values, ratio):
    """@return 已排序序列的分位值；空序列返回 0。"""
    if not values:
        return 0.0
    data = sorted(values)
    return data[min(len(data) - 1, int(len(data) * ratio))]


def target_point(run):
    """@brief 从运行目录的地图副本读取敌方装甲板目标点。
    @param run 运行目录。
    @return (x, y) 元组；读取失败返回 None。
    """
    config = run / "map.json"
    if not config.exists():
        return None
    try:
        mission = json.loads(config.read_text(encoding="utf-8"))["team_mission"]
        return (mission["target"]["x"], mission["target"]["y"])
    except (OSError, ValueError, KeyError):
        return None


def entry_distance(run, vehicle, begin, target):
    """@brief 求 CONTACT 开始时本机到目标点的距离。
    @param run 运行目录。
    @param vehicle 机号。
    @param begin 阶段起点 us。
    @param target 目标点 (x, y)；为 None 时返回 None。
    @return 距离，单位 m；窗口内没有估计时返回 None。
    @note 取起点后 0.2 s 内的首条估计，避免阶段切换瞬间没有新样本。
    """
    if target is None:
        return None
    limit = begin + int(0.2e6)
    with (run / f"companion_{vehicle}.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            try:
                item = json.loads(line)
            except ValueError:
                continue
            stamp = item.get("sim_time_us", 0)
            if stamp < begin:
                continue
            if stamp > limit:
                return None
            if item.get("kind") == "estimate" and item.get("vehicle") == vehicle:
                x, y = item.get("x_m", 0.0), item.get("y_m", 0.0)
                return ((x - target[0]) ** 2 + (y - target[1]) ** 2) ** 0.5
    return None


def main():
    """@brief 解析参数、打印阶段时序与每架机的撞击阶段构成。"""
    parser = argparse.ArgumentParser(description="撞击任务时间去向统计")
    parser.add_argument("run", type=Path, help="仿真运行目录")
    parser.add_argument("--vehicle", type=int, help="只分析指定机号")
    parser.add_argument("--trace", action="store_true", help="打印该机的位置轨迹")
    args = parser.parse_args()

    phases, last = read_phases(args.run)
    print(f"run: {args.run.name}  总时长 {last / 1e6:.2f} s\n")
    print("== 阶段时序 ==")
    for index, (stamp, phase, active) in enumerate(phases):
        end = phases[index + 1][0] if index + 1 < len(phases) else last
        print(
            f"{stamp / 1e6:9.2f} s  {phase:14s} active={active}  "
            f"历时 {(end - stamp) / 1e6:7.2f} s"
        )

    windows = contact_windows(phases, last)
    if args.vehicle is not None:
        windows = {k: v for k, v in windows.items() if k == args.vehicle}
    if not windows:
        print("\n没有 CONTACT 阶段记录。")
        return

    target = target_point(args.run)
    print(
        f"\n== CONTACT 阶段构成 ==\n"
        f"{'机':>3} {'进入距离 m':>10} {'时长 s':>7} {'推进':>6} {'后退':>6} "
        f"{'前向清零':>8} {'丢失':>6} {'全停':>6} {'PnP':>5} "
        f"{'帧龄p50':>8} {'帧龄p95':>8} {'检测率':>7}"
    )
    for vehicle, (begin, end) in sorted(windows.items()):
        data = scan(args.run, vehicle, begin, end)
        total = max(1, sum(data["buckets"].values()))
        detect = data["detect"]
        entry = entry_distance(args.run, vehicle, begin, target)
        entry_text = "         -" if entry is None else f"{entry:10.3f}"
        print(
            f"{vehicle:>3} {entry_text} {(end - begin) / 1e6:7.2f} "
            f"{100 * data['buckets'][PUSH] / total:5.0f}% "
            f"{100 * data['buckets'][BACK] / total:5.0f}% "
            f"{100 * data['buckets'][ZERO_FWD] / total:7.0f}% "
            f"{100 * data['buckets'][LOST] / total:5.0f}% "
            f"{100 * data['buckets'][STOP] / total:5.0f}% "
            f"{len(data['ages']):5d} "
            f"{percentile(data['ages'], 0.5):7.0f}ms "
            f"{percentile(data['ages'], 0.95):7.0f}ms "
            f"{100 * detect['ok'] / max(1, detect['total']):6.1f}%"
        )

    if args.trace and args.vehicle is not None:
        begin, end = windows[args.vehicle]
        print(f"\n== 机 {args.vehicle} 位置轨迹 ==")
        target = None
        config = args.run / "map.json"
        if config.exists():
            try:
                mission = json.loads(config.read_text(encoding="utf-8"))["team_mission"]
                target = (mission["target"]["x"], mission["target"]["y"])
            except (OSError, ValueError, KeyError):
                target = None
        print(f"{'时间 s':>8} {'x m':>9} {'y m':>9} {'到目标 m':>9}")
        last_print = -1.0
        with (args.run / f"companion_{args.vehicle}.jsonl").open(encoding="utf-8") as handle:
            for line in handle:
                if not line.strip():
                    continue
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                stamp = item.get("sim_time_us", 0)
                if not begin <= stamp <= end or item.get("kind") != "estimate":
                    continue
                if item.get("vehicle") != args.vehicle:
                    continue
                seconds = stamp / 1e6
                if seconds - last_print < 0.5:
                    continue
                last_print = seconds
                x, y = item.get("x_m", 0.0), item.get("y_m", 0.0)
                if target:
                    distance = f"{((x - target[0]) ** 2 + (y - target[1]) ** 2) ** 0.5:9.4f}"
                else:
                    distance = "        -"
                print(f"{seconds:8.2f} {x:9.4f} {y:9.4f} {distance}")


if __name__ == "__main__":
    sys.exit(main())
