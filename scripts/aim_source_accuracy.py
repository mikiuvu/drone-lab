"""@file aim_source_accuracy.py
@brief 把每次俯冲瞄准的落点与真值板面位置对比，按落点来源（nominal/linear/periodic）
       分别统计误差，用来判断某个来源值不值得用。

俯冲给出的 aim_y_m 是对 t+lead_s 时刻板面 Y 的预测，因此与真值在同一时刻比较。
压力面半宽为 67 mm。预测误差用于比较落点来源；是否有效接触还取决于机体轨迹、
姿态和到达时间，应结合 summarize_contact_guidance.py 的穿面误差及压力记录判断。

用法：python scripts/aim_source_accuracy.py [run 目录]
"""

import bisect
import json
import sys
from pathlib import Path

RUNS = Path("simulation/runtime")


def load_truth(run):
    stamps, values = [], []
    path = run / "armor_truth.jsonl"
    if not path.exists():
        return stamps, values
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            try:
                item = json.loads(line)
            except ValueError:
                continue
            stamps.append(item["sim_time_us"] / 1e6)
            values.append(item["y_m"] + 0.001205049455165863)
    order = sorted(range(len(stamps)), key=lambda i: stamps[i])
    return [stamps[i] for i in order], [values[i] for i in order]


def main():
    if len(sys.argv) > 1:
        run = Path(sys.argv[1])
    else:
        run = max((p for p in RUNS.glob("run_*") if p.is_dir()), key=lambda p: p.name)
    stamps, values = load_truth(run)
    print(f"run {run.name}，真值 {len(stamps)} 点")
    if not stamps:
        return
    by_source = {}
    for vehicle in (0, 1, 2, 3):
        path = run / f"companion_{vehicle}.jsonl"
        if not path.exists():
            continue
        print(f"--- 机 {vehicle}")
        with path.open(encoding="utf-8") as handle:
            for line in handle:
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                if item.get("kind") != "dive_aim":
                    continue
                hit = item["sim_time_us"] / 1e6 + item.get("lead_s", 0)
                index = bisect.bisect_left(stamps, hit)
                if index >= len(stamps) or abs(stamps[index] - hit) > 0.3:
                    continue
                truth = values[index]
                error = item["aim_y_m"] - truth
                # 只看「已提交」的落点：未提交的那些是飞行途中反复重算的中间值。
                if item.get("committed"):
                    source = str(item.get("aim_source", "?"))
                    by_source.setdefault(source, []).append(abs(error))
                print(f"    t={item['sim_time_us']/1e6:6.2f} 提前 {item.get('lead_s',0):.2f} s "
                      f"来源 {item.get('aim_source'):16s} 瞄 {item['aim_y_m']:+.3f} "
                      f"真值 {truth:+.3f} 误差 {error*1000:+6.1f} mm "
                      f"置信 {item.get('predicted_confidence',0):.2f} "
                      f"提交={item.get('committed')}")
    print("=== 各落点来源的绝对误差（只统计已提交的落点）")
    for source, errors in sorted(by_source.items()):
        errors.sort()
        print(f"    {source:16s} {len(errors):3d} 次  "
              f"中位 {errors[len(errors)//2]*1000:6.1f} mm  "
              f"最小 {errors[0]*1000:6.1f}  最大 {errors[-1]*1000:6.1f}")


if __name__ == "__main__":
    main()
