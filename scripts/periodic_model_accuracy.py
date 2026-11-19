"""@file periodic_model_accuracy.py
@brief 把 periodic_prediction 报出的板面 Y 与真值逐帧比较，直接量出周期模板的绝对误差。

predict(sim_us) 给的是「当前时刻板面在哪」，所以与同刻真值直接相减即可。
这一项能把「周期偏差」「模板相位偏差」「跟踪偏置」三种原因分开：
  - 若误差随时间是缓慢漂移的斜坡 → 周期不准；
  - 若是接近恒定的偏置 → 模板相对跟踪输出有偏；
  - 若误差与真值同相位地摆动 → 模板幅度或相位不对。
实测参考：跟踪输出的板面 Y 本身误差约 100 mm（中位），而模板在 60 s 窗口下为
25 mm（中位）、最大 73 mm，即折叠平均把精度提高了约四倍。

注意 periodic_prediction 只在置信度 ≥ 0.85 时记录，因此看不到低置信度时段的模板质量；
要看那些时段请读 periodic_broadcast 里的 template_error_m 字段。

用法：python scripts/periodic_model_accuracy.py [run 目录]
"""

import bisect
import json
import statistics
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
    print(f"run {run.name}")
    if not stamps:
        print("没有真值")
        return
    for vehicle in (0, 1, 2, 3):
        path = run / f"companion_{vehicle}.jsonl"
        if not path.exists():
            continue
        rows = []
        with path.open(encoding="utf-8") as handle:
            for line in handle:
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                if item.get("kind") != "periodic_prediction":
                    continue
                t = item["sim_time_us"] / 1e6
                index = bisect.bisect_left(stamps, t)
                if index >= len(stamps) or abs(stamps[index] - t) > 0.05:
                    continue
                rows.append((t, item["y_m"], values[index]))
        if not rows:
            print(f"机 {vehicle}: 没有周期预测帧")
            continue
        errors = [p - truth for _, p, truth in rows]
        print(f"机 {vehicle}: {len(rows)} 帧，t={rows[0][0]:.1f}..{rows[-1][0]:.1f}")
        print(f"    误差 中位 {statistics.median(errors)*1000:+.1f} mm "
              f"均值 {statistics.fmean(errors)*1000:+.1f} mm "
              f"|e| 中位 {statistics.median(abs(e) for e in errors)*1000:.1f} mm "
              f"最大 {max(abs(e) for e in errors)*1000:.1f} mm")
        # 分段看误差是否随时间漂移（周期误差的特征）。
        for start in range(0, len(rows), max(1, len(rows) // 4)):
            chunk = rows[start:start + max(1, len(rows) // 4)]
            if len(chunk) < 10:
                continue
            chunk_errors = [p - truth for _, p, truth in chunk]
            print(f"    t={chunk[0][0]:6.1f}..{chunk[-1][0]:6.1f} "
                  f"误差 中位 {statistics.median(chunk_errors)*1000:+7.1f} mm "
                  f"|e| 中位 {statistics.median(abs(e) for e in chunk_errors)*1000:5.1f} mm")


if __name__ == "__main__":
    main()
