"""同步与错相回放的逐 tick 对照：IMU/高度一致性、XY 有效率与失效时间段、XY 误差时间线。

主结果是整段 1000 tick 窗口；`--eval-start` 参数按绝对仿真时间与 t_s 比较，因此
start=7、eval-start=3 时整段窗口都在统计内，第二个窗口（t >= 传入绝对时间）只是
显式二级诊断，不替代主表。

真值按 Trajectory::Position 的同一规则线性插值（端点截断 + 相邻样本线性），
误差只用于定位失效段，不参与任何门限或算法判断。
"""
import json
import math
import sys


def load_truth(path, vehicle=0):
    samples = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            record = json.loads(line)
            if record.get("vehicle") != vehicle:
                continue
            samples.append((record["sim_time_us"] * 1e-6, record["x_m"], record["y_m"]))
    samples.sort(key=lambda item: item[0])
    return samples


def truth_at(samples, t_s):
    if t_s <= samples[0][0]:
        return samples[0][1], samples[0][2]
    if t_s >= samples[-1][0]:
        return samples[-1][1], samples[-1][2]
    low, high = 0, len(samples) - 1
    while low + 1 < high:
        middle = (low + high) // 2
        if samples[middle][0] <= t_s:
            low = middle
        else:
            high = middle
    t0, x0, y0 = samples[low]
    t1, x1, y1 = samples[high]
    fraction = (t_s - t0) / (t1 - t0)
    return x0 + fraction * (x1 - x0), y0 + fraction * (y1 - y0)


def load_ticks(path):
    ticks = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            record = json.loads(line)
            if record.get("kind") == "tick":
                ticks.append(record)
    ticks.sort(key=lambda item: item["tick"])
    return ticks


def report(name, rows, label):
    if not rows:
        print(f"{name} [{label}]: no ticks")
        return
    rmse = math.sqrt(sum(row[2] ** 2 for row in rows) / len(rows))
    worst = max(rows, key=lambda row: row[2])
    invalid = [row for row in rows if not row[3]]
    runs = []
    start = None
    for row in rows:
        if not row[3]:
            if start is None:
                start = row[0]
        elif start is not None:
            runs.append((start, row[0] - 1))
            start = None
    if start is not None:
        runs.append((start, rows[-1][0]))
    longest = max(runs, key=lambda item: item[1] - item[0]) if runs else None
    print(f"{name} [{label}]: ticks={len(rows)} invalid={len(invalid)} rmse={rmse:.9f} "
          f"max={worst[2]:.9f}@tick{worst[0]}(t={worst[1]:.2f}s,valid={worst[3]},mode={worst[4]})")
    if longest is None:
        print(f"{name} [{label}]: longest_invalid_run=none runs=none")
    else:
        a, b = longest
        print(f"{name} [{label}]: longest_invalid_run=ticks[{a}..{b}] "
              f"({a * 0.01 + 7.0:.2f}..{b * 0.01 + 7.0:.2f}s) len={b - a + 1} runs={len(runs)}")
        for run_start, run_end in runs[:12]:
            print(f"    run ticks[{run_start}..{run_end}] "
                  f"({run_start * 0.01 + 7.0:.2f}..{run_end * 0.01 + 7.0:.2f}s) len={run_end - run_start + 1}")


def main():
    truth = load_truth(sys.argv[1])
    sync = load_ticks(sys.argv[2])
    phase = load_ticks(sys.argv[3])
    # 二级诊断窗口起点：绝对仿真时间，与驱动里 `t_s < evaluation_start_s` 的比较口径一致。
    diagnostic_start_abs_s = float(sys.argv[4])

    if len(sync) != len(phase):
        print("tick count differs")
        return 1

    mismatch = 0
    for a, b in zip(sync, phase):
        for key in ("imu_yaw", "imu_acc", "height_z", "t_us", "tick"):
            if json.dumps(a[key]) != json.dumps(b[key]):
                mismatch += 1
                print(f"tick {a['tick']}: input {key} differs")
    print(f"ticks={len(sync)} imu_height_bit_mismatch={mismatch}")

    for name, ticks in (("sync", sync), ("phase", phase)):
        rows = []
        for tick in ticks:
            t_s = tick["t_us"] * 1e-6
            tx, ty = truth_at(truth, t_s)
            rows.append((tick["tick"], t_s, math.hypot(tick["pose"][0] - tx, tick["pose"][1] - ty),
                         tick["xy_valid"], tick["mode"]))
        report(name, rows, "full window")
        report(name, [row for row in rows if row[1] >= diagnostic_start_abs_s],
               f"diagnostic t>={diagnostic_start_abs_s:.2f}s")
    return 1 if mismatch else 0


if __name__ == "__main__":
    sys.exit(main())
