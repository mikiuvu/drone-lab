#!/usr/bin/env python3
# @file profile_pairs.py
# @brief 按时间分段汇总 score_comm_pair.py 的 pairs.csv，定位误差所在阶段。

"""Time-bucket profile of pairs.csv (read-only).

Usage:
    python tools/profile_pairs.py out/pair/pairs.csv [--arm off|on]
"""

import argparse
import csv
import math


def summary(rows):
    n = len(rows)
    xy = [row["xy"] for row in rows]
    yaw = [row["yaw"] for row in rows]
    z = [row["z"] for row in rows]
    return {
        "n": n,
        "xy_rmse": math.sqrt(sum(v * v for v in xy) / n),
        "xy_mean": sum(xy) / n,
        "xy_max": max(xy),
        "yaw_rmse_deg": math.degrees(math.sqrt(sum(v * v for v in yaw) / n)),
        "yaw_mean_deg": math.degrees(sum(yaw) / n),
        "yaw_max_deg": math.degrees(max(abs(v) for v in yaw)),
        "z_rmse": math.sqrt(sum(v * v for v in z) / n),
        "z_max_abs": max(abs(v) for v in z),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pairs", help="pairs.csv produced by score_comm_pair.py")
    parser.add_argument("--arm", default="off", choices=("off", "on"))
    arguments = parser.parse_args()

    rows = []
    with open(arguments.pairs, encoding="utf-8", newline="") as stream:
        for raw in csv.DictReader(stream):
            rows.append(
                {
                    "t": float(raw["t_s"]),
                    "xy": float(raw[f"{arguments.arm}_xy_err_m"]),
                    "yaw": float(raw[f"{arguments.arm}_yaw_err_rad"]),
                    "z": float(raw[f"{arguments.arm}_z_err_m"]),
                }
            )
    if not rows:
        raise SystemExit("pairs.csv has no rows")
    print(f"rows={len(rows)} t={rows[0]['t']:.3f}..{rows[-1]['t']:.3f}s arm={arguments.arm}")
    edges = [(0, 5), (5, 10), (10, 20), (20, 30), (30, 40), (40, 50), (50, 60), (60, 10**6)]
    for lo, hi in edges:
        bucket = [row for row in rows if lo <= row["t"] < hi]
        if not bucket:
            continue
        stats = summary(bucket)
        label = f"[{lo:>2},{hi:>2})" if hi < 10**6 else f"[{lo:>2},inf)"
        print(
            f"{label} n={stats['n']:>4} xy_rmse={stats['xy_rmse']:.6f} xy_max={stats['xy_max']:.6f} "
            f"yaw_rmse_deg={stats['yaw_rmse_deg']:>7.3f} yaw_mean_deg={stats['yaw_mean_deg']:+7.3f} "
            f"yaw_max_deg={stats['yaw_max_deg']:>7.3f} z_rmse={stats['z_rmse']:.6f} "
            f"z_max_abs={stats['z_max_abs']:.6f}"
        )
    for key, magnitude in (("xy", "xy"), ("yaw", "yaw"), ("z", "z")):
        top = sorted(rows, key=lambda row: -abs(row[magnitude]))[:3]
        print(f"--- top |{key}| ---")
        for row in top:
            print(
                f"t={row['t']:.3f} xy={row['xy']:.6f} yaw_deg={math.degrees(row['yaw']):+.3f} "
                f"z={row['z']:.9f}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
