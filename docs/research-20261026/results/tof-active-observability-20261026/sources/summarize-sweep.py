"""Summarise the 12-angle yaw sweep with the production-style geometric criterion.

Each sweep row already carries hits_4m, min_eigen_4m, max_eigen_4m, prod_threshold_4m and
max_cross_4m, so an angle counts as feasible only when all of the following hold together:

  hits_4m >= 8
  max_cross_4m > 0.20                 (>=2 normals with a real cross product)
  min_eigen_4m > prod_threshold_4m    (prod_threshold_4m == max(0.1, max_eigen_4m*1e-3))

The best angle is the feasible angle with the largest min_eigen_4m (weak-direction information),
ties broken by hits_4m; the return count is secondary. The source is the derived JSON-lines file,
not the raw capture.
"""

import json
import sys
from collections import defaultdict
from pathlib import Path

HITS_MIN = 8
CROSS_MIN = 0.20


def feasible(row):
    return (row["hits_4m"] >= HITS_MIN
            and row["max_cross_4m"] > CROSS_MIN
            and row["min_eigen_4m"] > row["prod_threshold_4m"])


def main():
    source = Path(sys.argv[1])
    out_json = Path(sys.argv[2])
    groups = defaultdict(list)
    for line in source.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line.startswith("{"):
            continue
        row = json.loads(line)
        if "sweep_yaw_deg" in row:
            groups[row["label"]].append(row)

    summary = {}
    for label, rows in groups.items():
        rows.sort(key=lambda r: r["sweep_yaw_deg"])
        ok = [r for r in rows if feasible(r)]
        best = max(ok, key=lambda r: (r["min_eigen_4m"], r["hits_4m"])) if ok else None
        summary[label] = {
            "n_angles": len(rows),
            "n_feasible": len(ok),
            "feasible_yaw_deg": [r["sweep_yaw_deg"] for r in ok],
            "best": ({"sweep_yaw_deg": best["sweep_yaw_deg"], "hits_4m": best["hits_4m"],
                      "min_eigen_4m": best["min_eigen_4m"], "max_eigen_4m": best["max_eigen_4m"],
                      "prod_threshold_4m": best["prod_threshold_4m"],
                      "max_cross_4m": best["max_cross_4m"]} if best else None),
            "max_min_eigen_any_angle": max(r["min_eigen_4m"] for r in rows),
        }
    out_json.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n",
                        encoding="utf-8")

    print("| label | feasible/total | best yaw | hits | min_eig | max_eig | threshold | cross |")
    print("|---|---|---|---|---|---|---|---|")
    for label, s in summary.items():
        b = s["best"]
        if b:
            print(f"| {label} | {s['n_feasible']}/{s['n_angles']} | {b['sweep_yaw_deg']:.0f} | "
                  f"{b['hits_4m']} | {b['min_eigen_4m']:.4g} | {b['max_eigen_4m']:.4g} | "
                  f"{b['prod_threshold_4m']:.4g} | {b['max_cross_4m']:.3f} |")
        else:
            print(f"| {label} | 0/{s['n_angles']} | - | - | "
                  f"(max {s['max_min_eigen_any_angle']:.4g}) | - | - | - |")


if __name__ == "__main__":
    main()
