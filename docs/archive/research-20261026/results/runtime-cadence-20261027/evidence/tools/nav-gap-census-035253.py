"""Read-only census of navigation-tick starvation windows in one run.

A navigation tick is the only place the runner submits an OFFBOARD setpoint
(runner.cpp:1495-1532), so the gap between consecutive control_intention rows is
the setpoint-submit cadence. control_intention rows carry no wall clock; the wall
span is bracketed by the nearest preceding rows that do carry receive_wall_us.
"""
import bisect, json
from pathlib import Path

RUN = Path(r"D:\Robomaster code\drone\simulation\runtime\run_20261027_035253")
LIMIT_US = 100_000

def scan(path):
    wall_lines, wall_vals, nav = [], [], []
    with path.open(encoding="utf-8") as f:
        for n, line in enumerate(f, 1):
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            w = r.get("receive_wall_us")
            if w:
                wall_lines.append(n); wall_vals.append(w)
            if r.get("kind") == "control_intention":
                nav.append((r.get("sim_time_us"), n))
    return wall_lines, wall_vals, nav

def wall_before(lines, vals, n):
    i = bisect.bisect_left(lines, n) - 1
    return vals[i] if i >= 0 else None

report = {}
for v in range(4):
    lines, vals, nav = scan(RUN / f"companion_{v}.jsonl")
    gaps = []
    for (s0, n0), (s1, n1) in zip(nav, nav[1:]):
        if s1 - s0 <= LIMIT_US:
            continue
        w0, w1 = wall_before(lines, vals, n0), wall_before(lines, vals, n1)
        gaps.append({
            "sim_start_s": round(s0 / 1e6, 3), "sim_end_s": round(s1 / 1e6, 3),
            "sim_gap_ms": round((s1 - s0) / 1e3, 1),
            "wall_gap_ms_lower_bound": None if w0 is None or w1 is None else round((w1 - w0) / 1e3, 1),
        })
    gaps.sort(key=lambda g: -(g["wall_gap_ms_lower_bound"] or 0))
    report[str(v)] = {
        "nav_ticks": len(nav),
        "gaps_over_100ms": len(gaps),
        "gaps_at_or_over_500ms_wall": sum(1 for g in gaps if (g["wall_gap_ms_lower_bound"] or 0) >= 500),
        "top_gaps": gaps[:8],
    }
out = Path(__file__).with_name("nav-gap-census.json")
out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps({v: {"gaps": r["gaps_over_100ms"], "over500": r["gaps_at_or_over_500ms_wall"]} for v, r in report.items()}))
