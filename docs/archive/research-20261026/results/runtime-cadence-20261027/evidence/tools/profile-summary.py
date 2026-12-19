"""Read-only summary of the RuntimeProfile arm (run_20261027_043700).

Reports per-vehicle navigation_timing cadence, actual setpoint submit cadence,
the end-of-run RuntimeProfile stage table, and unrecoverable events.
"""
import json
import statistics
from pathlib import Path

RUN = Path(r"D:\Robomaster code\drone\simulation\runtime\run_20261027_043700")
out = Path(__file__).with_name("profile-summary.json")

def rows(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            try:
                yield json.loads(line)
            except json.JSONDecodeError:
                continue

def pct(values, q):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(len(ordered) * q / 100))]

summary = {}
for vehicle in range(4):
    nav, submits, stages, unrec = [], [], None, []
    for row in rows(RUN / f"companion_{vehicle}.jsonl"):
        kind = row.get("kind")
        if kind == "navigation_timing":
            nav.append(row)
            if row.get("setpoint_submit_wall_us"):
                submits.append(row["setpoint_submit_wall_us"])
        elif kind == "runtime_profile":
            stages = row.get("stages")
        elif kind == "unrecoverable":
            unrec.append({"sim_s": row.get("sim_time_us", 0) / 1e6, "reason": row.get("reason")})
    nav_gaps = [(b - a) / 1e3 for a, b in zip([r["navigation_wall_us"] for r in nav],
                                              [r["navigation_wall_us"] for r in nav][1:])]
    sub_gaps = [(b - a) / 1e3 for a, b in zip(submits, submits[1:])]
    summary[str(vehicle)] = {
        "navigation_timing_rows": len(nav),
        "navigation_timing_with_setpoint_submit": len(submits),
        "nav_tick_gap_ms": {
            "count": len(nav_gaps),
            "p50": round(pct(nav_gaps, 50), 1) if nav_gaps else None,
            "p99": round(pct(nav_gaps, 99), 1) if nav_gaps else None,
            "max": round(max(nav_gaps), 1) if nav_gaps else None,
            "over_100ms": sum(1 for g in nav_gaps if g >= 100),
            "over_500ms": sum(1 for g in nav_gaps if g >= 500),
        },
        "setpoint_submit_gap_ms": {
            "count": len(sub_gaps),
            "p50": round(pct(sub_gaps, 50), 1) if sub_gaps else None,
            "p99": round(pct(sub_gaps, 99), 1) if sub_gaps else None,
            "max": round(max(sub_gaps), 1) if sub_gaps else None,
            "over_500ms": sum(1 for g in sub_gaps if g >= 500),
        },
        "worst_nav_gaps_ms": sorted([round(g, 1) for g in nav_gaps], reverse=True)[:6],
        "unrecoverable": unrec,
        "stages": stages,
    }

out.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps({v: {"nav_rows": s["navigation_timing_rows"],
                      "nav_max_ms": s["nav_tick_gap_ms"]["max"],
                      "nav_over500": s["nav_tick_gap_ms"]["over_500ms"],
                      "submit_over500": s["setpoint_submit_gap_ms"]["over_500ms"],
                      "unrecoverable": len(s["unrecoverable"])} for v, s in summary.items()},
                 ensure_ascii=False))
