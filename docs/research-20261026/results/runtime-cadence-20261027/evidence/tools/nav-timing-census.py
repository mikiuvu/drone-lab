"""Read-only census of navigation-tick cadence for the profile arm run_20261027_043700.

Uses the navigation_timing rows emitted while DRONE_PROFILE_RUNTIME=1: each row
carries the navigation slot wall clock and the setpoint submit wall clock, so the
cadence here is measured on the same steady clock the runner uses.
"""
import bisect
import json
import sys
from pathlib import Path

RUN = Path(sys.argv[1] if len(sys.argv) > 1 else
           "/mnt/d/Robomaster code/drone/simulation/runtime/run_20261027_043700")
OUT = Path(__file__).with_name("nav-timing-census.json")


def rows(path):
    with path.open(encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            try:
                yield line_no, json.loads(line)
            except json.JSONDecodeError:
                continue


def percentile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(len(ordered) * q / 100))]


def gap_block(gaps):
    values = [gap for _, _, gap in gaps]
    worst = sorted(gaps, key=lambda item: -item[2])[:8]
    return {
        "count": len(gaps),
        "p50_ms": round(percentile(values, 50), 1) if values else None,
        "p99_ms": round(percentile(values, 99), 1) if values else None,
        "max_ms": round(max(values), 1) if values else None,
        "over_100ms": sum(1 for value in values if value >= 100),
        "at_or_over_500ms": sum(1 for value in values if value >= 500),
        "worst": [
            {"sim_start_s": round(start / 1e6, 3),
             "sim_end_s": round(end / 1e6, 3),
             "gap_ms": round(gap, 1)}
            for start, end, gap in worst
        ],
    }


report = {}
for vehicle in range(4):
    nav, unrecoverable, latched = [], [], 0
    wall_lines, wall_vals, intention = [], [], []
    for line_no, row in rows(RUN / f"companion_{vehicle}.jsonl"):
        wall = row.get("receive_wall_us")
        if wall:
            wall_lines.append(line_no)
            wall_vals.append(wall)
        if row.get("kind") == "control_intention":
            intention.append((row.get("sim_time_us"), line_no))
        kind = row.get("kind")
        if kind == "navigation_timing":
            nav.append(row)
            if row.get("setpoint_gap_latched"):
                latched += 1
        elif kind == "unrecoverable":
            unrecoverable.append({"sim_s": round(row.get("sim_time_us", 0) / 1e6, 3),
                                  "reason": row.get("reason")})
    nav_gaps = [(a["sim_time_us"], b["sim_time_us"],
                 (b["navigation_wall_us"] - a["navigation_wall_us"]) / 1e3)
                for a, b in zip(nav, nav[1:])]
    submit_gaps = [(a["sim_time_us"], b["sim_time_us"],
                    (b["setpoint_submit_wall_us"] - a["setpoint_submit_wall_us"]) / 1e3)
                   for a, b in zip(nav, nav[1:])
                   if a.get("setpoint_submit_wall_us") and b.get("setpoint_submit_wall_us")]
    # Same bracketing as the run_20261027_035253 census so the two runs compare directly.
    bracketed = []
    for (s0, n0), (s1, n1) in zip(intention, intention[1:]):
        if s1 - s0 <= 100_000:
            continue
        i0 = bisect.bisect_left(wall_lines, n0) - 1
        i1 = bisect.bisect_left(wall_lines, n1) - 1
        w0 = wall_vals[i0] if i0 >= 0 else None
        w1 = wall_vals[i1] if i1 >= 0 else None
        bracketed.append({
            "sim_start_s": round(s0 / 1e6, 3),
            "sim_end_s": round(s1 / 1e6, 3),
            "sim_gap_ms": round((s1 - s0) / 1e3, 1),
            "wall_gap_ms_lower_bound": None if w0 is None or w1 is None
            else round((w1 - w0) / 1e3, 1),
        })
    bracketed.sort(key=lambda item: -(item["wall_gap_ms_lower_bound"] or 0))
    report[str(vehicle)] = {
        "navigation_timing_rows": len(nav),
        "setpoint_gap_latched_rows": latched,
        "navigation_wall_gap": gap_block(nav_gaps),
        "setpoint_submit_wall_gap": gap_block(submit_gaps),
        "control_intention_sim_gaps_over_100ms": len(bracketed),
        "control_intention_bracketed_top": bracketed[:8],
        "unrecoverable": unrecoverable,
    }

OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps({v: {"nav_rows": r["navigation_timing_rows"],
                      "max_nav_gap_ms": r["navigation_wall_gap"]["max_ms"],
                      "nav_over_100ms": r["navigation_wall_gap"]["over_100ms"],
                      "submit_over_500ms": r["setpoint_submit_wall_gap"]["at_or_over_500ms"],
                      "latched": r["setpoint_gap_latched_rows"],
                      "unrecoverable": len(r["unrecoverable"])}
                  for v, r in report.items()}, ensure_ascii=False))
